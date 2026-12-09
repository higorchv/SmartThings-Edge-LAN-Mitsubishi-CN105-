local Driver       = require "st.driver"
local capabilities = require "st.capabilities"
local cosock       = require "cosock"
local socket       = require "cosock.socket"
local http         = cosock.asyncify "socket.http"
-- socket.http sobrescreve o settimeout() do socket com http.TIMEOUT (padrao 60 s) antes do connect
http.TIMEOUT = 2.5
local ltn12        = require "ltn12"
local json         = require "st.json"
local log          = require "log"
local discovery    = require "discovery"

local VANE_CAP_ID = "publicwinter41658.mitsubishiVane"
local TILE_CAP_ID = "publicwinter41658.mitsubishiTile"

local PREFERRED_PUSH_PORT    = 39555
local OFFLINE_FAIL_THRESHOLD = 3
local WATCHDOG_SILENCE_S     = 240
local DEG = "\xC2\xB0"
local DOT = "\xE2\x80\xA2"

local VANE_CAP_JSON = string.format([[
{
  "id": "%s",
  "version": 1,
  "status": "proposed",
  "name": "Mitsubishi Vane",
  "ephemeral": false,
  "attributes": {
    "vaneMode": {
      "schema": {
        "type": "object",
        "properties": {
          "value": { "type": "string", "enum": ["auto","1","2","3","4","5","swing"] }
        },
        "additionalProperties": false,
        "required": ["value"]
      },
      "setter": "setVaneMode",
      "enumCommands": []
    }
  },
  "commands": {
    "setVaneMode": {
      "name": "setVaneMode",
      "arguments": [
        {
          "name": "mode",
          "optional": false,
          "schema": { "type": "string", "enum": ["auto","1","2","3","4","5","swing"] }
        }
      ],
      "sensitive": false
    }
  }
}
]], VANE_CAP_ID)

local TILE_CAP_JSON = string.format([[
{
  "id": "%s",
  "version": 1,
  "status": "proposed",
  "name": "Mitsubishi Tile",
  "ephemeral": false,
  "attributes": {
    "status": {
      "schema": {
        "type": "object",
        "properties": {
          "value": { "type": "string", "maxLength": 40 }
        },
        "additionalProperties": false,
        "required": ["value"]
      },
      "enumCommands": []
    }
  },
  "commands": {}
}
]], TILE_CAP_ID)

local vane_cap = capabilities.build_cap_from_json_string(VANE_CAP_JSON)
local tile_cap = capabilities.build_cap_from_json_string(TILE_CAP_JSON)

-- Mapeamentos bidirecionais SmartThings (thermostatMode) <-> CN105
local MODE_CN105_TO_ST = { COOL = "cool", HEAT = "heat", DRY = "dryair", FAN = "fanonly", AUTO = "auto" }
local MODE_ST_TO_CN105 = { cool = "COOL", heat = "HEAT", dryair = "DRY", dry = "DRY", fanonly = "FAN", fan = "FAN", auto = "AUTO" }

-- 5 estagios reais (Auto, Baixa, Media, Alta, Turbo)
local FAN_CN105_TO_ST  = { AUTO = "auto", QUIET = "low", ["1"] = "low", ["2"] = "medium", ["3"] = "high", ["4"] = "turbo" }
local FAN_ST_TO_CN105  = { auto = "AUTO", quiet = "1", sleep = "1", low = "1", medium = "2", high = "3", turbo = "4" }

local VANE_CN105_TO_ST = { AUTO = "auto", ["1"] = "1", ["2"] = "2", ["3"] = "3", ["4"] = "4", ["5"] = "5", SWING = "swing" }
local VANE_ST_TO_CN105 = { auto = "AUTO", ["1"] = "1", ["2"] = "2", ["3"] = "3", ["4"] = "4", ["5"] = "5", swing = "SWING" }

local SUPPORTED_MODES     = { "off", "cool", "heat", "dryair", "fanonly", "auto" }
local SUPPORTED_FAN_MODES = { "auto", "low", "medium", "high", "turbo" }

local TILE_MODE_LABEL = {
  cool    = "Frio",
  heat    = "Calor",
  dryair  = "Seco",
  fanonly = "Vent.",
  auto    = "Auto",
}

local function trim(s)
  if type(s) ~= "string" then return nil end
  local t = s:match("^%s*(.-)%s*$")
  return (t ~= "") and t or nil
end

local function get_esp_ip(device)
  local ip = trim(device.preferences and device.preferences.ipAddress)
  if not ip then return nil end
  local a, b, c, d = ip:match("^(%d+)%.(%d+)%.(%d+)%.(%d+)$")
  a, b, c, d = tonumber(a), tonumber(b), tonumber(c), tonumber(d)
  if a and b and c and d and a <= 255 and b <= 255 and c <= 255 and d <= 255 then
    return ip
  end
  return nil
end

local function get_hub_ip(driver)
  local ip = driver.hub_ipv4 or (driver.environment_info and driver.environment_info.hub_ipv4)
  if type(ip) == "string" and ip ~= "" and ip ~= "0.0.0.0" then
    return ip
  end
  return nil
end

local function get_api_token(device)
  return trim(device.preferences and device.preferences.apiToken)
end

local function http_request(method, url, token)
  local resp = {}
  local call_ok, ok, code = pcall(http.request, {
    url = url,
    method = method,
    headers = {
      ["Content-Length"] = "0",
      ["Connection"] = "close",
      ["X-Api-Token"] = token,
    },
    sink = ltn12.sink.table(resp),
  })
  if not call_ok then
    log.warn(string.format("HTTP %s %s excecao: %s", method, url, tostring(ok)))
    return nil, "exception"
  end
  if not ok or type(code) ~= "number" or code < 200 or code >= 300 then
    log.warn(string.format("HTTP %s %s falhou: code=%s", method, url, tostring(code)))
    return nil, code
  end
  return table.concat(resp), code
end

local function emit_tile_status(device)
  local power = device:get_field("last_power")
  if not power then
    local sw = device:get_latest_state("main", capabilities.switch.ID, capabilities.switch.switch.NAME)
    power = (sw == "on") and "ON" or "OFF"
  end

  local room = device:get_field("last_room")
  if type(room) ~= "number" then
    room = device:get_latest_state("main", capabilities.temperatureMeasurement.ID, capabilities.temperatureMeasurement.temperature.NAME)
  end

  local mode = device:get_field("last_active_mode") or "cool"
  local sp   = device:get_field("last_setpoint")
  if type(sp) ~= "number" then
    sp = device:get_latest_state("main", capabilities.thermostatCoolingSetpoint.ID, capabilities.thermostatCoolingSetpoint.coolingSetpoint.NAME) or 24
  end

  if power ~= "ON" then
    if type(room) == "number" then
      local r = math.max(10, math.min(40, math.floor(room + 0.5)))
      device:emit_event(tile_cap.status("off_" .. tostring(r)))
    else
      device:emit_event(tile_cap.status("off"))
    end
    return
  end

  local m_label = TILE_MODE_LABEL[mode] or "Ligado"
  local prefix  = (type(room) == "number")
    and string.format("%d%sC %s ", math.floor(room + 0.5), DEG, DOT)
    or ""

  if mode == "dryair" or mode == "fanonly" then
    device:emit_event(tile_cap.status(prefix .. m_label))
  else
    device:emit_event(tile_cap.status(string.format("%s%s %d%s", prefix, m_label, math.floor(sp + 0.5), DEG)))
  end
end

local function emit_static_metadata(device)
  local meta_opts = { visibility = { displayed = false }, state_change = true }
  device:emit_event(capabilities.thermostatMode.supportedThermostatModes(SUPPORTED_MODES, meta_opts))
  device:emit_event(capabilities.airConditionerFanMode.supportedAcFanModes(SUPPORTED_FAN_MODES, meta_opts))
  device:emit_event(capabilities.thermostatCoolingSetpoint.coolingSetpointRange({
    value = { minimum = 16, maximum = 31, step = 1 },
    unit = "C",
  }, meta_opts))
end

local function mark_online(device)
  device:online()
  device:set_field("is_offline", false)
  device:set_field("consec_net_fails", 0)
  device:set_field("last_rx_ts", os.time())
end

local function mark_offline(device)
  device:offline()
  device:set_field("is_offline", true)
end

local function register_net_failure(device, force_offline)
  local fails = (device:get_field("consec_net_fails") or 0) + 1
  device:set_field("consec_net_fails", fails)
  if force_offline or fails >= OFFLINE_FAIL_THRESHOLD then
    mark_offline(device)
  end
end

local function apply_state_json(device, body)
  if not body or body == "" then return false end
  local ok, data = pcall(json.decode, body)
  if not ok or type(data) ~= "table" then
    log.warn("JSON invalido recebido do ESP32")
    return false
  end

  mark_online(device)

  if not device:get_field("meta_synced") then
    emit_static_metadata(device)
    device:set_field("meta_synced", true)
  end

  -- Evita sobrescrever estado real antes do 1o frame CN105 apos boot/OTA
  local synced   = (data.synced ~= false)
  local has_room = (data.has_room ~= false)

  if synced then
    if data.mode and MODE_CN105_TO_ST[data.mode] then
      device:set_field("last_active_mode", MODE_CN105_TO_ST[data.mode], { persist = true })
    end

    if data.power == "ON" then
      device:set_field("last_power", "ON")
      device:emit_event(capabilities.switch.switch.on())
      local st_mode = (data.mode and MODE_CN105_TO_ST[data.mode]) or device:get_field("last_active_mode") or "cool"
      device:emit_event(capabilities.thermostatMode.thermostatMode(st_mode))
    elseif data.power == "OFF" then
      device:set_field("last_power", "OFF")
      device:emit_event(capabilities.switch.switch.off())
      device:emit_event(capabilities.thermostatMode.thermostatMode("off"))
    end

    if type(data.temp) == "number" then
      local t = math.max(16, math.min(31, math.floor(data.temp + 0.5)))
      device:set_field("last_setpoint", t, { persist = true })
      device:emit_event(capabilities.thermostatCoolingSetpoint.coolingSetpoint({ value = t, unit = "C" }))
    end

    if data.fan and FAN_CN105_TO_ST[data.fan] then
      device:emit_event(capabilities.airConditionerFanMode.fanMode(FAN_CN105_TO_ST[data.fan]))
    end

    if data.vane and VANE_CN105_TO_ST[data.vane] then
      device:emit_event(vane_cap.vaneMode(VANE_CN105_TO_ST[data.vane]))
    end
  end

  if has_room and type(data.room) == "number" then
    device:set_field("last_room", data.room)
    device:emit_event(capabilities.temperatureMeasurement.temperature({ value = data.room, unit = "C" }))
  end

  if synced or has_room then
    emit_tile_status(device)
  end

  return true
end

local function subscribe_and_sync(driver, device)
  local ip = get_esp_ip(device)
  if not ip then
    log.info("Aguardando configuracao de IPv4 valido do ESP32 nas Preferencias.")
    return
  end

  local hub_ip   = get_hub_ip(driver)
  local hub_port = driver.server_port
  local body, code
  local sub_ok   = false

  if hub_ip and hub_port then
    local sub_url = string.format("http://%s/subscribe?ip=%s&port=%d", ip, hub_ip, hub_port)
    body, code = http_request("POST", sub_url, get_api_token(device))
    sub_ok = (body ~= nil)
  else
    body, code = http_request("GET", string.format("http://%s/state", ip))
  end

  device:set_field("hub_subscribed", sub_ok)

  if body then
    apply_state_json(device, body)
  elseif type(code) ~= "number" then
    register_net_failure(device, false)
  end
end

local function send_cmd(device, query)
  local ip = get_esp_ip(device)
  if not ip then
    log.warn("Comando ignorado: configure o IP do ESP32 nas Preferencias.")
    return false
  end

  device:set_field("last_cmd_ts", os.time())
  local url = string.format("http://%s/cmd?%s", ip, query)
  local token = get_api_token(device)
  local resp, code = http_request("POST", url, token)

  -- 1 retry automatico em falha de rede/timeout ou 5xx (nao repete em 4xx)
  if not resp and (type(code) ~= "number" or code >= 500) then
    socket.sleep(0.25)
    resp, code = http_request("POST", url, token)
  end
  if code == 401 then
    log.warn("ESP32 recusou o comando (401): confira o Token da API nas Preferencias e no secrets.h.")
  end

  device:set_field("last_cmd_ts", os.time())

  if not resp then
    -- Apenas falhas de socket/rede contam para Offline (qualquer HTTP 4xx/5xx prova ESP32 vivo)
    if type(code) ~= "number" then
      register_net_failure(device, false)
    end
    return false
  end

  mark_online(device)
  return true
end

-- receive("*l") nao tem limite: uma linha gigante sem \n esgotaria a memoria do driver.
-- Leitura byte a byte e simples e barata aqui: o LuaSocket bufferiza o recv e as requisicoes do ESP32 tem ~200 B
local MAX_LINE = 512
local function read_line(client)
  local buf = {}
  for _ = 1, MAX_LINE do
    local c = client:receive(1)
    if not c then return nil end
    if c == "\n" then return (table.concat(buf):gsub("\r$", "")) end
    buf[#buf + 1] = c
  end
  return nil
end

-- Servidor HTTP local no Hub (porta preferencial 39555; backlog 16 p/ ate 5 unidades simultaneas)
local function start_push_server(driver)
  local server = assert(socket.tcp())
  pcall(function() server:setoption("reuseaddr", true) end)
  local bound = server:bind("0.0.0.0", PREFERRED_PUSH_PORT)
  if not bound then
    pcall(function() server:close() end)
    server = assert(socket.tcp())
    assert(server:bind("0.0.0.0", 0))
  end
  assert(server:listen(16))
  local _, port = server:getsockname()
  driver.server_port = port
  log.info(string.format("Servidor push LAN ativo na porta %d", port))

  cosock.spawn(function()
    while true do
      local client, err = server:accept()
      if client then
        cosock.spawn(function()
          local peer_ip, req_line, body
          pcall(function()
            client:settimeout(3)
            peer_ip = client:getpeername()
            if type(peer_ip) == "string" then
              peer_ip = peer_ip:gsub("^::[fF][fF][fF][fF]:", "")
            end

            req_line = read_line(client)
            if not req_line then return end

            local content_len = 0
            local hdr_count = 0
            while hdr_count < 32 do
              local hdr = read_line(client)
              if not hdr or hdr == "" then break end
              hdr_count = hdr_count + 1
              local cl = hdr:lower():match("^content%-length:%s*(%d+)")
              if cl then content_len = tonumber(cl) or 0 end
            end

            body = ""
            if content_len > 0 and content_len < 4096 then
              body = client:receive(content_len) or ""
            end

            -- Content-Length: 0 evita bytes pendentes no RX do HTTPClient (teardown FIN limpo)
            client:send("HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
          end)
          pcall(function() client:close() end)

          if req_line and req_line:find("^POST /event[ ?]") and body and body ~= "" then
            pcall(function()
              -- Aceita apenas o IP cadastrado: sem fallback, qualquer host da LAN forjaria o estado
              local matched = false
              for _, dev in ipairs(driver:get_devices()) do
                if peer_ip and get_esp_ip(dev) == peer_ip then
                  dev:set_field("hub_subscribed", true)
                  apply_state_json(dev, body)
                  matched = true
                end
              end
              if not matched then
                log.warn("Push /event ignorado de IP nao cadastrado: " .. tostring(peer_ip))
              end
            end)
          end
        end, "push-client")
      else
        log.warn("Erro accept push server: " .. tostring(err))
        socket.sleep(1)
      end
    end
  end, "push-server")
end

-- Handlers de comandos do app SmartThings / Alexa
local function handle_switch_on(_driver, device, _cmd)
  if send_cmd(device, "power=ON") then
    local active_mode = device:get_field("last_active_mode") or "cool"
    device:set_field("last_power", "ON")
    device:emit_event(capabilities.switch.switch.on({ state_change = true }))
    device:emit_event(capabilities.thermostatMode.thermostatMode(active_mode))
    emit_tile_status(device)
  end
end

local function handle_switch_off(_driver, device, _cmd)
  if send_cmd(device, "power=OFF") then
    device:set_field("last_power", "OFF")
    device:emit_event(capabilities.switch.switch.off({ state_change = true }))
    device:emit_event(capabilities.thermostatMode.thermostatMode("off", { state_change = true }))
    emit_tile_status(device)
  end
end

local function set_mode_internal(device, st_mode)
  if st_mode == "off" then
    if send_cmd(device, "power=OFF") then
      device:set_field("last_power", "OFF")
      device:emit_event(capabilities.switch.switch.off({ state_change = true }))
      device:emit_event(capabilities.thermostatMode.thermostatMode("off", { state_change = true }))
      emit_tile_status(device)
    end
    return
  end
  local cn_mode = MODE_ST_TO_CN105[st_mode]
  if not cn_mode then return end
  if send_cmd(device, "power=ON&mode=" .. cn_mode) then
    device:set_field("last_power", "ON")
    device:set_field("last_active_mode", st_mode, { persist = true })
    device:emit_event(capabilities.switch.switch.on())
    device:emit_event(capabilities.thermostatMode.thermostatMode(st_mode, { state_change = true }))
    emit_tile_status(device)
  end
end

local function handle_thermostat_mode(_driver, device, cmd)
  local st_mode = cmd.args and cmd.args.mode
  if st_mode then set_mode_internal(device, st_mode) end
end

local function handle_setpoint(_driver, device, cmd)
  local raw = cmd.args and (cmd.args.setpoint or cmd.args.value)
  if type(raw) ~= "number" then return end

  -- Converte passos de +/-0,5 C da Alexa em passos inteiros de +/-1 C sem travar no botao "-"
  local cur = device:get_field("last_setpoint")
  if type(cur) ~= "number" then
    cur = device:get_latest_state("main", capabilities.thermostatCoolingSetpoint.ID, capabilities.thermostatCoolingSetpoint.coolingSetpoint.NAME) or 24
  end

  local t
  if raw < cur and (cur - raw) < 1.0 then
    t = math.floor(raw)
  elseif raw > cur and (raw - cur) < 1.0 then
    t = math.ceil(raw)
  else
    t = math.floor(raw + 0.5)
  end
  t = math.max(16, math.min(31, t))

  local active_mode = device:get_field("last_active_mode") or "cool"
  local query = "power=ON&temp=" .. tostring(t)
  if active_mode == "fanonly" or active_mode == "dryair" then
    active_mode = "cool"
    query = "power=ON&mode=COOL&temp=" .. tostring(t)
  end

  if send_cmd(device, query) then
    device:set_field("last_power", "ON")
    device:set_field("last_active_mode", active_mode, { persist = true })
    device:set_field("last_setpoint", t, { persist = true })
    device:emit_event(capabilities.switch.switch.on())
    device:emit_event(capabilities.thermostatMode.thermostatMode(active_mode))
    device:emit_event(capabilities.thermostatCoolingSetpoint.coolingSetpoint(
      { value = t, unit = "C" },
      { state_change = true }
    ))
    emit_tile_status(device)
  end
end

local function handle_fan_mode(_driver, device, cmd)
  local st_fan = cmd.args and cmd.args.fanMode
  local cn_fan = FAN_ST_TO_CN105[st_fan]
  if not cn_fan then return end
  if send_cmd(device, "fan=" .. cn_fan) then
    device:emit_event(capabilities.airConditionerFanMode.fanMode(st_fan, { state_change = true }))
  end
end

local function handle_vane_mode(_driver, device, cmd)
  local st_vane = cmd.args and cmd.args.mode
  local cn_vane = VANE_ST_TO_CN105[st_vane]
  if not cn_vane then return end
  if send_cmd(device, "vane=" .. cn_vane) then
    device:emit_event(vane_cap.vaneMode(st_vane, { state_change = true }))
  end
end

-- Lifecycles
local function device_added(_driver, device)
  device:set_field("last_power", "OFF")
  device:set_field("last_room", 22)
  device:set_field("last_active_mode", "cool", { persist = true })
  device:set_field("last_setpoint", 24, { persist = true })
  device:set_field("consec_net_fails", 0)
  device:set_field("last_cmd_ts", 0)
  emit_static_metadata(device)
  device:emit_event(capabilities.switch.switch.off())
  device:emit_event(capabilities.thermostatMode.thermostatMode("off"))
  device:emit_event(capabilities.airConditionerFanMode.fanMode("auto"))
  device:emit_event(capabilities.thermostatCoolingSetpoint.coolingSetpoint({ value = 24, unit = "C" }))
  device:emit_event(capabilities.temperatureMeasurement.temperature({ value = 22, unit = "C" }))
  device:emit_event(vane_cap.vaneMode("auto"))
  emit_tile_status(device)
end

local function device_init(driver, device)
  device:set_field("meta_synced", false)
  device:set_field("hub_subscribed", false)
  device:set_field("consec_net_fails", 0)
  device:set_field("last_cmd_ts", 0)
  emit_static_metadata(device)

  -- Sync inicial assincrono (1 s) p/ aguardar hub_ipv4 sem duplicar caso lan_info_changed ja tenha assinado
  device.thread:call_with_delay(1, function()
    if device:get_field("hub_subscribed") ~= true then
      subscribe_and_sync(driver, device)
    end
  end, "init-sync")

  -- Checagem leve em RAM (30 s): zero rede quando saudavel; recupera em <= 30 s apos qualquer falha
  device.thread:call_on_schedule(30, function()
    if not get_esp_ip(device) then return end
    local now      = os.time()
    local last_cmd = device:get_field("last_cmd_ts") or 0
    if (now - last_cmd) < 5 then return end

    local is_offline     = device:get_field("is_offline") == true
    local not_subscribed = device:get_field("hub_subscribed") ~= true
    local has_fails      = (device:get_field("consec_net_fails") or 0) > 0
    local last_rx        = device:get_field("last_rx_ts") or 0
    if is_offline or not_subscribed or has_fails or (now - last_rx) > WATCHDOG_SILENCE_S then
      log.info("Watchdog LAN: sincronizando com ESP32...")
      subscribe_and_sync(driver, device)
    end
  end, "lan-watchdog")
end

local function device_info_changed(driver, device, _event, args)
  local old_prefs = (args and args.old_st_store and args.old_st_store.preferences) or {}
  local new_ip = get_esp_ip(device)
  if new_ip and (new_ip ~= trim(old_prefs.ipAddress) or get_api_token(device) ~= trim(old_prefs.apiToken)) then
    device:set_field("hub_subscribed", false)
    device:set_field("consec_net_fails", 0)
    log.info("Preferencias do ESP32 atualizadas (" .. new_ip .. ") — sincronizando...")
    subscribe_and_sync(driver, device)
  end
end

local function lan_info_changed(driver, hub_ipv4)
  driver.hub_ipv4 = hub_ipv4
  log.info("IP do Hub atualizado para " .. tostring(hub_ipv4) .. " — re-assinando dispositivos.")
  for _, dev in ipairs(driver:get_devices()) do
    dev:set_field("hub_subscribed", false)
    cosock.spawn(function()
      subscribe_and_sync(driver, dev)
    end, "resub-" .. tostring(dev.id))
  end
end

local ac_driver = Driver("mitsubishi-cn105-lan", {
  discovery = discovery.handle_discovery,
  lifecycle_handlers = {
    added       = device_added,
    init        = device_init,
    infoChanged = device_info_changed,
  },
  lan_info_changed_handler = lan_info_changed,
  capability_handlers = {
    [capabilities.switch.ID] = {
      [capabilities.switch.commands.on.NAME]  = handle_switch_on,
      [capabilities.switch.commands.off.NAME] = handle_switch_off,
    },
    [capabilities.thermostatMode.ID] = {
      [capabilities.thermostatMode.commands.setThermostatMode.NAME] = handle_thermostat_mode,
      [capabilities.thermostatMode.commands.off.NAME]               = handle_switch_off,
      [capabilities.thermostatMode.commands.cool.NAME]              = function(_, dev) set_mode_internal(dev, "cool") end,
      [capabilities.thermostatMode.commands.heat.NAME]              = function(_, dev) set_mode_internal(dev, "heat") end,
      [capabilities.thermostatMode.commands.auto.NAME]              = function(_, dev) set_mode_internal(dev, "auto") end,
    },
    [capabilities.thermostatCoolingSetpoint.ID] = {
      [capabilities.thermostatCoolingSetpoint.commands.setCoolingSetpoint.NAME] = handle_setpoint,
    },
    [capabilities.airConditionerFanMode.ID] = {
      [capabilities.airConditionerFanMode.commands.setFanMode.NAME] = handle_fan_mode,
    },
    [vane_cap.ID] = {
      [vane_cap.commands.setVaneMode.NAME] = handle_vane_mode,
    },
  },
})

start_push_server(ac_driver)
ac_driver:run()
