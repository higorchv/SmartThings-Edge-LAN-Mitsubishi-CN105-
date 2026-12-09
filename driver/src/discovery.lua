local log = require "log"

local discovery = {}

local MAX_DEVICES = 5

function discovery.handle_discovery(driver, _opts, _should_continue)
  local existing = driver:get_devices()
  local count = #existing

  if count >= MAX_DEVICES then
    log.info(string.format("Limite de %d aparelhos atingido; nenhum novo card criado.", MAX_DEVICES))
    return
  end

  local next_num = count + 1
  local dni = string.format("mitsubishi-cn105-%d-%d", next_num, os.time())
  local label = string.format("Ar Mitsubishi %d", next_num)

  local metadata = {
    type = "LAN",
    device_network_id = dni,
    label = label,
    profile = "mitsubishi-ac",
    manufacturer = "Mitsubishi Electric",
    model = "CN105-LAN",
    vendor_provided_label = label,
  }

  log.info("Criando dispositivo LAN: " .. dni)
  driver:try_create_device(metadata)
end

return discovery
