# Mitsubishi Electric Split (CN105) — Integração Local SmartThings Edge (LAN)

Integração **100% local (Wi-Fi/LAN)** entre condicionadores de ar **Mitsubishi Electric** equipados com porta serial **CN105** (validado em produção na linha MSZ-GC22/25/50) e o **Samsung SmartThings Hub** (com suporte a Alexa), sem nuvem proprietária, sem Home Assistant, sem MQTT e sem bibliotecas externas no firmware.

> **Referência do protocolo CN105:** A engenharia da comunicação serial CN105 (frames, checksum, handshakes, decodificação de temperatura estendida e polling) baseou-se no projeto comunitário [MitsubishiCN105ESPHome](https://github.com/MitsubishiCN105ESPHome/MitsubishiCN105ESPHome).

---

## Sumário

1. [Arquitetura e Recursos](#1-arquitetura-e-recursos)
2. [Estrutura do Repositório](#2-estrutura-do-repositório)
3. [Lista de Materiais (BOM)](#3-lista-de-materiais-bom)
4. [Esquema de Ligação e Segurança Elétrica (CN105)](#4-esquema-de-ligação-e-segurança-elétrica-cn105)
5. [Passo a Passo Completo de Instalação](#5-passo-a-passo-completo-de-instalação)
6. [API HTTP Local, OTA e Diagnóstico (`/state`)](#6-api-http-local-ota-e-diagnóstico-state)
7. [Solução de Problemas (Troubleshooting)](#7-solução-de-problemas-troubleshooting)
8. [Guia de Adaptação para Outras Marcas de Ar-Condicionado](#8-guia-de-adaptação-para-outras-marcas-de-ar-condicionado)
9. [Créditos e Licença](#9-créditos-e-licença)

---

## 1. Arquitetura e Recursos

```text
+-----------------------+    CN105 (5V UART)    +--------------------+   HTTP/JSON LAN   +----------------------+
|  Evaporadora Split    | <===================> |  Conversor 5V<->3V | <===============> |   SmartThings Hub    |
|  Mitsubishi Electric  |   2400 bps (8E1)      |  + XIAO ESP32-C6   |  POST /cmd        |   Edge Driver (Lua)  |
|  (Placa Principal)    |                       |  (v4.1.0-lan)      |  POST /subscribe  |   Porta push: 39555  |
+-----------------------+                       +--------------------+  POST /event <--- +----------------------+
```

* **Sincronização bidirecional em tempo real (~1–3 s):** qualquer alteração feita no controle remoto infravermelho físico da Mitsubishi é lida via CN105 e enviada imediatamente ao Hub SmartThings via push HTTP (`POST /event`).
* **Controle completo no SmartThings e Alexa:**
  * Liga/Desliga (`switch` + `thermostatMode: off`)
  * Modos: `Frio (cool)`, `Calor (heat)`, `Seco (dryair)`, `Ventilação (fanonly)` e `Auto (auto)`
  * Setpoint de temperatura (`16–31 °C`, com conversão automática dos incrementos de `±0,5 °C` da Alexa para passos inteiros de `±1 °C`)
  * Velocidade da ventilação: `Auto`, `Baixa`, `Média`, `Alta`, `Turbo`
  * Aleta vertical (*vane*): `Auto`, posições `1–5` e `Swing`
  * Temperatura ambiente real lida do termistor interno da evaporadora (com histerese Schmitt `0,55 °C` e *throttle* de `60 s` para evitar spam na rede)
* **Firmware autônomo e resiliente (`v4.1.0-lan`):**
  * Driver CN105 nativo não-bloqueante (zero dependências externas).
  * Wi-Fi travado em `802.11b/g/n`, largura `20 MHz`, `15 dBm` e `WIFI_PS_NONE` para eliminar desconexões silenciosas ("link zumbi") comuns em roteadores Wi-Fi 6 / TWT.
  * Watchdog anti-zumbi em L7, backoff exponencial com *jitter*, failsafe de 15 min offline e *Hardware Task Watchdog* (`30 s`).
  * **Sincronização UART ↔ Rede:** o push HTTP aguarda o barramento CN105 ficar ocioso (`IDLE`/`DISCONNECTED` e `rxPos == 0`), evitando perda de frames seriais durante timeouts de rede.
  * **LED blackout operacional:** piscada rápida (`200 ms`) sem Wi-Fi, piscada lenta (`1 s`) sem CN105, aceso fixo nos primeiros `60 s` de operação estável para conferência visual e apagado automaticamente em regime normal (não vaza luz no quarto à noite).
  * **Web OTA e Reboot remoto seguro:** atualização de firmware (`.bin`) e reinício via `POST /reboot` direto pelo navegador em `http://<IP>/update`, protegidos por login (`OTA_USER`/`OTA_PASS`).
  * **API autenticada:** `/cmd` e `/subscribe` exigem o header `X-Api-Token` (segredo compartilhado com o Edge Driver).
* **Edge Driver robusto (`driver/src/init.lua`):**
  * Servidor HTTP embarcado no Hub (porta preferencial `39555`, backlog `16` para até 5 unidades simultâneas).
  * Timeout de socket de `2,5 s` com 1 retry automático (`250 ms`), histerese de `3` falhas consecutivas de rede antes de marcar *Offline* e watchdog LAN leve (`30 s` em RAM, zero tráfego quando saudável).
  * *Tile* dinâmico customizado exibindo temperatura ambiente, modo e setpoint no cartão do SmartThings.

---

## 2. Estrutura do Repositório

```text
.
├── .gitignore
├── LICENSE
├── README.md
├── firmware/
│   └── Mitsubishi_CN105/
│       ├── Mitsubishi_CN105.ino       # Firmware único p/ ESP32-C6 (v4.1.0-lan)
│       └── secrets.example.h          # Modelo de credenciais (copie para secrets.h)
└── driver/
    ├── config.yml                     # Manifesto e permissões LAN/Discovery
    ├── profiles/
    │   └── mitsubishi-ac.yml          # Perfil do dispositivo, capabilities e preferências
    └── src/
        ├── discovery.lua              # Criação incremental dos cards (até 5 unidades)
        └── init.lua                   # Driver LAN, servidor push e handlers SmartThings
```

> **Segurança ao publicar forks:** o `.gitignore` bloqueia `build/`, `*.bin` e `secrets.h`. **Nunca** envie `secrets.h` nem arquivos `.bin` compilados para repositórios públicos, pois o compilador grava seu SSID e senha Wi-Fi em texto puro dentro do binário.

---

## 3. Lista de Materiais (BOM)

Por unidade evaporadora:

| Componente | Especificação | Observações |
| :--- | :--- | :--- |
| **Microcontrolador** | Seeed Studio **XIAO ESP32-C6** |(https://s.click.aliexpress.com/e/_mKcrM2J) `5 V` direto do CN105 |
| **Conversor lógico** | Bidirecional 4 canais `5 V <-> 3,3 V` (MOSFET BSS138) | (https://s.click.aliexpress.com/e/_mtvdg3Z) |
| **Conector CN105** | **JST PAP-05V-S** (passo `2,0 mm`, 5 vias) + chicote | (https://s.click.aliexpress.com/e/_mPAlv7V) |
| **Isolamento / Fixação** | Tubo termo-retrátil + abraçadeiras de nylon | Isolamento completo dentro da caixa seca da eletrônica |
| **Capacitor *(opcional)*** | Eletrolítico `470 µF` a `1000 µF / 16 V` | Apenas se alguma placa apresentar `"rst": 9` (*brownout*) no `/state` |

---

## 4. Esquema de Ligação e Segurança Elétrica (CN105)

> ⚠️ **AVISO DE SEGURANÇA ELÉTRICA:**
> 1. **Desligue o disjuntor dedicado da evaporadora** antes de abrir a carenagem. A placa eletrônica possui bornes de tensão de rede (`127/220 V`) expostos.
> 2. **Nunca conecte o cabo USB-C ao XIAO ESP32-C6 enquanto ele estiver plugado no conector CN105** do ar-condicionado (risco de laço de terra e dano irreversível à placa da evaporadora ou ao computador).

Olhando o conector **CN105** na placa eletrônica da evaporadora (Pino 1 marcado na serigrafia ou lado da trava):

| Pino CN105 | Sinal na Evaporadora | Ligação no Conversor Lógico e XIAO ESP32-C6 |
| :---: | :--- | :--- |
| **Pino 1** | `+12 V` | **NÃO CONECTAR** — corte rente, isole com termo-retrátil, dobre `180°` e prenda ao chicote |
| **Pino 2** | `GND` | `GND` do conversor lógico **+** pino `GND` do XIAO ESP32-C6 |
| **Pino 3** | `+5 V` | `HV` do conversor lógico **+** pino `5V` do XIAO ESP32-C6 |
| **Pino 4** | `TX` da placa (`5 V`) | `HV2` → `LV2` → **`D7` (`GPIO17` / RX)** do XIAO ESP32-C6 |
| **Pino 5** | `RX` da placa (`5 V`) | `HV1` ← `LV1` ← **`D6` (`GPIO16` / TX)** do XIAO ESP32-C6 |
| — | Referência `3,3 V` | Pino `3V3` do XIAO ESP32-C6 → `LV` do conversor lógico |

### Boas práticas de bancada e montagem
1. **Teste de continuidade a frio:** antes de plugar na evaporadora, use um multímetro em continuidade para confirmar ausência de curto entre `5V–GND`, `3V3–GND` e `D6–D7`.
2. **Imunidade a ruído (EMI):** passe o chicote do CN105 afastado dos bornes `220 V` (`L/N/S`) e dos cabos do motor/inversor. Na telemetria `/state`, o contador `"crc"` deve permanecer em `0`.
3. **Posicionamento da antena e proteção contra condensação:** aloje o conjunto isolado na caixa plástica seca da placa principal, mantendo a antena cerâmica livre de contato com chapas metálicas e deixando eventuais aberturas do isolamento voltadas para baixo.

---

## 5. Passo a Passo Completo de Instalação

### Etapa 1 — Preparar a Rede Local (Roteador e Hub)
1. Conecte o **SmartThings Hub via cabo Ethernet** ao roteador (reduz latência e elimina duplo salto 2,4 GHz).
2. Na rede **Wi-Fi 2,4 GHz** utilizada pelos ESP32:
   * Trave a largura de canal em **`20 MHz`**.
   * Defina um canal fixo (**`1`, `6` ou `11`**).
   * Utilize segurança **`WPA2-PSK (AES)`** (evite WPA3 obrigatório/PMF nessa rede IoT).
3. Crie **reservas DHCP (IP Fixo por MAC)** para o **SmartThings Hub** e para cada placa **XIAO ESP32-C6**.

### Etapa 2 — Configurar a Arduino IDE e Gravar o Firmware
1. Instale a **Arduino IDE 2.x** e o pacote de placas **esp32 by Espressif Systems** (`v4.0.0+` / ESP-IDF 6.x).
   > *Nota de compatibilidade:* no ESP-IDF 6.x (`arduino-esp32 4.0.0+`), a constante de largura de banda é `WIFI_BW20` (já usada neste código). Caso utilize o core antigo `arduino-esp32 3.0.x/3.1.x` (ESP-IDF 5.x) e o compilador acuse erro em `WIFI_BW20`, substitua-a por `WIFI_BW_HT20` na função `setup()`.
2. Em `firmware/Mitsubishi_CN105/`, copie `secrets.example.h` para `secrets.h` e preencha (o firmware não compila sem `OTA_PASS` e `API_TOKEN`):
   ```cpp
   #define WIFI_SSID  "SEU_WIFI_24GHZ"
   #define WIFI_PASS  "SUA_SENHA_WIFI"
   #define OTA_USER   "admin"
   #define OTA_PASS   "uma-senha-forte"      // login de /update e /reboot
   #define API_TOKEN  "um-token-aleatorio"   // mesmo valor no SmartThings (Etapa 4)
   ```
   > Gere um token aleatório com `openssl rand -hex 16`. O `secrets.h` fica fora do git.
3. Configure o menu **Tools (Ferramentas)** exatamente com estas opções:
   * **Board:** `XIAO_ESP32C6`
   * **USB CDC On Boot:** `Enabled` *(obrigatório — sem isso o firmware trava na diretiva `#error` para evitar conflito nos pinos `D6`/`D7`)*
   * **Partition Scheme:** `Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)` *(necessário para Web OTA)*
   * **Erase All Flash Before Sketch Upload:** `Enabled` *(apenas na 1ª gravação de cada placa nova; volte para `Disabled` depois)*
4. Conecte o XIAO via USB-C na bancada e clique em **Upload**.
5. Abra o **Serial Monitor (`115200 bps`)**:
   * Anote o hostname exclusivo (`mitsubishi-ac-XXXX`, derivado dos 2 últimos bytes do MAC) e o endereço MAC para fixar o IP no roteador.
   * Comandos disponíveis no CLI serial: `s` (status/telemetria) e `r` (reboot).
6. Valide na bancada acessando `http://<IP_FIXO>/state` no navegador e confirmando `"fw":"4.1.0-lan"`.
7. Desconecte o USB-C, instale o módulo na evaporadora com o disjuntor desligado e religue a energia. Em até `15 s` o LED amarelo ficará aceso fixo (Wi-Fi + CN105 conectados) e apagará automaticamente após `60 s` (modo *blackout*).

### Etapa 3 — Empacotar e Instalar o Edge Driver no SmartThings Hub
1. Instale a [SmartThings CLI](https://github.com/SmartThingsCommunity/smartthings-cli) no seu computador.
2. No terminal (PowerShell / Bash), autentique na sua conta Samsung e navegue até a pasta raiz do repositório:
   ```powershell
   smartthings edge:channels:create
   smartthings edge:drivers:package driver
   smartthings edge:channels:assign
   smartthings edge:drivers:install
   ```
   *(Siga os prompts interativos para selecionar o canal recém-criado, o driver empacotado e o seu Hub SmartThings.)*
3. **Atualizações futuras do driver** (sem excluir os aparelhos já cadastrados):
   ```powershell
   smartthings edge:drivers:package driver
   smartthings edge:channels:assign
   smartthings edge:drivers:install <DRIVER_ID>
   ```
   > **Sobre as capabilities customizadas:** o perfil `mitsubishi-ac.yml` referencia as capabilities já registradas no ecossistema SmartThings Community (`publicwinter41658.mitsubishiVane`, `publicwinter41658.mitsubishiTile` e VID `7a7d711b-0687-3c00-8209-7b464edce8ad`), permitindo empacotar e usar o driver imediatamente sem recriar apresentações JSON. Se desejar traduzir rótulos ou adicionar novas capabilities, crie seu próprio namespace via `smartthings capabilities:create` e gere um novo VID com `smartthings presentation:device-config:create`.

### Etapa 4 — Adicionar as Unidades no App SmartThings (e Alexa)
1. No app **SmartThings**, toque em **`+` → Adicionar dispositivo → Procurar por perto**.
   * Cada busca cria uma nova unidade (`Ar Mitsubishi 1`, `2`, ..., até o limite `MAX_DEVICES = 5` em `discovery.lua`, editável se você tiver mais splits).
2. Abra o card criado → **`⋮` → Configurações (Settings)** → insira o **IP Fixo do ESP32** (ex.: `192.168.1.150`) e o **Token da API** (o mesmo `API_TOKEN` do `secrets.h`) e salve. Em ~1–2 s o Hub executa `POST /subscribe` e sincroniza o estado real do ar-condicionado.
3. Toque em **`⋮` → Editar** para renomear, definir o cômodo e selecionar o ícone de **Ar-condicionado**.
4. *(Opcional)* Para controle por voz na Alexa, diga: *"Alexa, descobrir dispositivos"*.

### Etapa 5 — Atualizações Futuras via Web OTA (Sem Abrir a Evaporadora)
> **Atualizando de `4.0.x` para `4.1.0`:** primeiro atualize o Edge Driver (Etapa 3, item 3) e preencha o **Token da API** em cada card; só então envie o firmware novo. Até o token coincidir nos dois lados, os comandos retornam `401`.

1. Na Arduino IDE, execute **Sketch → Export Compiled Binary** (`Ctrl + Alt + S`).
2. Abra a pasta do sketch (`Ctrl + K`) → `build/esp32.esp32.XIAO_ESP32C6/` e localize **apenas** o arquivo `Mitsubishi_CN105.ino.bin` *(ignore `.bootloader.bin`, `.partitions.bin` e `.merged.bin`)*.
3. Acesse `http://<IP_FIXO>/update`, faça login com `OTA_USER`/`OTA_PASS` e envie o `.ino.bin` (ou use via terminal: `curl.exe -v -u admin:<OTA_PASS> -H "Expect:" -F "fw=@Mitsubishi_CN105.ino.bin" http://<IP_FIXO>/update`).
4. Aguarde ~5 s, confirme a nova versão em `http://<IP_FIXO>/state` e **feche as abas do navegador** para não manter conexões especulativas ocupando o servidor HTTP do ESP32.

---

## 6. API HTTP Local, OTA e Diagnóstico (`/state`)

| Endpoint | Método | Autenticação | Função |
| :--- | :---: | :---: | :--- |
| `/state` | `GET` | — | Retorna JSON completo do estado do AC e telemetria do ESP32 |
| `/cmd` | `POST` | `X-Api-Token` | Envia comandos: `?power=ON&mode=COOL&temp=23&fan=1&vane=SWING` |
| `/subscribe` | `POST` | `X-Api-Token` | Registra callback do Hub na NVS: `?ip=192.168.1.10&port=39555` |
| `/update` | `GET` / `POST` | `OTA_USER`/`OTA_PASS` | Página Web OTA (`.bin`) + botão de reboot remoto |
| `/reboot` | `POST` | `OTA_USER`/`OTA_PASS` | Reinício remoto seguro (recusa com `409` durante OTA) |

Teste manual de comando: `curl -X POST -H "X-Api-Token: <API_TOKEN>" "http://<IP_FIXO>/cmd?power=ON&temp=23"`. Token ausente ou errado retorna `401`.

### Exemplo de resposta `GET /state` e interpretação dos campos
```json
{
  "host": "mitsubishi-ac-XXXX",
  "power": "OFF",
  "mode": "COOL",
  "temp": 25,
  "room": 25.5,
  "fan": "AUTO",
  "vane": "SWING",
  "operating": false,
  "freq": 0,
  "cn105": true,
  "synced": true,
  "has_room": true,
  "rssi": -56,
  "uptime": 86400,
  "rst": 1,
  "wdrop": 0,
  "pfail": 0,
  "perr": 0,
  "heap": 320000,
  "cto": 2,
  "crc": 0,
  "fw": "4.1.0-lan"
}
```

* **`cn105` / `synced` / `has_room`:** todos devem ser `true` em operação normal.
* **`rssi`:** sinal Wi-Fi em dBm (ideal melhor que `-75 dBm`; se pior que `-78 dBm`, avalie aproximar o AP ou testar `WIFI_POWER_17dBm`).
* **`rst`:** causa do último boot (`1` = Power-On normal; `3` = software/OTA; `9` = *brownout* → instale capacitor `470–1000 µF / 16 V` em `5V–GND`).
* **`wdrop` / `pfail` / `perr`:** quedas de Wi-Fi, falhas de push ao Hub e último código de erro (`-1` = falha TCP/ARP na rede; `-11` = timeout de leitura no Hub).
* **`cto` / `crc`:** timeouts e erros de checksum na serial CN105. `cto: 1–2` logo após o boot é normal (detecção inicial); `crc` deve permanecer `0`.
* **`heap`:** RAM livre em bytes (~315–320 KB estáveis ao longo de dias confirmam ausência de *memory leak*).

---

## 7. Solução de Problemas (Troubleshooting)

| Sintoma | Causa mais provável | Correção |
| :--- | :--- | :--- |
| Erro de compilação `'WIFI_BW20' was not declared` | Core `arduino-esp32` anterior à v4.0.0 (ESP-IDF 5.x) | Troque `WIFI_BW20` por `WIFI_BW_HT20` no `setup()` ou atualize o pacote `esp32` na Arduino IDE |
| LED pisca lento (`1 s`) e `"cn105": false` | `TX`/`RX` invertidos no conversor ou `USB CDC On Boot` desativado | Confira `D7 (RX) ← Pino 4` e `D6 (TX) → Pino 5`, alimentação `HV=5V` / `LV=3V3` e `USB CDC On Boot: Enabled` |
| `"rst": 9` recorrente em uma unidade | Queda momentânea no rail `5 V` do CN105 durante pico TX Wi-Fi | Solde capacitor eletrolítico `470–1000 µF / 16 V` entre `5V` e `GND` próximo ao XIAO |
| `"crc"` aumentando continuamente | Interferência eletromagnética (EMI) no cabo serial | Afaste o chicote CN105 dos cabos `220 V` e do módulo inversor |
| `"pfail"` alto com `"perr": -1` | Perda de pacote 2,4 GHz ou Hub SmartThings no Wi-Fi | Plugue o Hub no cabo Ethernet; fixe 2,4 GHz em `20 MHz`, canal `1/6/11` e `WPA2-PSK` |
| Comandos do app não funcionam e o logcat mostra `code=401` | `Token da API` no SmartThings diferente do `API_TOKEN` gravado no firmware | Copie o mesmo valor nos dois lados (Configurações do card e `secrets.h`) |
| App não encontra ou demora para responder | Aba do Chrome deixada aberta em `/state` ou IP mudou no DHCP | Feche abas abertas do ESP32 no navegador e fixe o IP do ESP32 e do Hub no roteador |
| Acompanhar logs em tempo real do Hub | Diagnóstico avançado do Edge Driver | Execute `smartthings edge:drivers:logcat --hub-address=<IP_DO_HUB>` |

---

## 8. Guia de Adaptação para Outras Marcas de Ar-Condicionado

A arquitetura deste projeto foi desenhada em **camadas desacopladas**. O Edge Driver SmartThings (`driver/src/init.lua`) **não conhece o protocolo CN105** — ele conversa exclusivamente via um contrato HTTP/JSON simples na LAN.

Isso significa que, para adaptar este projeto para **qualquer outra marca de ar-condicionado**, você pode manter intactos:
* Todo o **Edge Driver SmartThings** (`init.lua`, `discovery.lua`, `mitsubishi-ac.yml`);
* Toda a **infraestrutura do ESP32** (Wi-Fi anti-zumbi, NVS, Web OTA, `/reboot`, `/subscribe`, push `/event`, LED blackout e watchdog).

### O que você precisa alterar para outra marca

#### 1. Contrato HTTP/JSON (mantenha igual para zero mudança no SmartThings)
Qualquer driver serial ou IR que você escreva no ESP32 só precisa preencher `AcRuntimeState g_ac` e responder ao mesmo JSON no `/state` e no push `POST /event`:

```json
{
  "power": "ON",
  "mode": "COOL",
  "temp": 23,
  "room": 24.5,
  "fan": "2",
  "vane": "SWING",
  "cn105": true,
  "synced": true,
  "has_room": true
}
```
* **Valores canônicos aceitos pelo `init.lua`:**
  * `power`: `"ON"` | `"OFF"`
  * `mode`: `"COOL"` | `"HEAT"` | `"DRY"` | `"FAN"` | `"AUTO"`
  * `temp`: inteiro `16` a `31` (`°C`)
  * `room`: número em `°C` (ex.: `24.5`)
  * `fan`: `"AUTO"` | `"QUIET"` | `"1"` | `"2"` | `"3"` | `"4"`
  * `vane`: `"AUTO"` | `"1"` | `"2"` | `"3"` | `"4"` | `"5"` | `"SWING"`

#### 2. Camada de Hardware e Protocolo no `.ino` (substitua apenas a Seção 6)
Na Seção 6 (`DRIVER CN105 NATIVO NAO-BLOQUEANTE`), substitua a máquina de estados serial conforme o protocolo da marca alvo:

| Marca / Família | Porta Física / Nível Lógico | Parâmetros UART Típicos | Pontos-chave de Adaptação |
| :--- | :--- | :--- | :--- |
| **Daikin** *(série residencial)* | Porta **S21** (5 pinos, `5 V`) | `2400 bps`, **`8E2`** *(2 stop bits)* | Protocolo baseado em comandos ASCII delimitados por `STX (0x02)` / `ETX (0x03)` + checksum simples (ex.: `F1` settings, `D1` set, `RH` room temp). Troque `SERIAL_8E1` por `SERIAL_8E2` e reescreva `cn105PollRxFrame` / `cn105SendSet`. |
| **Midea / Carrier / Springer / Elgin / Comfee / Komeco** | Dongle Wi-Fi USB (`CN1` / `OSK-102/105`, **`5 V` UART** disfarçada de conector USB-A) | `9600 bps`, **`8N1`** | Frames iniciam com `0xAA`, byte de tamanho, tipo de dispositivo `0xAC`, payload de estado/comando e **CRC-8 + checksum**. Exige conversor `5 V ↔ 3,3 V` (apesar do conector parecer USB, é UART `5 V`, **nunca** ligue no PC). Referência aberta: *Dudanov / Midea UART / ESPHome `midea_ac`*. |
| **Fujitsu General** | Barramento UART interno (3 fios / half-duplex ou 2 fios conforme geração) | `500 bps` (`8E1` invertido) ou `9600 bps` | Gerações antigas usam barramento LIN/half-duplex em `12 V` (exigem circuito transceiver específico, não apenas conversor `5 V`). Verifique o manual de serviço antes de ligar. |
| **Hitachi / Panasonic / Toshiba / LG / Samsung** | Variam entre portas proprietárias (`H-Link`, `CN-CNT`, `CN-NMODE`, `F1/F2` RS-485) | Variável (UART `5 V` ou `RS-485` diferencial) | Unidades com barramento `RS-485` (como Samsung F1/F2 ou LG) exigem módulo transceiver **MAX485/MAX3485** no lugar do conversor BSS138. |
| **Qualquer marca via Infravermelho (IR) *(fallback universal)*** | LED emissor IR (`940 nm` + transistor NPN) + opcionalmente sensor `DHT22`/`BME280` | PWM `38 kHz` (lib `IRremoteESP8266`) | Se o split não tiver porta serial documentada, substitua a Seção 6 por envio de frames IR via `IRremoteESP8266` ao receber `/cmd`. Nesse modo a comunicação é **unidirecional** (não detecta o controle físico), e `synced` pode ficar sempre `true` refletindo o último comando enviado. |

#### 3. Ajustes opcionais no Edge Driver (`driver/src/init.lua` e `mitsubishi-ac.yml`)
* **Faixa de temperatura diferente (ex.: `17–30 °C` na linha Midea/Carrier):**
  * No `.ino`: ajuste `Config::AC_MIN_C` e `Config::AC_MAX_C`.
  * No `init.lua`: ajuste `minimum`/`maximum` em `emit_static_metadata()`, `apply_state_json()` e `handle_setpoint()`.
* **Modelos só Frio (*Cool Only*, sem modo Calor/Heat):**
  * No `init.lua`: remova `"heat"` da lista `SUPPORTED_MODES`.
* **Quantidade de velocidades de vento diferente (ex.: 3 velocidades ou modo Silencioso separado):**
  * Ajuste `SUPPORTED_FAN_MODES`, `FAN_CN105_TO_ST` e `FAN_ST_TO_CN105` no `init.lua`.
* **Mais de 5 aparelhos na mesma casa:**
  * Aumente `local MAX_DEVICES = 5` em `driver/src/discovery.lua`.
* **Usar outro ESP32 (ex.: ESP32-S3, ESP32-C3 ou ESP32 clássico DevKit):**
  * Em `namespace Hardware` no `.ino`, atualize `PIN_CN105_RX`, `PIN_CN105_TX` e `PIN_STATUS_LED`.
  * Remova os pinos exclusivos da antena do XIAO ESP32-C6 (`PIN_RF_SWITCH_EN` e `PIN_RF_ANT_SEL`) no `setup()`.
  * Em placas com chip USB-UART dedicado (CP2102/CH340), remova a diretiva `#if defined(ARDUINO_USB_CDC_ON_BOOT)` no topo do arquivo.

---

## 9. Créditos e Licença

* **Protocolo CN105:** Referência técnica baseada no projeto [MitsubishiCN105ESPHome](https://github.com/MitsubishiCN105ESPHome/MitsubishiCN105ESPHome).
* **Licença:** Distribuído sob a licença **MIT** (veja o arquivo `LICENSE`).
