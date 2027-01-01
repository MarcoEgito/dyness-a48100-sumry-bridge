# dyness-a48100-sumry-bridge
Arduino Uno BMS protocol bridge: Dyness A48100 (CAN 29-bit) to SUMRY 6.2 kW (RS485 LIL)
# Dyness A48100 (CAN 29-bit) to SUMRY 6.2 kW (RS485) BMS Bridge

Ponte protocolar (*protocol bridge*) baseada em **Arduino Uno**, **MCP2515 (8 MHz)**, transceiver **RS485** e **LCD Keypad Shield** para traduzir a telemetria proprietária CAN estendida (29-bit, 500 kbps) da bateria de lítio **Dyness A48100 (LiFePO4 48V 15S)** para o protocolo RS485 Pylontech/Pace V3.5 (`CID2=0x61`, 9600 bps) esperado pelo inversor híbrido **SUMRY 6.2 kW** operando em modo **LIL**.

---

## Principais Funcionalidades

- **Decodificação CAN 29-bit da Dyness A48100 (500 kbps):** Leitura em tempo real de tensão total, corrente com sinal, limite de corrente, tensões máxima/mínima de célula (com IDs), delta mV, temperaturas máxima/mínima, ciclos, alarmes, **SOC** e **SOH**.
- **Tradução RS485 para SUMRY 6.2 kW (Modo LIL, 9600 bps):** Resposta dinâmica ao polling `CID2=0x61` com quadro único de 36 bytes em ASCII-HEX e checksum Pylontech.
- **Arquitetura Não-Bloqueante:** Prioridade total ao esvaziamento do buffer do `MCP2515` no `loop()`, com máquina de estados não-bloqueante (timeout de `40 ms`) para a recepção `SoftwareSerial` RS485.
- **Watchdog de Segurança CAN:** Se os quadros da bateria pararem por mais de `5 s`, a resposta RS485 ao inversor é pausada automaticamente e o LCD exibe alerta de perda de comunicação.
- **Interface LCD Interativa (16x2):**
  - 4 telas fixas navegáveis manualmente pelos botões **UP / DOWN** (sem rotação automática).
  - **Backlight temporizado (60 segundos):** Apaga automaticamente após 60 s de inatividade no pino `D10`; o primeiro toque em qualquer botão apenas reacende a tela sem mudar de página.
- **Otimização de Memória (ATmega328P):** Strings estáticas alocadas em Flash via `F()` / `PSTR()` para preservar SRAM e evitar instabilidade em operação contínua.

---

## Hardware Necessário

- **Arduino Uno** (ATmega328P)
- **LCD Keypad Shield 16x2** (compatível com pinagem padrão `D4..D9`, backlight `D10`, botões em `A0`)
- **Módulo CAN MCP2515** com cristal de **8 MHz** (transceiver TJA1050)
- **Transceiver RS485** (com controle automático de direção TX/RX, ex.: módulo MAX485 / SP3485 auto-direction)
- Cabos RJ45 e fonte 5 V estável

---

## Esquema de Ligações e Pinagem

### 1. Arduino Uno ↔ LCD Keypad Shield
| Pino Shield | Pino Arduino | Função |
| :--- | :--- | :--- |
| `RS`, `EN`, `D4..D7` | `D8`, `D9`, `D4..D7` | Barramento LCD 4-bit |
| `Backlight` | `D10` | Controle de luz de fundo (`HIGH` = aceso, `LOW` = apagado) |
| `Keypad` | `A0` | Leitura analógica (divisor resistivo: `RIGHT`, `UP`, `DOWN`, `LEFT`, `SELECT`) |

### 2. Arduino Uno ↔ Módulo CAN (MCP2515 8 MHz) ↔ Dyness A48100
| MCP2515 | Arduino Uno | Observação |
| :--- | :--- | :--- |
| `CS` | `A1` | Chip Select SPI |
| `SCK` | `D13` | Clock SPI |
| `MOSI` | `D11` | Dados SPI |
| `MISO` | `D12` | Dados SPI |
| `VCC` / `GND` | `5V` / `GND` | Alimentação |

**Cabo RJ45 — Bateria Dyness A48100 (Porta CAN):**
- Pino **4**: `CAN_H`
- Pino **5**: `CAN_L`
- Pinos **2 / 7**: `GND`

### 3. Arduino Uno ↔ Módulo RS485 ↔ Inversor SUMRY 6.2 kW
| Módulo RS485 | Arduino Uno | Observação |
| :--- | :--- | :--- |
| `RO` (RX) | `D2` | `SoftwareSerial` RX |
| `DI` (TX) | `D3` | `SoftwareSerial` TX |
| `VCC` / `GND` | `5V` / `GND` | Alimentação |

**Cabo RJ45 — Inversor SUMRY 6.2 kW (Porta BMS):**
- Pino **1**: `RS485-B`
- Pino **2**: `RS485-A`

---

## Mapeamento CAN 29-bit Validado (Dyness A48100 @ 500 kbps)

Todos os valores de 16 bits abaixo estão em formato **Big-Endian (`uint16_BE`)**.

| CAN ID (Hex) | Bytes | Campo | Escala / Fórmula | Observações |
| :--- | :--- | :--- | :--- | :--- |
| `0x18F21116` | `0..1` | `raw1116_w0` | bruto (`uint16_BE`) | Capacidade / diagnóstico interno |
| `0x18F21116` | `2..3` | `raw1116_w1` | bruto (`uint16_BE`) | Capacidade / diagnóstico interno |
| `0x18F21116` | `4..5` | Ciclos | `1` ciclo/unidade | Contagem de ciclos completos |
| `0x18F21121` | `0..1` | Tensão Total | `raw * 0.01` V | Multiplicada por `10` (`mV`) no envio RS485 |
| `0x18F21121` | `2..3` | Corrente | `(4000 - raw) * 0.1` A | Dyness: `>4000` descarga, `<4000` carga. SUMRY: `+` carga, `-` descarga (dividido por `10` -> `1 A`) |
| `0x18F21121` | `6..7` | Limite de Corrente | `raw * 0.1` A | Exibido na Tela 3/4 do LCD |
| `0x18F21122` | `0..1` | Tensão Máx. Célula | `1 mV` | — |
| `0x18F21122` | `2` | ID Célula Máx. | `1..15` | Se `0`, normalizado para `1` |
| `0x18F21122` | `3..4` | Tensão Mín. Célula | `1 mV` | — |
| `0x18F21122` | `5` | ID Célula Mín. | `1..15` | Se `0`, normalizado para `1` |
| `0x18F21123` | `0..1` | Temperatura 1 | `(raw - 400) * 0.1` °C | Offset `-40.0 °C` |
| `0x18F21123` | `3..4` | Temperatura 2 | `(raw - 400) * 0.1` °C | Offset `-40.0 °C` |
| `0x18F21123` | `6` | **SOH** | `0..100` % | Estado de saúde (valor direto) |
| `0x18F21123` | `7` | **SOC** | `0..100` % | Estado de carga real (espelha os LEDs frontais da bateria) |
| `0x18F21124` | `0..1` | Alarm Flags | bitmask (`uint16_BE`) | `0x0000` = Normal (`OK`) |

---

## Protocolo RS485 — Inversor SUMRY 6.2 kW (`CID2 = 0x61`)

- **Baud rate:** `9600 bps`, 8N1, Half-Duplex.
- **Formato:** Quadro ASCII iniciado por `~`, terminado por `\r`, com checksum Pylontech (complemento de 2 da soma dos bytes ASCII entre `~` e o checksum).
- **Cabeçalho de resposta:** `200246004048` + 36 bytes de payload em HEX (72 caracteres ASCII):
  - `Bytes 00–01`: Tensão total (`1 mV`)
  - `Bytes 02–03`: Corrente (`1 A`, `int16_t` com sinal: `+` carga / `-` descarga)
  - `Byte  04`: SOC (`0–100%`)
  - `Bytes 05–08`: Ciclos / Ciclos Máx.
  - `Bytes 09–10`: SOH (`0–100%`)
  - `Bytes 11–18`: Tensão Máx./Mín. de célula (`mV`) e respectivos IDs
  - `Bytes 19–32`: Temperaturas em décimos de Kelvin (`2730 + tempC * 10`) e IDs de sensor
  - `Bytes 33–35`: Alarm Flags + Status Enable (`0xC0` quando sem alarmes)

---

## Interface Local (LCD 16x2)

Use os botões **UP** e **DOWN** do shield para alternar entre as 4 telas fixas:

- **Tela 1/4:** Tensão total (`V`), `SOC (%)`, Corrente (`A`) e Ciclos (`Cyc`).
- **Tela 2/4:** Tensão de célula mínima/máxima (`mV`), desbalanceamento (`d:mV`) e faixa de temperatura (`°C`).
- **Tela 3/4:** `SOH (%)`, limite de corrente (`Lim A`) e status/alarmes da BMS (`OK` ou `0xXXXX`).
- **Tela 4/4:** Contadores de pacotes `CAN RX` e `485 TX`.

---

## Compilação (PlatformIO)

Dependências necessárias no `platformio.ini`:
- `arduino-libraries/LiquidCrystal`
- `coryjfowler/mcp_can`

Após gravar o firmware, abra o Monitor Serial em **115200 bps** para acompanhar os logs periódicos a cada 3 segundos (`[OK] V=... I=... SOC=...% SOH=...% T=...C`).

---

## Próximos Passos (Roadmap)

- Migração para **Waveshare ESP32-S3-RS485-CAN** utilizando controlador **CAN (TWAI)** nativo em hardware e **UART** dedicada (com controle de direção RS485 no `GPIO21`), eliminando as limitações de SRAM e `SoftwareSerial` do Arduino Uno.

---

## Licença

Distribuído sob a licença **MIT**. Sinta-se à vontade para usar, adaptar e contribuir.
