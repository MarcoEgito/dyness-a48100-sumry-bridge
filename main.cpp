/**
 * @file main.cpp
 * @brief Ponte Protocolar BMS: Dyness A48100 (CAN 29-bit) -> SUMRY 6.2 kW (RS485 V3.5)
 *        Versão 1.6 - SOC/SOH corrigidos em 0x18F21123 (alinhado com ESP32-S3),
 *                     arquitetura não-bloqueante e LCD interativo.
 *
 * =================================================================================================
 * HARDWARE E PINAGEM (ARDUINO UNO + LCD KEYPAD SHIELD + MCP2515 8MHz + TRANSCEIVER RS485)
 * =================================================================================================
 * 1. LCD KEYPAD SHIELD:
 *    - Dados/Controle: RS=D8, EN=D9, D4=D4, D5=D5, D6=D6, D7=D7
 *    - Backlight: D10 (HIGH = aceso, LOW = apagado após 60s de inatividade)
 *    - Teclado Analógico: A0 (divisor resistivo para RIGHT, UP, DOWN, LEFT, SELECT)
 *
 * 2. BATERIA DYNESS A48100 (CAN Bus Estendido 29-bit @ 500 kbps via MCP2515 8 MHz):
 *    - SPI: CS=A1 | SCK=D13 | MOSI=D11 | MISO=D12 | VCC=5V | GND=GND
 *    - RJ45 Dyness (Porta CAN): Pino 4 = CAN_H | Pino 5 = CAN_L | Pino 2/7 = GND
 *
 * 3. INVERSOR HÍBRIDO SUMRY 6.2 kW (RS485 Half-Duplex @ 9600 bps, Modo LIL):
 *    - Serial: D2 = RX (RO) | D3 = TX (DI) (transceiver com controle automático de direção)
 *    - RJ45 SUMRY (Porta BMS): Pino 1 = RS485-B | Pino 2 = RS485-A
 * =================================================================================================
 */

#include <Arduino.h>
#include <LiquidCrystal.h>
#include <SPI.h>
#include <SoftwareSerial.h>
#include <mcp_can.h>

// Pinos de Hardware
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
SoftwareSerial rs485Serial(2, 3); // D2 = RX, D3 = TX
const uint8_t LCD_BACKLIGHT_PIN = 10;
const uint8_t LCD_KEYPAD_PIN    = A0;
const uint8_t CAN_CS_PIN        = A1;

MCP_CAN CAN0(CAN_CS_PIN);

// Constantes de Tempo
const unsigned long CAN_TIMEOUT_MS         = 5000UL;  // Watchdog CAN (5s)
const unsigned long BACKLIGHT_TIMEOUT_MS   = 60000UL; // Apaga LCD após 60s sem teclas
const unsigned long LCD_REFRESH_MS         = 1000UL;  // Atualização do display (1s)
const unsigned long SERIAL_LOG_MS          = 3000UL;  // Log serial periódico (3s)
const unsigned long KEY_DEBOUNCE_MS        = 220UL;   // Debounce dos botões
const unsigned long RS485_FRAME_TIMEOUT_MS = 40UL;    // Timeout de recepção RS485

enum KeypadButton {
  BTN_NONE,
  BTN_RIGHT,
  BTN_UP,
  BTN_DOWN,
  BTN_LEFT,
  BTN_SELECT
};

struct DynessTelemetry {
  uint16_t rawVoltage01V = 0;   // Escala 0.01 V (ex: 5179 = 51.79 V)
  int16_t current01A     = 0;   // Escala 0.1 A (+ carga / - descarga)
  uint16_t currLimit01A  = 500; // Escala 0.1 A (500 = 50.0 A)
  uint8_t soc            = 0;   // 0..100% (extraído de 0x18F21123 byte 6)
  uint8_t soh            = 100; // 0..100% (extraído de 0x18F21123 byte 7)
  uint16_t cycles        = 0;   // Ciclos completos (0x18F21116 bytes 4-5)
  uint16_t maxCellMv     = 3300;
  uint8_t maxCellId      = 1;
  uint16_t minCellMv     = 3300;
  uint8_t minCellId      = 1;
  float maxTempC         = 25.0f;
  float minTempC         = 25.0f;
  uint16_t alarmFlags    = 0;
  uint16_t raw1116_w0    = 0;   // Capacidade/diagnóstico bruto (0x18F21116 bytes 0-1)
  uint16_t raw1116_w1    = 0;   // Capacidade/diagnóstico bruto (0x18F21116 bytes 2-3)
  unsigned long lastUpdate = 0;
  bool valid             = false;
} bat;

unsigned long canRxCount      = 0;
unsigned long rs485RxCount    = 0;
unsigned long rs485TxCount    = 0;
unsigned long lastLcdRefresh  = 0;
unsigned long lastSerialLog   = 0;
unsigned long lastKeyActivity = 0;
unsigned long lastKeyPress    = 0;
bool backlightOn              = true;
uint8_t currentScreen         = 0;
const uint8_t TOTAL_SCREENS   = 4;

// Buffer e temporizador da máquina de estados não-bloqueante RS485
char rs485RxBuf[48];
uint8_t rs485Idx = 0;
unsigned long rs485FrameTimer = 0;

inline uint16_t readU16BE(const uint8_t *buf, uint8_t offset) {
  return ((uint16_t)buf[offset] << 8) | buf[offset + 1];
}

KeypadButton readKeypadButton() {
  int adc = analogRead(LCD_KEYPAD_PIN);
  if (adc > 1000) return BTN_NONE;
  if (adc < 60)   return BTN_RIGHT;
  if (adc < 220)  return BTN_UP;
  if (adc < 400)  return BTN_DOWN;
  if (adc < 600)  return BTN_LEFT;
  if (adc < 850)  return BTN_SELECT;
  return BTN_NONE;
}

/**
 * @brief Decodifica quadros CAN estendidos (29-bit) da Dyness A48100.
 */
void parseDynessCanFrame(uint32_t id, uint8_t len, const uint8_t *buf) {
  if (len < 8) return;
  canRxCount++;

  switch (id) {
    case 0x18F21116: {
      // 0x18F21116 transmite capacidade dinâmica e contagem de ciclos
      bat.raw1116_w0 = readU16BE(buf, 0);
      bat.raw1116_w1 = readU16BE(buf, 2);
      bat.cycles     = readU16BE(buf, 4);
      break;
    }

    case 0x18F21121: {
      bat.rawVoltage01V = readU16BE(buf, 0);
      uint16_t rawI     = readU16BE(buf, 2);
      // Dyness: >4000 descarga, <4000 carga | SUMRY: + carga, - descarga
      bat.current01A    = (int16_t)(4000L - (int32_t)rawI);
      bat.currLimit01A  = readU16BE(buf, 6);
      bat.lastUpdate    = millis();
      bat.valid         = true;
      break;
    }

    case 0x18F21122:
      bat.maxCellMv = readU16BE(buf, 0);
      bat.maxCellId = (buf[2] == 0) ? 1 : buf[2];
      bat.minCellMv = readU16BE(buf, 3);
      bat.minCellId = (buf[5] == 0) ? 1 : buf[5];
      break;

    case 0x18F21123: {
      // Temperaturas em palavras de 16 bits BE (escala 0.1 °C, offset +400 -> -40.0 °C)
      uint16_t rawT1 = readU16BE(buf, 0);
      uint16_t rawT2 = readU16BE(buf, 3);
      float t1 = ((int32_t)rawT1 - 400L) * 0.1f;
      float t2 = ((int32_t)rawT2 - 400L) * 0.1f;

      if (t1 >= t2) {
        bat.maxTempC = t1;
        bat.minTempC = t2;
      } else {
        bat.maxTempC = t2;
        bat.minTempC = t1;
      }

// SOH (Byte 6) e SOC (Byte 7) oficiais em 0x18F21123 (faixa 0..100%)
      uint8_t candSoh = buf[6];
      uint8_t candSoc = buf[7];
      if (candSoc <= 100) {
        bat.soc = candSoc;
      }
      if (candSoh <= 100) {
        bat.soh = candSoh;
      }      break;
    }

    case 0x18F21124:
      bat.alarmFlags = readU16BE(buf, 0);
      break;

    default:
      break;
  }
}

uint16_t pylonChecksum(const char *str) {
  uint32_t sum = 0;
  while (*str) {
    sum += (uint8_t)(*str++);
  }
  return (~(sum & 0xFFFF) + 1) & 0xFFFF;
}

uint16_t celsiusToSumryKelvin(float tempC) {
  int32_t val = 2730L + (int32_t)(tempC * 10.0f);
  if (val < 2730) val = 2730;
  if (val > 3730) val = 3730;
  return (uint16_t)val;
}

/**
 * @brief Envia a resposta RS485 de 36 bytes (CID2=0x61) para o inversor SUMRY 6.2 kW.
 */
void sendDynamicReply61() {
  if (!bat.valid || (millis() - bat.lastUpdate > CAN_TIMEOUT_MS)) {
    return;
  }

  uint16_t vBatMv    = bat.rawVoltage01V * 10U;
  int16_t iBatAmps   = bat.current01A / 10;
  uint16_t iBatRaw   = (uint16_t)iBatAmps;
  uint16_t minTempK  = celsiusToSumryKelvin(bat.minTempC);
  uint16_t maxTempK  = celsiusToSumryKelvin(bat.maxTempC);
  uint8_t statusByte = (bat.alarmFlags == 0) ? 0xC0 : 0x00;

  char payload[88];
  snprintf(payload, sizeof(payload),
           "200246004048"
           "%04X%04X%02X%04X%04X%04X%04X01%02X%04X01%02X%04X%04X0101%04X0102%04X%04X%04X%02X",
           vBatMv, iBatRaw, bat.soc, bat.cycles, bat.cycles, (uint16_t)bat.soh,
           bat.maxCellMv, bat.maxCellId, bat.minCellMv, bat.minCellId,
           maxTempK, minTempK, maxTempK, maxTempK, minTempK, bat.alarmFlags, statusByte);

  uint16_t chk = pylonChecksum(payload);
  char frame[96];
  snprintf(frame, sizeof(frame), "~%s%04X\r", payload, chk);

  delay(4); // Guarda-tempo para estabilização half-duplex
  rs485Serial.print(frame);
  rs485Serial.flush();
  rs485TxCount++;
}

/**
 * @brief Processa a recepção RS485 de forma não-bloqueante.
 */
void processRs485Incoming() {
  while (rs485Serial.available()) {
    char c = rs485Serial.read();
    unsigned long now = millis();

    if (rs485Idx == 0) {
      if (c == '~') {
        rs485RxBuf[rs485Idx++] = c;
        rs485FrameTimer = now;
      }
    } else {
      if (now - rs485FrameTimer > RS485_FRAME_TIMEOUT_MS) {
        rs485Idx = 0;
      }

      if (c == '\r') {
        rs485RxBuf[rs485Idx] = '\0';
        if (rs485Idx >= 9 && rs485RxBuf[0] == '~') {
          rs485RxCount++;
          char cid2[3] = { rs485RxBuf[7], rs485RxBuf[8], '\0' };
          if (strcmp(cid2, "61") == 0) {
            sendDynamicReply61();
          }
        }
        rs485Idx = 0;
      } else if (c != '\n' && rs485Idx < sizeof(rs485RxBuf) - 1) {
        rs485RxBuf[rs485Idx++] = c;
      }
    }
  }
}

void renderCurrentLcdScreen() {
  bool canOnline = bat.valid && (millis() - bat.lastUpdate <= CAN_TIMEOUT_MS);
  char line0[17];
  char line1[17];

  if (!canOnline) {
    snprintf_P(line0, sizeof(line0), PSTR("CAN: Sem Dados! "));
    snprintf_P(line1, sizeof(line1), PSTR("RS485 Pausado   "));
    lcd.setCursor(0, 0); lcd.print(line0);
    lcd.setCursor(0, 1); lcd.print(line1);
    return;
  }

  switch (currentScreen) {
    case 0: { // Tela 1/4: Tensão, SOC, Corrente e Ciclos
      char vStr[7], iStr[7];
      dtostrf(bat.rawVoltage01V * 0.01f, 5, 2, vStr);
      dtostrf(bat.current01A * 0.1f, 5, 1, iStr);
      snprintf(line0, sizeof(line0), "%sV SOC:%3u%%", vStr, bat.soc);
      snprintf(line1, sizeof(line1), "I:%sA Cyc:%u", iStr, bat.cycles);
      break;
    }

    case 1: { // Tela 2/4: Células Mín/Máx, Delta e Temperaturas
      char tMinStr[5], tMaxStr[5];
      dtostrf(bat.minTempC, 4, 1, tMinStr);
      dtostrf(bat.maxTempC, 4, 1, tMaxStr);
      uint16_t dMv = (bat.maxCellMv >= bat.minCellMv) ? (bat.maxCellMv - bat.minCellMv) : 0;
      snprintf(line0, sizeof(line0), "%u-%umV d:%u", bat.minCellMv, bat.maxCellMv, dMv);
      snprintf(line1, sizeof(line1), "T:%s..%sC", tMinStr, tMaxStr);
      break;
    }

    case 2: { // Tela 3/4: SOH, Limite de Corrente e Status/Alarmes
      uint16_t limAmps = bat.currLimit01A / 10U;
      snprintf(line0, sizeof(line0), "SOH:%3u%% Lim:%2uA", bat.soh, limAmps);
      if (bat.alarmFlags == 0) {
        snprintf_P(line1, sizeof(line1), PSTR("BMS Status: OK  "));
      } else {
        snprintf(line1, sizeof(line1), "ALARM: 0x%04X   ", bat.alarmFlags);
      }
      break;
    }

    case 3: // Tela 4/4: Contadores CAN/RS485
      snprintf(line0, sizeof(line0), "CAN RX:%9lu", canRxCount);
      snprintf(line1, sizeof(line1), "485 TX:%9lu", rs485TxCount);
      break;
  }

  lcd.setCursor(0, 0); lcd.print(line0);
  for (uint8_t i = strlen(line0); i < 16; i++) lcd.print(' ');
  lcd.setCursor(0, 1); lcd.print(line1);
  for (uint8_t i = strlen(line1); i < 16; i++) lcd.print(' ');
}

void handleKeypadAndBacklight() {
  unsigned long now = millis();
  KeypadButton btn = readKeypadButton();

  if (btn != BTN_NONE && (now - lastKeyPress >= KEY_DEBOUNCE_MS)) {
    lastKeyPress = now;
    lastKeyActivity = now;

    if (!backlightOn) {
      backlightOn = true;
      digitalWrite(LCD_BACKLIGHT_PIN, HIGH);
      renderCurrentLcdScreen();
      return;
    }

    if (btn == BTN_UP) {
      currentScreen = (currentScreen == 0) ? (TOTAL_SCREENS - 1) : (currentScreen - 1);
      renderCurrentLcdScreen();
    } else if (btn == BTN_DOWN) {
      currentScreen = (currentScreen + 1) % TOTAL_SCREENS;
      renderCurrentLcdScreen();
    }
  }

  if (backlightOn && (now - lastKeyActivity >= BACKLIGHT_TIMEOUT_MS)) {
    backlightOn = false;
    digitalWrite(LCD_BACKLIGHT_PIN, LOW);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(LCD_BACKLIGHT_PIN, OUTPUT);
  digitalWrite(LCD_BACKLIGHT_PIN, HIGH);
  backlightOn = true;
  lastKeyActivity = millis();

  lcd.begin(16, 2);
  lcd.clear();
  lcd.print(F("DYNESS -> SUMRY"));
  lcd.setCursor(0, 1);
  lcd.print(F("Bridge v1.6 OK "));

  if (CAN0.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) == CAN_OK) {
    Serial.print(F("MCP2515 OK (500 kbps / 8 MHz)\r\n"));
  } else {
    Serial.print(F("ERRO MCP2515!\r\n"));
    lcd.setCursor(0, 1);
    lcd.print(F("ERRO MCP2515!   "));
    while (1) {}
  }
  CAN0.setMode(MCP_NORMAL);

  rs485Serial.begin(9600);
  delay(800);
  lcd.clear();
  renderCurrentLcdScreen();
}

void loop() {
  // 1. Prioridade máxima: Esvazia o buffer do MCP2515 (CAN 500 kbps)
  while (CAN0.checkReceive() == CAN_MSGAVAIL) {
    long unsigned int rxId;
    unsigned char len = 0;
    unsigned char rxBuf[8];
    CAN0.readMsgBuf(&rxId, &len, rxBuf);
    parseDynessCanFrame(rxId & 0x1FFFFFFF, len, rxBuf);
  }

  // 2. Recepção e resposta RS485 não-bloqueante (9600 bps)
  processRs485Incoming();

  // 3. Leitura dos botões UP/DOWN e controle de 60s do backlight
  handleKeypadAndBacklight();

  // 4. Atualização periódica da tela fixa atual
  unsigned long now = millis();
  if (now - lastLcdRefresh >= LCD_REFRESH_MS) {
    lastLcdRefresh = now;
    renderCurrentLcdScreen();
  }

  // 5. Log serial periódico com strings em Flash
  if (now - lastSerialLog >= SERIAL_LOG_MS) {
    lastSerialLog = now;
    if (bat.valid && (now - bat.lastUpdate <= CAN_TIMEOUT_MS)) {
      Serial.print(F("[OK] V="));
      Serial.print(bat.rawVoltage01V * 0.01f, 2);
      Serial.print(F("V I="));
      Serial.print(bat.current01A * 0.1f, 1);
      Serial.print(F("A SOC="));
      Serial.print(bat.soc);
      Serial.print(F("% SOH="));
      Serial.print(bat.soh);
      Serial.print(F("% T="));
      Serial.print(bat.minTempC, 1);
      Serial.print(F(".."));
      Serial.print(bat.maxTempC, 1);
      Serial.print(F("C (1116: w0="));
      Serial.print(bat.raw1116_w0);
      Serial.print(F(" w1="));
      Serial.print(bat.raw1116_w1);
      Serial.print(F(")\r\n"));
    } else {
      Serial.print(F("[WATCHDOG] Aguardando CAN Dyness...\r\n"));
    }
  }
}
