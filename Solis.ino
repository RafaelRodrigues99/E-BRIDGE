// V17 BANCADA: arranque com os 20 pedidos do professor; B ativa modo basico.
/*
 * Simulador do padrao de consultas do Solis real ao Eastron (mestre Modbus RTU).
 * ESP32 DevKit / Node32s + transceiver RS485 half-duplex, DE/RE manual.
 * Os enderecos e a sequencia foram extraidos do log de 21-11-2026.
 * Apenas FC04: NUNCA escreve configuracao no contador.
 * Arduino-ESP32 com driver/uart.h e API HardwareSerial::setMode() (v2/v3).
 */
#include <Arduino.h>
#include <HardwareSerial.h>
#include <driver/uart.h>
#include <soc/soc.h>
#include <soc/uart_reg.h>
#include <math.h>
#include <string.h>

// ========= CONFIGURACAO =========
static constexpr int MODBUS_UART = 2;   // Nao interfere com Serial USB (UART0)
static constexpr int PIN_RX = 16;
static constexpr int PIN_TX = 17;
static constexpr int PIN_DE = 4;       // DE e /RE do transceiver, se aplicavel
static constexpr uint32_t SERIAL_BAUD = 115200;
static constexpr uint32_t METER_BAUD = 9600;  // AJUSTAR ao SDM120CT real!
static constexpr uint8_t METER_ID = 1;
static constexpr uint32_t POLL_US = 70000;       // 70 ms: periodo observado no Solis
static constexpr uint32_t RESPONSE_TIMEOUT_US = 250000;
static constexpr uint32_t TX_TIMEOUT_MS = 60;
static constexpr uint16_t RX_CAPACITY = 260;
// Saida compacta: DUAS linhas por transacao (TX e RX), um timestamp por linha.
// Tramas hex com um espaco entre bytes.
// X alterna bytes TX/RX; V alterna floats; ambos ativos por omissao.
static constexpr bool PRINT_FRAMES_DEFAULT = true;
static constexpr bool PRINT_VALUES_DEFAULT = true;
// =================================

HardwareSerial bus(MODBUS_UART);
static constexpr uint16_t REG_LIST[] = {
  0x0034, 0x000C, 0x0018, 0x0006,
  0x0034, 0x000C, 0x0018, 0x0012,
  0x0034, 0x000C, 0x0018, 0x001E,
  0x0034, 0x000C, 0x0018, 0x0046,
  0x0034, 0x000C, 0x0018, 0x0000
};
// Basico: apenas grandezas que o MAIN v12 ja disponibiliza.
static constexpr uint16_t REG_BASICOS[] = {0x0000, 0x0006, 0x000C, 0x0012, 0x001E, 0x0046};
bool modoProfessor = true;
bool modoPedido = true;
static constexpr size_t QUERY_COUNT = sizeof(REG_LIST) / sizeof(REG_LIST[0]);
static_assert(QUERY_COUNT == 20, "Sequencia Solis deve conter 20 pedidos");

struct Record {
  uint8_t tx[8];
  uint8_t rx[RX_CAPACITY];
  uint16_t rxLen = 0;
  uint8_t raw[RX_CAPACITY];
  uint16_t rawLen = 0;
  uint16_t frameOffset = 0;
  uint16_t startReg = 0;
  uint16_t qty = 0;
  uint32_t requestNo = 0;
  uint32_t txStart = 0;       // instante antes de escrever primeiro byte no driver
  uint32_t txQueued = 0;      // instante apos entregar ultimo byte ao driver
  uint32_t txDone = 0;        // apos uart_wait_tx_done + DE baixo (aproximacao)
  uint32_t rxFirst = 0;       // primeira leitura do driver, NAO primeira transicao na linha
  uint32_t rxLast = 0;        // ultima leitura do driver
  uint8_t exception = 0;
  bool crcOk = false;
  bool complete = false;
  bool overflow = false;
  bool timedOut = false;
  bool txFailed = false;
};

Record rec;
uint32_t nextSendAt = 0;
size_t queryPos = 0;
uint32_t reqCounter = 0;
uint32_t countOk = 0, countTimeout = 0, countBadCrc = 0, countException = 0;
uint32_t countOther = 0, countTxError = 0;
uint32_t countLate = 0;
bool active = false;
bool printFrames = PRINT_FRAMES_DEFAULT;
bool printValues = PRINT_VALUES_DEFAULT;

uint16_t crc16(const uint8_t *ptr, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= ptr[i];
    for (uint8_t j = 0; j < 8; j++)
      crc = (crc & 1U) ? ((crc >> 1U) ^ 0xA001U) : (crc >> 1U);
  }
  return crc;
}

// Um espaco entre bytes para leitura humana; duas linhas por transacao.
void printHexCompact(const uint8_t *data, uint16_t n) {
  const char hex[] = "0123456789ABCDEF";
  for (uint16_t i = 0; i < n; ++i) {
    if (i) Serial.write(' ');
    Serial.write(hex[data[i] >> 4]);
    Serial.write(hex[data[i] & 15]);
  }
}

const char* resultName() {
  if (rec.txFailed) return "TX_ERR";
  if (rec.timedOut) return rec.rxLen ? "TIMEOUT_PART" : "TIMEOUT";
  if (rec.overflow) return "OVERFLOW";
  if (!rec.complete) return "INCOMPLETE";
  if (!rec.crcOk) return "CRC_ERR";
  if (rec.exception) return "EXCEPTION";
  if (rec.rx[0] != METER_ID || rec.rx[1] != 0x04 ||
      rec.rx[2] != rec.qty * 2U) return "UNEXPECTED";
  return "OK";
}

// Duas linhas por pedido, com o mesmo identificador para emparelhamento:
// #N <txQueued> TX i=... r=... <hex do pedido>
// #N <rxLast> RX OK <hex da resposta> V=...
// TX: micros() imediatamente apos bus.write(), como no master do gateway.
// RX: micros() da ultima leitura do driver UART que compoe a trama.
// Estas marcas NAO sao instantes eletricos medidos no barramento.
// Imprimimos as duas linhas APOS a transacao para nao atrasar a rececao.
// Sem bytes recebidos, RX usa '-' em lugar de um timestamp ficticio.
void printResult() {
  const size_t total = modoProfessor ? QUERY_COUNT : sizeof(REG_BASICOS) / sizeof(REG_BASICOS[0]);
  const unsigned idx = (unsigned)(queryPos == 0 ? total - 1 : queryPos - 1);
  Serial.printf("#%lu %lu TX i=%u r=%04X/%u",
      (unsigned long)rec.requestNo, (unsigned long)rec.txQueued,
      idx, rec.startReg, rec.qty);
  if (printFrames) {
    Serial.print(" ");
    printHexCompact(rec.tx, 8);
  }
  Serial.println();

  if (rec.rxLen) {
    Serial.printf("#%lu %lu RX ", (unsigned long)rec.requestNo,
                  (unsigned long)rec.rxLast);
  } else {
    Serial.printf("#%lu - RX ", (unsigned long)rec.requestNo);
  }
  Serial.print(resultName());
  if (rec.exception && rec.rxLen >= 3) Serial.printf(" e=%02X", rec.rx[2]);
  if (printFrames) {
    Serial.print(" ");
    if (rec.rxLen) printHexCompact(rec.rx, rec.rxLen);
    else Serial.print('-');
  }
  if (printValues && !rec.txFailed && !rec.timedOut && !rec.overflow &&
      rec.complete && rec.crcOk && !rec.exception &&
      rec.rx[0] == METER_ID && rec.rx[1] == 0x04 && rec.rx[2] == rec.qty * 2U) {
    Serial.print(" V=");
    for (uint16_t i = 0; i < rec.qty; i += 2) {
      const size_t off = 3U + i * 2U;
      const uint32_t bits = ((uint32_t)rec.rx[off] << 24) |
                            ((uint32_t)rec.rx[off + 1] << 16) |
                            ((uint32_t)rec.rx[off + 2] << 8) |
                            rec.rx[off + 3];
      float value;
      memcpy(&value, &bits, sizeof(value));
      if (i) Serial.print(',');
      if (isnan(value)) Serial.print("NaN");
      else if (isinf(value)) Serial.print(signbit(value) ? "-Inf" : "+Inf");
      else Serial.print(value, 4);
    }
  }
  Serial.println();
  if (printFrames && rec.rawLen) {
    Serial.printf("#%lu RAW offset=%u ", (unsigned long)rec.requestNo, rec.frameOffset);
    printHexCompact(rec.raw, rec.rawLen);
    Serial.println();
  }
}

void printStats() {
  Serial.printf("STATS sent=%lu ok=%lu exceptions=%lu timeout=%lu bad_crc=%lu other=%lu tx_error=%lu delayed=%lu\n",
     (unsigned long)reqCounter, (unsigned long)countOk,
     (unsigned long)countException, (unsigned long)countTimeout,
     (unsigned long)countBadCrc, (unsigned long)countOther,
     (unsigned long)countTxError, (unsigned long)countLate);
}

// Procurar resposta completa sem aceitar um prefixo espurio como cabecalho.
bool isDone() {
  for (uint16_t off = 0; off + 5 <= rec.rxLen; ++off) {
    if (rec.rx[off] != METER_ID) continue;
    uint16_t size = 0;
    if (rec.rx[off + 1] == 0x84) size = 5;
    else if (rec.rx[off + 1] == 0x04 && rec.rx[off + 2] == rec.qty * 2U)
      size = rec.rx[off + 2] + 5U;
    else continue;
    if (off + size > rec.rxLen) continue;
    uint16_t crc = crc16(rec.rx + off, size - 2);
    if (rec.rx[off + size - 2] != uint8_t(crc) ||
        rec.rx[off + size - 1] != uint8_t(crc >> 8)) continue;
    rec.frameOffset = off;
    return true;
  }
  return false;
}

void finishResponse() {
  if (!rec.timedOut && !rec.txFailed && !rec.overflow && rec.rxLen) {
    rec.complete = isDone();
    if (rec.complete) {
      // Preservar toda a captura para diagnostico antes de extrair a trama.
      rec.rawLen = rec.rxLen;
      memcpy(rec.raw, rec.rx, rec.rawLen);
      const uint16_t off = rec.frameOffset;
      const uint16_t size = rec.rx[off + 1] == 0x84 ? 5U : rec.rx[off + 2] + 5U;
      memmove(rec.rx, rec.rx + off, size);
      rec.rxLen = size;
      const uint16_t expected = (rec.rx[1] & 0x80) ? 5U : ((uint16_t)rec.rx[2] + 5U);
      if (rec.rxLen != expected) rec.complete = false;
      if (rec.complete) {
        const uint16_t actualCrc = crc16(rec.rx, rec.rxLen - 2);
        rec.crcOk = rec.rx[rec.rxLen - 2] == (actualCrc & 0xFF) &&
                    rec.rx[rec.rxLen - 1] == (actualCrc >> 8);
        rec.exception = (rec.rx[1] & 0x80) ? 1 : 0;
      }
    }
  }
  if (rec.txFailed) ++countTxError;
  else if (rec.timedOut) ++countTimeout;
  else if (rec.overflow || !rec.complete) ++countOther;
  else if (!rec.crcOk) ++countBadCrc;
  else if (rec.exception) ++countException;
  else if (rec.rx[0] == METER_ID && rec.rx[1] == 0x04 && rec.rx[2] == rec.qty*2U) ++countOk;
  else ++countOther;
  printResult();
  active = false;
}

void beginQuery() {
  while (bus.available()) (void)bus.read(); // limpeza de lixo entre pedidos
  memset(&rec, 0, sizeof(rec));
  rec.requestNo = ++reqCounter;
  rec.startReg = modoProfessor ? REG_LIST[queryPos] : REG_BASICOS[queryPos];
  rec.qty = modoProfessor ? ((rec.startReg == 0x0034) ? 10 : 6) : 2;
  ++queryPos;
  const size_t total = modoProfessor ? QUERY_COUNT : sizeof(REG_BASICOS) / sizeof(REG_BASICOS[0]);
  if (queryPos == total) queryPos = 0;
  rec.tx[0] = METER_ID;
  rec.tx[1] = 0x04;
  rec.tx[2] = rec.startReg >> 8;
  rec.tx[3] = rec.startReg & 0xFF;
  rec.tx[4] = rec.qty >> 8;
  rec.tx[5] = rec.qty & 0xFF;
  const uint16_t crc = crc16(rec.tx, 6);
  rec.tx[6] = crc & 0xFF;
  rec.tx[7] = crc >> 8;

  digitalWrite(PIN_DE, HIGH);
  delayMicroseconds(100);
  rec.txStart = micros();
  const size_t sent = bus.write(rec.tx, 8);
  rec.txQueued = micros();
  const esp_err_t status = uart_wait_tx_done((uart_port_t)MODBUS_UART,
                                              pdMS_TO_TICKS(TX_TIMEOUT_MS));
  digitalWrite(PIN_DE, LOW);
  rec.txDone = micros();
  rec.txFailed = sent != 8 || status != ESP_OK;
  // Proximo pedido relativo ao inicio do atual; sem sobreposicao.
  nextSendAt = rec.txStart + POLL_US;
  active = true;
  if (rec.txFailed) finishResponse();
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  bus.begin(METER_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
  if (!bus.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE) ||
      !bus.setMode(UART_MODE_UART)) {
    Serial.println("FATAL: erro UART; nao enviar pedidos");
    while (true) delay(1000);
  }
  pinMode(PIN_DE, OUTPUT);
  digitalWrite(PIN_DE, LOW);
  nextSendAt = micros() + 1500000UL;
  Serial.println("SOLIS V17 - BANCADA / PEDIDOS DO PROFESSOR");
  Serial.printf("UART%d RX=%d TX=%d DE=%d / Modbus=%lu 8N1 addr=%u / USB=%lu\n",
      MODBUS_UART, PIN_RX, PIN_TX, PIN_DE, (unsigned long)METER_BAUD,
      METER_ID, (unsigned long)SERIAL_BAUD);
  Serial.println("Arranque PROFESSOR: 20 pedidos agrupados / intervalo nominal 70000 us");
  Serial.println("LOG: #N micros TX ... / #N micros RX ... (um timestamp por linha)");
  Serial.println("LOG: hexadecimal com espacos; #N permite emparelhar TX/RX; V=floats");
  Serial.println("USB: B=basico P=professor S=stats R=reset X=hex V=floats H=ajuda");
  Serial.println("TX apos bus.write(); RX apos leitura do ultimo byte; micros() wrap ~71,6 min");
  Serial.println("ATENCAO: usar isoladamente na RS485, sem Solis conectado ao mesmo barramento");
}

void loop() {
  while (Serial.available()) {
    const char cmd = toupper((unsigned char)Serial.read());
    if (cmd == 'B' || cmd == 'P') modoPedido = cmd == 'P';
    else if (cmd == 'S') printStats();
    else if (cmd == 'R') { countOk=countTimeout=countBadCrc=countException=countOther=countTxError=countLate=0; Serial.println("STATS reiniciadas"); }
    else if (cmd == 'X') { printFrames = !printFrames; Serial.printf("HEX=%s\n", printFrames ? "ON" : "OFF"); }
    else if (cmd == 'V') { printValues = !printValues; Serial.printf("FLOATS=%s\n", printValues ? "ON" : "OFF"); }
    else if (cmd == 'H') Serial.println("B=basico P=professor S=stats R=reset X=hex V=floats H=ajuda");
  }
  if (active) {
    while (bus.available()) {
      const int c = bus.read();
      const uint32_t receivedAt = micros();
      if (c < 0) break;
      if (rec.rxLen == 0) rec.rxFirst = receivedAt;
      if (rec.rxLen < RX_CAPACITY) rec.rx[rec.rxLen++] = (uint8_t)c;
      else rec.overflow = true;
      rec.rxLast = receivedAt;
    }
    if (rec.overflow || isDone()) { finishResponse(); return; }
    if ((uint32_t)(micros() - rec.txStart) > RESPONSE_TIMEOUT_US) {
      rec.timedOut = true; finishResponse(); return;
    }
    // Um byte isolado ou uma trama incorreta nao termina o pedido.
    // Aguardar resposta com CRC valido, overflow ou timeout de 250 ms.
    return;
  }
  // Mudar apenas depois de terminar a resposta em curso.
  if (modoProfessor != modoPedido) {
    modoProfessor = modoPedido;
    queryPos = 0;
    Serial.println(modoProfessor ? "MODO PROFESSOR: 20 pedidos originais; mapa ainda parcial no MAIN" : "MODO BASICO: 6 valores disponiveis no MAIN");
  }
  const uint32_t now = micros();
  if ((int32_t)(now - nextSendAt) >= 0) {
    if ((uint32_t)(now - nextSendAt) > 1000U) ++countLate;
    beginQuery();
  }
}
