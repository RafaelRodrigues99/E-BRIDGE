/*
  Simulador simples da porta HAN E-Redes para testes com o gateway ESP32.
  ESP32 + transceiver MAX485 (3,3 V compativel).
  RS485: RX=26 (RO), TX=25 (DI), RTS=27 (DE e /RE unidos).
  Direcao manual no GPIO27; UART2 normal.
  Modbus RTU: 9600, 8N1, slave ID=1, funcao 04.
  HAN v11 BANCADA: snapshot por ciclo de leitura (0x006C).
  Potencia alvo: sinusoide -5000...+5000 W, periodo 30 s.
  Valores quantizados coerentes com U, I e fator de potencia.
  Totalizadores simulados: integracao temporal da mesma carga.
  Positivo = importacao da rede; negativo = exportacao.
  Nao e necessario GatewayModbus.h nem bibliotecas Modbus.
*/
#include <Arduino.h>
#include <HardwareSerial.h>
#include <math.h>
#include <driver/uart.h>

#define HAN_UART_PORT 2
#define PIN_RX 26
#define PIN_TX 25
#define PIN_RTS 27
#define ID 1
#define BAUD 9600

// Experiencias com o osciloscopio: 150 ms imita a latencia observada na HAN;
// 10 ms permite testar a comutacao rapida do gateway para rececao.
uint32_t responseDelayMs = 150;  // ajustavel pelo Monitor Serie (0..10000 ms)
#define PEAK_POWER_W 5000.0f
#define PERIOD_MS 30000UL
#define LOG_USB true  // true para mostrar pedidos/valores no PC

HardwareSerial han(2);
uint8_t req[8];
uint8_t nreq = 0;
uint32_t lastByteMs = 0;
uint32_t bootMs = 0;
uint32_t energyUpdatedMs = 0;
double importedWh = 1200000.0;
double exportedWh = 200000.0;

// Snapshot das grandezas instantaneas, independente dos totalizadores.
constexpr uint16_t VOLTAGE_X10 = 2300;
constexpr uint16_t PF_X1000 = 980;
constexpr uint16_t FREQUENCY_X10 = 500;

struct SampleHAN {
  uint16_t currentX10;
  int32_t powerW;  // positiva = importacao; negativa = exportacao
};

SampleHAN snapshot = {};
bool snapshotValid = false;
uint32_t snapshotMs = 0;
uint32_t snapshotCount = 0;

// Diagnostico independente dos pedidos: confirma que o programa esta vivo.
uint32_t bytesRX = 0, pedidosValidos = 0, respostasTX = 0;
uint32_t errosCRC = 0, bytesIgnorados = 0, falhasTX = 0;
uint32_t ultimoEstadoMs = 0;
uint8_t amostraRX[8] = {};
uint8_t posAmostra = 0, totalAmostra = 0;

void mostrarEstado() {
  uint32_t agora = millis();
  if ((uint32_t)(agora - ultimoEstadoMs) < 2000) return;
  ultimoEstadoMs = agora;
  Serial.printf("[HAN v11] vivo %lu s | RX=%lu pedidos=%lu TX=%lu CRC=%lu ignorados=%lu falhasTX=%lu\n",
    (unsigned long)(agora / 1000), (unsigned long)bytesRX,
    (unsigned long)pedidosValidos, (unsigned long)respostasTX,
    (unsigned long)errosCRC, (unsigned long)bytesIgnorados,
    (unsigned long)falhasTX);
  if (totalAmostra) {
    Serial.print("Ultimos bytes RX:");
    uint8_t inicio = totalAmostra == 8 ? posAmostra : 0;
    for (uint8_t i = 0; i < totalAmostra; i++)
      Serial.printf(" %02X", amostraRX[(inicio + i) % 8]);
    Serial.println();
  }
}

uint16_t crc16(const uint8_t *data, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

void finishCRC(uint8_t *msg, size_t n) { // n = comprimento antes do CRC
  uint16_t crc = crc16(msg, n);
  msg[n] = (uint8_t)crc;
  msg[n + 1] = (uint8_t)(crc >> 8);
}

void put16(uint8_t *p, uint16_t value) {
  p[0] = value >> 8;
  p[1] = value;
}

void put32(uint8_t *p, uint32_t value) {
  p[0] = value >> 24;
  p[1] = value >> 16;
  p[2] = value >> 8;
  p[3] = value;
}

float powerAt(uint32_t elapsedMs) {
  const float phase = 6.28318530718f * (elapsedMs % PERIOD_MS) / PERIOD_MS;
  return PEAK_POWER_W * sinf(phase);
}

SampleHAN sampleAt(uint32_t elapsedMs) {
  const float target = powerAt(elapsedMs);
  const float u = VOLTAGE_X10 / 10.0f;
  const float fp = PF_X1000 / 1000.0f;

  // Quantizar primeiro a corrente tal como sera enviada pela HAN.
  const uint16_t i10 = (uint16_t)lroundf(fabsf(target) * 10.0f / (u * fp));
  const float apparent = u * (i10 / 10.0f);
  // Calcular P a partir da corrente quantizada. Limitar ao inteiro <= S.
  int32_t magnitude = (int32_t)lroundf(apparent * fp);
  const int32_t limit = (int32_t)floorf(apparent);
  if (magnitude > limit) magnitude = limit;
  SampleHAN sample = {i10, target < 0.0f ? -magnitude : magnitude};
  return sample;
}

void updateEnergy(uint32_t now) {
  uint32_t dt = now - energyUpdatedMs;
  if (dt < 1000) return;
  // Integracao por ponto medio, em intervalos de ate 1 segundo.
  // A carga simulada evolui mesmo sem pedidos do MAIN.
  while (dt > 0) {
    const uint32_t step = dt > 1000 ? 1000 : dt;
    const int32_t w = sampleAt((energyUpdatedMs + step / 2) - bootMs).powerW;
    const double wh = fabs((double)w) * step / 3600000.0;
    if (w >= 0) importedWh += wh;
    else exportedWh += wh;
    energyUpdatedMs += step;
    dt -= step;
  }
}

void captureSnapshot(uint32_t now) {
  snapshot = sampleAt(now - bootMs);
  snapshotMs = now;
  snapshotValid = true;
  snapshotCount++;
}

void sendFrame(uint8_t *frame, size_t n) {
  finishCRC(frame, n);
  digitalWrite(PIN_RTS, HIGH); // DE=1 e /RE=1: transmitir, sem eco local.
  delayMicroseconds(50);
  size_t enviados = han.write(frame, n + 2);
  esp_err_t estadoTX = uart_wait_tx_done(UART_NUM_2, pdMS_TO_TICKS(100));
  digitalWrite(PIN_RTS, LOW);  // Voltar sempre a rececao, mesmo em erro.
  if (enviados == n + 2 && estadoTX == ESP_OK) respostasTX++;
  else falhasTX++;
}

void handleRequest() {
  if (req[0] != ID || req[1] != 4) return;
  if (crc16(req, 6) != (uint16_t)(req[6] | (req[7] << 8))) {
    errosCRC++;
    return;
  }
  pedidosValidos++;

  const uint16_t address = ((uint16_t)req[2] << 8) | req[3];
  const uint16_t count = ((uint16_t)req[4] << 8) | req[5];
  uint8_t response[15] = {ID, 4, 0}; // 3 + ate 10 bytes de dados + 2 CRC

  const uint32_t now = millis();
  updateEnergy(now);
  // 0x006C inicia o ciclo do MAIN. Os blocos seguintes reutilizam
  // a mesma amostra, mesmo durante os 150 ms de latencia por pedido.
  // Se o primeiro bloco falhar, permitir resposta a pedidos isolados.
  const bool instantaneous =
    (address == 0x006C && count == 2) ||
    (address == 0x0079 && count == 3) ||
    (address == 0x007F && count == 1);
  if (instantaneous &&
      ((address == 0x006C && count == 2) ||
       !snapshotValid || (uint32_t)(now - snapshotMs) > 2500UL)) {
    captureSnapshot(now);
  }
  // A leitura suplementar de energia nao altera o snapshot.
  const int32_t power = snapshotValid ? snapshot.powerW : sampleAt(now - bootMs).powerW;
  const uint32_t pIn = power > 0 ? (uint32_t)power : 0;
  const uint32_t pOut = power < 0 ? (uint32_t)(-power) : 0;

  if (address == 0x006C && count == 2) {
    response[2] = 4;
    put16(response + 3, VOLTAGE_X10); // tensao: 230,0 V (x10)
    put16(response + 5, snapshot.currentX10);
  } else if (address == 0x0079 && count == 3) {
    response[2] = 10;
    put32(response + 3, pIn);  // potencia importada: W
    put32(response + 7, pOut); // potencia exportada: W
    put16(response + 11, PF_X1000); // fator de potencia: 0,980 (x1000)
  } else if (address == 0x007F && count == 1) {
    response[2] = 2;
    put16(response + 3, FREQUENCY_X10); // frequencia: 50,0 Hz (x10)
  } else if (address == 0x0016 && count == 2) {
    response[2] = 8;
    put32(response + 3, (uint32_t)importedWh); // Wh; gateway divide por 1000
    put32(response + 7, (uint32_t)exportedWh);
  } else {
    uint8_t exception[5] = {ID, 0x84, 0x02, 0, 0}; // illegal data address
    delay(responseDelayMs);
    sendFrame(exception, 3);
    return;
  }

  if (LOG_USB) {
    Serial.printf("HAN pedido: 0x%04X x%u, potencia: %ld W, Ein: %.3f kWh, Eout: %.3f kWh, snapshot=%lu I=%.1f A\n",
                  address, count, (long)power, importedWh / 1000.0, exportedWh / 1000.0,
                  (unsigned long)snapshotCount, snapshot.currentX10 / 10.0);
  }
  delay(responseDelayMs);  // simula tempo de processamento do contador
  sendFrame(response, 3 + response[2]);
}

void setup() {
  Serial.begin(115200);  // sempre ativo para receber comandos de configuracao
  Serial.println("\n=== HAN v11 BANCADA - ESP32 CONTADOR ===");
  Serial.println("RX26 TX25 DE/RE27 MANUAL | Modbus ID1 9600 8N1 | USB 115200");
  // Nao atribuir este GPIO ao RTS automatico nesta variante.
  pinMode(PIN_RTS, OUTPUT);
  digitalWrite(PIN_RTS, LOW);
  han.begin(BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
  bootMs = energyUpdatedMs = millis();
  Serial.printf("Simulador HAN pronto. Atraso atual: %lu ms\n",
  (unsigned long)responseDelayMs);
}

// Ler comandos USB sem String nem esperas. Ex.: "10" + Enter => 10 ms.
void readDelayCommand() {
  static uint32_t value = 0;
  static bool hasDigits = false;
  static bool invalid = false;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (hasDigits && !invalid && value <= 10000) {
        responseDelayMs = value;
        Serial.printf("Atraso de resposta: %lu ms\n", (unsigned long)responseDelayMs);
      } else if (hasDigits || invalid) {
        Serial.println("Valor invalido. Envia um numero de 0 a 10000 ms.");
      }
      value = 0;
      hasDigits = false;
      invalid = false;
    } else if (c >= '0' && c <= '9') {
      hasDigits = true;
      if (value <= 10000) value = value * 10 + (c - '0');
      else invalid = true;
      if (value > 10000) invalid = true;
    } else if (c != ' ' && c != '\t') {
      invalid = true;
    }
  }
}

void loop() {
  readDelayCommand();
  while (han.available()) {
    int c = han.read();
    if (c < 0) break;
    bytesRX++;
    amostraRX[posAmostra] = uint8_t(c);
    posAmostra = (posAmostra + 1) % 8;
    if (totalAmostra < 8) totalAmostra++;
    uint32_t now = millis();
    if (now - lastByteMs > 25) nreq = 0; // pedido antigo/incompleto
    lastByteMs = now;
    if (nreq == 0 && c != ID) { bytesIgnorados++; continue; }
    req[nreq++] = (uint8_t)c;
    if (nreq == sizeof(req)) {
      nreq = 0;
      handleRequest();
    }
  }
  updateEnergy(millis());
  readDelayCommand();
  mostrarEstado();
}
