// MAIN v34 - HAN + um inversor, Node32s ESP32 classico.
// UART0 exclusivamente USB 115200; UART1 Solis; UART2 HAN.
// Mapa de registos fornecido pelo professor em 30-11-2026; testar no simulador.
// Nao utilizar com inversor real antes de validar mapa e grandezas.
// Q estimado nunca transmitido nesta versao. Nao inventar dados ausentes.
// Garantir niveis logicos de 3.3V e DE baixo durante reset.

#include <Arduino.h>
#include <HardwareSerial.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include "hal/uart_ll.h"
#include "soc/uart_struct.h"
#include <esp_log.h>
#include <string.h>
#include <math.h>

#include "soc/soc.h"
#include "soc/uart_reg.h"

class ServidorCarregador;

// =========================================
// E-BRIDGE MAIN
// =========================================

// Contador - UART2
#define RX_PIN 33
#define TX_PIN 32
#define DE_RE_PIN 14

#define ID_CONTADOR 1

// Carregador 1 - UART1
const int EV1_RX = 26;
const int EV1_TX = 25;
const int EV1_DE = 27;

const byte ID_EV1 = 1;
// Ensaio A/B: polarizar RX da UART1 em repouso. Nao corrige niveis de 5 V.
constexpr bool EV1_RX_PULLUP_BANCADA = true;

HardwareSerial contador(2);
HardwareSerial carregador1(1);

// Fila de diagnostico USB, sem espera pela UART0.
// Apenas o loop escreve nesta fila. Descartes contabilizados se encher.
class DiagnosticoUSB : public Print {

  static constexpr size_t CAP = 8192;
  uint8_t fila[CAP];
  size_t ler = 0, escrever = 0;
  
  public:
    unsigned long descartados = 0;
    using Print::write;
    size_t write(uint8_t c) override {
      size_t prox = (escrever + 1) % CAP;
      if (prox == ler) {
         ++descartados; return 0; 
      }
      fila[escrever] = c; escrever = prox; return 1;
  }
  void atualizar() {
    if (ler == escrever){
      return;
    }

    size_t n = escrever > ler ? escrever - ler : CAP - ler;

    if (n > 64) {
      n = 64;
    }

    int enviados = uart_tx_chars(UART_NUM_0,reinterpret_cast<const char *>(fila + ler), n);

    if (enviados > 0){
      ler = (ler + size_t(enviados)) % CAP;
    }

  }
};

DiagnosticoUSB diagnosticoUSB;
bool inicializacaoOK = false;

static bool txLivre(uart_port_t porta) {
  switch (porta) {
    case UART_NUM_1: return uart_ll_is_tx_idle(&UART1);
    case UART_NUM_2: return uart_ll_is_tx_idle(&UART2);
    default: return false;
  }
}

// Cada chamada avanca a TX e devolve imediatamente ao loop.
// As UARTs sao usadas apenas por este loop, sem buffer TX de software.
class TransmissaoUART {
  public:
    enum Resultado { PENDENTE, CONCLUIDA, FALHOU };
    bool ativa = false;
    byte dados[32] = {};
    int tamanho = 0, enviados = 0;
    uint32_t inicio = 0;
    // EV1: limite minimo de tempo no fio, independente do estado IDLE.
    uint32_t ev1InicioLoteUs = 0, ev1MinLoteUs = 0;
    uart_port_t porta;

    bool iniciar(uart_port_t uart, const byte *origem, int n) {
      if (ativa || n <= 0 || n > int(sizeof(dados))){
        return false;
      }

      memcpy(dados, origem, n);
      porta = uart; tamanho = n; enviados = 0;
      inicio = millis(); ativa = true;
      ev1InicioLoteUs = 0; ev1MinLoteUs = 0;
      return true;

    }

    Resultado atualizar() {
      if (!ativa){
        return FALHOU;
      }

      if ((uint32_t)(millis() - inicio) >= 100) {
        ativa = false;
        return FALHOU;
      }
      if (enviados < tamanho) {

        // Copia apenas o que cabe na FIFO; nao espera que os bytes saiam.
        const uint32_t antesFIFO = micros();
        int n = uart_tx_chars(porta,
          reinterpret_cast<const char *>(dados + enviados), tamanho - enviados);

        if (n < 0){ 
          ativa = false; return FALHOU; 
        }

        if (porta == UART_NUM_1 && n > 0) {
          // 9600 8N1: 10 bits por byte. Acrescentar um bit de margem.
          // Usar o instante anterior a escrita na FIFO, sem espera ativa.
          ev1InicioLoteUs = antesFIFO;
          ev1MinLoteUs = ((uint32_t(n) * 10U + 1U) * 1000000U + 9599U) / 9600U;
        }

        enviados += n;
        return PENDENTE;

      }
      // Consulta direta do hardware; sem espera pelo fim da TX.
      if (!txLivre(porta)){
        return PENDENTE;
      }
      if (porta == UART_NUM_1 && uint32_t(micros() - ev1InicioLoteUs) < ev1MinLoteUs){
        return PENDENTE;
      }

      ativa = false;
      return CONCLUIDA;
    }
};

TransmissaoUART txHAN;

// Tempos
const unsigned long INTERVALO = 1000;
const unsigned long TIMEOUT = 600;
const unsigned long SILENCIO_RTU_US = 4500;
const unsigned long IDADE_MAXIMA = 3000;

// =========================================
// MEDICOES DO CONTADOR
// =========================================

struct Medicao {
  uint16_t endereco;
  int bytes;
  float escala;
  const char* nome;
  float valor;
  bool valido;
};

Medicao medicoes[] = {
  {0x006C, 2, 0.1, "Tensao", 0, false},
  {0x006D, 2, 0.1, "Corrente", 0, false},
  {0x0079, 4, 1.0, "Potencia importada", 0, false},
  {0x007A, 4, 1.0, "Potencia exportada", 0, false},
  {0x007B, 2, 0.001, "Fator de potencia", 0, false},
  {0x007F, 2, 0.1, "Frequencia", 0, false}
};

const int TOTAL =  sizeof(medicoes) / sizeof(medicoes[0]);

// =========================================
// VARIAVEIS DO CONTADOR
// =========================================

byte pedido[8];
byte resposta[32];

int indice = 0;
int recebidos = 0;
int comprimentoEsperado = 0;

unsigned long inicioPedido = 0;
unsigned long ultimoCiclo = 0;
unsigned long ultimaTransacaoUs = 0;
unsigned long inicioCicloReal = 0;
unsigned long periodoRealMs = 0;
unsigned long ciclos = 0;
unsigned long errosCRC = 0;
unsigned long timeouts = 0;
unsigned long respostasInvalidas = 0;

bool houveInicioAnterior = false;
bool existeTransacaoAnterior = false;



// =========================================
// MAQUINA DE ESTADOS DO CONTADOR
// =========================================

enum Estado {
  PREPARAR,
  ENVIAR,
  RECEBER,
  MOSTRAR,
  ESPERAR
};

Estado estado = PREPARAR;

// =========================================
// CRC16 MODBUS
// =========================================

uint16_t calcularCRC(const byte* dados, int tamanho) {

  uint16_t crc = 0xFFFF;

  for (int i = 0; i < tamanho; i++) {

    crc ^= dados[i];

    for (int j = 0; j < 8; j++) {

      if (crc & 1){
        crc = (crc >> 1) ^ 0xA001;
      }
      else
        crc >>= 1;
    }
  }

  return crc;
}

// =========================================
// PREPARAR PEDIDO AO CONTADOR
// =========================================

// INICIO DIAGNOSTICO HAN V11
// Copia somente bytes ja lidos pelo codigo original. Nao le a UART aqui.
struct CapturaHAN {
  byte rx[32];
  byte limpeza[32];
  unsigned totalRX, totalLimpeza;
  int aceites, esperado;
  bool valido;
};

CapturaHAN capturasHAN[3] = {};

int blocoCapturaHAN() {
  return indice == 0 ? 0 : (indice == 2 ? 1 : 2);
}

void iniciarCapturaHAN() {
  capturasHAN[blocoCapturaHAN()] = {};
}

void guardarByteHAN(int valor, bool limpeza) {
  if (valor < 0){
    return;
  }

  CapturaHAN &c = capturasHAN[blocoCapturaHAN()];
  
  if (limpeza) {
    if (c.totalLimpeza < sizeof(c.limpeza)){
      c.limpeza[c.totalLimpeza] = byte(valor);
      c.totalLimpeza++;
    }
  } else {
    if (c.totalRX < sizeof(c.rx)){
      c.rx[c.totalRX] = byte(valor);
      c.totalRX++;
    }
  }
}

void fecharCapturaHAN() {
  CapturaHAN &c = capturasHAN[blocoCapturaHAN()];
  c.aceites = recebidos;
  c.esperado = comprimentoEsperado;
  c.valido = medicoes[indice].valido;
}

void imprimirHexHAN(const byte *bytes, unsigned total){

    unsigned limite = total < 32 ? total : 32;

    for(unsigned i = 0; i < limite; i++){
        diagnosticoUSB.printf(" %02X", bytes[i]);
    }

    if(total > limite){
        diagnosticoUSB.print(" ... TRUNCADO");
    }

    if(!total){
        diagnosticoUSB.print(" (nenhum)");
    }

    diagnosticoUSB.println();
}

void mostrarCapturasHAN(){

    const unsigned enderecos[3] = {0x006C, 0x0079, 0x007F};

    // Percorrer os três blocos de medições HAN
    for(int i = 0; i < 3; i++){

        const CapturaHAN &c = capturasHAN[i];

        // Apresentar informações sobre a resposta recebida
        diagnosticoUSB.printf(
            "[TRACE HAN] reg=0x%04X valido=%u lidos=%u aceites=%d esperado=%d RX:",
            enderecos[i],
            unsigned(c.valido),
            c.totalRX,
            c.aceites,
            c.esperado
        );

        // Apresentar os bytes recebidos em hexadecimal
        imprimirHexHAN(c.rx, c.totalRX);

        // Verificar se foram removidos bytes antigos
        if(c.totalLimpeza){

            diagnosticoUSB.printf(
                "[TRACE HAN] limpeza ANTES de 0x%04X (%u bytes):",
                enderecos[i],
                c.totalLimpeza
            );

            // Apresentar os bytes removidos
            imprimirHexHAN(c.limpeza, c.totalLimpeza);
        }
    }
}

// FIM DIAGNOSTICO HAN V11

void prepararPedido() {
  iniciarCapturaHAN();

  pedido[0] = ID_CONTADOR;
  pedido[1] = 0x04;

  pedido[2] = highByte(medicoes[indice].endereco);
  pedido[3] = lowByte(medicoes[indice].endereco);

  pedido[4] = 0;

  // Pedidos agrupados:
  // Tensao + corrente = 2 registos
  // Potencias + fator = 3 registos
  // Frequencia = 1 registo

  pedido[5] =
    (indice == 0) ? 2 :
    ((indice == 2) ? 3 : 1);

  uint16_t crc = calcularCRC(pedido, 6);

  pedido[6] = lowByte(crc);
  pedido[7] = highByte(crc);

  // Limpar dados antigos
  // Limpeza limitada ao tamanho observado, evitando loop infinito com ruido.
  for (int pendentes = contador.available(); pendentes > 0; --pendentes) {
    int b = contador.read();
    if (b < 0) break;
    guardarByteHAN(b, true);
  }

  recebidos = 0;
  comprimentoEsperado = 0;
}

// =========================================
// PROXIMA MEDICAO
// =========================================

void proximaMedicao() {
  fecharCapturaHAN();

  ultimaTransacaoUs = micros();
  existeTransacaoAnterior = true;

  // Avancar de acordo com o bloco recebido
  indice +=
    (indice == 0) ? 2 :
    ((indice == 2) ? 3 : 1);

  if (indice >= TOTAL)
    estado = MOSTRAR;
  else
    estado = PREPARAR;
}

// =========================================
// ENVIAR PEDIDO AO CONTADOR
// =========================================

void enviarPedido() {
  if (!txHAN.ativa) {
    if (existeTransacaoAnterior &&
        (uint32_t)(micros() - ultimaTransacaoUs) < SILENCIO_RTU_US) return;
    if (!txHAN.iniciar(UART_NUM_2, pedido, sizeof(pedido))) {
      proximaMedicao();
      return;
    }
  }
  TransmissaoUART::Resultado resultado = txHAN.atualizar();
  if (resultado == TransmissaoUART::PENDENTE) return;
  if (resultado == TransmissaoUART::FALHOU) {
    diagnosticoUSB.println("Falha na transmissao HAN");
    proximaMedicao();
    return;
  }
  // O timeout da resposta comeca so depois de terminar o pedido.
  inicioPedido = millis();
  estado = RECEBER;
}

// =========================================
// VERIFICAR RESPOSTA DO CONTADOR
// =========================================

bool verificarResposta() {

  const int tamanhoDados =
    (indice == 0) ? 4 :
    ((indice == 2) ? 10 : 2);

  const int tamanho = tamanhoDados + 5;

  if (recebidos != tamanho)
    return false;

  if (resposta[0] != ID_CONTADOR ||
      resposta[1] != 0x04 ||
      resposta[2] != tamanhoDados) {

    return false;
  }

  uint16_t crcRecebido =
    resposta[tamanho - 2] |
    (uint16_t(resposta[tamanho - 1]) << 8);

  uint16_t crcCalculado =
    calcularCRC(resposta, tamanho - 2);

  if (crcRecebido != crcCalculado) {

    errosCRC++;
    return false;
  }

  // Descodificar as medicoes agrupadas
  int pos = 3;

  const int fim =
    (indice == 0) ? 2 :
    ((indice == 2) ? 5 : 6);

  for (int m = indice; m < fim; m++) {

    uint32_t valor = 0;

    for (int b = 0; b < medicoes[m].bytes; b++) {

      valor = (valor << 8) | resposta[pos++];
    }

    medicoes[m].valor =
      valor * medicoes[m].escala;

    medicoes[m].valido = true;
  }

  return true;
}

// =========================================
// RECECAO HAN: PROCURAR UMA TRAMA VALIDA
// =========================================
// O buffer pode comecar com bytes espurios, incluindo 0x01.
// Nao abandonar o pedido so por encontrar um cabecalho falso.
// Continuar a procurar ate uma resposta valida ou ate ao TIMEOUT.

void descartarPrimeiroByteHAN() {
  if (recebidos <= 0) return;
  recebidos--;
  if (recebidos > 0)
    memmove(resposta, resposta + 1, recebidos);
  comprimentoEsperado = 0;
}

// Devolve true apenas quando a transacao terminou de verdade.
bool procurarRespostaHAN() {

  const int bytesDados =
    (indice == 0) ? 4 :
    ((indice == 2) ? 10 : 2);

  while (recebidos > 0) {

    // Procurar o ID do contador.
    if (resposta[0] != ID_CONTADOR) {
      descartarPrimeiroByteHAN();
      continue;
    }

    // Ainda nao chegou a funcao.
    if (recebidos < 2) return false;

    // Um 0x01 espurio pode ser seguido por outra funcao.
    if (resposta[1] != 0x04 && resposta[1] != 0x84) {
      descartarPrimeiroByteHAN();
      continue;
    }

    if (resposta[1] == 0x84) {
      comprimentoEsperado = 5;
      if (recebidos < comprimentoEsperado) return false;

      // Aceitar a excecao somente com CRC valido.
      const uint16_t crcRecebido =
        uint16_t(resposta[3]) |
        (uint16_t(resposta[4]) << 8);

      if (calcularCRC(resposta, 3) == crcRecebido) {
        diagnosticoUSB.printf("Excecao Modbus: %02X\n", resposta[2]);
        respostasInvalidas++;
        proximaMedicao();
        return true;
      }

      errosCRC++;
      descartarPrimeiroByteHAN();
      continue;
    }

    // A resposta normal declara a quantidade de bytes.
    if (recebidos < 3) return false;

    // Rejeitar respostas atrasadas de outro bloco.
    if (resposta[2] != bytesDados) {
      descartarPrimeiroByteHAN();
      continue;
    }

    comprimentoEsperado = bytesDados + 5;
    if (recebidos < comprimentoEsperado) return false;

    // verificarResposta valida ID, funcao, tamanho e CRC,
    // e so depois atualiza as medicoes deste bloco.
    if (verificarResposta()) {
      proximaMedicao();
      return true;
    }

    // CRC errado ou trama falsa: procurar a proxima sequencia
    // possivel sem interromper o pedido atual.
    respostasInvalidas++;
    descartarPrimeiroByteHAN();
  }

  return false;
}

// =========================================
// MOSTRAR MEDICOES
// =========================================

void mostrarMedicoes() {

  diagnosticoUSB.println();
  diagnosticoUSB.println("===== CONTADOR E-REDES =====");

  for (int i = 0; i < TOTAL; i++) {

    diagnosticoUSB.print(medicoes[i].nome);
    diagnosticoUSB.print(": ");

    if (medicoes[i].valido)
      diagnosticoUSB.println(medicoes[i].valor, 3);
    else
      diagnosticoUSB.println("Sem dados");
  }

  diagnosticoUSB.print("Periodo entre inicios (ms): ");
  diagnosticoUSB.println(periodoRealMs);

  diagnosticoUSB.print("Ciclos: ");
  diagnosticoUSB.println(ciclos);

  diagnosticoUSB.print("Erros CRC: ");
  diagnosticoUSB.println(errosCRC);

  diagnosticoUSB.print("Timeouts: ");
  diagnosticoUSB.println(timeouts);

  diagnosticoUSB.print("Respostas invalidas: ");
  diagnosticoUSB.println(respostasInvalidas);

  diagnosticoUSB.println("===========================");
}

// =========================================
// MEMORIA DO MAIN
// =========================================

// Guarda a ultima leitura completa
// recebida do contador.

struct DadosGuardados {

  float tensao;
  float corrente;

  float fator;
  float frequencia;

  uint32_t importada;
  uint32_t exportada;

  unsigned long instante;
  unsigned long ciclo;

  bool valido;
};

DadosGuardados memoria = {};

unsigned long ciclosValidos = 0;

// =========================================
// GUARDAR OS DADOS
// =========================================

void guardarDados() {

  // Confirmar se todas as medicoes chegaram
  for (int i = 0; i < TOTAL; i++) {

    if (!medicoes[i].valido) {

      diagnosticoUSB.println(
        "[MAIN] Ciclo incompleto. Memoria anterior mantida."
      );

      return;
    }
  }

  DadosGuardados novos = {};

  novos.tensao = medicoes[0].valor;
  novos.corrente = medicoes[1].valor;

  novos.importada =
    (uint32_t)medicoes[2].valor;

  novos.exportada =
    (uint32_t)medicoes[3].valor;

  novos.fator = medicoes[4].valor;
  novos.frequencia = medicoes[5].valor;

  novos.instante = millis();
  novos.ciclo = ciclos;
  novos.valido = true;

  // Atualizar a memoria
  memoria = novos;

  ciclosValidos++;

  diagnosticoUSB.printf(
    "[MAIN] Memoria atualizada - ciclo %lu\n",
    memoria.ciclo
  );
}

// Modo EXCLUSIVO de bancada: sinalizar com NaN os dados indisponiveis
// nos blocos observados. Nao usar para controlo de inversor real.
// O mapa do professor devolve NaN para registos indisponiveis.
constexpr bool MODO_BANCADA = true;

// v20: leitura suplementar dos totalizadores HAN (DEF-C44-509, 5.6.4).
// 0x0016 = energia importada Wh; 0x0017 = energia exportada Wh.
// FC04, quantidade 2 objetos de 32 bits => 8 bytes de dados.
// Nao altera os tres pedidos de medicoes instantaneas nem os seus contadores.
constexpr bool LER_ENERGIA_HAN = true;
constexpr unsigned long PERIODO_ENERGIA_MS = 5000;
constexpr unsigned long VALIDADE_ENERGIA_MS = 15000;
// Timeout independente: nao alterar TIMEOUT (600 ms) dos pedidos principais.
constexpr unsigned long TIMEOUT_ENERGIA_MS = 250;
// Janela minima: ate 100 ms de TX + 250 ms RX + 50 ms de folga.
constexpr unsigned long MARGEM_ENERGIA_MS = 400;
// EXCLUSIVO PARA SIMULADOR HAN v11: convencao de bancada Q positivo
// (carga indutiva assumida, nao medida), inclusive durante exportacao de P.
// Nao permite inferir quadrante ou sinal real de Q. Nunca usar em inversor real.
constexpr bool PUBLICAR_MAGNITUDE_Q_BANCADA = false;

struct EnergiaHAN {
  uint32_t importadaWh = 0, exportadaWh = 0;
  unsigned long instante = 0;
  bool valida = false;
} energiaHAN;

bool energiaFresca() {
  return energiaHAN.valida &&
    (uint32_t)(millis() - energiaHAN.instante) <= VALIDADE_ENERGIA_MS;
}

// Magnitude da potencia nao ativa; equivale a |Q| sob hipotese sinusoidal.
// Nao permite determinar sinal indutivo/capacitivo; P e S de blocos diferentes
// podem ser incoerentes. Nunca limitar artificialmente P a S.
float estimarMagnitudeQ() {
  if (!memoria.valido || (uint32_t)(millis() - memoria.instante) > IDADE_MAXIMA)
    return NAN;
  const float S = memoria.tensao * memoria.corrente;
  const float P = fabsf(float(memoria.importada) - float(memoria.exportada));
  if (!isfinite(S) || !isfinite(P) || S < 0.0f || P > S) return NAN;
  return sqrtf((S - P) * (S + P));
}

// Parser independente da leitura instantanea HAN: procurar ID, FC, tamanho e CRC.
byte rxEnergia[13] = {};
int nEnergia = 0;
bool energiaEmCurso = false, energiaTentada = false;
bool energiaTXPendente = false;
unsigned long inicioEnergia = 0, ultimoPedidoEnergia = 0;
unsigned long energiaOK = 0, energiaTimeout = 0, energiaExcecoes = 0;
unsigned long energiaCRC = 0, energiaFalhasTX = 0;
byte ultimoErroEnergia = 0;

void terminarEnergia() {
  energiaEmCurso = false;
  energiaTXPendente = false;
  nEnergia = 0;
  ultimaTransacaoUs = micros();
  existeTransacaoAnterior = true;
}

void descartarByteEnergia() {
  if (nEnergia > 0) {
    --nEnergia;
    memmove(rxEnergia, rxEnergia + 1, nEnergia);
  }
}

uint32_t lerU32BE(const byte *p) {
  return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
    (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

bool procurarEnergiaHAN() {
  while (nEnergia > 0) {
    if (rxEnergia[0] != ID_CONTADOR) { descartarByteEnergia(); continue; }
    if (nEnergia < 2) return false;
    if (rxEnergia[1] != 0x04 && rxEnergia[1] != 0x84) {
      descartarByteEnergia(); continue;
    }
    if (nEnergia < 3) return false;
    bool erro = rxEnergia[1] == 0x84;
    if (!erro && rxEnergia[2] != 8) { descartarByteEnergia(); continue; }
    int tamanho = erro ? 5 : 13;
    if (nEnergia < tamanho) return false;
    uint16_t crc = uint16_t(rxEnergia[tamanho-2]) |
      (uint16_t(rxEnergia[tamanho-1]) << 8);
    if (calcularCRC(rxEnergia, tamanho-2) != crc) {
      ++energiaCRC; descartarByteEnergia(); continue;
    }
    if (erro) {
      ++energiaExcecoes; ultimoErroEnergia = rxEnergia[2];
      energiaHAN.valida = false;
    } else {
      energiaHAN.importadaWh = lerU32BE(rxEnergia + 3);
      energiaHAN.exportadaWh = lerU32BE(rxEnergia + 7);
      energiaHAN.instante = millis(); energiaHAN.valida = true; ++energiaOK;
    }
    terminarEnergia(); return true;
  }
  return false;
}

// Executar apenas em ESPERAR. Nao inicia pedido se a janela livre for curta.
// Devolve true enquanto a UART2 estiver reservada para a leitura de energia.
bool atualizarEnergiaHAN() {
  if (!LER_ENERGIA_HAN) return false;
  if (energiaEmCurso) {
    if (energiaTXPendente) {
      TransmissaoUART::Resultado resultado = txHAN.atualizar();
      if (resultado == TransmissaoUART::PENDENTE) return true;
      if (resultado == TransmissaoUART::FALHOU) {
        ++energiaFalhasTX; terminarEnergia(); return false;
      }
      energiaTXPendente = false;
      inicioEnergia = millis();
    }
    for (int i = 0; i < 32 && contador.available(); ++i) {
      int b = contador.read(); if (b < 0) break;
      if (nEnergia >= int(sizeof(rxEnergia))) descartarByteEnergia();
      rxEnergia[nEnergia++] = byte(b);
      if (procurarEnergiaHAN()) return false;
    }
    if ((uint32_t)(millis() - inicioEnergia) >= TIMEOUT_ENERGIA_MS) {
      ++energiaTimeout; terminarEnergia(); return false;
    }
    return true;
  }
  unsigned long agora = millis();
  if (!memoria.valido || (uint32_t)(agora - memoria.instante) > IDADE_MAXIMA)
    return false;
  if (energiaTentada && (uint32_t)(agora - ultimoPedidoEnergia) < PERIODO_ENERGIA_MS)
    return false;
  uint32_t decorrido = uint32_t(agora - ultimoCiclo);
  if (decorrido >= INTERVALO || INTERVALO - decorrido < MARGEM_ENERGIA_MS)
    return false;
  if (existeTransacaoAnterior &&
      (uint32_t)(micros() - ultimaTransacaoUs) < SILENCIO_RTU_US) return false;
  if (contador.available()) {
    // Drenar sobras e esperar novo silencio antes de iniciar.
    for (int i = 0; i < 32 && contador.available(); ++i) contador.read();
    ultimaTransacaoUs = micros(); existeTransacaoAnterior = true;
    return false;
  }
  byte tx[8] = {ID_CONTADOR, 0x04, 0x00, 0x16, 0x00, 0x02, 0, 0};
  uint16_t crc = calcularCRC(tx, 6);
  tx[6] = lowByte(crc); tx[7] = highByte(crc);
  energiaTentada = true; ultimoPedidoEnergia = agora; nEnergia = 0;
  if (!txHAN.iniciar(UART_NUM_2, tx, sizeof(tx))) {
    ++energiaFalhasTX; terminarEnergia(); return false;
  }
  energiaEmCurso = true;
  energiaTXPendente = true;
  return true;
}


// =========================================
// MAIN COMO SLAVE SOLIS
// =========================================

class ServidorCarregador {

public:

  Stream &serial;

  byte id;
  int de;
  uart_port_t uart; // Porta fisica desta instancia
  TransmissaoUART tx;

  byte pedido[256] = {};
  bool excesso = false;
  unsigned long bytesRX = 0, outrosIDs = 0, tramasInvalidas = 0;
  unsigned long falhasTX = 0, excecoes = 0;
  unsigned long zerosIsolados = 0;
  unsigned long exSemMemoria = 0, exMemoriaAntiga = 0, exSemMedicao = 0, exNaoFinito = 0;
  uint16_t ultimoRegistoExcecao = 0;
  const char *ultimaCausaExcecao = "nenhuma";
  unsigned long recuperadas = 0, bytesExtras = 0, ambiguas = 0;
  byte ultimaTrama[16] = {};
  int ultimaQuantidade = 0, ultimoTamanho = 0;
  bool ultimoCRC = false;

  void mostrarDiagnostico(const char *nome) {
    diagnosticoUSB.printf("[%s] Bytes=%lu Pedidos=%lu Respostas=%lu CRC=%lu OutrosIDs=%lu Invalidas=%lu TXfalhas=%lu Excecoes=%lu\n",
      nome, bytesRX, pedidosOK, respostasOK, errosCRC, outrosIDs,
      tramasInvalidas, falhasTX, excecoes);
    diagnosticoUSB.printf("[%s] ZerosIsolados=%lu (incluidos em Invalidas)\n", nome, zerosIsolados);
    diagnosticoUSB.printf("[%s] Recuperadas=%lu BytesExtras=%lu Ambiguas=%lu\n", nome, recuperadas, bytesExtras, ambiguas);
    diagnosticoUSB.printf("[%s] EX04 semMemoria=%lu memoriaAntiga=%lu semMedicao=%lu naoFinito=%lu ultimaCausa=%s reg=0x%04X\n",
      nome, exSemMemoria, exMemoriaAntiga, exSemMedicao, exNaoFinito,
      ultimaCausaExcecao, unsigned(ultimoRegistoExcecao));
    if (pedidosOK) {
      diagnosticoUSB.printf("[%s] Ultimo pedido valido:", nome);
      for (int i = 0; i < 8; ++i) diagnosticoUSB.printf(" %02X", ultimoPedidoValido[i]);
      diagnosticoUSB.println();
    }
    if (ultimaRespostaTXLen) {
      diagnosticoUSB.printf("[%s] Ultimo TX concluido:", nome);
      for (int i = 0; i < ultimaRespostaTXLen; ++i) diagnosticoUSB.printf(" %02X", ultimaRespostaTX[i]);
      diagnosticoUSB.println();
    }
    if (!ultimaQuantidade) return;
    diagnosticoUSB.printf("[%s] Ultima trama: tamanho=%d CRC=%s HEX:", nome,
      ultimoTamanho, ultimoCRC ? "OK" : "INVALIDO");
    for (int i = 0; i < ultimaQuantidade; i++) diagnosticoUSB.printf(" %02X", ultimaTrama[i]);
    diagnosticoUSB.println();
    if (ultimoTamanho == 8 && ultimoCRC) {
      diagnosticoUSB.printf("[%s] ID=%u Funcao=0x%02X Campo1=0x%04X Campo2=%u\n",
        nome, ultimaTrama[0], ultimaTrama[1],
        (unsigned(ultimaTrama[2]) << 8) | ultimaTrama[3],
        (unsigned(ultimaTrama[4]) << 8) | ultimaTrama[5]);
    }
  }
  byte resposta[32] = {};
  byte ultimoPedidoValido[8] = {};
  byte ultimaRespostaTX[32] = {};
  int ultimaRespostaTXLen = 0;

  int n = 0;
  int nResposta = 0;

  unsigned long ultimoByteUs = 0;
  unsigned long inicioRespostaUs = 0;

  unsigned long pedidosOK = 0;
  unsigned long respostasOK = 0;
  unsigned long errosCRC = 0;

  // Estados do servidor
  enum Estado {
    OUVIR,
    PREPARAR_TX,
    ENVIAR_TX
  };

  Estado estado = OUVIR;

  ServidorCarregador(
    Stream &porta,
    byte endereco,
    int pinoDE,
    uart_port_t portaFisica
  ) :
    serial(porta),
    id(endereco),
    de(pinoDE),
    uart(portaFisica) {
  }

  // =====================================
  // INICIALIZAR SERVIDOR
  // =====================================

  void iniciar() {

    // EV1: DE e /RE controlados pelo programa.
    pinMode(de, OUTPUT);
    digitalWrite(de, LOW);
  }

  // =====================================
  // LIMPAR PEDIDO
  // =====================================

  void limpar() {

    n = 0;
    excesso = false;
    nResposta = 0;

    estado = OUVIR;
  }

  // =====================================
  // COLOCAR CRC NA RESPOSTA
  // =====================================

  void finalizarResposta() {

    uint16_t crc =
      calcularCRC(resposta, nResposta);

    resposta[nResposta++] = lowByte(crc);
    resposta[nResposta++] = highByte(crc);
  }

  // =====================================
  // RESPOSTA DE ERRO MODBUS
  // =====================================

  void excecao(byte funcao, byte erro) {

    excecoes++;
    resposta[0] = id;
    resposta[1] = funcao | 0x80;
    resposta[2] = erro;

    nResposta = 3;

    finalizarResposta();
  }

  // FC04: mapa indicado pelo professor, float IEEE754, palavra alta primeiro.
  unsigned long blocosParciais = 0;
  uint16_t ultimoInicioParcial = 0;
  uint16_t ultimaMascaraNaN = 0;

  bool responderEastron(uint16_t inicio, uint16_t quantidade) {
    if (quantidade == 0 || quantidade > 10 || (quantidade & 1)) {
      excecao(0x04, 0x03); return true;
    }
    if (inicio & 1) { excecao(0x04, 0x02); return true; }
    if (!memoria.valido || (uint32_t)(millis() - memoria.instante) > IDADE_MAXIMA) {
      ultimoRegistoExcecao = inicio;
      if (!memoria.valido) { ++exSemMemoria; ultimaCausaExcecao = "HAN_SEM_MEMORIA_VALIDA"; }
      else { ++exMemoriaAntiga; ultimaCausaExcecao = "HAN_MEMORIA_EXPIRADA"; }
      excecao(0x04, 0x04); return true;
    }
    float valores[5];
    uint16_t mascaraNaN = 0;
    for (unsigned i = 0; i < quantidade / 2; i++) {
      uint32_t endereco = uint32_t(inicio) + i * 2;
      // Cada par de registos representa um float de 32 bits.
      // Energia indisponivel ou expirada tambem devolve NaN, nunca zero ficticio.
      float v = NAN;
      switch (endereco) {
        case 0x0000: v = memoria.tensao; break;
        case 0x0006: v = memoria.corrente; break;
        case 0x000C:
          v = float(memoria.exportada) - float(memoria.importada); break;
        case 0x001E: v = memoria.fator; break;
        case 0x0046: v = memoria.frequencia; break;
        case 0x0048:
          if (energiaFresca()) v = energiaHAN.importadaWh / 1000.0f;
          break;
        case 0x004A:
          if (energiaFresca()) v = energiaHAN.exportadaWh / 1000.0f;
          break;
        default: v = NAN; break;
      }
      valores[i] = v;
      if (!isfinite(v)) mascaraNaN |= uint16_t(1U << i);
    }
    static_assert(sizeof(float) == 4, "Requer float de 32 bits");
    resposta[0] = id;
    resposta[1] = 0x04;
    resposta[2] = quantidade * 2;
    nResposta = 3;
    for (unsigned i = 0; i < quantidade / 2; i++) {
      uint32_t bits = 0x7FC00000UL; // quiet NaN IEEE754: nao disponivel
      if (!(mascaraNaN & (1U << i))) memcpy(&bits, &valores[i], 4);
      resposta[nResposta++] = byte(bits >> 24);
      resposta[nResposta++] = byte(bits >> 16);
      resposta[nResposta++] = byte(bits >> 8);
      resposta[nResposta++] = byte(bits);
    }
    finalizarResposta();
    if (mascaraNaN) {
      blocosParciais++;
      ultimoInicioParcial = inicio;
      ultimaMascaraNaN = mascaraNaN;
    }
    return true;
  }

  // =====================================
  // PROCESSAR PEDIDO DO CARREGADOR
  // =====================================

  bool processar() {

    // Recuperar uma unica trama FC04 de 8 bytes com ID e CRC validos.
    // Nao aceitar duas tramas candidatas na mesma janela de silencio.
    if (!excesso && n > 8) {
      int offset = -1;
      for (int i = 0; i <= n - 8; ++i) {
        if (pedido[i] != id || pedido[i+1] != 0x04) continue;
        uint16_t crc = uint16_t(pedido[i+6]) | (uint16_t(pedido[i+7]) << 8);
        if (calcularCRC(pedido+i, 6) != crc) continue;
        if (offset >= 0) { ++ambiguas; ++tramasInvalidas; return false; }
        offset = i;
      }
      if (offset >= 0) {
        ++recuperadas; bytesExtras += n - 8;
        memmove(pedido, pedido + offset, 8); n = 8;
      }
    }
    ultimoTamanho = n;
    ultimaQuantidade = n < 16 ? n : 16;
    memcpy(ultimaTrama, pedido, ultimaQuantidade);
    ultimoCRC = !excesso && n >= 4 && calcularCRC(pedido, n - 2) ==
      (uint16_t(pedido[n - 2]) | (uint16_t(pedido[n - 1]) << 8));
    if (!excesso && n == 1 && pedido[0] == 0x00) zerosIsolados++;
    if (excesso || n < 4) { tramasInvalidas++; return false; }
    if (!ultimoCRC) { errosCRC++; return false; }
    // Capturar primeiro, filtrar o endereco depois.
    if (pedido[0] != id) { outrosIDs++; return false; }
    if (n != 8) { tramasInvalidas++; return false; }

    pedidosOK++;
    memcpy(ultimoPedidoValido, pedido, 8);

    byte funcao = pedido[1];

    // Apenas leitura de registos
    if (funcao != 0x04) {

      excecao(funcao, 0x01);
      return true;
    }

    uint16_t inicio =
      (uint16_t(pedido[2]) << 8) |
      pedido[3];

    uint16_t quantidade =
      (uint16_t(pedido[4]) << 8) |
      pedido[5];

    // Responder com o mapa indicado pelo professor.
    return responderEastron(inicio, quantidade);
  }

  // =====================================
  // ATUALIZAR COMUNICACAO
  // =====================================

  void atualizar() {

    switch (estado) {

      case OUVIR:

        for (int i = 0;
             i < 32 && serial.available();
             i++) {

          int b = serial.read();

          if (b < 0)
            break;

          bytesRX++;
          ultimoByteUs = micros();
          if (n < (int)sizeof(pedido)) pedido[n++] = (byte)b;
          else excesso = true;
        }

        // Esperar silencio no barramento
        if (n && !serial.available() &&
            (uint32_t)(micros() - ultimoByteUs)
            >= SILENCIO_RTU_US) {

          if (processar()) {

            // Ativar transmissao antes de escrever na UART.
            digitalWrite(de, HIGH);

            inicioRespostaUs = micros();

            estado = PREPARAR_TX;

          } else {

            limpar();
          }
        }

        break;

      case PREPARAR_TX:

        if ((uint32_t)(micros() - inicioRespostaUs)
            >= 100) {

          estado = ENVIAR_TX;
        }

        break;

      case ENVIAR_TX: {
        if (!tx.ativa && !tx.iniciar(uart, resposta, nResposta)) {
          digitalWrite(de, LOW);
          ++falhasTX; limpar(); break;
        }
        TransmissaoUART::Resultado resultado = tx.atualizar();
        if (resultado == TransmissaoUART::PENDENTE) break;
        // DE fica alto ate ao fim real de TX, ou e libertado em erro.
        digitalWrite(de, LOW);
        if (resultado == TransmissaoUART::CONCLUIDA) {
          ++respostasOK;
          ultimaRespostaTXLen = nResposta;
          memcpy(ultimaRespostaTX, resposta, nResposta);
        } else ++falhasTX;
        limpar();
        break;
      }
    }
  }
};

// =========================================
// SERVIDOR SOLIS - UART1
// =========================================

ServidorCarregador servidorEV1(carregador1, ID_EV1, EV1_DE, UART_NUM_1);

// =========================================
// DIAGNOSTICO GERAL
// =========================================

unsigned long ultimoDiagnostico = 0;

void diagnostico() {

  if ((uint32_t)(millis() - ultimoDiagnostico)
      < 5000) {

    return;
  }

  if (estado == RECEBER || energiaEmCurso)
    return;

  ultimoDiagnostico = millis();

  unsigned long idade =
    memoria.valido ?
    millis() - memoria.instante : 0;

  diagnosticoUSB.printf(
    "[MAIN] Ciclos validos=%lu, memoria=%s, idade=%lu ms\n",
    ciclosValidos,
    memoria.valido && idade <= IDADE_MAXIMA ?
      "VALIDA" : "INVALIDA",
    idade
  );

  diagnosticoUSB.printf("[HAN ENERGIA] pedidos=%s OK=%lu timeout=%lu excecoes=%lu ultimoErro=0x%02X CRC=%lu falhasTX=%lu\n",
    energiaTentada ? "SIM" : "AINDA NAO", energiaOK, energiaTimeout,
    energiaExcecoes, unsigned(ultimoErroEnergia), energiaCRC, energiaFalhasTX);
  if (energiaFresca()) {
    diagnosticoUSB.printf("[HAN ENERGIA] importada=%.3f kWh exportada=%.3f kWh idade=%lu ms\n",
      energiaHAN.importadaWh / 1000.0, energiaHAN.exportadaWh / 1000.0,
      millis() - energiaHAN.instante);
  } else diagnosticoUSB.println("[HAN ENERGIA] indisponivel ou desatualizada");
  float q = estimarMagnitudeQ();
  if (isfinite(q)) diagnosticoUSB.printf("[ESTIMATIVA] |Q|=%.2f VAr (hipotese sinusoidal; TX=%s)\n",
    q, MODO_BANCADA && PUBLICAR_MAGNITUDE_Q_BANCADA ? "SIM, +Q assumido indutivo (SO BANCADA)" : "NAO, sinal desconhecido");
  else diagnosticoUSB.println("[ESTIMATIVA] |Q| indisponivel: P/S invalidos ou memoria antiga");
  servidorEV1.mostrarDiagnostico("EV1");
  diagnosticoUSB.printf("[MAIN] USB descartados=%lu\n", diagnosticoUSB.descartados);
  diagnosticoUSB.printf("[EV1] BlocosParciais=%lu UltimoInicio=0x%04X MascaraNaN=0x%02X\n",
    servidorEV1.blocosParciais, unsigned(servidorEV1.ultimoInicioParcial),
    unsigned(servidorEV1.ultimaMascaraNaN));
}

// =========================================
// SETUP
// =========================================

// Estado USB: nao depende de receber pedidos dos carregadores.
void mostrarVidaUSB() {
  static unsigned long ultimoAviso = 0;
  if ((uint32_t)(millis() - ultimoAviso) < 2000) return;
  // Imprimir entre ciclos para reduzir interferencia na rececao HAN.
  if (estado != ESPERAR || energiaEmCurso) return;
  ultimoAviso = millis();
  diagnosticoUSB.printf("[MAIN v34] vivo %lu s | ciclos=%lu validos=%lu timeouts=%lu\n",
    millis() / 1000UL, (unsigned long)ciclos,
    (unsigned long)ciclosValidos, (unsigned long)timeouts);
}

void setup() {

  Serial.setTxBufferSize(0);
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  esp_log_level_set("*", ESP_LOG_NONE);
  // UART0 fica exclusivamente para diagnostico USB.
  pinMode(4, OUTPUT); // DE do antigo EV2, manter transceiver desativado
  digitalWrite(4, LOW);
  servidorEV1.iniciar();

  // -------------------------------------
  // CONTADOR - UART2
  // -------------------------------------

  contador.setTxBufferSize(0);
  contador.begin(
    9600,
    SERIAL_8N1,
    RX_PIN,
    TX_PIN
  );

  // Configuracao corrigida pelo professor
  const bool rs485Ok =
    contador.setPins(
      RX_PIN,
      TX_PIN,
      -1,
      DE_RE_PIN
    ) &&
    contador.setHwFlowCtrlMode(
      UART_HW_FLOWCTRL_DISABLE
    ) &&
    contador.setMode(
      UART_MODE_RS485_HALF_DUPLEX
    );

  if (!rs485Ok) {

    diagnosticoUSB.println(
      "ERRO: inicializacao RS485 da UART2"
    );

    return; // loop continua a escoar diagnostico USB
  }

  // Correcao do registo UART
  REG_SET_BIT(
    UART_RS485_CONF_REG(UART_NUM_2),
    UART_RS485TX_RX_EN
  );

  diagnosticoUSB.println("E-BRIDGE MAIN");
  diagnosticoUSB.println("Comunicacao com o contador");
  diagnosticoUSB.println("UART2 - 9600 baud");

  // -------------------------------------
  // CARREGADOR 1 - UART1
  // -------------------------------------

  carregador1.setTxBufferSize(0);
  carregador1.begin(
    9600,
    SERIAL_8N1,
    EV1_RX,
    EV1_TX
  );

  // UART normal: o GPIO27 controla DE/RE, sem RTS automatico.
  const bool ev1Ok =
    carregador1.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE) &&
    carregador1.setMode(UART_MODE_UART);
  if (!ev1Ok) {
    diagnosticoUSB.println("ERRO: UART1 / EV1");
    return;
  }

  servidorEV1.iniciar();

  // Aplicar depois de begin/setMode, sem chamar pinMode no RX da UART.
  if (EV1_RX_PULLUP_BANCADA) {
    const esp_err_t pull = gpio_set_pull_mode(static_cast<gpio_num_t>(EV1_RX), GPIO_PULLUP_ONLY);
    diagnosticoUSB.printf("[EV1] RX GPIO%d pull-up interno: %s (codigo=%d)\n",
      EV1_RX, pull == ESP_OK ? "OK" : "ERRO", int(pull));
  } else {
    diagnosticoUSB.println("[EV1] RX pull-up adicional desativado (referencia A/B)");
  }

  // -------------------------------------
  // INICIALIZACAO CONCLUIDA
  // -------------------------------------

  diagnosticoUSB.println();
  diagnosticoUSB.println("===== E-BRIDGE MAIN v34 HAN + SOLIS =====");
  diagnosticoUSB.println("HAN: RX33 TX32 RTS14");
  diagnosticoUSB.printf("EV1: UART1 RX%d TX%d DE%d - ID%u\n", EV1_RX, EV1_TX, EV1_DE, ID_EV1);
  diagnosticoUSB.println("MAPA PROFESSOR: exportada - importada; registos indisponiveis = NaN");
  diagnosticoUSB.println("Q: estimativa apenas no diagnostico; nunca transmitida");
  diagnosticoUSB.println("Modbus RTU 9600 8N1");
  diagnosticoUSB.println("=========================");

  diagnosticoUSB.println("[SETUP] UART0 USB=OK UART1 SOLIS=OK UART2 HAN=OK");
  inicializacaoOK = true;
  ultimoCiclo = millis();
}

// =========================================
// LOOP
// =========================================

void loop() {
  if (!inicializacaoOK) { diagnosticoUSB.atualizar(); return; }
  mostrarVidaUSB();

  // -------------------------------------
  // 1 - COMUNICACAO COM O CONTADOR
  // -------------------------------------

  switch (estado) {

    case PREPARAR: {

      if (indice == 0) {

        const unsigned long agora = millis();

        if (houveInicioAnterior) {
          periodoRealMs =
            agora - inicioCicloReal;
        }

        inicioCicloReal = agora;
        houveInicioAnterior = true;
      }

      // Invalidar as medicoes do bloco
      const int fim =
        (indice == 0) ? 2 :
        ((indice == 2) ? 5 : 6);

      for (int m = indice; m < fim; m++) {
        medicoes[m].valido = false;
      }

      prepararPedido();

      estado = ENVIAR;
      break;
    }

    case ENVIAR:

      enviarPedido();
      break;

    case RECEBER:

      // Ler os bytes disponiveis sem abandonar o pedido
      // por causa de bytes extras ou de um cabecalho falso.
      for (int limiteRX = 0; limiteRX < 32 && estado == RECEBER && contador.available(); ++limiteRX) {

        int b = contador.read();
        if (b < 0) break;

        guardarByteHAN(b, false);

        // Se o buffer estiver cheio, procurar novamente
        // a partir do byte seguinte.
        if (recebidos >= (int)sizeof(resposta))
          descartarPrimeiroByteHAN();

        resposta[recebidos++] = byte(b);

        if (procurarRespostaHAN())
          break;
      }

      // Mantem o mesmo timeout do professor: 600 ms.
      // So avancamos sem resposta depois de esgotar esse tempo.
      if (estado == RECEBER &&
          (uint32_t)(millis() - inicioPedido) >= TIMEOUT) {

        timeouts++;
        diagnosticoUSB.printf(
          "Timeout registo 0x%04X (%d bytes)\n",
          medicoes[indice].endereco,
          recebidos
        );
        proximaMedicao();
      }

      break;

    case MOSTRAR:

      ciclos++;

      // Atualizar a memoria
      guardarDados();

      // Mostrar valores
      mostrarMedicoes();
      mostrarCapturasHAN();

      estado = ESPERAR;
      break;

    case ESPERAR:

      // Leitura suplementar apenas quando ha margem no periodo atual.
      if (atualizarEnergiaHAN()) break;

      // Manter cadencia de 1000 ms
      if ((uint32_t)(millis() - ultimoCiclo)
          >= INTERVALO) {

        ultimoCiclo += INTERVALO;

        indice = 0;
        estado = PREPARAR;
      }

      break;
  }

  // -------------------------------------
  // 2 - RESPONDER AO SOLIS
  // -------------------------------------

  servidorEV1.atualizar();

  // -------------------------------------
  // 3 - MOSTRAR DIAGNOSTICO
  // -------------------------------------

  diagnostico();
  diagnosticoUSB.atualizar();
}
