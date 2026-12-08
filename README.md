
# E-BRIDGE

## Sistema de interoperabilidade para gestão energética

![ESP32](https://img.shields.io/badge/Hardware-ESP32-blue)
![Modbus](https://img.shields.io/badge/Protocol-Modbus%20RTU-orange)
![RS485](https://img.shields.io/badge/Communication-RS485-green)
![Language](https://img.shields.io/badge/Language-C%2B%2B-blue)
![Version](https://img.shields.io/badge/Version-MAIN%20v34-blue)

## 1. Descrição do projeto

O E-BRIDGE é um sistema embebido desenvolvido no âmbito
do projeto final da Licenciatura em Engenharia Informática
do Instituto Politécnico da Guarda.

O projeto tem como finalidade estabelecer uma ponte de
comunicação entre a porta HAN de um contador inteligente
da E-REDES e um inversor Solis, através da aquisição,
validação, conversão e disponibilização de grandezas
elétricas.

A solução é baseada no microcontrolador ESP32 e utiliza
comunicação RS-485 através do protocolo Modbus RTU,
emulando um contador de energia Eastron.

## 2. Objetivos

- Aquisição de grandezas elétricas através da porta HAN.
- Validação das mensagens através de CRC16.
- Armazenamento intermédio das medições.
- Conversão entre diferentes mapas de registos.
- Emulação de um contador de energia Eastron.
- Comunicação não bloqueante através de máquinas de estados.
- Avaliação experimental da estabilidade do sistema.

## 3. Arquitetura do sistema

O sistema é constituído por dois segmentos independentes
e bidirecionais de comunicação RS-485.

| Equipamento | Segmento HAN | Segmento Solis |
|---|---|---|
| Contador E-REDES | Slave | — |
| E-BRIDGE | Master | Slave |
| Inversor Solis | — | Master |

A unidade E-BRIDGE efetua pedidos de leitura ao contador
inteligente e responde aos pedidos efetuados pelo inversor
Solis.

## 4. Tecnologias utilizadas

- ESP32
- Arduino IDE
- C/C++
- UART
- RS-485
- Modbus RTU
- CRC16
- Máquinas de estados
- Comunicação não bloqueante
- Representação IEEE 754
- Osciloscópio

## 5. Firmware

| Firmware | Versão | Descrição |
|---|---|---|
| MAIN | v34 | Unidade principal E-BRIDGE |
| HAN | v10 | Simulador do contador inteligente |
| Solis | v16 | Simulador do inversor Solis |

Os códigos disponibilizados correspondem às versões
utilizadas no ensaio de funcionamento contínuo de 24 horas.

## 6. Validação experimental

O desenvolvimento do projeto incluiu ensaios funcionais,
análise dos sinais de comunicação através de osciloscópio
e um ensaio de funcionamento contínuo de 24 horas.

### Resultados do ensaio de 24 horas

| Indicador | Resultado |
|---|---|
| Duração do ensaio | 24 horas |
| Taxa de sucesso HAN | 100 % |
| Taxa de sucesso Solis | 99,9983 % |
| Pedidos Solis | Superior a 1,23 milhões |
| Falhas de receção Solis | 21 |
| Cadência de aquisição | 1 Hz |

O ensaio prolongado foi realizado numa bancada experimental
constituída pela unidade MAIN, pelo simulador HAN e pelo
simulador Solis.

Os resultados demonstram a viabilidade técnica da solução
nas condições experimentais analisadas.

## 7. Organização do repositório

- firmware/ — Código-fonte dos três ESP32.
- hardware/ — Esquemas e arquitetura do sistema.
- resultados/ — Resultados da validação experimental.
- docs/ — Documentação complementar.

## 8. Limitações e trabalho futuro

- Expansão da comunicação para múltiplos equipamentos.
- Implementação de novos mapas de registos.
- Realização de ensaios prolongados com equipamentos reais.
- Investigação das falhas pontuais de comunicação.
- Aperfeiçoamento das interfaces elétricas RS-485.

## 9. Autor

**Rafael Amaral Rodrigues**

Licenciatura em Engenharia Informática

Escola Superior de Tecnologia e Gestão

Instituto Politécnico da Guarda

2026

## 10. Orientação

Professor Luís Filipe da Costa Figueiredo

Instituto Politécnico da Guarda

---

Projeto desenvolvido em contexto académico.
