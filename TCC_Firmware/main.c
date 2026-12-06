// =============================================================================
//  OBC DO SATELITE (PocketQube 1P) - MSP430G2553 + radio LoRa SX1278
// =============================================================================
//  RESUMO
//    O firmware fica em baixo consumo (LPM0) e acorda a cada 100 ms (Timer1)
//    ou quando o radio avisa que chegou um pacote (DIO0).
//      - Recebe comandos da Ground em 468,5 MHz e responde em 401,5 MHz.
//      - Envia um beacon periodico com o status do satelite.
//      - Le a temperatura (NTC), a bateria (ADC) e a IMU (MPU6050).
//      - Queima o fio da antena (MOSFET em P2.4).
//
//  MODOS DE OPERACAO (maquina de estados em tarefas_1s):
//
//      ATIVACAO -> DESDOBRAMENTO -> NOMINAL <-> SEGURO
//
//    ATIVACAO      radio desligado; espera T_ATIVACAO_S (10 s bancada / 30 min voo).
//    DESDOBRAMENTO queima o fio da antena sozinho (ao fim da ATIVACAO) e vai
//                  para NOMINAL.
//    NOMINAL       operacao normal; beacon a cada BEACON_NOM_S.
//    SEGURO        economia de energia; beacon a cada BEACON_SEG_S e IMU em repouso.
//                  Entra com bateria < VBAT_SEGURO_MV ou por comando. Sai com
//                  bateria >= VBAT_OK_MV (se foi forcado por comando, so sai por
//                  comando).
//
//  PROTOCOLO Ground <-> satelite: ver protocolo_tcc.h (arquivo compartilhado).
//    Quadro: [MAGIC][CMD][SEQ][LEN][dados...]. Uplink usa MAGIC 0xA5, downlink 0x5A.
//    A resposta a um comando usa CMD|0x80 e repete o SEQ.
//
//  ORGANIZACAO DESTE ARQUIVO
//    1. Configuracao de build         6. Dispositivos externos
//    2. Pinagem                          6.1 Radio SX1278
//    3. Estado global                    6.2 IMU MPU6050
//    4. Funcoes de apoio                 6.3 Antena (queima do fio)
//    5. Drivers dos perifericos       7. Quadros de downlink
//       5.1 Timer1 e tempo            8. Processamento dos comandos
//       5.2 Porta 1 (DIO0)            9. Maquina de estados
//       5.3 SPI (USCI_A0)            10. Programa principal
//       5.4 I2C (USCI_B0)
//       5.5 ADC10 (NTC e bateria)
//       5.6 UART de depuracao
//
//  Este arquivo e autonomo: usa so o cabecalho <msp430.h> do compilador.
// =============================================================================
#include <msp430.h>
#include <stdint.h>
#include "protocolo_tcc.h"

// =============================================================================
// 1. CONFIGURACAO DE BUILD
// =============================================================================
#define MODO_BANCADA       1   // 1 = teste (ATIVACAO de 10 s, potencia baixa). 0 = voo (30 min)
#define QUEIMA_AUTOMATICA  1   // 1 = queima a antena sozinho ao fim da ATIVACAO. 0 = so pelo comando ABRIR_ANTENA
#define USAR_WDT           0   // 1 = watchdog ligado (ative so depois de validar o enlace)
#define DEPURACAO_UART     0   // 1 = log por software em P2.1 (so bancada). Em voo fica 0 e P2.1 fica livre

#define IMU_IMPLEMENTADO       1   // 1 = MPU6050 via I2C. 0 = LER_IMU responde com um PING
#define BATERIA_IMPLEMENTADA   1   // 1 = mede a bateria (P1.5). 0 = LER_VBAT responde com um PING e nao ha SEGURO por tensao

#define T_ATIVACAO_S   (MODO_BANCADA ? 10u : 1800u)   // duracao do modo ATIVACAO (s)
#define QUEIMA_DS      100u      // duracao da queima: 50 x 100 ms = 5 s
#define VBAT_SEGURO_MV 3300u    // abaixo disso entra em SEGURO (Li-ion 18650)
#define VBAT_OK_MV     3600u    // a partir disso sai do SEGURO (histerese de 300 mV)
#define T_RESP_MS      1200u    // espera antes de responder a um comando. A Ground (SX1262 sem o pino
                                // BUSY ligado) leva ~0,5-1 s para voltar ao RX; com BUSY pode ser ~300
#define BEACON_NOM_S   30u      // periodo do beacon em NOMINAL (s)
#define BEACON_SEG_S   120u     // periodo do beacon em SEGURO (s)

// Potencia de TX do SX1278 (PA_BOOST): potencia = 2 + OutputPower(0..15) dBm
//   0x80 = +2 dBm  (bancada: com +17 dBm o PA puxa ~120 mA e pode derrubar a alimentacao)
//   0x8F = +17 dBm (voo)
#define SX_PA_CONFIG   (MODO_BANCADA ? 0x80 : 0x8F)

// Macros de log: so geram codigo com DEPURACAO_UART 1 (em voo desaparecem)
#if DEPURACAO_UART
  #define DEP_TXT(s) dep_texto(s)   // texto
  #define DEP_NUM(n) dep_num(n)     // numero decimal
  #define DEP_HEX(n) dep_hex(n)     // byte em hexadecimal
#else
  #define DEP_TXT(s)
  #define DEP_NUM(n)
  #define DEP_HEX(n)
#endif

// Watchdog: com USAR_WDT 0 fica parado; com 1 reinicia o MSP430 se o laco travar (~1 s)
#if USAR_WDT
  #define WDT_INICIA()   (WDTCTL = WDT_ARST_1000)
  #define WDT_ALIMENTA() (WDTCTL = WDT_ARST_1000)   // "alimenta" o watchdog
#else
  #define WDT_INICIA()   (WDTCTL = WDTPW | WDTHOLD)
  #define WDT_ALIMENTA()
#endif

// =============================================================================
// 2. PINAGEM (datasheet SLAS735J)
// =============================================================================
//   Funcao                    Pino MSP430          Observacao
//   ------------------------  -------------------  ------------------------------
//   SPI do radio (USCI_A0)    MISO P1.1, MOSI P1.2, SCK P1.4
//   CS do radio               P2.0                 GPIO comum
//   DIO0 do radio             P1.0                 interrupcao de "pacote recebido"
//   I2C do MPU6050 (USCI_B0)  SCL P1.6, SDA P1.7
//   NTC (temperatura)         P1.3 (canal A3)
//   Tensao da bateria         P1.5 (canal A5)      divisor resistivo 220k / 100k
//   Queima da antena          P2.4                 nivel alto liga o resistor
//   Debug TX (opcional)       P2.1                 so com DEPURACAO_UART 1
//   INT do MPU6050            P2.3                 reservado, nao usado
//   (P2.x nao tem USCI, por isso SPI e I2C ficam todos na porta P1)
#define PINO_QUEIMA BIT4   // P2.4
#define PINO_DIO0   BIT0   // P1.0
#define PINO_DEP_TX BIT1   // P2.1
#define CS_INICIA() do { P2OUT |= BIT0; P2DIR |= BIT0; } while (0)   // CS = P2.0, inicia em nivel alto
#define CS_BAIXO()  (P2OUT &= ~BIT0)                                  // seleciona o radio
#define CS_ALTO()   (P2OUT |=  BIT0)                                  // libera o radio

// =============================================================================
// 3. ESTADO GLOBAL
// =============================================================================
// ---- Tempo e eventos (alterados nas interrupcoes) ----
static volatile uint32_t tempo_ds  = 0;   // tempo desde o boot, em decimos de segundo (Timer1)
static volatile uint8_t  rx_pronto = 0;   // 1 = DIO0 subiu (chegou pacote); tratado no laco principal

// ---- Modo de operacao ----
static uint8_t modo = MODO_ATIVACAO, modo_ant = 0;   // modo atual e modo da iteracao anterior (detecta a entrada em um modo novo)
static uint8_t trava_seguro = 0;                     // 1 = SEGURO forcado por comando (so sai por comando)

// ---- Estado dos dispositivos ----
static uint8_t  ant_ok = 0;            // 1 = antena ja queimada
static uint8_t  imu_ok = 0;            // 1 = IMU respondeu
static uint8_t  imu_dorme = 0;         // 1 = MPU6050 em sleep (modo SEGURO)
static uint8_t  radio_ligado = 0;      // 1 = radio ja ligado (depois da ATIVACAO)
static uint8_t  radio_reinicios = 0;   // quantas vezes o radio precisou ser reconfigurado
static uint16_t vbat_mv = 0;           // tensao da bateria (mV)

// ---- Beacon ----
static uint16_t beacon_s = 0;          // periodo do beacon (s); 0 = desligado
static uint16_t beacon_cont = 0;       // contador de segundos desde o ultimo beacon
static uint8_t  beacon_seq = 0;        // numero de sequencia do beacon

// ---- Recepcao ----
static uint16_t rx_acertos = 0;        // comandos validos recebidos
static uint8_t  rx_erros = 0;          // pacotes com erro (CRC ou tamanho)
static int16_t  rssi_dbm = 0;          // RSSI do ultimo pacote recebido (dBm)
static int8_t   snr_q = 0;             // SNR do ultimo pacote, em passos de 0,25 dB
static uint8_t  ultima_seq = 0, ultimo_cmd = 0, seq_valida = 0;   // ultimo comando recebido (detecta retransmissao da Ground)

// ---- Buffers dos quadros ----
static uint8_t buf_rx[PQ_TAM_MAX_QUADRO];   // quadro recebido
static uint8_t buf_tx[PQ_TAM_MAX_QUADRO];   // quadro a transmitir
static uint8_t tx_tam;                      // bytes ja montados em buf_tx

// =============================================================================
// 4. FUNCOES DE APOIO
// =============================================================================
// Predicados da bateria. Usam vbat_mv, atualizado a cada segundo em tarefas_1s.

// Bateria abaixo do limite de SEGURO? (sempre 0 se BATERIA_IMPLEMENTADA for 0)
static uint8_t bateria_baixa(void) {
    return (BATERIA_IMPLEMENTADA && vbat_mv < VBAT_SEGURO_MV);
}
// Bateria recuperada o bastante para sair do SEGURO?
static uint8_t bateria_ok_para_sair_seguro(void) {
    return (!BATERIA_IMPLEMENTADA || vbat_mv >= VBAT_OK_MV);
}

// =============================================================================
// 5. DRIVERS DOS PERIFERICOS DO MSP430
// =============================================================================

// ---- 5.1 Timer1 e tempo ------------------------------------------------------
// O GCC (msp430-gcc) declara a interrupcao com __attribute__; o compilador TI do CCS usa #pragma vector.

// ISR do Timer1: a cada 100 ms conta o tempo e acorda a CPU
#if defined(__GNUC__)
__attribute__((interrupt(TIMER1_A0_VECTOR))) void isr_timer1(void)
#else
#pragma vector = TIMER1_A0_VECTOR
__interrupt void isr_timer1(void)
#endif
{
    tempo_ds++;
    __bic_SR_register_on_exit(LPM0_bits);
}

// Configura o Timer1 para interromper a 10 Hz (SMCLK/8 = 125 kHz, CCR0 = 12500)
static void timer_inicia(void) {
    TA1CCR0  = 12500 - 1;
    TA1CCTL0 = CCIE;
    TA1CTL   = TASSEL_2 | ID_3 | MC_1 | TACLR;
}

// Le tempo_ds com as interrupcoes desligadas (e um valor de 32 bits)
static uint32_t tempo_ds_ler(void) {
    uint32_t v;
    _DINT(); v = tempo_ds; _EINT();
    return v;
}
static uint32_t tempo_s(void) { return tempo_ds_ler() / 10; }   // segundos desde o boot

// Espera bloqueante de "ms" milissegundos (com o DCO em 1 MHz)
static void atraso_ms(uint16_t ms) {
    while (ms--) { __delay_cycles(1000); WDT_ALIMENTA(); }
}

// ---- 5.2 Porta 1: DIO0 do radio (P1.0) --------------------------------------
// ISR da porta 1: o DIO0 sobe quando o SX1278 termina de receber um pacote (RxDone)
#if defined(__GNUC__)
__attribute__((interrupt(PORT1_VECTOR))) void isr_porta1(void)
#else
#pragma vector = PORT1_VECTOR
__interrupt void isr_porta1(void)
#endif
{
    if (P1IFG & PINO_DIO0) {
        P1IFG &= ~PINO_DIO0;
        rx_pronto = 1;
        __bic_SR_register_on_exit(LPM0_bits);
    }
}

// Configura P1.0 como entrada com pull-down e interrupcao na borda de subida
static void dio0_inicia(void) {
    P1DIR  &= ~PINO_DIO0;
    P1REN  |=  PINO_DIO0;
    P1OUT  &= ~PINO_DIO0;     // com REN ligado, OUT = 0 seleciona pull-down
    P1IES  &= ~PINO_DIO0;     // borda de subida
    P1IFG  &= ~PINO_DIO0;
    P1IE   |=  PINO_DIO0;
}

// ---- 5.3 SPI no USCI_A0 (radio) ---------------------------------------------
// SPI mestre: modo 0, MSB primeiro, 100 kHz (SMCLK 1 MHz / 10)
static void spi_inicia(void) {
    P1SEL  |= BIT1 | BIT2 | BIT4;     // P1.1/P1.2/P1.4 = UCA0SOMI/UCA0SIMO/UCA0CLK
    P1SEL2 |= BIT1 | BIT2 | BIT4;
    CS_INICIA();
    UCA0CTL1 |= UCSWRST;              // configura com o modulo em reset
    UCA0CTL0  = UCCKPH | UCMSB | UCMST | UCMODE_0 | UCSYNC;
    UCA0CTL1  = UCSSEL_2 | UCSWRST;
    UCA0BR0   = 10;
    UCA0BR1   = 0;
    UCA0MCTL  = 0;
    UCA0CTL1 &= ~UCSWRST;
}
// Envia 1 byte e devolve o byte recebido ao mesmo tempo (SPI e full-duplex)
static uint8_t spi_troca(uint8_t d) {
    while (!(IFG2 & UCA0TXIFG));
    UCA0TXBUF = d;
    while (!(IFG2 & UCA0RXIFG));
    return UCA0RXBUF;
}

// ---- 5.4 I2C no USCI_B0 (IMU) -----------------------------------------------
// As rotinas I2C tem tempo-limite: se o sensor nao responder (NACK ou barramento
// preso) elas retornam 0 e o satelite continua funcionando, sem travar o laco principal.
#if IMU_IMPLEMENTADO
#define I2C_ESCRAVO  0x68      // endereco do MPU6050 (AD0 em GND)
#define I2C_LIMITE   10000u    // limite de espera (iteracoes) por etapa do I2C

// I2C mestre: SCL = P1.6, SDA = P1.7, 100 kHz (SMCLK 1 MHz / 10). Requer pull-ups externos.
static void i2c_inicia(void) {
    P1SEL  |= BIT6 | BIT7;
    P1SEL2 |= BIT6 | BIT7;
    UCB0CTL1 |= UCSWRST;                                 // configura com o modulo em reset
    UCB0CTL0  = UCMST | UCMODE_3 | UCSYNC;               // mestre, modo I2C, sincrono
    UCB0CTL1  = UCSSEL_2 | UCSWRST;
    UCB0BR0   = 10;
    UCB0BR1   = 0;
    UCB0CTL1 &= ~UCSWRST;
}
// Encerra a transferencia com STOP e reinicia o modulo I2C (usado em caso de erro)
static void i2c_recupera(void) {
    uint16_t t = I2C_LIMITE;
    UCB0CTL1 |= UCTXSTP;
    while ((UCB0CTL1 & UCTXSTP) && --t);
    UCB0CTL1 |= UCSWRST;
    UCB0CTL1 &= ~UCSWRST;
    UCB0STAT &= ~UCNACKIFG;
}
// Espera o buffer de transmissao ficar livre. Retorna 0 se houve NACK ou estouro de tempo
static uint8_t i2c_espera_tx(void) {
    uint16_t t = I2C_LIMITE;
    while (!(IFG2 & UCB0TXIFG)) {
        if ((UCB0STAT & UCNACKIFG) || !--t) return 0;
    }
    return 1;
}
// Escreve "val" no registrador "reg" do escravo. Retorna 1 se deu certo
static uint8_t i2c_escreve(uint8_t reg, uint8_t val) {
    uint16_t t = I2C_LIMITE;
    uint8_t ok;
    UCB0I2CSA = I2C_ESCRAVO;
    UCB0CTL1 |= UCTR | UCTXSTT;                          // START em modo escrita
    ok = i2c_espera_tx();
    if (ok) { UCB0TXBUF = reg; ok = i2c_espera_tx(); }   // 1o byte: registrador
    if (ok) { UCB0TXBUF = val; ok = i2c_espera_tx(); }   // 2o byte: valor
    if (ok && (UCB0STAT & UCNACKIFG)) ok = 0;
    if (!ok) { i2c_recupera(); return 0; }
    UCB0CTL1 |= UCTXSTP;                                 // STOP
    while ((UCB0CTL1 & UCTXSTP) && --t);
    if (!t) { i2c_recupera(); return 0; }
    return 1;
}
// Le "n" bytes a partir do registrador "reg" para b[]. Retorna 1 se deu certo
static uint8_t i2c_ler(uint8_t reg, uint8_t *b, uint8_t n) {
    uint16_t t;
    uint8_t i, ok;
    UCB0I2CSA = I2C_ESCRAVO;
    UCB0CTL1 |= UCTR | UCTXSTT;                          // START em modo escrita (envia o registrador)
    ok = i2c_espera_tx();
    if (ok) { UCB0TXBUF = reg; ok = i2c_espera_tx(); }
    if (ok) {
        UCB0CTL1 &= ~UCTR;                               // START repetido em modo leitura
        UCB0CTL1 |= UCTXSTT;
        IFG2 &= ~UCB0TXIFG;
        t = I2C_LIMITE;
        while ((UCB0CTL1 & UCTXSTT) && --t) { if (UCB0STAT & UCNACKIFG) break; }
        if (!t || (UCB0STAT & UCNACKIFG)) ok = 0;
    }
    for (i = 0; ok && i < n; i++) {
        if (i == n - 1) UCB0CTL1 |= UCTXSTP;             // pede o STOP antes do ultimo byte
        t = I2C_LIMITE;
        while (!(IFG2 & UCB0RXIFG) && --t);
        if (!t) ok = 0; else b[i] = UCB0RXBUF;
    }
    if (!ok) { i2c_recupera(); return 0; }
    t = I2C_LIMITE;
    while ((UCB0CTL1 & UCTXSTP) && --t);
    if (!t) { i2c_recupera(); return 0; }
    return 1;
}
#endif   // IMU_IMPLEMENTADO

// ---- 5.5 ADC10: NTC (temperatura) e bateria ---------------------------------
// O ADC fica desligado entre as leituras para economizar energia.

// Faz 1 conversao no canal indicado (0..7 = pino P1.x) e devolve o valor 0..1023.
// Referencia = VCC (o divisor do NTC e alimentado pelo mesmo VCC)
static uint16_t adc_ler(uint8_t canal) {
    uint16_t t = 10000, v;
    ADC10CTL0 &= ~ENC;                                   // so se configura com a conversao parada
    ADC10CTL1  = (uint16_t)canal << 12;                  // INCH = canal escolhido
    ADC10AE0  |= (uint8_t)(1u << canal);                 // pino em modo analogico
    ADC10CTL0  = SREF_0 | ADC10SHT_3 | ADC10ON;          // ref. VCC/GND, amostragem de 64 ciclos
    __delay_cycles(100);                                 // estabiliza o conversor
    ADC10CTL0 |= ENC | ADC10SC;                          // inicia a conversao
    while ((ADC10CTL1 & ADC10BUSY) && --t);              // espera terminar (com limite de tempo)
    v = ADC10MEM;
    ADC10CTL0 &= ~ENC;
    ADC10CTL0 &= ~ADC10ON;                               // desliga o ADC
    return v;
}

// Temperatura: NTC em P1.3 (canal A3). O satelite envia o valor bruto (0..1023);
// a Ground converte para graus Celsius.
static uint16_t ler_temp_bruta(void) {
    return adc_ler(3);
}


// ADC da bateria
#define BAT_DIV_NUM_MV    4800UL   // 1500 mV x 3,2 (razao do divisor)
#define BAT_CAL_MILESIMOS 1000UL   // ajuste fino: 1000 = sem correcao (mV_real/mV_lido x 1000)
#define BAT_AMOSTRAS      8u

// Devolve a tensao da bateria em mV (media de 8 conversoes). Deve ser chamada fora da
// queima da antena e fora do TX, pois a bateria "afunda" sob carga.
static uint16_t bateria_ler_mv(void) {
    uint32_t soma = 0;
    uint16_t t;
    uint8_t i;
    ADC10CTL0 &= ~ENC;
    ADC10CTL1  = INCH_5;                                 // canal A5 = P1.5
    ADC10AE0  |= BIT5;                                   // pino em modo analogico
    ADC10CTL0  = SREF_1 | ADC10SHT_3 | REFON | ADC10ON;  // referencia interna 1,5 V
    __delay_cycles(100);                                 // a referencia estabiliza (~30 us)
    for (i = 0; i < BAT_AMOSTRAS; i++) {
        t = 10000;
        ADC10CTL0 |= ENC | ADC10SC;
        while ((ADC10CTL1 & ADC10BUSY) && --t);
        soma += ADC10MEM;
        ADC10CTL0 &= ~ENC;
    }
    ADC10CTL0 &= ~(ADC10ON | REFON);                     // desliga ADC e referencia
    // Atencao: unsigned long tem 32 bits no MSP430. Multiplicar soma x 4800 x 1000 de uma vez
    // estoura (da a volta) e a leitura sai errada. Por isso a calibracao e aplicada depois da divisao.
    soma = (soma * BAT_DIV_NUM_MV) / ((uint32_t)BAT_AMOSTRAS * 1023UL);   // mV (max 8184 x 4800 = 39 milhoes: cabe)
    return (uint16_t)((soma * BAT_CAL_MILESIMOS) / 1000UL);
}

// ---- 5.6 UART de depuracao por software (so existe com DEPURACAO_UART 1) -----
// So TX em P2.1, 9600 8N1. O USCI_A0 esta ocupado pelo SPI, por isso a UART e feita por software.
#if DEPURACAO_UART
static void dep_inicia(void) { P2OUT |= PINO_DEP_TX; P2DIR |= PINO_DEP_TX; }
// Envia 1 caractere: start (0) + 8 bits (LSB primeiro) + stop (1)
static void dep_char(char c) {
    uint16_t quadro = ((uint16_t)(uint8_t)c << 1) | 0x200;
    uint8_t i;
    uint16_t sr = __get_SR_register();
    _DINT();                                                  // sem interrupcao para nao distorcer os bits
    for (i = 0; i < 10; i++) {
        if (quadro & 1) P2OUT |= PINO_DEP_TX; else P2OUT &= ~PINO_DEP_TX;
        quadro >>= 1;
        __delay_cycles(90);                                   // ~104 us por bit, contando o overhead do laco
    }
    if (sr & GIE) _EINT();
}
static void dep_texto(const char *t) { while (*t) dep_char(*t++); }
static void dep_num(uint16_t n) {                             // numero em decimal
    char b[5]; uint8_t i = 0;
    if (n == 0) { dep_char('0'); return; }
    while (n) { b[i++] = '0' + (n % 10); n /= 10; }
    while (i) dep_char(b[--i]);
}
static void dep_hex(uint8_t v) {                              // byte em hexadecimal (2 digitos)
    const char *h = "0123456789ABCDEF";
    dep_char(h[v >> 4]); dep_char(h[v & 15]);
}
#endif

// =============================================================================
// 6. DISPOSITIVOS EXTERNOS
// =============================================================================

// ---- 6.1 Radio SX1278 (SPI no USCI_A0, CS = P2.0, DIO0 = P1.0) ---------------
// Registradores usados (modo LoRa)
#define REG_FIFO          0x00   // acesso ao FIFO de dados
#define REG_OP_MODE       0x01   // modo de operacao
#define REG_FRF_MSB       0x06   // frequencia (3 bytes: 0x06, 0x07, 0x08)
#define REG_PA_CONFIG     0x09   // amplificador / potencia
#define REG_FIFO_ADDR_PTR 0x0D   // ponteiro de acesso ao FIFO
#define REG_FIFO_TX_BASE  0x0E   // inicio da area de TX no FIFO
#define REG_FIFO_RX_BASE  0x0F   // inicio da area de RX no FIFO
#define REG_FIFO_RX_CUR   0x10   // inicio do ultimo pacote recebido
#define REG_IRQ_FLAGS     0x12   // flags: RxDone 0x40, PayloadCrcError 0x20, TxDone 0x08
#define REG_RX_NB_BYTES   0x13   // tamanho do ultimo pacote recebido
#define REG_PKT_SNR       0x19   // SNR do ultimo pacote
#define REG_PKT_RSSI      0x1A   // RSSI do ultimo pacote
#define REG_PAYLOAD_LEN   0x22   // tamanho do pacote a transmitir
#define REG_DIO_MAPPING1  0x40   // funcao do pino DIO0
#define REG_VERSION       0x42   // identificacao do chip: deve ler 0x12
// Valores do REG_OP_MODE (bit 7 = modo LoRa)
#define MODO_RADIO_DORMIR  0x80
#define MODO_RADIO_ESPERA  0x81
#define MODO_RADIO_TX      0x83
#define MODO_RADIO_RX_CONT 0x85   // recepcao continua

// Acesso aos registradores
// Escreve 1 registrador (bit 7 do endereco = 1 indica escrita)
static void sx_esc(uint8_t reg, uint8_t v) {
    CS_BAIXO(); spi_troca(reg | 0x80); spi_troca(v); CS_ALTO();
}
// Le 1 registrador (bit 7 = 0 indica leitura; o byte 0x00 so gera o clock)
static uint8_t sx_ler(uint8_t reg) {
    uint8_t v;
    CS_BAIXO(); spi_troca(reg & 0x7F); v = spi_troca(0x00); CS_ALTO();
    return v;
}
// Escreve n bytes em sequencia (usado no FIFO)
static void sx_esc_bloco(uint8_t reg, const uint8_t *b, uint8_t n) {
    CS_BAIXO(); spi_troca(reg | 0x80);
    while (n--) spi_troca(*b++);
    CS_ALTO();
}
// Le n bytes em sequencia (usado no FIFO)
static void sx_ler_bloco(uint8_t reg, uint8_t *b, uint8_t n) {
    CS_BAIXO(); spi_troca(reg & 0x7F);
    while (n--) *b++ = spi_troca(0x00);
    CS_ALTO();
}

// Frequencias. FRF = f * 2^19 / 32 MHz:  401,5 MHz = 0x646000 | 468,5 MHz = 0x752000
static void sx_freq_tx(void) { sx_esc(REG_FRF_MSB, 0x64); sx_esc(REG_FRF_MSB + 1, 0x60); sx_esc(REG_FRF_MSB + 2, 0x00); }   // downlink 401,5 MHz
static void sx_freq_rx(void) { sx_esc(REG_FRF_MSB, 0x75); sx_esc(REG_FRF_MSB + 1, 0x20); sx_esc(REG_FRF_MSB + 2, 0x00); }   // uplink 468,5 MHz

// Configura o SX1278 em LoRa com os mesmos parametros da Ground: SF9, BW 125 kHz, CR 4/7,
// sync word 0x12, CRC ligado, cabecalho explicito. Termina em sleep (radio desligado).
static void lora_inicia(void) {
    sx_esc(REG_OP_MODE, 0x00);  __delay_cycles(10000);   // sleep em FSK (so no sleep se troca para LoRa)
    sx_esc(REG_OP_MODE, 0x80);  __delay_cycles(10000);   // sleep em LoRa
    sx_esc(0x1D, 0x76);          // ModemConfig1: BW 125 kHz, CR 4/7, cabecalho explicito
    sx_esc(0x1E, 0x94);          // ModemConfig2: SF9, CRC ligado
    sx_esc(0x26, 0x04);          // ModemConfig3: ganho do receptor automatico (AGC)
    sx_esc(0x39, 0x12);          // sync word
    sx_esc(REG_PA_CONFIG, SX_PA_CONFIG);      // saida PA_BOOST (potencia: ver SX_PA_CONFIG)
    sx_esc(REG_DIO_MAPPING1, 0x00);           // DIO0 = RxDone
    sx_esc(REG_FIFO_TX_BASE, 0x80);           // FIFO: TX a partir de 0x80, RX a partir de 0x00
    sx_esc(REG_FIFO_RX_BASE, 0x00);
    sx_esc(REG_OP_MODE, MODO_RADIO_DORMIR);   // radio desligado ate sair da ATIVACAO
}
// Entra em recepcao continua no uplink (468,5 MHz)
static void lora_rx_inicia(void) {
    sx_esc(REG_OP_MODE, MODO_RADIO_ESPERA);
    sx_freq_rx();
    sx_esc(REG_IRQ_FLAGS, 0xFF);      // limpa flags antigas
    sx_esc(REG_OP_MODE, MODO_RADIO_RX_CONT);
}
// Le o pacote recebido, se houver. Retorna o tamanho em bytes, ou 0 se nao ha pacote
// ou se ele chegou com erro de CRC (nesse caso conta em rx_erros).
static uint8_t lora_verifica(uint8_t *buf, uint8_t max) {
    uint8_t f = sx_ler(REG_IRQ_FLAGS), n;
    if (!(f & 0x40)) return 0;                           // RxDone: nada recebido
    sx_esc(REG_IRQ_FLAGS, 0xFF);
    if (f & 0x20) { if (rx_erros < 255) rx_erros++; DEP_TXT("[RX] erro de CRC\r\n"); return 0; }   // PayloadCrcError
    n = sx_ler(REG_RX_NB_BYTES);
    if (n > max) { if (rx_erros < 255) rx_erros++; return 0; }
    sx_esc(REG_FIFO_ADDR_PTR, sx_ler(REG_FIFO_RX_CUR));   // aponta para o inicio do pacote
    sx_ler_bloco(REG_FIFO, buf, n);
    rssi_dbm = (int16_t)sx_ler(REG_PKT_RSSI) - 164;       // RSSI = registrador - 164 (porta de baixa frequencia, < 525 MHz)
    snr_q    = (int8_t)sx_ler(REG_PKT_SNR);
    DEP_TXT("[RX] "); DEP_NUM(n); DEP_TXT(" bytes, RSSI -"); DEP_NUM((uint16_t)(-rssi_dbm)); DEP_TXT(" dBm\r\n");
    return n;
}
// Transmite um pacote no downlink (401,5 MHz) e volta a escutar o uplink
static void lora_tx(const uint8_t *buf, uint8_t n) {
    uint16_t to = 3000;                                  // limite de espera pelo fim do TX (~3 s)
    sx_esc(REG_OP_MODE, MODO_RADIO_ESPERA);
    sx_freq_tx();
    sx_esc(REG_FIFO_ADDR_PTR, sx_ler(REG_FIFO_TX_BASE));   // aponta para a area de TX
    sx_esc_bloco(REG_FIFO, buf, n);
    sx_esc(REG_PAYLOAD_LEN, n);
    sx_esc(REG_OP_MODE, MODO_RADIO_TX);
    while (!(sx_ler(REG_IRQ_FLAGS) & 0x08) && to--) { __delay_cycles(1000); WDT_ALIMENTA(); }   // espera TxDone
    sx_esc(REG_IRQ_FLAGS, 0xFF);
    lora_rx_inicia();
}

// ---- 6.2 IMU MPU6050 (I2C no USCI_B0, endereco 0x68) -------------------------
// imu_ler() devolve out[] = {ax, ay, az, gx, gy, gz} em valores brutos (+/-2 g, +/-250 graus/s).
#if IMU_IMPLEMENTADO
#define MPU_SMPLRT_DIV  0x19     // divisor da taxa de amostragem
#define MPU_CONFIG      0x1A     // filtro digital
#define MPU_GYRO_CFG    0x1B     // fundo de escala do giroscopio
#define MPU_ACCEL_CFG   0x1C     // fundo de escala do acelerometro
#define MPU_ACCEL_XOUT  0x3B     // inicio dos dados: 14 bytes = AX AY AZ TEMP GX GY GZ (MSB, LSB)
#define MPU_PWR_MGMT_1  0x6B     // energia / sleep
#define MPU_WHO_AM_I    0x75     // identificacao do chip

// Confere o WHO_AM_I, acorda o MPU6050 e configura (+/-2 g, +/-250 graus/s, filtro ~44 Hz).
// Retorna 1 se o sensor respondeu.
static uint8_t imu_inicia(void) {
    uint8_t id = 0;
    imu_ok = 0;
    if (!i2c_ler(MPU_WHO_AM_I, &id, 1)) { DEP_TXT("[IMU] sem resposta no I2C\r\n"); return 0; }
    DEP_TXT("[IMU] WHO_AM_I=0x"); DEP_HEX(id); DEP_TXT("\r\n");
    // 0x68 = MPU6050; aceita tambem variantes/clones comuns (0x70/0x71/0x72 = MPU6500, 0x98)
    if (id != 0x68 && id != 0x70 && id != 0x71 && id != 0x72 && id != 0x98) return 0;
    if (!i2c_escreve(MPU_PWR_MGMT_1, 0x01)) return 0;    // sai do sleep; clock = PLL do giroscopio X
    atraso_ms(50);                                       // o giroscopio leva ~30 ms para estabilizar
    if (!i2c_escreve(MPU_SMPLRT_DIV, 0x00)) return 0;
    if (!i2c_escreve(MPU_CONFIG,     0x03)) return 0;    // filtro digital ~44 Hz
    if (!i2c_escreve(MPU_GYRO_CFG,   0x00)) return 0;    // +/-250 graus/s
    if (!i2c_escreve(MPU_ACCEL_CFG,  0x00)) return 0;    // +/-2 g
    imu_ok = 1; imu_dorme = 0;
    return 1;
}
// Le aceleracao e rotacao. Se o sensor estiver dormindo ou nao tiver respondido, tenta
// acorda-lo antes. Retorna 1 se out[] foi preenchido.
static uint8_t imu_ler(int16_t *out) {
    uint8_t b[14];
    if ((!imu_ok || imu_dorme) && !imu_inicia()) return 0;
    if (!i2c_ler(MPU_ACCEL_XOUT, b, 14)) { imu_ok = 0; return 0; }
    out[0] = (int16_t)(((uint16_t)b[0]  << 8) | b[1]);   // ax
    out[1] = (int16_t)(((uint16_t)b[2]  << 8) | b[3]);   // ay
    out[2] = (int16_t)(((uint16_t)b[4]  << 8) | b[5]);   // az
    out[3] = (int16_t)(((uint16_t)b[8]  << 8) | b[9]);   // gx (b[6..7] = temperatura do chip, ignorada)
    out[4] = (int16_t)(((uint16_t)b[10] << 8) | b[11]);  // gy
    out[5] = (int16_t)(((uint16_t)b[12] << 8) | b[13]);  // gz
    return 1;
}
// Entrando em SEGURO: coloca o MPU6050 em sleep (economiza ~4 mA)
static void imu_energia_baixa(void) {
    if (imu_ok && !imu_dorme && i2c_escreve(MPU_PWR_MGMT_1, 0x40)) imu_dorme = 1;
}
#else   // IMU desligado: funcoes vazias (LER_IMU responde com um PING)
static uint8_t imu_inicia(void)          { return 0; }
static uint8_t imu_ler(int16_t *out)     { (void)out; return 0; }
static void    imu_energia_baixa(void)   { }
#endif

// ---- 6.3 Antena: queima do fio (P2.4 em nivel alto por 10 s) ------------------
// A contagem usa o Timer1 (10 Hz), nao __delay_cycles. Durante a queima o satelite
// nao atende comandos.
static void antena_queima(void) {
    uint32_t t0 = tempo_ds_ler();
    P2OUT |= PINO_QUEIMA;                                // liga o resistor
    while ((tempo_ds_ler() - t0) < QUEIMA_DS) {
        WDT_ALIMENTA();
        __bis_SR_register(LPM0_bits | GIE);              // dorme ate o proximo tick de 100 ms
    }
    P2OUT &= ~PINO_QUEIMA;                               // desliga
    ant_ok = 1;
}

// =============================================================================
// 7. QUADROS DE DOWNLINK
// =============================================================================
// Os quadros sao montados em buf_tx[] em big-endian (byte mais significativo primeiro).

// Acrescenta valores ao quadro
static void poe8(uint8_t v)   { if (tx_tam < PQ_TAM_MAX_QUADRO) buf_tx[tx_tam++] = v; }
static void poe16(uint16_t v) { poe8(v >> 8); poe8(v & 0xFF); }
static void poe32(uint32_t v) { poe16(v >> 16); poe16(v & 0xFFFF); }

// Comeca um quadro novo com o cabecalho [MAGIC][CMD][SEQ][LEN]; o LEN e preenchido ao enviar
static void quadro_inicia(uint8_t cmd, uint8_t seq) {
    tx_tam = 0; poe8(PQ_MAGIC_DESCIDA); poe8(cmd); poe8(seq); poe8(0);
}
// Preenche o LEN e transmite o quadro
static void quadro_envia(void) {
    buf_tx[3] = tx_tam - PQ_TAM_CABECALHO;
    lora_tx(buf_tx, tx_tam);
}

// Byte de flags do status: antena queimada, IMU ok, bateria baixa, beacon ligado
static uint8_t flags_atuais(void) {
    return (uint8_t)((ant_ok ? FLAG_ANTENA_LIBERADA : 0) | (imu_ok ? FLAG_IMU_OK : 0) |
                     (bateria_baixa() ? FLAG_BATERIA_BAIXA : 0) | (beacon_s ? FLAG_BEACON_LIGADO : 0));
}
// Dados do status (13 bytes), usados no beacon e na resposta a LER_STATUS:
// modo, flags, uptime (s), vbat (mV), temperatura (bruto), comandos ok, erros de recepcao
static void poe_status(void) {
    uint16_t temp = ler_temp_bruta();                    // le o NTC antes de montar o quadro
    poe8(modo); poe8(flags_atuais()); poe32(tempo_s());
    poe16(vbat_mv); poe16(temp); poe16(rx_acertos); poe8(rx_erros);
}
// Resposta de erro: [comando que falhou][codigo do erro]
static void responde_erro(uint8_t cmd, uint8_t seq, uint8_t cod) {
    quadro_inicia(PQ_RESP_ERRO, seq); poe8(cmd); poe8(cod); quadro_envia();
}
// Resposta de PING (7 bytes): modo, uptime (s), RSSI e SNR do ultimo uplink.
// Tambem serve de resposta provisoria a LER_IMU e LER_VBAT quando nao implementados.
static void responde_ping(uint8_t cmd, uint8_t seq) {
    quadro_inicia(cmd | 0x80, seq);
    poe8(modo); poe32(tempo_s()); poe8((uint8_t)(int8_t)rssi_dbm); poe8((uint8_t)snr_q);
    quadro_envia();
}

// =============================================================================
// 8. PROCESSAMENTO DOS COMANDOS (uplink)
// =============================================================================
// Comandos criticos exigem a chave de 2 bytes (PQ_CHAVE0, PQ_CHAVE1) no inicio dos dados
static uint8_t autenticado(const uint8_t *a, uint8_t tam) {
    return (tam >= 2 && a[0] == PQ_CHAVE0 && a[1] == PQ_CHAVE1);
}

// Interpreta um quadro recebido e envia a resposta. Quadros que nao comecam com o
// MAGIC de uplink (0xA5) sao ignorados.
static void processa(const uint8_t *f, uint8_t n) {
    uint8_t cmd, seq, tam, duplicado, i;
    const uint8_t *a;                                    // argumentos do comando
    int16_t v[6];

    if (n < PQ_TAM_CABECALHO || f[0] != PQ_MAGIC_SUBIDA) return;
    cmd = f[1]; seq = f[2]; tam = f[3]; a = &f[PQ_TAM_CABECALHO];
    rx_acertos++;
    duplicado = (seq_valida && seq == ultima_seq && cmd == ultimo_cmd);   // mesma SEQ e CMD = retransmissao da Ground
    ultima_seq = seq; ultimo_cmd = cmd; seq_valida = 1;
    DEP_TXT("[CMD] "); DEP_NUM(cmd); DEP_TXT("\r\n");

    atraso_ms(T_RESP_MS);                                // espera a Ground voltar a escutar
    if (tam != n - PQ_TAM_CABECALHO) { responde_erro(cmd, seq, ERR_TAMANHO); return; }

    switch (cmd) {
    case CMD_PING:
        responde_ping(cmd, seq);
        break;

    case CMD_LER_TEMP:                                   // resposta: temperatura bruta (2 bytes)
        quadro_inicia(cmd | 0x80, seq); poe16(ler_temp_bruta()); quadro_envia();
        break;

    case CMD_LER_VBAT:                                   // resposta: tensao em mV (2 bytes)
        if (!BATERIA_IMPLEMENTADA) { responde_ping(cmd, seq); break; }   // provisorio
        vbat_mv = bateria_ler_mv();
        quadro_inicia(cmd | 0x80, seq); poe16(vbat_mv); quadro_envia();
        break;

    case CMD_LER_IMU:                                    // resposta: ax ay az gx gy gz (12 bytes)
        if (!IMU_IMPLEMENTADO)  { responde_ping(cmd, seq); break; }      // provisorio
        if (!imu_ler(v))        { responde_erro(cmd, seq, ERR_SENSOR); break; }
        quadro_inicia(cmd | 0x80, seq);
        for (i = 0; i < 6; i++) poe16((uint16_t)v[i]);
        quadro_envia();
        break;

    case CMD_LER_STATUS:                                 // resposta: status completo (13 bytes)
        quadro_inicia(cmd | 0x80, seq); poe_status(); quadro_envia();
        break;

    case CMD_DEF_BEACON: {                               // dados: periodo em segundos (2 bytes; 0 = desliga)
        uint16_t s;
        if (tam != 2) { responde_erro(cmd, seq, ERR_TAMANHO); break; }
        if (modo != MODO_NOMINAL && modo != MODO_SEGURO) { responde_erro(cmd, seq, ERR_MODO); break; }
        s = ((uint16_t)a[0] << 8) | a[1];
        if (s != 0 && s < 5) s = 5;                      // minimo de 5 s, para proteger a energia
        beacon_s = s; beacon_cont = 0;
        quadro_inicia(cmd | 0x80, seq); poe16(beacon_s); quadro_envia();
        break; }

    case CMD_DEF_MODO:                                   // dados: chave (2 bytes) + novo modo (NOMINAL ou SEGURO)
        if (!autenticado(a, tam))  { responde_erro(cmd, seq, ERR_AUTENTICACAO); break; }
        if (tam != 3 || (a[2] != MODO_NOMINAL && a[2] != MODO_SEGURO)) { responde_erro(cmd, seq, ERR_TAMANHO); break; }
        if (modo != MODO_NOMINAL && modo != MODO_SEGURO) { responde_erro(cmd, seq, ERR_MODO); break; }
        if (a[2] == MODO_NOMINAL && !bateria_ok_para_sair_seguro()) { responde_erro(cmd, seq, ERR_BATERIA); break; }
        trava_seguro = (a[2] == MODO_SEGURO);            // SEGURO pedido por comando so sai por comando
        modo = a[2];
        quadro_inicia(cmd | 0x80, seq); poe8(modo); quadro_envia();
        break;

    case CMD_ABRIR_ANTENA:                               // dados: chave (2 bytes). Queima a antena
        if (!autenticado(a, tam))  { responde_erro(cmd, seq, ERR_AUTENTICACAO); break; }
        if (tam != 2)              { responde_erro(cmd, seq, ERR_TAMANHO); break; }
        if (modo != MODO_NOMINAL && modo != MODO_SEGURO) { responde_erro(cmd, seq, ERR_MODO); break; }
        if (bateria_baixa())       { responde_erro(cmd, seq, ERR_BATERIA); break; }
        quadro_inicia(cmd | 0x80, seq); poe8(duplicado ? 0 : 1); quadro_envia();   // confirma ANTES da queima (0 = ja executado)
        if (!duplicado) {                                // uma retransmissao nao queima de novo
            DEP_TXT("[ANT] queima 10 s\r\n");
            antena_queima();
            quadro_inicia(PQ_EVT_ANTENA_OK, seq); poe8(1); quadro_envia();   // evento: queima concluida
        }
        break;

    case CMD_REINICIAR:                                  // dados: chave (2 bytes). Reinicia o MSP430
        if (!autenticado(a, tam))  { responde_erro(cmd, seq, ERR_AUTENTICACAO); break; }
        quadro_inicia(cmd | 0x80, seq); quadro_envia();
        WDTCTL = 0x0000;                                 // escrita sem a senha do watchdog forca o reset
        break;

    default:
        responde_erro(cmd, seq, ERR_CMD_DESCONHECIDO);
    }
}

// =============================================================================
// 9. MAQUINA DE ESTADOS (executada 1 vez por segundo)
// =============================================================================
static void tarefas_1s(void) {
    // ---- Medicao da bateria ----
    if (BATERIA_IMPLEMENTADA) vbat_mv = bateria_ler_mv();

    // ---- Supervisao do radio ----
    // Se o SX1278 reiniciou sozinho (ex.: queda de tensao durante o TX), ele volta ao modo
    // padrao e o enlace morre em silencio. Aqui ele e reconfigurado.
    if (radio_ligado && (sx_ler(REG_OP_MODE) & 0x87) != (MODO_RADIO_RX_CONT & 0x87)) {   // ignora bits que nao indicam o modo
        lora_inicia(); lora_rx_inicia();
        if (radio_reinicios < 255) radio_reinicios++;
        DEP_TXT("[SX] reinicializado\r\n");
    }

    // ---- Transicoes de modo ----
    switch (modo) {
    case MODO_ATIVACAO:
        if (bateria_baixa()) modo = MODO_SEGURO;
        else if (tempo_s() >= T_ATIVACAO_S) modo = ant_ok ? MODO_NOMINAL : MODO_DESDOBRAMENTO;
        break;
    case MODO_DESDOBRAMENTO:
        if (bateria_baixa()) { modo = MODO_SEGURO; break; }
#if QUEIMA_AUTOMATICA
        DEP_TXT("[ANT] queima automatica\r\n");
        antena_queima();
#endif
        modo = MODO_NOMINAL;
        break;
    case MODO_NOMINAL:
        if (bateria_baixa()) modo = MODO_SEGURO;
        break;
    case MODO_SEGURO:
        if (!trava_seguro && bateria_ok_para_sair_seguro()) modo = ant_ok ? MODO_NOMINAL : MODO_DESDOBRAMENTO;
        break;
    }

    // ---- Entrada em um modo novo: ajusta o beacon (o 1o sai ~2 s depois) e a IMU ----
    if (modo != modo_ant) {
        DEP_TXT("[MODO] "); DEP_NUM(modo); DEP_TXT("\r\n");
        beacon_s    = (modo == MODO_NOMINAL) ? BEACON_NOM_S :
                      (modo == MODO_SEGURO)  ? BEACON_SEG_S : 0;
        beacon_cont = (beacon_s > 2) ? (beacon_s - 2) : 0;
        if (modo == MODO_SEGURO) imu_energia_baixa();
        modo_ant    = modo;
    }

    // ---- Beacon periodico ----
    if (radio_ligado && beacon_s && ++beacon_cont >= beacon_s) {
        beacon_cont = 0;
        quadro_inicia(PQ_BEACON, beacon_seq++); poe_status(); quadro_envia();
    }
}

// =============================================================================
// 10. PROGRAMA PRINCIPAL
// =============================================================================
int main(void) {
    uint32_t s_prev = 0xFFFFFFFF, s;                     // segundo da iteracao anterior / atual
    uint8_t n;

    // ---- Inicializacao ----
    WDTCTL = WDTPW | WDTHOLD;
    P2OUT &= ~PINO_QUEIMA; P2DIR |= PINO_QUEIMA;         // 1a coisa: garante o resistor de queima desligado
    BCSCTL1 = CALBC1_1MHZ; DCOCTL = CALDCO_1MHZ;         // clock calibrado em 1 MHz (SPI, I2C e atrasos)

    spi_inicia();                                        // SPI no USCI_A0 (radio)
#if IMU_IMPLEMENTADO
    i2c_inicia();                                        // I2C no USCI_B0 (MPU6050)
#endif
#if DEPURACAO_UART
    dep_inicia();
#endif
    timer_inicia();
    dio0_inicia();
    __delay_cycles(100000);                              // 100 ms para o radio estabilizar apos o boot

    lora_inicia();
    imu_inicia();                                        // se falhar, LER_IMU tenta de novo depois
    DEP_TXT("\r\n=== PocketQube OBC ===\r\n");
    DEP_TXT("[SX] RegVersion=0x"); DEP_HEX(sx_ler(REG_VERSION)); DEP_TXT(" (esperado 0x12)\r\n");
    WDT_INICIA();
    _EINT();

    // ---- Laco principal: dorme em LPM0 e acorda a cada 100 ms ou com o DIO0 ----
    while (1) {
        WDT_ALIMENTA();
        __bis_SR_register(LPM0_bits | GIE);

        // O radio so liga depois do modo ATIVACAO
        if (!radio_ligado && modo != MODO_ATIVACAO) { lora_rx_inicia(); radio_ligado = 1; }

        // Verifica pacote recebido: quando o DIO0 avisa e, por seguranca, 1 vez por segundo
        s = tempo_s();
        if (radio_ligado && (rx_pronto || s != s_prev)) {
            rx_pronto = 0;
            n = lora_verifica(buf_rx, PQ_TAM_MAX_QUADRO);
            if (n) processa(buf_rx, n);
        }

        // Tarefas de 1 segundo (maquina de estados e beacon)
        if (s != s_prev) { s_prev = s; tarefas_1s(); }
    }
}
