// =========================================================================
// GROUND STATION - radio e laco principal  (ESP32 + SX1278)
// Este sketch tem 2 abas (arquivos .ino na mesma pasta):
//   Ground_TCC.ino : inicializacao do radio + loop           (este arquivo)
//   comandos.ino   : comandos de envio, retransmissao e decodificacao
// E o header compartilhado com o satelite: protocolo_tcc.h
// =========================================================================
#include <SPI.h>
#include <RadioLib.h>
#include "protocolo_tcc.h"

// ---- Pinos (conforme esquematico) -------------------------------------------
// SPI padrao (VSPI) do ESP32: SCK=18  MISO=19  MOSI=23
#define SCK_RF   18
#define MISO_RF  19
#define MOSI_RF  23
#define CS_RF    5     // NSS  (CSS(SX))   -> D5
#define RST_RF   14    // REST (RESET(SX)) -> D14
#define DIO0_RF  25    // DIO0 -> D25  (RxDone / TxDone).

// ---- Enlace ---------------------------------------------------------------
#define FREQ_DOWN 401.5f        // Ground RECEBE aqui (satelite transmite)
#define FREQ_UP   468.5f        // Ground TRANSMITE aqui (satelite recebe)
#define POTENCIA_DBM 2          // SX1278 (saida PA_BOOST): 2..17 dBm. 2 dBm = mesma potencia do satelite em bancada.

SX1278 radio = new Module(CS_RF, DIO0_RF, RST_RF, RADIOLIB_NC);   // 4o argumento (DIO1) nao usado
volatile bool recebeuFlag = false;

#if defined(ESP8266) || defined(ESP32)
  ICACHE_RAM_ATTR
#endif
void marcaFlag(void) { recebeuFlag = true; }

int motivoReset = 0;

const char* nomeMotivoReset(int r) {
  switch ((esp_reset_reason_t)r) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_EXT:      return "reset externo";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "PANIC (erro de software)";
    case ESP_RST_INT_WDT:  return "watchdog de interrupcao";
    case ESP_RST_TASK_WDT: return "watchdog de tarefa";
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT (queda de tensao)";
    default:               return "outro";
  }
}

void voltaParaRx() {
  radio.setFrequency(FREQ_DOWN);
  radio.startReceive();
  recebeuFlag = false;          // descarta o IRQ de TxDone (mesmo pino DIO0)
}

void setup() {
  Serial.begin(115200);
  delay(300);
  // Diagnostico de reinicializacoes: 1=power-on 3=software 4=PANIC 5/6/7=watchdog 9=BROWNOUT
  motivoReset = (int)esp_reset_reason();
  Serial.printf("\n[BOOT] motivo do reset = %d (%s)\n", motivoReset, nomeMotivoReset(motivoReset));

  SPI.begin(SCK_RF, MISO_RF, MOSI_RF, CS_RF);

  Serial.print(F("\n[SX1278] Inicializando ... "));
  // begin(freq, bw, sf, cr, syncWord, potencia dBm, preambulo, ganho do LNA)
  // ganho 0 = AGC automatico (igual ao satelite: ModemConfig3 = 0x04)
  int state = radio.begin(FREQ_DOWN, 125.0f, 9, 7, 0x12, POTENCIA_DBM, 8, 0);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("falha, erro %d\n", state);
    while (true) delay(1000);
  }
  Serial.println(F("ok"));

  radio.setCRC(true);            // garante CRC ligado (igual ao satelite)

  radio.setPacketReceivedAction(marcaFlag);   // DIO0 = RxDone
  radio.startReceive();
  Serial.printf("[SX1278] Escutando %.1f MHz | TX em %.1f MHz\n", FREQ_DOWN, FREQ_UP);
  comandosAjuda();
}

void loop() {
  // Reimprime o motivo do ultimo reset 3 s apos o boot (o texto do boot costuma se perder)
  static bool bootMsg = false;
  if (!bootMsg && millis() > 3000) {
    bootMsg = true;
    Serial.printf("[BOOT] ultimo reset: %s (%d)\n", nomeMotivoReset(motivoReset), motivoReset);
  }

  // --- Comandos digitados no Monitor Serial (115200, "Nova linha") ---------
  if (Serial.available() > 0) comandoSerial(Serial.readStringUntil('\n'));

  // --- Recepcao (interrupcao do DIO0) --------------------------------------
  if (recebeuFlag) {
    recebeuFlag = false;
    if (radio.getIRQFlags() & RADIOLIB_SX127X_CLEAR_IRQ_FLAG_RX_DONE) {   // ignora pulso sem pacote
      uint8_t buf[PQ_TAM_MAX_QUADRO];
      size_t n = radio.getPacketLength();
      if (n > sizeof(buf)) n = sizeof(buf);
      int st = radio.readData(buf, n);
      if (st == RADIOLIB_ERR_NONE) processaQuadro(buf, n, radio.getRSSI(), radio.getSNR());
      else if (st == RADIOLIB_ERR_CRC_MISMATCH) Serial.println(F("[RX] CRC invalido"));
      else Serial.printf("[RX] pacote descartado (erro %d)\n", st);
    }
    radio.startReceive();
  }

  // --- Retransmissao / timeout dos comandos --------------------------------
  comandosLoop();
}
