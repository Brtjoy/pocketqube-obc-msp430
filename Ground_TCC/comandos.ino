// =========================================================================
// COMANDOS DA GROUND STATION -> SATELITE
//
//   ping | temp | vbat | imu | status
//   beacon <seg>            (0 desliga)
//   modo seguro | modo nominal
//   antena confirmar        (liga P2.4 por 10 s)
//   reiniciar confirmar
//   texto <texto>           (texto puro, sem protocolo)
//   pot <dBm>               (potencia de TX da ground, 2 a 17; diagnostico)
// =========================================================================

#define NTC_R_FIXO 10000.0f
#define NTC_R0     10000.0f
#define NTC_BETA   3950.0f

// ---- Requisicao pendente (para retransmissao com o mesmo SEQ) -------------
struct Pendente {
  bool     ativo = false;
  uint8_t  cmd = 0, seq = 0, n = 0, tentativas = 0;
  uint8_t  args[8];
  uint32_t t = 0;
};
Pendente pend;
uint8_t seqTx = 0;

const char* NOMES_MODO[] = {"?", "ATIVACAO", "DESDOBRAMENTO", "NOMINAL", "SEGURO"};
const char* nomeModo(uint8_t m) { return NOMES_MODO[m <= 4 ? m : 0]; }

// ---------------------------------------------------------------------------
uint16_t be16(const uint8_t* p) { return ((uint16_t)p[0] << 8) | p[1]; }
uint32_t be32(const uint8_t* p) { return ((uint32_t)be16(p) << 16) | be16(p + 2); }

float ntcParaC(uint16_t bruto) {
  if (bruto == 0 || bruto >= 1023) return NAN;
  float r = NTC_R_FIXO * bruto / (1023.0f - bruto);          // NTC no lado de baixo do divisor
  return 1.0f / (1.0f / 298.15f + log(r / NTC_R0) / NTC_BETA) - 273.15f;
}

// ===========================================================================
// ENVIO
// ===========================================================================
void transmitePendente() {
  uint8_t f[PQ_TAM_MAX_QUADRO];
  f[0] = PQ_MAGIC_SUBIDA; f[1] = pend.cmd; f[2] = pend.seq; f[3] = pend.n;
  for (uint8_t i = 0; i < pend.n; i++) f[PQ_TAM_CABECALHO + i] = pend.args[i];

  Serial.printf("[TX] cmd=0x%02X seq=%u tentativa %u/%u\n", pend.cmd, pend.seq, pend.tentativas + 1, PQ_MAX_TENTATIVAS);
  Serial.flush();                                        // garante que a linha saia antes de transmitir
  radio.setFrequency(FREQ_UP);
  int st = radio.transmit(f, PQ_TAM_CABECALHO + pend.n);
  Serial.printf("[TX] transmissao concluida (estado %d)\n", st);   // se esta linha nao aparece, o reset foi DENTRO do transmit
  if (st != RADIOLIB_ERR_NONE) { Serial.printf("[TX] erro %d\n", st); pend.ativo = false; }
  voltaParaRx();
  Serial.println(F("[RX] voltou a escutar"));
  pend.t = millis();
  pend.tentativas++;
}

void enviaCmd(uint8_t cmd, const uint8_t* args, uint8_t n) {
  pend.cmd = cmd; pend.seq = ++seqTx; pend.n = n; pend.tentativas = 0; pend.ativo = true;
  for (uint8_t i = 0; i < n; i++) pend.args[i] = args[i];
  transmitePendente();
}

void comandosLoop() {
  if (pend.ativo && millis() - pend.t > PQ_TEMPO_LIMITE_MS) {
    if (pend.tentativas < PQ_MAX_TENTATIVAS) transmitePendente();    // retransmite com o MESMO seq
    else { Serial.println(F("[!] sem resposta do satelite (timeout)")); pend.ativo = false; }
  }
}

// ===========================================================================
// DECODIFICACAO DAS RESPOSTAS
// ===========================================================================
void imprimePong(const char* rotulo, const uint8_t* d) {
  Serial.printf("[%s] modo=%s | uptime=%lu s | uplink: RSSI %d dBm, SNR %.2f dB\n",
                rotulo, nomeModo(d[0]), (unsigned long)be32(d + 1), (int8_t)d[5], (int8_t)d[6] / 4.0f);
}

void processaQuadro(const uint8_t* f, size_t n, float rssi, float snr) {
  if (n < PQ_TAM_CABECALHO || f[0] != PQ_MAGIC_DESCIDA) {         
    Serial.print(F("[RX] (texto) "));
    for (size_t i = 0; i < n; i++) Serial.print((char)f[i]);
    Serial.printf("\n[RX] RSSI %.1f dBm | SNR %.1f dB\n", rssi, snr);
    return;
  }
  uint8_t cmd = f[1], seq = f[2], len = f[3];
  const uint8_t* d = f + PQ_TAM_CABECALHO;
  if (len != n - PQ_TAM_CABECALHO) { Serial.println(F("[RX] quadro com LEN inconsistente")); return; }

  if (pend.ativo && seq == pend.seq && (cmd == (pend.cmd | 0x80) || cmd == PQ_RESP_ERRO)) pend.ativo = false;

  Serial.println(F("===================================="));
  switch (cmd) {
    case CMD_PING | 0x80:
      if (len >= 7) imprimePong("PONG", d);
      break;

    case CMD_LER_TEMP | 0x80:
      if (len >= 2) Serial.printf("[TEMP] ADC=%u -> %.1f C\n", be16(d), ntcParaC(be16(d)));
      break;

    case CMD_LER_VBAT | 0x80:
      if (len == 7)      imprimePong("VBAT - ainda nao implementado, resposta PING", d);
      else if (len >= 2) Serial.printf("[VBAT] %u mV (%.2f V)\n", be16(d), be16(d) / 1000.0f);
      break;

    case CMD_LER_IMU | 0x80:
      if (len == 7)       imprimePong("IMU - ainda nao implementada, resposta PING", d);
      else if (len >= 12) Serial.printf("[IMU] acel(g): %.3f %.3f %.3f | giro(graus/s): %.1f %.1f %.1f\n",
                    (int16_t)be16(d) / 16384.0f, (int16_t)be16(d + 2) / 16384.0f, (int16_t)be16(d + 4) / 16384.0f,
                    (int16_t)be16(d + 6) / 131.0f, (int16_t)be16(d + 8) / 131.0f, (int16_t)be16(d + 10) / 131.0f);
      break;

    case CMD_LER_STATUS | 0x80:
    case PQ_BEACON:
      if (len < 13) break;
      Serial.println(cmd == PQ_BEACON ? F("[BEACON]") : F("[STATUS]"));
      Serial.printf("  modo=%s | uptime=%lu s | VBAT=%u mV | TEMP=%.1f C (ADC %u)\n",
                    nomeModo(d[0]), (unsigned long)be32(d + 2), be16(d + 6), ntcParaC(be16(d + 8)), be16(d + 8));
      Serial.printf("  antena=%s | imu=%s | bateria=%s | beacon=%s | cmds_ok=%u | rx_erros=%u\n",
                    (d[1] & FLAG_ANTENA_LIBERADA) ? "ABERTA" : "fechada", (d[1] & FLAG_IMU_OK) ? "ok" : "--",
                    (d[1] & FLAG_BATERIA_BAIXA) ? "BAIXA" : "ok", (d[1] & FLAG_BEACON_LIGADO) ? "on" : "off",
                    be16(d + 10), d[12]);
      break;

    case CMD_DEF_BEACON | 0x80:  Serial.printf("[ACK] beacon = %u s\n", be16(d)); break;
    case CMD_DEF_MODO | 0x80:    Serial.printf("[ACK] modo agora = %s\n", nomeModo(d[0])); break;
    case CMD_ABRIR_ANTENA | 0x80:  Serial.println(d[0] ? F("[ACK] P2.4 ligado por 10 s (satelite fica surdo ate terminar)")
                                                    : F("[ACK] comando repetido, ignorado")); break;
    case CMD_REINICIAR | 0x80:       Serial.println(F("[ACK] satelite vai reiniciar")); break;
    case PQ_EVT_ANTENA_OK:        Serial.println(F("[EVENTO] P2.4 desligado, queima concluida")); break;

    case PQ_RESP_ERRO:
      if (len >= 2) Serial.printf("[ERRO] cmd=0x%02X codigo=0x%02X\n", d[0], d[1]);
      break;

    default: Serial.printf("[RX] cmd desconhecido 0x%02X\n", cmd);
  }
  Serial.printf("[link] RSSI %.1f dBm | SNR %.1f dB\n", rssi, snr);
}

// ===========================================================================
// INTERPRETADOR DO MONITOR SERIAL
// ===========================================================================
void comandosAjuda() {
  Serial.println(F("\nComandos:"));
  Serial.println(F("  ping | temp | vbat | imu | status"));
  Serial.println(F("  beacon <seg>          (0 desliga)"));
  Serial.println(F("  modo seguro | modo nominal"));
  Serial.println(F("  antena confirmar      (liga P2.4 por 10 s)"));
  Serial.println(F("  reiniciar confirmar"));
  Serial.println(F("  texto <texto>         (texto puro, sem protocolo)"));
  Serial.println(F("  pot <dBm>             (potencia de TX da ground, 2 a 17)"));
}

void comandoSerial(String line) {
  line.trim();
  if (!line.length()) return;
  String low = line; low.toLowerCase();
  uint8_t a[8];
  a[0] = PQ_CHAVE0; a[1] = PQ_CHAVE1;

  if (pend.ativo) { Serial.println(F("[!] aguardando resposta do comando anterior")); return; }

  if      (low == "ping")   enviaCmd(CMD_PING, nullptr, 0);
  else if (low == "temp")   enviaCmd(CMD_LER_TEMP, nullptr, 0);
  else if (low == "vbat")   enviaCmd(CMD_LER_VBAT, nullptr, 0);
  else if (low == "imu")    enviaCmd(CMD_LER_IMU, nullptr, 0);
  else if (low == "status") enviaCmd(CMD_LER_STATUS, nullptr, 0);
  else if (low.startsWith("beacon ")) {
    uint16_t s = low.substring(7).toInt();
    a[0] = s >> 8; a[1] = s & 0xFF;
    enviaCmd(CMD_DEF_BEACON, a, 2);
  }
  else if (low == "modo seguro")      { a[2] = MODO_SEGURO;    enviaCmd(CMD_DEF_MODO, a, 3); }
  else if (low == "modo nominal")     { a[2] = MODO_NOMINAL; enviaCmd(CMD_DEF_MODO, a, 3); }
  else if (low == "antena confirmar") enviaCmd(CMD_ABRIR_ANTENA, a, 2);
  else if (low == "reiniciar confirmar") enviaCmd(CMD_REINICIAR, a, 2);
  else if (low == "antena" || low == "reiniciar") Serial.printf("[!] digite '%s confirmar'\n", low.c_str());
  else if (low.startsWith("pot ")) {                     // diagnostico: muda a potencia de TX da ground
    int p = low.substring(4).toInt();
    int st = radio.setOutputPower(p);
    Serial.printf("[TX] potencia = %d dBm -> %s\n", p, st == RADIOLIB_ERR_NONE ? "ok" : "invalida (use 2 a 17)");
    voltaParaRx();
  }
  else if (low.startsWith("texto ")) {
    String t = line.substring(4);
    radio.setFrequency(FREQ_UP);
    radio.transmit(t);
    voltaParaRx();
    Serial.println(F("[TX] texto enviado"));
  }
  else comandosAjuda();
}
