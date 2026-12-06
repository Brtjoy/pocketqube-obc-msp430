// =========================================================================
// PROTOCOLO_TCC.H  -  Protocolo de enlace Estacao de Solo <-> PocketQube
// Arquivo COMPARTILHADO: o mesmo .h e usado no MSP430 (CCS) e no ESP32 (Arduino IDE).
//
// Enlace (half-duplex, LoRa SF9 / BW125 / CR4/7 / sync 0x12 / CRC ligado):
//   SUBIDA  (uplink)   Solo -> Satelite : 468,5 MHz
//   DESCIDA (downlink) Satelite -> Solo : 401,5 MHz
//
// Quadro (campos de 16/32 bits em BIG-ENDIAN):
//   [0] MAGIC   0xA5 (subida)  | 0x5A (descida)
//   [1] CMD     id do comando  | (CMD | 0x80) na resposta
//   [2] SEQ     contador do comando (a resposta devolve o mesmo SEQ)
//   [3] LEN     no de bytes de DADOS que seguem
//   [4..] DADOS
// =========================================================================
#ifndef PROTOCOLO_TCC_H
#define PROTOCOLO_TCC_H

#include <stdint.h>

#define PQ_MAGIC_SUBIDA    0xA5
#define PQ_MAGIC_DESCIDA   0x5A
#define PQ_TAM_CABECALHO   4
#define PQ_TAM_MAX_QUADRO  32    // limite de RAM no MSP430 (512 B)

// Chave de autenticacao dos comandos criticos (2 primeiros bytes de DADOS)
#define PQ_CHAVE0          0xC3
#define PQ_CHAVE1          0x3C

// ---- Comandos (subida) ---------------------------------------------------
#define CMD_PING           0x01  // DADOS: -
#define CMD_LER_TEMP       0x02  // DADOS: -
#define CMD_LER_VBAT       0x03  // DADOS: -   (resposta: u16 mV; formato PING se BATERIA_IMPLEMENTADA for 0)
#define CMD_LER_IMU        0x04  // DADOS: -   (resposta: 6 x i16; ou formato PING se a IMU estiver desligada)
#define CMD_LER_STATUS     0x05  // DADOS: -
#define CMD_DEF_BEACON     0x10  // DADOS: intervalo_s(u16)  0 = desliga
#define CMD_DEF_MODO       0x11  // DADOS: CHAVE0 CHAVE1 modo(u8: 3 = NOMINAL, 4 = SEGURO)
#define CMD_ABRIR_ANTENA   0x20  // DADOS: CHAVE0 CHAVE1  (queima a antena por 10 s)
#define CMD_REINICIAR      0x30  // DADOS: CHAVE0 CHAVE1

// ---- Respostas / mensagens espontaneas (descida) -------------------------
//   resposta normal = CMD | 0x80   (ex.: PING -> 0x81)
#define PQ_BEACON          0xC5  // DADOS: mesmo formato do STATUS (SEQ = contador do beacon)
#define PQ_EVT_ANTENA_OK   0xE1  // DADOS: resultado(u8) 1 = queima concluida
#define PQ_RESP_ERRO       0xFF  // DADOS: cmd_original(u8) codigo_erro(u8)

// ---- Codigos de erro -----------------------------------------------------
#define ERR_CMD_DESCONHECIDO 0x01
#define ERR_TAMANHO          0x02
#define ERR_AUTENTICACAO     0x03
#define ERR_MODO             0x04   // comando nao permitido no modo atual
#define ERR_SENSOR           0x05
#define ERR_BATERIA          0x06

// ---- Modos de operacao (iguais a maquina de estados do TCC) --------------
#define MODO_ATIVACAO        1
#define MODO_DESDOBRAMENTO   2
#define MODO_NOMINAL         3
#define MODO_SEGURO          4

// ---- Bits do byte FLAGS no STATUS ----------------------------------------
#define FLAG_ANTENA_LIBERADA 0x01
#define FLAG_IMU_OK          0x02
#define FLAG_BATERIA_BAIXA   0x04
#define FLAG_BEACON_LIGADO   0x08

// ---- Temporizacao do lado da estacao de solo -----------------------------
#define PQ_TEMPO_LIMITE_MS   2500
#define PQ_MAX_TENTATIVAS    3

#endif
