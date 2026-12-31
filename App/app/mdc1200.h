#ifndef MDC1200_H
#define MDC1200_H

#include <stdbool.h>
#include <stdint.h>

// Standard MDC1200 sync word (40 bits, LSB-first on air):
//   0x07, 0x09, 0x2A, 0x44, 0x6F
// Raw 112-bit (14-byte / 7-word) interleaved payload follows sync.

#define MDC1200_WORDS_RX 7u // 14 bytes = 112 bits

// Last successfully decoded packet info
extern uint16_t gMDC1200_LastID;
extern uint8_t  gMDC1200_LastOp;
extern uint8_t  gMDC1200_LastArg;
extern bool     gMDC1200_RxArmed;

// Configure BK4819/BK4829 FFSK 1200/1800 engine for MDC1200 RX
void MDC1200_ArmRX(void);

// Disarm FSK RX (when entering TX or when AirCopy/BEAM takes ownership)
void MDC1200_DisarmRX(void);

// Read 7 words from BK4819_REG_5F FIFO and try to decode as MDC1200
bool MDC1200_ProcessFskRx(void);

// Decode a raw 14-byte (112-bit) MDC1200 frame buffer (MSB-first words)
bool MDC1200_DecodeFrame(const uint8_t raw[14], uint8_t *outOp, uint8_t *outArg, uint16_t *outId);

// Derive 16-bit MDC1200 TX unit ID from existing gEeprom.ANI_DTMF_ID (fallback 0x1001)
uint16_t MDC1200_GetTxId(void);

// Encode a CRC-valid standard MDC1200 14-byte (7-word) payload (LSB-first bytes)
void MDC1200_EncodeFrame(uint8_t op, uint8_t arg, uint16_t id, uint16_t outWords[MDC1200_WORDS_RX]);

#endif
