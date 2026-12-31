#include "app/mdc1200.h"

#include <stdio.h>
#include <string.h>

#include "app/dtmf.h"
#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "driver/bk4819-regs.h"
#include "external/printf/printf.h"
#include "misc.h"
#include "settings.h"

uint16_t gMDC1200_LastID  = 0;
uint8_t  gMDC1200_LastOp  = 0;
uint8_t  gMDC1200_LastArg = 0;
bool     gMDC1200_RxArmed = false;

static uint16_t MDC1200_CRC16(const uint8_t *data, uint8_t len)
{
    uint16_t crc = 0x0000;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0x8408u;
            } else {
                crc >>= 1;
            }
        }
    }
    return (uint16_t)(crc ^ 0xFFFFu);
}

static const char *MDC1200_GetAlias(uint16_t id)
{
    switch (id) {
        case 0x1001: return "HELIUM";
        case 0x1002: return "UV-32";
        case 0x1003: return "UV-82";
        case 0x1004: return "UV-5R";
        case 0x1005: return "UV-K1";
        default:     return NULL;
    }
}

// Extract one 7-byte MDC1200 message from 112 raw bits (given bit polarity)
static bool MDC1200_TryDecodeBits(const uint8_t bits[112], uint8_t *outOp, uint8_t *outArg, uint16_t *outId)
{
    uint8_t msg[7] = {0};

    // Standard MDC1200 interleaver: 16 rows x 7 columns.
    // The 56 data bits (7 bytes, LSB first per byte) occupy the first 7 bytes
    // interleaved across rows 0..7 (col = byte index, row = bit index).
    // Wait: standard MDC1200 uses 16x7 where row r, col c -> raw index (c * 16 + r)
    // OR (r * 7 + c). Check row-major (r * 7 + c) which is standard transmit order.
    for (uint8_t byteIdx = 0; byteIdx < 7; byteIdx++) {
        uint8_t val = 0;
        for (uint8_t bitIdx = 0; bitIdx < 8; bitIdx++) {
            const uint8_t rawIdx = (uint8_t)(bitIdx * 7u + byteIdx);
            if (bits[rawIdx]) {
                val |= (uint8_t)(1u << bitIdx);
            }
        }
        msg[byteIdx] = val;
    }

    const uint16_t calcCrc = MDC1200_CRC16(msg, 4);
    const uint16_t rxCrc   = (uint16_t)(msg[4] | ((uint16_t)msg[5] << 8));

    if (calcCrc != rxCrc) {
        return false;
    }

    *outOp  = msg[0];
    *outArg = msg[1];
    *outId  = (uint16_t)(((uint16_t)msg[2] << 8) | msg[3]);
    return true;
}

bool MDC1200_DecodeFrame(const uint8_t raw[14], uint8_t *outOp, uint8_t *outArg, uint16_t *outId)
{
    uint8_t bits[112];
    uint8_t diffBits[112];

    // Try both bit orders (LSB-first per byte is standard on air;
    // MSB-first covers BK4819 FIFO endian variants) and both polarities.
    for (uint8_t bitOrder = 0; bitOrder < 2; bitOrder++) {
        uint8_t prev = 0;
        for (uint8_t i = 0; i < 14; i++) {
            for (uint8_t b = 0; b < 8; b++) {
                const uint8_t shift = (bitOrder == 0) ? b : (uint8_t)(7u - b);
                const uint8_t cur   = (uint8_t)((raw[i] >> shift) & 1u);
                const uint8_t idx   = (uint8_t)(i * 8u + b);
                bits[idx]     = cur;
                diffBits[idx] = (uint8_t)(cur ^ prev);
                prev = cur;
            }
        }

        if (MDC1200_TryDecodeBits(bits, outOp, outArg, outId)) {
            return true;
        }
        if (MDC1200_TryDecodeBits(diffBits, outOp, outArg, outId)) {
            return true;
        }
    }

    return false;
}

static void MDC1200_FormatHex4(uint16_t id, char out[5])
{
    static const char hex[] = "0123456789ABCDEF";
    out[0] = hex[(id >> 12) & 0x0Fu];
    out[1] = hex[(id >> 8) & 0x0Fu];
    out[2] = hex[(id >> 4) & 0x0Fu];
    out[3] = hex[id & 0x0Fu];
    out[4] = 0;
}

static void MDC1200_ShowBanner(uint8_t op, uint16_t id)
{
    const char *alias = MDC1200_GetAlias(id);
    const bool isEmg  = (op == 0x00 || op == 0x80);
    char hexId[5];

    if (alias == NULL) {
        MDC1200_FormatHex4(id, hexId);
    }

    if (isEmg) {
        sprintf(gHeliumAlertText, "EMG: %s", (alias != NULL) ? alias : hexId);
        gHeliumAlertTimeout_500ms = 120; // 60s screen prompt only (no TX / siren)
    } else {
        sprintf(gHeliumAlertText, "MDC: %s", (alias != NULL) ? alias : hexId);
        gHeliumAlertTimeout_500ms = 10; // 5s caller ID banner
    }

    BACKLIGHT_TurnOn();
    gUpdateDisplay = true;
}

void MDC1200_ArmRX(void)
{
    // FFSK 1200/1800 RX:
    //  REG_58: 0x37C1 = FSK Enable, FFSK 1200/1800 RX BW, 0xAA/0x55 preamble,
    //                   RX gain 11, RX mode 101, TX mode FFSK
    //  REG_59: 4-byte sync (0x68), 6-byte preamble, clear RX FIFO (bit 14 = 0x4000)
    //  REG_5A/5B: First 4 bytes of MDC1200 sync word (0x07, 0x09, 0x2A, 0x44)
    //  REG_5C: Disable HW CRC (we validate MDC1200 CRC-16 in software)
    //  REG_5D: 14 bytes (length register = N - 1 = 13 -> 0x0D00)
    BK4819_WriteRegister(BK4819_REG_58, 0x37C1);
    BK4819_WriteRegister(BK4819_REG_72, 0x3065);
    BK4819_WriteRegister(BK4819_REG_5A, 0x0709);
    BK4819_WriteRegister(BK4819_REG_5B, 0x2A44);
    BK4819_WriteRegister(BK4819_REG_5C, 0xAA30);
    BK4819_WriteRegister(BK4819_REG_5D, 0x0D00);
    BK4819_WriteRegister(BK4819_REG_59, 0x4068); // clear RX FIFO
    BK4819_WriteRegister(BK4819_REG_59, 0x0068); // enable RX sync detect

    // Enable FSK RX finished interrupt bit while keeping existing bits intact
    const uint16_t irqMask = BK4819_ReadRegister(BK4819_REG_3F);
    BK4819_WriteRegister(BK4819_REG_3F, irqMask | BK4819_REG_3F_FSK_RX_FINISHED);

    gMDC1200_RxArmed = true;
}

void MDC1200_DisarmRX(void)
{
    if (!gMDC1200_RxArmed) {
        return;
    }

    const uint16_t irqMask = BK4819_ReadRegister(BK4819_REG_3F);
    BK4819_WriteRegister(BK4819_REG_3F, irqMask & (uint16_t)~BK4819_REG_3F_FSK_RX_FINISHED);
    BK4819_WriteRegister(BK4819_REG_58, 0x0000);
    gMDC1200_RxArmed = false;
}

bool MDC1200_ProcessFskRx(void)
{
    uint8_t raw[14];

    for (uint8_t i = 0; i < MDC1200_WORDS_RX; i++) {
        const uint16_t word = BK4819_ReadRegister(BK4819_REG_5F);
        raw[i * 2u]      = (uint8_t)((word >> 8) & 0xFFu);
        raw[i * 2u + 1u] = (uint8_t)(word & 0xFFu);
    }

    // Re-arm RX FIFO cleanly for the next burst
    BK4819_WriteRegister(BK4819_REG_59, 0x4068);
    BK4819_WriteRegister(BK4819_REG_59, 0x0068);

    uint8_t  op  = 0;
    uint8_t  arg = 0;
    uint16_t id  = 0;

    if (!MDC1200_DecodeFrame(raw, &op, &arg, &id)) {
        return false;
    }

    gMDC1200_LastOp  = op;
    gMDC1200_LastArg = arg;
    gMDC1200_LastID  = id;

    MDC1200_ShowBanner(op, id);
    return true;
}

uint16_t MDC1200_GetTxId(void)
{
#ifdef ENABLE_DTMF_CALLING
    uint16_t id = 0;
    uint8_t digits = 0;

    for (uint8_t i = 0; i < sizeof(gEeprom.ANI_DTMF_ID) && gEeprom.ANI_DTMF_ID[i] != 0 && digits < 4; i++) {
        const char ch = gEeprom.ANI_DTMF_ID[i];
        uint8_t nibble;
        if (ch >= '0' && ch <= '9') {
            nibble = (uint8_t)(ch - '0');
        } else if (ch >= 'A' && ch <= 'F') {
            nibble = (uint8_t)(ch - 'A' + 10);
        } else if (ch >= 'a' && ch <= 'f') {
            nibble = (uint8_t)(ch - 'a' + 10);
        } else {
            continue;
        }
        id = (uint16_t)((id << 4) | nibble);
        digits++;
    }

    return (digits > 0 && id != 0) ? id : 0x1001u;
#else
    return 0x1001u; // Default HELIUM unit ID when ENABLE_DTMF_CALLING is off
#endif
}

void MDC1200_EncodeFrame(uint8_t op, uint8_t arg, uint16_t id, uint16_t outWords[MDC1200_WORDS_RX])
{
    uint8_t msg[7] = {0};
    msg[0] = op;
    msg[1] = arg;
    msg[2] = (uint8_t)((id >> 8) & 0xFFu);
    msg[3] = (uint8_t)(id & 0xFFu);

    const uint16_t crc = MDC1200_CRC16(msg, 4);
    msg[4] = (uint8_t)(crc & 0xFFu);
    msg[5] = (uint8_t)((crc >> 8) & 0xFFu);
    msg[6] = 0x00u;

    uint8_t bits[112];
    memset(bits, 0, sizeof(bits));

    // Standard 16x7 row-major interleave (matches MDC1200_TryDecodeBits)
    for (uint8_t byteIdx = 0; byteIdx < 7; byteIdx++) {
        for (uint8_t bitIdx = 0; bitIdx < 8; bitIdx++) {
            bits[bitIdx * 7u + byteIdx] = (uint8_t)((msg[byteIdx] >> bitIdx) & 1u);
        }
    }

    // Pack LSB-first into 14 bytes, then big-endian 16-bit FIFO words
    uint8_t raw[14];
    memset(raw, 0, sizeof(raw));
    for (uint8_t i = 0; i < 14; i++) {
        uint8_t val = 0;
        for (uint8_t b = 0; b < 8; b++) {
            if (bits[i * 8u + b]) {
                val |= (uint8_t)(1u << b);
            }
        }
        raw[i] = val;
    }

    for (uint8_t i = 0; i < MDC1200_WORDS_RX; i++) {
        outWords[i] = (uint16_t)(((uint16_t)raw[i * 2u] << 8) | raw[i * 2u + 1u]);
    }
}
