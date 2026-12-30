/*
 * domIOT: devices that answer a SPI master, M17. An MFRC522 (RC522) RFID
 * reader and the ISO 14443-A card domIOT puts on it.
 *
 * The reader is selected while its chip select GPIO is low; its first byte is
 * an address (bit 7: read, bits 6-1: the register), then each byte answers the
 * register named by the byte before (a read) or is written to the register (a
 * write; the FIFO takes several). The model keeps the registers the drivers
 * use (ESPHome's rc522, MFRC522 for Arduino): the FIFO, the interrupt flags,
 * CalcCRC and Transceive. A card answers REQA/WUPA (ATQA), the cascade level 1
 * anticollision (its 4-byte UID and BCC), SELECT (SAK 08, a MIFARE Classic 1K)
 * and HLTA; anything else times out, as with no card.
 *
 * domIOT sends {"msg":"spi_dev","type":"rc522","cs":<gpio>,"uid":"<hex>"}: an
 * empty uid takes the card away. A new uid is a new card, idle. A microSD card,
 * {"type":"sd","cs":<gpio>,"path":"<image>"}, is domiot_sdcard.c's.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qmp/qdict.h"
#include "hw/misc/domiot_logic.h"
#include "hw/misc/domiot_spi_dev.h"

enum {
    CommandReg = 0x01, ComIEnReg = 0x02, DivIEnReg = 0x03, ComIrqReg = 0x04,
    DivIrqReg = 0x05, ErrorReg = 0x06, Status1Reg = 0x07, Status2Reg = 0x08,
    FIFODataReg = 0x09, FIFOLevelReg = 0x0A, ControlReg = 0x0C,
    BitFramingReg = 0x0D, CollReg = 0x0E, CRCResultRegH = 0x21,
    CRCResultRegL = 0x22, VersionReg = 0x37,
};
enum { CMD_IDLE = 0x0, CMD_CALC_CRC = 0x3, CMD_TRANSCEIVE = 0xC, CMD_SOFT_RESET = 0xF };
enum { IRQ_TX = 0x40, IRQ_RX = 0x20, IRQ_IDLE = 0x10, IRQ_ERR = 0x02, IRQ_TIMER = 0x01 };
enum { CARD_IDLE, CARD_READY, CARD_ACTIVE, CARD_HALT };

#define FIFO_SIZE 64

typedef struct Rc522 {
    bool used;
    int cs;
    bool selected;
    int pos;            /* bytes of the frame so far */
    bool read;
    uint8_t addr;
    uint8_t regs[64];
    uint8_t fifo[FIFO_SIZE];
    int fifo_len;
    uint8_t uid[10];
    int uid_len;        /* 0: no card */
    int card;
} Rc522;

static Rc522 reader;

static uint16_t crc_a(const uint8_t *data, int n)
{
    uint16_t crc = 0x6363;

    for (int i = 0; i < n; i++) {
        uint8_t b = data[i] ^ (crc & 0xFF);

        b ^= b << 4;
        crc = (crc >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ (b >> 4);
    }
    return crc;
}

static void rc522_reset(Rc522 *r)
{
    memset(r->regs, 0, sizeof(r->regs));
    r->regs[CommandReg] = 0x20;
    r->regs[ComIEnReg] = 0x80;
    r->regs[ComIrqReg] = 0x14;
    r->regs[FIFOLevelReg] = 0;
    r->regs[ControlReg] = 0x10;
    r->regs[VersionReg] = 0x92;  /* MFRC522 v2.0 */
    r->fifo_len = 0;
}

static void fifo_put(Rc522 *r, const uint8_t *data, int n)
{
    for (int i = 0; i < n && r->fifo_len < FIFO_SIZE; i++) {
        r->fifo[r->fifo_len++] = data[i];
    }
}

/* What the card answers to the bytes the reader sent; -1: nothing (a timeout) */
static int card_answer(Rc522 *r, const uint8_t *in, int n, uint8_t *out)
{
    if (!r->uid_len || n < 1) {
        return -1;
    }
    if (n == 1 && (in[0] == 0x26 || in[0] == 0x52)) {     /* REQA, WUPA */
        if (r->card == CARD_HALT && in[0] == 0x26) {
            return -1;
        }
        r->card = CARD_READY;
        out[0] = 0x04;      /* ATQA: a single size UID */
        out[1] = 0x00;
        return 2;
    }
    if (r->card == CARD_IDLE || r->card == CARD_HALT) {
        return -1;
    }
    if (n == 2 && in[0] == 0x93 && in[1] == 0x20) {         /* anticollision CL1 */
        memcpy(out, r->uid, 4);
        out[4] = r->uid[0] ^ r->uid[1] ^ r->uid[2] ^ r->uid[3];
        return 5;
    }
    if (n == 9 && in[0] == 0x93 && in[1] == 0x70) {         /* SELECT CL1 */
        uint16_t crc;

        if (memcmp(in + 2, r->uid, 4)) {
            return -1;
        }
        r->card = CARD_ACTIVE;
        out[0] = 0x08;      /* SAK: MIFARE Classic 1K, UID complete */
        crc = crc_a(out, 1);
        out[1] = crc & 0xFF;
        out[2] = crc >> 8;
        return 3;
    }
    if (n >= 2 && in[0] == 0x50 && in[1] == 0x00) {         /* HLTA */
        r->card = CARD_HALT;
        return -1;
    }
    return -1;
}

static void rc522_transceive(Rc522 *r)
{
    uint8_t in[FIFO_SIZE], out[16];
    int n = r->fifo_len, m;

    memcpy(in, r->fifo, n);
    r->fifo_len = 0;
    r->regs[BitFramingReg] &= ~0x80;   /* StartSend clears */
    m = card_answer(r, in, n, out);
    r->regs[ComIrqReg] |= IRQ_TX;
    r->regs[ErrorReg] = 0;
    r->regs[ControlReg] = (r->regs[ControlReg] & ~7);  /* RxLastBits: whole bytes */
    if (m < 0) {
        r->regs[ComIrqReg] |= IRQ_TIMER;
        return;
    }
    fifo_put(r, out, m);
    r->regs[ComIrqReg] |= IRQ_RX | IRQ_IDLE;
}

static void rc522_command(Rc522 *r, uint8_t value)
{
    uint8_t cmd = value & 0x0F;

    r->regs[CommandReg] = value;
    switch (cmd) {
    case CMD_SOFT_RESET:
        rc522_reset(r);
        r->regs[CommandReg] = 0x20;
        break;
    case CMD_CALC_CRC: {
        uint16_t crc = crc_a(r->fifo, r->fifo_len);

        r->regs[CRCResultRegH] = crc >> 8;
        r->regs[CRCResultRegL] = crc & 0xFF;
        r->regs[DivIrqReg] |= 0x04;    /* CRCIRq */
        r->regs[Status1Reg] |= 0x20;   /* CRCReady */
        r->regs[CommandReg] = (value & 0xF0) | CMD_IDLE;
        break;
    }
    case CMD_TRANSCEIVE:
        if (r->regs[BitFramingReg] & 0x80) {
            rc522_transceive(r);
        }
        break;
    default:
        break;
    }
}

static uint8_t rc522_read(Rc522 *r, uint8_t addr)
{
    switch (addr) {
    case FIFODataReg: {
        uint8_t b = 0;

        if (r->fifo_len) {
            b = r->fifo[0];
            memmove(r->fifo, r->fifo + 1, --r->fifo_len);
        }
        return b;
    }
    case FIFOLevelReg:
        return r->fifo_len;
    default:
        return r->regs[addr & 0x3F];
    }
}

static void rc522_write(Rc522 *r, uint8_t addr, uint8_t value)
{
    switch (addr) {
    case CommandReg:
        rc522_command(r, value);
        break;
    case ComIrqReg:
    case DivIrqReg:
        if (value & 0x80) {
            r->regs[addr] |= value & 0x7F;
        } else {
            r->regs[addr] &= ~value;
        }
        break;
    case FIFODataReg:
        fifo_put(r, &value, 1);
        break;
    case FIFOLevelReg:
        if (value & 0x80) {
            r->fifo_len = 0;
        }
        break;
    case BitFramingReg:
        r->regs[addr] = value;
        if ((value & 0x80) && (r->regs[CommandReg] & 0x0F) == CMD_TRANSCEIVE) {
            rc522_transceive(r);
        }
        break;
    case VersionReg:
        break;
    default:
        r->regs[addr & 0x3F] = value;
        break;
    }
}

static uint8_t rc522_byte(Rc522 *r, uint8_t mosi)
{
    uint8_t miso = 0;

    if (r->pos == 0) {
        r->read = mosi & 0x80;
        r->addr = (mosi >> 1) & 0x3F;
    } else if (r->read) {
        miso = rc522_read(r, r->addr);
        if (mosi & 0x80) {
            r->addr = (mosi >> 1) & 0x3F;
        }
    } else {
        rc522_write(r, r->addr, mosi);
    }
    r->pos++;
    return miso;
}

bool domiot_spi_dev_xfer(const uint8_t *mosi, uint8_t *miso, size_t n)
{
    Rc522 *r = &reader;

    if (sdcard_selected()) {
        for (size_t i = 0; i < n; i++) {
            miso[i] = sdcard_byte(mosi[i]);
        }
        return true;
    }
    if (!r->used || !r->selected) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        miso[i] = rc522_byte(r, mosi[i]);
    }
    return true;
}

void domiot_spi_dev_pin(int gpio, int level)
{
    Rc522 *r = &reader;

    sdcard_pin(gpio, level);
    if (r->used && gpio == r->cs) {
        r->selected = !level;
        r->pos = 0;     /* a new frame starts at each select */
    }
}

void domiot_spi_dev_msg(QDict *in, Error **errp)
{
    Rc522 *r = &reader;
    const char *type = qdict_get_try_str(in, "type");
    const char *uid = qdict_get_try_str(in, "uid");
    int64_t cs = qdict_get_try_int(in, "cs", -1);
    size_t len = uid ? strlen(uid) : 0;
    uint8_t bytes[10];

    if (type && !strcmp(type, "sd")) {
        const char *wrong = sdcard_dev(in);

        if (wrong) {
            error_setg(errp, "%s", wrong);
        }
        return;
    }
    if (!type || strcmp(type, "rc522")) {
        error_setg(errp, "spi_dev: type rc522 or sd");
        return;
    }
    if (cs < 0 || cs > 63) {
        error_setg(errp, "spi_dev: cs is the GPIO of its chip select");
        return;
    }
    if (len != 0 && len != 8) {
        error_setg(errp, "spi_dev: uid is 4 bytes in hex, or empty for no card");
        return;
    }
    for (size_t i = 0; i < len / 2; i++) {
        int hi = g_ascii_xdigit_value(uid[2 * i]);
        int lo = g_ascii_xdigit_value(uid[2 * i + 1]);

        if (hi < 0 || lo < 0) {
            error_setg(errp, "spi_dev: uid is hex");
            return;
        }
        bytes[i] = hi << 4 | lo;
    }
    if (!r->used || r->cs != cs) {
        memset(r, 0, sizeof(*r));
        rc522_reset(r);
        r->used = true;
        r->cs = cs;
    }
    if ((size_t)r->uid_len != len / 2 || memcmp(r->uid, bytes, len / 2)) {
        memcpy(r->uid, bytes, len / 2);
        r->uid_len = len / 2;
        r->card = CARD_IDLE;
    }
}
