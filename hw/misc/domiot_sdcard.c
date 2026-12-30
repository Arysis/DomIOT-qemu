/*
 * domIOT: a microSD card on SPI, whose sectors are those of an image file.
 * License: GPL-2.0-or-later. This file and logic.c are the same, line for line after the
 * includes, in domIOT (emulators/common) and in DomIOT-qemu (hw/misc).
 *
 * {"msg":"spi_dev","type":"sd","cs":10,"path":"/.../card.img"}; an empty path: no card in the
 * reader. It speaks the SPI mode of the SD specification as an SDHC card (sectors of 512
 * bytes): what the Arduino, ESP32 and SdFat libraries use to start, read and write.
 */

#include "qemu/osdep.h"
#include "hw/misc/domiot_logic.h"
#include "domiot_host.h"

#define SECTOR 512
#define ILLEGAL 0x04
#define BAD_ADDRESS 0x20

/* The path is in UTF-8, which Windows's own fopen() does not take */
static FILE *open_image(const char *path)
{
#ifdef _WIN32
    static wchar_t wide[1024];

    if (!MultiByteToWideChar(CP_UTF8, 0, path, -1, wide, 1024)) {
        return NULL;
    }
    return _wfopen(wide, L"r+b");
#else
    return fopen(path, "r+b");
#endif
}

typedef enum { IDLE, READ_MANY, WAIT_BLOCK, WAIT_BLOCKS, GET_BLOCK } State;

static struct {
    bool used, selected, idle, app;
    int cs;
    char path[1024];
    FILE *file;
    uint32_t sectors;
    uint8_t frame[6];                /* a command, so far */
    int got;
    uint8_t out[SECTOR + 16];        /* what it says next */
    int out_len, out_at;
    uint8_t in[SECTOR + 2];
    int in_len;
    State state;
    bool many;
    uint32_t sector, erase_from, erase_to;
    int tries;
} card;

static uint16_t crc16(const uint8_t *p, int n)
{
    uint16_t crc = 0;

    while (n--) {
        crc ^= *p++ << 8;
        for (int i = 0; i < 8; i++) {
            crc = crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}

static uint8_t crc7(const uint8_t *p, int n)
{
    uint8_t crc = 0;

    while (n--) {
        uint8_t b = *p++;

        for (int i = 0; i < 8; i++, b <<= 1) {
            crc = crc << 1 ^ ((crc ^ b) & 0x80 ? 0x12 : 0);
        }
    }
    return crc | 1;
}

static void put(uint8_t b)
{
    if (card.out_len < (int)sizeof(card.out)) {
        card.out[card.out_len++] = b;
    }
}

/* A block of data: its token, its bytes, its CRC */
static void put_block(const uint8_t *data, int n)
{
    uint16_t crc = crc16(data, n);

    put(0xFF);
    put(0xFE);
    for (int i = 0; i < n; i++) {
        put(data[i]);
    }
    put(crc >> 8);
    put(crc & 0xFF);
}

static bool sector_io(uint32_t sector, uint8_t *data, bool write)
{
    if (sector >= card.sectors || fseek(card.file, (long)sector * SECTOR, SEEK_SET)) {
        return false;
    }
    if (write) {
        return fwrite(data, SECTOR, 1, card.file) == 1 && !fflush(card.file);
    }
    return fread(data, SECTOR, 1, card.file) == 1;
}

static void put_sector(uint32_t sector)
{
    uint8_t data[SECTOR];

    if (sector_io(sector, data, false)) {
        put_block(data, SECTOR);
    } else {
        put(0x08);                   /* out of range */
        card.state = IDLE;
    }
}

static void put_register(int command)
{
    uint8_t r[16] = { 0 };

    if (command == 9) {              /* CSD, version 2: the capacity in steps of 512 KB */
        uint32_t size = card.sectors / 1024 - 1;
        static const uint8_t csd[6] = { 0x40, 0x0E, 0x00, 0x32, 0x5B, 0x59 };

        memcpy(r, csd, 6);
        r[7] = size >> 16 & 0x3F;
        r[8] = size >> 8;
        r[9] = size;
        r[10] = 0x7F;
        r[11] = 0x80;
        r[12] = 0x0A;
        r[13] = 0x40;
    } else {                         /* CID */
        memcpy(r, "\x00" "DMDOMIO\x10\x00\x00\x00\x01\x01\x9A", 15);
    }
    r[15] = crc7(r, 15);
    put_block(r, 16);
}

static void command(void)
{
    int n = card.frame[0] & 63;
    uint32_t arg = (uint32_t)card.frame[1] << 24 | card.frame[2] << 16 | card.frame[3] << 8
        | card.frame[4];
    bool app = card.app;
    uint8_t r1;

    card.app = false;
    card.out_len = card.out_at = 0;
    if (n != 12) {
        card.state = IDLE;
    }
    put(0xFF);                       /* it takes a byte to think */
    if (n == 0) {
        card.idle = true;
        card.tries = 0;
    }
    r1 = card.idle ? 1 : 0;
    if (app) {
        static const uint8_t scr[8] = { 0x02, 0x35, 0x80, 0x03 };
        uint8_t status[64] = { 0 };

        switch (n) {
        case 41:
            card.idle = card.idle && ++card.tries < 2;
            put(card.idle ? 1 : 0);
            return;
        case 13:
            put(r1);
            put(0);
            put_block(status, 64);
            return;
        case 51:
            put(r1);
            put_block(scr, 8);
            return;
        case 23:
        case 42:
            put(r1);
            return;
        }
    }
    switch (n) {
    case 0:
    case 16:
    case 59:
        put(r1);
        return;
    case 8:
        put(r1);
        put(0);
        put(0);
        put(arg >> 8 & 15);
        put(arg);
        return;
    case 55:
        card.app = true;
        put(r1);
        return;
    case 58:                         /* ready, and its addresses are sectors */
        put(r1);
        put(card.idle ? 0x40 : 0xC0);
        put(0xFF);
        put(0x80);
        put(0);
        return;
    case 12:
        card.state = IDLE;
        put(r1);
        put(0);
        return;
    }
    if (card.idle) {
        put(r1 | ILLEGAL);
        return;
    }
    switch (n) {
    case 9:
    case 10:
        put(0);
        put_register(n);
        return;
    case 13:
        put(0);
        put(0);
        return;
    case 17:
    case 18:
    case 24:
    case 25:
        if (arg >= card.sectors) {
            put(BAD_ADDRESS);
            return;
        }
        put(0);
        card.sector = arg;
        if (n < 24) {
            card.state = n == 18 ? READ_MANY : IDLE;
            put_sector(card.sector++);
        } else {
            card.many = n == 25;
            card.state = card.many ? WAIT_BLOCKS : WAIT_BLOCK;
        }
        return;
    case 32:
        card.erase_from = arg;
        put(0);
        return;
    case 33:
        card.erase_to = arg;
        put(0);
        return;
    case 38: {
        uint8_t none[SECTOR] = { 0 };

        for (uint32_t s = card.erase_from; s <= card.erase_to && s < card.sectors; s++) {
            sector_io(s, none, true);
        }
        put(0);
        put(0);
        return;
    }
    }
    put(ILLEGAL);
}

static void block_written(void)
{
    bool good = crc16(card.in, SECTOR) == (card.in[SECTOR] << 8 | card.in[SECTOR + 1]);
    bool sent = card.in[SECTOR] != 0xFF || card.in[SECTOR + 1] != 0xFF;

    card.out_len = card.out_at = 0;
    if (sent && !good && (card.in[SECTOR] || card.in[SECTOR + 1])) {
        put(0x0B);                   /* a wrong CRC; FF FF and 00 00 are no CRC at all */
    } else {
        put(sector_io(card.sector++, card.in, true) ? 0x05 : 0x0D);
    }
    put(0);                          /* busy */
    card.state = card.many ? WAIT_BLOCKS : IDLE;
}

uint8_t sdcard_byte(uint8_t b)
{
    uint8_t answer = 0xFF;

    if (!card.file) {
        return 0xFF;
    }
    if (card.state == GET_BLOCK) {
        card.in[card.in_len++] = b;
        if (card.in_len == SECTOR + 2) {
            block_written();
        }
        return 0xFF;
    }
    if (card.out_at < card.out_len) {
        answer = card.out[card.out_at++];
    } else if (card.state == READ_MANY && !card.got) {
        card.out_len = card.out_at = 0;
        put_sector(card.sector++);
        answer = card.out[card.out_at++];
    }
    if (card.got) {
        card.frame[card.got++] = b;
        if (card.got == 6) {
            card.got = 0;
            command();
        }
    } else if (card.state >= WAIT_BLOCK && card.out_at >= card.out_len
               && (b == 0xFE || b == 0xFC || b == 0xFD)) {
        if (b == 0xFD) {             /* no more blocks */
            card.out_len = card.out_at = 0;
            put(0xFF);
            put(0);
            card.state = IDLE;
        } else {
            card.state = GET_BLOCK;
            card.in_len = 0;
        }
    } else if (b >> 6 == 1) {
        card.frame[0] = b;
        card.got = 1;
    }
    return answer;
}

bool sdcard_selected(void)
{
    return card.used && card.selected;
}

void sdcard_pin(int gpio, bool level)
{
    if (card.used && gpio == card.cs) {
        card.selected = !level;
        card.got = 0;
    }
}

const char *sdcard_dev(const Json *in)
{
    const char *path = json_text(in, "path");
    int64_t cs = json_int(in, "cs", -1);
    long size;

    if (!pin_exists(cs)) {
        return "spi_dev: cs is the pin of its chip select";
    }
    if (!path || strlen(path) >= sizeof(card.path)) {
        return "spi_dev: an sd card needs the path of its image, or an empty one for no card";
    }
    if (card.used && card.cs != cs) {
        return "spi_dev: one microSD card at a time";
    }
    if (card.used && !strcmp(path, card.path)) {
        return NULL;
    }
    if (card.file) {
        fclose(card.file);
    }
    memset(&card, 0, sizeof(card));
    card.used = card.idle = true;
    card.cs = cs;
    strcpy(card.path, path);
    if (!*path) {
        return NULL;
    }
    card.file = open_image(path);
    if (!card.file || fseek(card.file, 0, SEEK_END) || (size = ftell(card.file)) < 1 << 20) {
        return "spi_dev: cannot use the image of the sd card";
    }
    card.sectors = size / SECTOR;
    return NULL;
}
