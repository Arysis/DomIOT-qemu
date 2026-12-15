/*
 * ESP32-S3 I2S, for domIOT: the standard (Philips) and TDM modes through the
 * GDMA, its audio carried by the domIOT bridge (ADR 0019 of domIOT).
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_ESP32S3_I2S_H
#define HW_MISC_ESP32S3_I2S_H

#include "hw/sysbus.h"
#include "hw/dma/esp_gdma.h"
#include "qemu/timer.h"

#define TYPE_ESP32S3_I2S "esp32s3.i2s"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32S3I2SState, ESP32S3_I2S)

#define ESP32S3_I2S_REGS 0x100
#define ESP32S3_I2S_IO_SIZE 0x1000

typedef struct ESP32S3I2SDir {
    QEMUTimer *timer;
    bool running;
    uint32_t moved, loud;           /* trace: descriptors and non-zero ones */
    int rate;
    int bits;
    int channels;
    /* TX: what the firmware played, not sent yet, from virtual time `since` */
    GByteArray *out;
    int64_t since;
} ESP32S3I2SDir;

struct ESP32S3I2SState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[ESP32S3_I2S_REGS / 4];
    uint32_t port;
    ESPGdmaState *gdma;
    ESP32S3I2SDir tx;
    ESP32S3I2SDir rx;
    /* The microphone's queue: 16-bit mono samples at `in_rate`, read from `in_pos` */
    GArray *in;
    int in_rate;
    double in_pos;
};

#endif
