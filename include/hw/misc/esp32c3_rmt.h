/*
 * ESP32-C3 RMT, transmit channels only (domIOT): what the firmware sends, for
 * the bridge (WS2812 strips, infrared).
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#pragma once

#include "hw/sysbus.h"
#include "qemu/timer.h"

#define TYPE_ESP32C3_RMT "esp32c3.rmt"
OBJECT_DECLARE_SIMPLE_TYPE(Esp32C3RmtState, ESP32C3_RMT)

#define ESP32C3_RMT_CHANNELS 4          /* 0 and 1 transmit, 2 and 3 receive */
#define ESP32C3_RMT_TX_CHANNELS 2
#define ESP32C3_RMT_BLOCK_WORDS 48
#define ESP32C3_RMT_RAM_OFFSET 0x400
#define ESP32C3_RMT_REGS 0x78

typedef struct Esp32C3RmtTx {
    bool busy;
    int pos;                    /* the next symbol, in words from the RAM's start */
    int sent;                   /* symbols sent since the start or the last event */
    GArray *symbols;            /* every symbol of this transmission */
    QEMUTimer *timer;
} Esp32C3RmtTx;

struct Esp32C3RmtState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[ESP32C3_RMT_REGS / 4];
    uint32_t ram[ESP32C3_RMT_CHANNELS * ESP32C3_RMT_BLOCK_WORDS];
    Esp32C3RmtTx tx[ESP32C3_RMT_TX_CHANNELS];
    /* The machine's way to know the pins a channel drives */
    uint64_t (*gpios)(int channel);
};
