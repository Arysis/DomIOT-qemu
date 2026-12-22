/*
 * ESP32-C3 RMT (domIOT): what the transmit channels send, for the bridge
 * (WS2812 strips, infrared, 433 MHz), and pulses from the bridge for the
 * receive channels (infrared and 433 MHz receivers).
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

#define ESP32C3_RMT_RX_CHANNELS 2

typedef struct Esp32C3RmtPulse {
    int level;
    uint64_t ns;
} Esp32C3RmtPulse;

typedef struct Esp32C3RmtRx {
    GArray *pulses;             /* the signal still to come on its input */
    guint next;                 /* the next pulse to record */
    int64_t at;                 /* virtual time of that pulse's start */
    int pos;                    /* the next word, from the RAM's start */
    int since_thr;              /* symbols since the last threshold event */
    bool in_frame;              /* recording a frame */
    uint32_t pending;           /* the event to raise at the timer */
    QEMUTimer *timer;
} Esp32C3RmtRx;

struct Esp32C3RmtState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[ESP32C3_RMT_REGS / 4];
    uint32_t ram[ESP32C3_RMT_CHANNELS * ESP32C3_RMT_BLOCK_WORDS];
    Esp32C3RmtTx tx[ESP32C3_RMT_TX_CHANNELS];
    Esp32C3RmtRx rx[ESP32C3_RMT_RX_CHANNELS];
    /* The machine's way to know the pins a channel drives */
    uint64_t (*gpios)(int channel);
    /* The GPIO a receive channel listens to (-1: none), and whether inverted */
    int (*rx_gpio)(int rx, bool *inverted);
};

/*
 * Pulses on a GPIO (ns; positive high, negative low) for the receive channel
 * that listens to it, from now on the virtual clock. False: no channel does.
 */
bool esp32c3_rmt_input(Esp32C3RmtState *s, int gpio, const int64_t *pulses, size_t n);
