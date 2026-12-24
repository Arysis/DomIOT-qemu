/*
 * RMT of the ESP32-C3, the ESP32-S3 and the classic ESP32 (domIOT): what the
 * transmit channels send, for the bridge (WS2812 strips, infrared, 433 MHz), and
 * pulses from the bridge for the receive channels (infrared and 433 MHz
 * receivers).
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#pragma once

#include "hw/sysbus.h"
#include "qemu/timer.h"

#define TYPE_DOMIOT_RMT "domiot.rmt"            /* abstract */
#define TYPE_ESP32C3_RMT "esp32c3.rmt"
#define TYPE_ESP32S3_RMT "esp32s3.rmt"
#define TYPE_ESP32_DOMIOT_RMT "esp32.rmt"
OBJECT_DECLARE_TYPE(DomiotRmtState, DomiotRmtClass, DOMIOT_RMT)

#define DOMIOT_RMT_MAX_CHANNELS 8
#define DOMIOT_RMT_MAX_WORDS (8 * 64)
#define DOMIOT_RMT_MAX_REGS 0x100

/* What differs from one chip's RMT to the other: its channels, its register map */
typedef struct DomiotRmtChip {
    int blocks;                 /* RAM blocks, one per channel */
    int block_words;
    int tx_channels, rx_channels;
    int rx_first;               /* the RAM block of receive channel 0 */
    hwaddr ram;
    hwaddr tx_conf, rx_conf0, rx_conf1, rx_status, int_raw, tx_lim;
    int tx_conf_step, rx_conf_step;
    hwaddr rx_lim;              /* 0: no ping-pong when receiving */
    hwaddr sys_conf;            /* 0: the classic ESP32, whose clock is per channel */
    hwaddr date;
    uint32_t date_value;
    uint32_t mem_size_mask;     /* of the "blocks per channel" fields */
    int rx_mem_size_shift;
    int rx_end, rx_err, rx_thr; /* interrupt bits of receive channel 0 */
    bool classic;               /* any channel sends or receives; its own bits */
} DomiotRmtChip;

typedef struct DomiotRmtTx {
    DomiotRmtState *rmt;
    int ch;
    bool busy;
    int pos;                    /* the next symbol, in words from the RAM's start */
    int sent;                   /* symbols sent since the start or the last event */
    GArray *symbols;            /* every symbol of this transmission */
    QEMUTimer *timer;
} DomiotRmtTx;

typedef struct DomiotRmtPulse {
    int level;
    uint64_t ns;
} DomiotRmtPulse;

typedef struct DomiotRmtRx {
    DomiotRmtState *rmt;
    int r;
    GArray *pulses;             /* the signal still to come on its input */
    guint next;                 /* the next pulse to record */
    int64_t at;                 /* virtual time of that pulse's start */
    int pos;                    /* the next word, from the RAM's start */
    int since_thr;              /* symbols since the last threshold event */
    bool in_frame;              /* recording a frame */
    uint32_t pending;           /* the event to raise at the timer */
    QEMUTimer *timer;
} DomiotRmtRx;

struct DomiotRmtState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[DOMIOT_RMT_MAX_REGS / 4];
    uint32_t ram[DOMIOT_RMT_MAX_WORDS];
    DomiotRmtTx tx[DOMIOT_RMT_MAX_CHANNELS];
    DomiotRmtRx rx[DOMIOT_RMT_MAX_CHANNELS];
    /* The machine's way to know the pins a channel drives */
    uint64_t (*gpios)(int channel);
    /* The GPIO a receive channel listens to (-1: none), and whether inverted */
    int (*rx_gpio)(int rx, bool *inverted);
};

struct DomiotRmtClass {
    SysBusDeviceClass parent_class;
    const DomiotRmtChip *chip;
};

/*
 * Pulses on a GPIO (ns; positive high, negative low) for the receive channel
 * that listens to it, from now on the virtual clock. False: no channel does.
 */
bool domiot_rmt_input(DomiotRmtState *s, int gpio, const int64_t *pulses, size_t n);
