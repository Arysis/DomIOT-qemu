/*
 * ESP32-S3 I2S, for domIOT (ADR 0019 of domIOT).
 *
 * The firmware's driver (ESP-IDF's i2s_std/i2s_tdm, which ESPHome uses) sets the
 * clocks and slots, then starts circular GDMA links. This model moves along them
 * one descriptor at a time, at the audio rate the registers give, in virtual time:
 *
 *   TX (speaker): each descriptor's bytes go to the domIOT bridge as "i2s"
 *                 messages, about 0.1 s of audio each; silent chunks are left out.
 *   RX (microphone): each descriptor is filled from the samples domIOT queued with
 *                 "i2s_in" (16-bit mono, at their own rate), then with silence.
 *
 * Only what that driver needs is modelled: no FIFO, PDM, interrupts of the I2S
 * itself (the driver uses the GDMA's) or external clock.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/qdev-properties.h"
#include "hw/misc/esp32s3_i2s.h"
#include "hw/misc/domiot_bridge.h"

#define R_INT_RAW       0x0C
#define R_INT_ST        0x10
#define R_INT_ENA       0x14
#define R_INT_CLR       0x18
#define R_RX_CONF       0x20
#define R_TX_CONF       0x24
#define R_RX_CONF1      0x28
#define R_TX_CONF1      0x2C
#define R_RX_CLKM_CONF  0x30
#define R_TX_CLKM_CONF  0x34
#define R_RX_TDM_CTRL   0x50
#define R_TX_TDM_CTRL   0x54
#define R_STATE         0x74
#define R_DATE          0x80

#define CONF_START      BIT(2)
#define CONF_UPDATE     BIT(8)
#define INT_RX_DONE     BIT(0)
#define INT_TX_DONE     BIT(1)

#define I2S_DATE        0x2009070
#define I2S_MAX_DESC    4096
#define I2S_IDLE_NS     (1 * 1000 * 1000)        /* poll a link that is not running */
#define I2S_CHUNK_NS    (100 * 1000 * 1000)      /* TX audio per bridge message */
#define I2S_MAX_QUEUE   (16000 * 600)            /* microphone samples: 10 min at 16 kHz */

static ESP32S3I2SState *i2s_ports[2];

static uint32_t i2s_reg(ESP32S3I2SState *s, hwaddr addr)
{
    return s->regs[addr / 4];
}

/* The rate, sample width and DMA channels of one direction, from its registers */
static void i2s_config(ESP32S3I2SState *s, bool tx, ESP32S3I2SDir *d)
{
    static const int rates[] = { 8000, 11025, 16000, 22050, 24000, 32000, 44100, 48000, 96000 };
    const uint32_t conf1 = i2s_reg(s, tx ? R_TX_CONF1 : R_RX_CONF1);
    const uint32_t clkm = i2s_reg(s, tx ? R_TX_CLKM_CONF : R_RX_CLKM_CONF);
    const uint32_t tdm = i2s_reg(s, tx ? R_TX_TDM_CTRL : R_RX_TDM_CTRL);
    const uint32_t sel = extract32(clkm, 27, 2);
    const double src = sel == 0 ? 40e6 : sel == 1 ? 240e6 : sel == 2 ? 160e6 : 0;
    const int div = extract32(clkm, 0, 8) ? extract32(clkm, 0, 8) : 256;
    const int bck = extract32(conf1, 7, 6) + 1;
    const int slot_bits = extract32(conf1, 24, 5) + 1;
    const int slots = extract32(tdm, 16, 4) + 1;
    double rate = src / div / bck / (slots * slot_bits);

    d->bits = extract32(conf1, 13, 5) + 1;
    d->channels = MAX(ctpop32(tdm & 0xffff), 1);
    d->rate = 16000;    /* an external clock, or registers that make no sense */
    for (size_t i = 0; rate > 0 && i < ARRAY_SIZE(rates); i++) {
        if (fabs(rate - rates[i]) < rates[i] * 0.03) {
            d->rate = rates[i];
        }
    }
}

static int i2s_frame_bytes(ESP32S3I2SDir *d)
{
    return (d->bits + 7) / 8 * d->channels;
}

static int64_t i2s_duration_ns(ESP32S3I2SDir *d, int bytes)
{
    return (int64_t)bytes * NANOSECONDS_PER_SECOND / ((int64_t)i2s_frame_bytes(d) * d->rate);
}

static void i2s_flush(ESP32S3I2SState *s)
{
    ESP32S3I2SDir *d = &s->tx;
    bool silent = true;

    for (guint i = 0; silent && i < d->out->len; i++) {
        silent = d->out->data[i] == 0;
    }
    if (!silent) {
        domiot_bridge_i2s(s->port, d->since, d->rate, d->bits, d->channels,
                          d->out->data, d->out->len);
    }
    g_byte_array_set_size(d->out, 0);
}

/* The next microphone sample, at the firmware's rate */
static int16_t i2s_mic_sample(ESP32S3I2SState *s, int rate)
{
    size_t i = (size_t)s->in_pos;
    int16_t v;

    if (i >= s->in->len) {
        g_array_set_size(s->in, 0);
        s->in_pos = 0;
        return 0;
    }
    v = g_array_index(s->in, int16_t, i);
    s->in_pos += (double)s->in_rate / rate;
    if (i > 16384) {
        g_array_remove_range(s->in, 0, i);
        s->in_pos -= i;
    }
    return v;
}

static void i2s_put_sample(uint8_t *p, int bits, int16_t v)
{
    if (bits <= 8) {
        p[0] = (uint8_t)(v >> 8);
    } else if (bits <= 16) {
        stw_le_p(p, v);
    } else if (bits <= 24) {
        const int32_t w = (int32_t)v << 8;

        p[0] = w;
        p[1] = w >> 8;
        p[2] = w >> 16;
    } else {
        stl_le_p(p, (uint32_t)((int32_t)v << 16));
    }
}

static void i2s_tick(ESP32S3I2SState *s, bool tx)
{
    ESP32S3I2SDir *d = tx ? &s->tx : &s->rx;
    const int dir = tx ? ESP_GDMA_OUT_IDX : ESP_GDMA_IN_IDX;
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t wait = I2S_IDLE_NS;
    uint8_t buf[I2S_MAX_DESC];
    uint32_t chan;
    int size;

    if (!d->running) {
        return;
    }
    if (s->gdma && esp_gdma_find_periph(s->gdma, GDMA_I2S0 + s->port, dir, &chan) &&
        (size = esp_gdma_stream_size(s->gdma, dir, chan)) >= 0) {
        if (tx) {
            const int n = esp_gdma_stream_out(s->gdma, chan, buf, sizeof(buf));

            if (n > 0) {
                d->moved++;
                for (int i = 0; i < n; i++) {
                    if (buf[i]) {
                        d->loud++;
                        break;
                    }
                }
                if (!s->tx.out->len) {
                    s->tx.since = now;
                }
                g_byte_array_append(s->tx.out, buf, n);
                wait = i2s_duration_ns(d, n);
                if (i2s_duration_ns(d, s->tx.out->len) >= I2S_CHUNK_NS) {
                    i2s_flush(s);
                }
            }
        } else if (size > 0) {
            const int step = (d->bits + 7) / 8;
            const int frames = MIN(size, (int)sizeof(buf)) / i2s_frame_bytes(d);
            const int n = frames * i2s_frame_bytes(d);

            for (int f = 0; f < frames; f++) {
                const int16_t v = i2s_mic_sample(s, d->rate);

                for (int c = 0; c < d->channels; c++) {
                    i2s_put_sample(buf + (f * d->channels + c) * step, d->bits, v);
                }
            }
            if (esp_gdma_stream_in(s->gdma, chan, buf, n) > 0) {
                wait = i2s_duration_ns(d, n);
            }
        }
    }
    timer_mod(d->timer, now + MAX(wait, 1000));
}

static void i2s_tx_tick(void *opaque)
{
    i2s_tick(opaque, true);
}

static void i2s_rx_tick(void *opaque)
{
    i2s_tick(opaque, false);
}

static void i2s_start_stop(ESP32S3I2SState *s, bool tx, bool start)
{
    ESP32S3I2SDir *d = tx ? &s->tx : &s->rx;

    if (start == d->running) {
        return;
    }
    if (tx) {
        i2s_flush(s);
    }
    d->running = start;
    if (start) {
        i2s_config(s, tx, d);
        if (getenv("DOMIOT_I2S_TRACE")) {
            uint32_t chan = 99;
            const int dir = tx ? ESP_GDMA_OUT_IDX : ESP_GDMA_IN_IDX;
            const bool ok = s->gdma && esp_gdma_find_periph(s->gdma, GDMA_I2S0 + s->port, dir, &chan);

            fprintf(stderr, "domiot i2s%u: %s starts, %d Hz %d bits %d ch, gdma %s ch%u size %d\n",
                    s->port, tx ? "tx" : "rx", d->rate, d->bits, d->channels,
                    ok ? "found" : "none", chan,
                    ok ? esp_gdma_stream_size(s->gdma, dir, chan) : -2);
        }
        timer_mod(d->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + i2s_duration_ns(d, 0) + 1000);
    } else {
        timer_del(d->timer);
        if (getenv("DOMIOT_I2S_TRACE")) {
            uint32_t chan = 99;
            const int dir = tx ? ESP_GDMA_OUT_IDX : ESP_GDMA_IN_IDX;
            const DmaIntState *st = NULL;

            if (s->gdma && esp_gdma_find_periph(s->gdma, GDMA_I2S0 + s->port, dir, &chan)) {
                st = &s->gdma->ch_conf[dir][chan].int_state;
            }
            fprintf(stderr, "domiot i2s%u: %s stops after %u descriptors (%u not silent), "
                    "gdma ch%u raw 0x%x ena 0x%x conf0 0x%x conf1 0x%x\n",
                    s->port, tx ? "tx" : "rx", d->moved, d->loud, chan,
                    st ? st->raw : 0, st ? st->ena : 0,
                    st ? s->gdma->ch_conf[dir][chan].conf0 : 0,
                    st ? s->gdma->ch_conf[dir][chan].conf1 : 0);
        }
        d->moved = d->loud = 0;
    }
}

static uint64_t esp32s3_i2s_read(void *opaque, hwaddr addr, unsigned int size)
{
    ESP32S3I2SState *s = ESP32S3_I2S(opaque);

    switch (addr) {
    case R_INT_ST:
        return s->regs[R_INT_RAW / 4] & s->regs[R_INT_ENA / 4];
    case R_INT_CLR:
        return 0;
    case R_STATE:
        return s->tx.running ? 0 : 1;   /* TX idle */
    case R_DATE:
        return I2S_DATE;
    default:
        return addr < ESP32S3_I2S_REGS ? s->regs[addr / 4] : 0;
    }
}

static void esp32s3_i2s_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    ESP32S3I2SState *s = ESP32S3_I2S(opaque);

    if (addr >= ESP32S3_I2S_REGS) {
        return;
    }
    switch (addr) {
    case R_INT_CLR:
        s->regs[R_INT_RAW / 4] &= ~value;
        return;
    case R_INT_RAW:
    case R_INT_ST:
    case R_STATE:
    case R_DATE:
        return;
    case R_TX_CONF:
    case R_RX_CONF:
        /* The driver waits for UPDATE to clear: the new settings apply at once */
        s->regs[addr / 4] = value & ~CONF_UPDATE;
        if (value & CONF_UPDATE) {
            ESP32S3I2SDir *d = addr == R_TX_CONF ? &s->tx : &s->rx;

            if (d->running) {
                if (addr == R_TX_CONF) {
                    i2s_flush(s);
                }
                i2s_config(s, addr == R_TX_CONF, d);
            }
        }
        i2s_start_stop(s, addr == R_TX_CONF, value & CONF_START);
        return;
    default:
        s->regs[addr / 4] = value;
    }
}

static const MemoryRegionOps esp32s3_i2s_ops = {
    .read = esp32s3_i2s_read,
    .write = esp32s3_i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* "i2s_in" from domIOT: samples for a port's microphone */
static void esp32s3_i2s_in(int port, int rate, const int16_t *samples, size_t n, Error **errp)
{
    ESP32S3I2SState *s = port >= 0 && port < ARRAY_SIZE(i2s_ports) ? i2s_ports[port] : NULL;

    if (!s) {
        error_setg(errp, "no I2S port %d", port);
        return;
    }
    if (s->in->len - (size_t)s->in_pos + n > I2S_MAX_QUEUE) {
        error_setg(errp, "I2S %d: over 10 minutes of microphone audio queued", port);
        return;
    }
    if (s->in->len && rate != s->in_rate) {
        /* Another rate: what is queued plays first, at its own rate, then this */
        error_setg(errp, "I2S %d: samples at %d Hz queued, wait before sending %d Hz",
                   port, s->in_rate, rate);
        return;
    }
    s->in_rate = rate;
    g_array_append_vals(s->in, samples, n);
}

static void esp32s3_i2s_reset_hold(Object *obj, ResetType type)
{
    ESP32S3I2SState *s = ESP32S3_I2S(obj);

    i2s_start_stop(s, true, false);
    i2s_start_stop(s, false, false);
    memset(s->regs, 0, sizeof(s->regs));
    g_byte_array_set_size(s->tx.out, 0);
    g_array_set_size(s->in, 0);
    s->in_pos = 0;
}

static void esp32s3_i2s_realize(DeviceState *dev, Error **errp)
{
    ESP32S3I2SState *s = ESP32S3_I2S(dev);

    if (s->port >= ARRAY_SIZE(i2s_ports)) {
        error_setg(errp, "I2S port %u: the ESP32-S3 has ports 0 and 1", s->port);
        return;
    }
    i2s_ports[s->port] = s;
    domiot_bridge_set_i2s_handler(esp32s3_i2s_in);
}

static void esp32s3_i2s_init(Object *obj)
{
    ESP32S3I2SState *s = ESP32S3_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &esp32s3_i2s_ops, s, TYPE_ESP32S3_I2S,
                          ESP32S3_I2S_IO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->tx.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_tx_tick, s);
    s->rx.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_rx_tick, s);
    s->tx.out = g_byte_array_new();
    s->in = g_array_new(false, false, sizeof(int16_t));
    s->in_rate = 16000;
    s->tx.rate = s->rx.rate = 16000;
    s->tx.bits = s->rx.bits = 16;
    s->tx.channels = s->rx.channels = 1;
}

static Property esp32s3_i2s_properties[] = {
    DEFINE_PROP_UINT32("port", ESP32S3I2SState, port, 0),
    DEFINE_PROP_LINK("gdma", ESP32S3I2SState, gdma, TYPE_ESP_GDMA, ESPGdmaState *),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32s3_i2s_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = esp32s3_i2s_realize;
    rc->phases.hold = esp32s3_i2s_reset_hold;
    device_class_set_props(dc, esp32s3_i2s_properties);
}

static const TypeInfo esp32s3_i2s_info = {
    .name = TYPE_ESP32S3_I2S,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32S3I2SState),
    .instance_init = esp32s3_i2s_init,
    .class_init = esp32s3_i2s_class_init,
};

static void esp32s3_i2s_register_types(void)
{
    type_register_static(&esp32s3_i2s_info);
}

type_init(esp32s3_i2s_register_types)
