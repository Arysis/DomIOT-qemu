/*
 * ESP32-C3 RMT, transmit channels (domIOT).
 *
 * A transmission reads the channel's symbols from the RMT RAM (level and
 * duration, twice per word) and takes their time on the virtual clock: the
 * threshold events of the ping-pong mode come when that many symbols have gone
 * out, so the driver's interrupt refills the RAM as on the chip. A symbol with
 * a zero duration ends it. The whole transmission then goes to the bridge.
 *
 * The receive channels record pulses domIOT sends for their GPIO
 * (esp32c3_rmt_input), on the virtual clock: a symbol per two levels in the
 * channel's RAM, the threshold event every RX_LIM symbols (the driver's
 * ping-pong), and the end of a frame when the line stays idle longer than the
 * channel's idle threshold, with a zero duration after its last level. A frame
 * that starts while the channel does not receive is lost, as on the chip.
 *
 * Not modelled: the carrier (and its demodulation), the input filter, loop
 * counts.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/misc/esp32c3_rmt.h"
#include "hw/misc/domiot_bridge.h"

#define R_TX_CONF(ch)   ((0x10 + 4 * (ch)) / 4)
#define R_INT_RAW       (0x38 / 4)
#define R_INT_ST        (0x3c / 4)
#define R_INT_ENA       (0x40 / 4)
#define R_INT_CLR       (0x44 / 4)
#define R_TX_LIM(ch)    ((0x58 + 4 * (ch)) / 4)
#define R_RX_CONF0(r)   ((0x18 + 8 * (r)) / 4)
#define R_RX_CONF1(r)   ((0x1c + 8 * (r)) / 4)
#define R_RX_STATUS(r)  ((0x30 + 4 * (r)) / 4)
#define R_RX_LIM(r)     ((0x60 + 4 * (r)) / 4)
#define R_SYS_CONF      (0x68 / 4)
#define R_DATE          (0x74 / 4)

#define TX_START        (1u << 0)
#define TX_MEM_RD_RST   (1u << 1)
#define TX_WRAP         (1u << 4)
#define TX_STOP         (1u << 7)
#define INT_TX_END(ch)  (1u << (ch))
#define INT_TX_THR(ch)  (1u << (8 + (ch)))
#define RX_EN           (1u << 0)
#define RX_MEM_WR_RST   (1u << 1)
#define RX_MEM_WRAP     (1u << 13)
#define INT_RX_END(r)   (1u << (2 + (r)))
#define INT_RX_ERR(r)   (1u << (6 + (r)))
#define INT_RX_THR(r)   (1u << (10 + (r)))

static void esp32c3_rmt_irq(Esp32C3RmtState *s)
{
    qemu_set_irq(s->irq, (s->regs[R_INT_RAW] & s->regs[R_INT_ENA]) != 0);
}

/* Nanoseconds per tick of a channel */
static double esp32c3_rmt_div_ns(Esp32C3RmtState *s, uint32_t div)
{
    uint32_t sys = s->regs[R_SYS_CONF];
    uint32_t sclk_div = ((sys >> 4) & 0xff) + 1;
    double sclk_hz;

    switch ((sys >> 24) & 3) {
    case 2:
        sclk_hz = 17.5e6;       /* RC_FAST */
        break;
    case 3:
        sclk_hz = 40e6;         /* XTAL */
        break;
    default:
        sclk_hz = 80e6;         /* APB */
        break;
    }
    return 1e9 * sclk_div * (div ? div : 256) / sclk_hz;
}

static double esp32c3_rmt_tick_ns(Esp32C3RmtState *s, int ch)
{
    return esp32c3_rmt_div_ns(s, (s->regs[R_TX_CONF(ch)] >> 8) & 0xff);
}

static int esp32c3_rmt_blocks(Esp32C3RmtState *s, int ch)
{
    int size = (s->regs[R_TX_CONF(ch)] >> 16) & 7;

    return MAX(1, MIN(size, ESP32C3_RMT_CHANNELS - ch));
}

static void esp32c3_rmt_done(Esp32C3RmtState *s, int ch)
{
    Esp32C3RmtTx *tx = &s->tx[ch];
    uint64_t gpios = s->gpios ? s->gpios(ch) : 0;

    tx->busy = false;
    s->regs[R_INT_RAW] |= INT_TX_END(ch);
    esp32c3_rmt_irq(s);
    domiot_bridge_rmt(ch, gpios, esp32c3_rmt_tick_ns(s, ch),
                      (const uint32_t *)tx->symbols->data, tx->symbols->len);
}

/*
 * Send symbols until the next event (a threshold, the end); come back when
 * they have gone out on the virtual clock.
 */
static void esp32c3_rmt_step(Esp32C3RmtState *s, int ch)
{
    Esp32C3RmtTx *tx = &s->tx[ch];
    int first = ch * ESP32C3_RMT_BLOCK_WORDS;
    int words = esp32c3_rmt_blocks(s, ch) * ESP32C3_RMT_BLOCK_WORDS;
    uint32_t lim = s->regs[R_TX_LIM(ch)] & 0x1ff;
    bool wrap = s->regs[R_TX_CONF(ch)] & TX_WRAP;
    uint64_t ticks = 0;
    bool end = false;

    while (!end) {
        uint32_t word = s->ram[tx->pos];
        uint32_t d0 = word & 0x7fff, d1 = (word >> 16) & 0x7fff;

        g_array_append_val(tx->symbols, word);
        ticks += d0 + d1;
        tx->sent++;
        if (++tx->pos >= first + words) {
            if (!wrap) {
                end = true;     /* the RAM ran out: the end, as on the chip */
            }
            tx->pos = first;
        }
        if (d0 == 0 || d1 == 0 || tx->symbols->len > 65536) {
            end = true;
        } else if (wrap && lim && tx->sent >= lim) {
            tx->sent = 0;
            break;              /* a threshold event when these are out */
        }
    }
    tx->busy = true;
    timer_mod(tx->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (int64_t)(ticks * esp32c3_rmt_tick_ns(s, ch)) + 1);
    if (end) {
        tx->sent = -1;          /* the timer ends it */
    }
}

static void esp32c3_rmt_timer0(void *opaque)
{
    Esp32C3RmtState *s = opaque;
    int ch = 0;

    if (s->tx[ch].sent < 0) {
        esp32c3_rmt_done(s, ch);
        return;
    }
    s->regs[R_INT_RAW] |= INT_TX_THR(ch);
    esp32c3_rmt_irq(s);
    esp32c3_rmt_step(s, ch);
}

static void esp32c3_rmt_timer1(void *opaque)
{
    Esp32C3RmtState *s = opaque;
    int ch = 1;

    if (s->tx[ch].sent < 0) {
        esp32c3_rmt_done(s, ch);
        return;
    }
    s->regs[R_INT_RAW] |= INT_TX_THR(ch);
    esp32c3_rmt_irq(s);
    esp32c3_rmt_step(s, ch);
}

static void esp32c3_rmt_start(Esp32C3RmtState *s, int ch)
{
    Esp32C3RmtTx *tx = &s->tx[ch];

    timer_del(tx->timer);
    g_array_set_size(tx->symbols, 0);
    tx->sent = 0;
    esp32c3_rmt_step(s, ch);
}


/* --- Receive channels ---------------------------------------------------- */

static int esp32c3_rmt_rx_first(int r)
{
    return (ESP32C3_RMT_TX_CHANNELS + r) * ESP32C3_RMT_BLOCK_WORDS;
}

static int esp32c3_rmt_rx_words(Esp32C3RmtState *s, int r)
{
    int size = (s->regs[R_RX_CONF0(r)] >> 23) & 7;
    int ch = ESP32C3_RMT_TX_CHANNELS + r;

    return MAX(1, MIN(size, ESP32C3_RMT_CHANNELS - ch)) * ESP32C3_RMT_BLOCK_WORDS;
}

static void esp32c3_rmt_rx_status(Esp32C3RmtState *s, int r)
{
    s->regs[R_RX_STATUS(r)] = (s->regs[R_RX_STATUS(r)] & ~0x1ffu) | (s->rx[r].pos & 0x1ff);
}

/* A symbol into the channel's RAM: RX_FULL (no wrap), RX_OK or RX_THR */
enum { RX_FULL, RX_OK, RX_THR };

static int esp32c3_rmt_rx_put(Esp32C3RmtState *s, int r, uint32_t word)
{
    Esp32C3RmtRx *rx = &s->rx[r];
    int first = esp32c3_rmt_rx_first(r);
    uint32_t lim = s->regs[R_RX_LIM(r)] & 0x1ff;

    if (rx->pos >= first + esp32c3_rmt_rx_words(s, r)) {
        if (!(s->regs[R_RX_CONF1(r)] & RX_MEM_WRAP)) {
            s->regs[R_INT_RAW] |= INT_RX_ERR(r);
            return RX_FULL;
        }
        rx->pos = first;
    }
    s->ram[rx->pos++] = word;
    esp32c3_rmt_rx_status(s, r);
    if ((s->regs[R_RX_CONF1(r)] & RX_MEM_WRAP) && lim && ++rx->since_thr >= lim) {
        rx->since_thr = 0;
        return RX_THR;          /* the caller raises it when it is due */
    }
    return RX_OK;
}

static uint32_t esp32c3_rmt_half(int level, uint64_t ticks)
{
    return (level ? 0x8000u : 0) | MIN(ticks, 0x7fffu);
}

/*
 * Record from the current pulse on: the pulses of a frame as symbols, a
 * threshold's worth at a time, up to the idle gap that ends it. The event (the
 * threshold, the end) comes when those pulses are over on the virtual clock,
 * so that the driver copies them out before the next ones.
 */
static void esp32c3_rmt_rx_step(Esp32C3RmtState *s, int r)
{
    Esp32C3RmtRx *rx = &s->rx[r];
    Esp32C3RmtPulse *p = (Esp32C3RmtPulse *)rx->pulses->data;
    guint n = rx->pulses->len;
    double tick = esp32c3_rmt_div_ns(s, s->regs[R_RX_CONF0(r)] & 0xff);
    uint64_t idle_ns = (uint64_t)(((s->regs[R_RX_CONF0(r)] >> 8) & 0x7fff) * tick);
    int64_t t = rx->at;
    uint32_t half = 0;
    bool have_half = false;

    if (!rx->in_frame) {
        /* Skip idle gaps, and what comes while the channel does not record */
        bool on = s->regs[R_RX_CONF1(r)] & RX_EN;

        while (rx->next < n && (!on || p[rx->next].ns >= idle_ns)) {
            t += p[rx->next].ns;
            rx->next++;
        }
        if (rx->next >= n) {
            g_array_set_size(rx->pulses, 0);
            rx->next = 0;
            return;
        }
        rx->at = t;
        if (t > qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)) {
            timer_mod(rx->timer, t);    /* the frame starts then */
            return;
        }
        rx->in_frame = true;
    }
    while (rx->next < n && p[rx->next].ns < idle_ns) {
        uint32_t h = esp32c3_rmt_half(p[rx->next].level, (uint64_t)(p[rx->next].ns / tick));
        int put;

        t += p[rx->next].ns;
        rx->next++;
        if (!have_half) {
            half = h;
            have_half = true;
            continue;
        }
        have_half = false;
        put = esp32c3_rmt_rx_put(s, r, half | h << 16);
        if (put == RX_FULL) {
            break;
        }
        if (put == RX_THR) {
            rx->pending = INT_RX_THR(r);
            rx->at = t;
            timer_mod(rx->timer, t);
            return;
        }
    }
    /* The end: a zero duration after the last level */
    {
        int idle_level = rx->next < n ? p[rx->next].level : !p[rx->next - 1].level;
        uint32_t end = esp32c3_rmt_half(idle_level, 0);

        esp32c3_rmt_rx_put(s, r, have_half ? (half | end << 16) : end);
    }
    rx->pending = INT_RX_END(r);
    rx->at = t;
    timer_mod(rx->timer, t);
}

/* The time of a pending event: raise it, then go on recording */
static void esp32c3_rmt_rx_timer(Esp32C3RmtState *s, int r)
{
    Esp32C3RmtRx *rx = &s->rx[r];
    uint32_t pending = rx->pending;

    rx->pending = 0;
    if (pending & INT_RX_END(r)) {
        s->regs[R_RX_CONF1(r)] &= ~RX_EN;   /* the driver starts it again */
        rx->since_thr = 0;
        rx->in_frame = false;
    }
    if (pending) {
        s->regs[R_INT_RAW] |= pending;
        esp32c3_rmt_irq(s);
    }
    esp32c3_rmt_rx_step(s, r);
}

static void esp32c3_rmt_rx_timer0(void *opaque)
{
    esp32c3_rmt_rx_timer(opaque, 0);
}

static void esp32c3_rmt_rx_timer1(void *opaque)
{
    esp32c3_rmt_rx_timer(opaque, 1);
}

bool esp32c3_rmt_input(Esp32C3RmtState *s, int gpio, const int64_t *pulses, size_t n)
{
    bool any = false;

    for (int r = 0; r < ESP32C3_RMT_RX_CHANNELS; r++) {
        Esp32C3RmtRx *rx = &s->rx[r];
        bool inverted = false;

        if (!s->rx_gpio || s->rx_gpio(r, &inverted) != gpio) {
            continue;
        }
        any = true;
        timer_del(rx->timer);
        g_array_set_size(rx->pulses, 0);
        rx->next = 0;
        rx->pending = 0;
        rx->in_frame = false;
        rx->at = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        for (size_t i = 0; i < n; i++) {
            Esp32C3RmtPulse p = { (pulses[i] > 0) ^ inverted,
                                  pulses[i] > 0 ? pulses[i] : -pulses[i] };

            g_array_append_val(rx->pulses, p);
        }
        esp32c3_rmt_rx_step(s, r);
    }
    return any;
}

static uint64_t esp32c3_rmt_read(void *opaque, hwaddr addr, unsigned size)
{
    Esp32C3RmtState *s = ESP32C3_RMT(opaque);

    if (addr >= ESP32C3_RMT_RAM_OFFSET) {
        hwaddr i = (addr - ESP32C3_RMT_RAM_OFFSET) / 4;

        return i < ARRAY_SIZE(s->ram) ? s->ram[i] : 0;
    }
    if (addr >= ESP32C3_RMT_REGS) {
        return 0;
    }
    switch (addr / 4) {
    case R_INT_ST:
        return s->regs[R_INT_RAW] & s->regs[R_INT_ENA];
    case R_DATE:
        return 0x2006231;
    default:
        return s->regs[addr / 4];
    }
}

static void esp32c3_rmt_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Esp32C3RmtState *s = ESP32C3_RMT(opaque);
    int r = addr / 4;

    if (addr >= ESP32C3_RMT_RAM_OFFSET) {
        hwaddr i = (addr - ESP32C3_RMT_RAM_OFFSET) / 4;

        if (i < ARRAY_SIZE(s->ram)) {
            s->ram[i] = value;
        }
        return;
    }
    if (addr >= ESP32C3_RMT_REGS) {
        return;
    }
    switch (r) {
    case R_TX_CONF(0):
    case R_TX_CONF(1): {
        int ch = r - R_TX_CONF(0);

        s->regs[r] = value & ~(TX_START | TX_MEM_RD_RST | TX_STOP);
        if (value & TX_MEM_RD_RST) {
            s->tx[ch].pos = ch * ESP32C3_RMT_BLOCK_WORDS;
        }
        if (value & TX_STOP) {
            timer_del(s->tx[ch].timer);
            s->tx[ch].busy = false;
        }
        if (value & TX_START) {
            esp32c3_rmt_start(s, ch);
        }
        break;
    }
    case R_RX_CONF1(0):
    case R_RX_CONF1(1): {
        int rc = (r - R_RX_CONF1(0)) / 2;

        s->regs[r] = value & ~RX_MEM_WR_RST;
        if (value & RX_MEM_WR_RST) {
            s->rx[rc].pos = esp32c3_rmt_rx_first(rc);
            s->rx[rc].since_thr = 0;
            esp32c3_rmt_rx_status(s, rc);
        }
        break;
    }
    case R_RX_STATUS(0):
    case R_RX_STATUS(1):
        break;
    case R_INT_CLR:
        s->regs[R_INT_RAW] &= ~value;
        esp32c3_rmt_irq(s);
        break;
    case R_INT_ENA:
        s->regs[r] = value;
        esp32c3_rmt_irq(s);
        break;
    case R_INT_RAW:
    case R_INT_ST:
    case R_DATE:
        break;
    default:
        s->regs[r] = value;
        break;
    }
}

static const MemoryRegionOps esp32c3_rmt_ops = {
    .read = esp32c3_rmt_read,
    .write = esp32c3_rmt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void esp32c3_rmt_reset(DeviceState *dev)
{
    Esp32C3RmtState *s = ESP32C3_RMT(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int ch = 0; ch < ESP32C3_RMT_TX_CHANNELS; ch++) {
        timer_del(s->tx[ch].timer);
        s->tx[ch].busy = false;
        s->tx[ch].pos = ch * ESP32C3_RMT_BLOCK_WORDS;
        s->regs[R_TX_CONF(ch)] = (1u << 16) | (2u << 8);  /* one block, div 2 */
    }
    for (int r = 0; r < ESP32C3_RMT_RX_CHANNELS; r++) {
        timer_del(s->rx[r].timer);
        g_array_set_size(s->rx[r].pulses, 0);
        s->rx[r].next = 0;
        s->rx[r].pending = 0;
        s->rx[r].in_frame = false;
        s->rx[r].pos = esp32c3_rmt_rx_first(r);
        s->rx[r].since_thr = 0;
        s->regs[R_RX_CONF0(r)] = (1u << 23) | (0x7fffu << 8) | 2;  /* one block */
        s->regs[R_RX_CONF1(r)] = 1u << 3;                         /* owner: RX */
        esp32c3_rmt_rx_status(s, r);
    }
    qemu_set_irq(s->irq, 0);
}

static void esp32c3_rmt_init(Object *obj)
{
    Esp32C3RmtState *s = ESP32C3_RMT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    QEMUTimerCB *cbs[ESP32C3_RMT_TX_CHANNELS] = { esp32c3_rmt_timer0, esp32c3_rmt_timer1 };

    memory_region_init_io(&s->iomem, obj, &esp32c3_rmt_ops, s, TYPE_ESP32C3_RMT, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    for (int ch = 0; ch < ESP32C3_RMT_TX_CHANNELS; ch++) {
        s->tx[ch].symbols = g_array_new(false, false, sizeof(uint32_t));
        s->tx[ch].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cbs[ch], s);
    }
    QEMUTimerCB *rx_cbs[ESP32C3_RMT_RX_CHANNELS] = { esp32c3_rmt_rx_timer0,
                                                      esp32c3_rmt_rx_timer1 };
    for (int r = 0; r < ESP32C3_RMT_RX_CHANNELS; r++) {
        s->rx[r].pulses = g_array_new(false, false, sizeof(Esp32C3RmtPulse));
        s->rx[r].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rx_cbs[r], s);
    }
}

static void esp32c3_rmt_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, esp32c3_rmt_reset);
}

static const TypeInfo esp32c3_rmt_info = {
    .name = TYPE_ESP32C3_RMT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32C3RmtState),
    .instance_init = esp32c3_rmt_init,
    .class_init = esp32c3_rmt_class_init,
};

static void esp32c3_rmt_register_types(void)
{
    type_register_static(&esp32c3_rmt_info);
}

type_init(esp32c3_rmt_register_types)
