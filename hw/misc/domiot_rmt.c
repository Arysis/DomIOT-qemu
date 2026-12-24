/*
 * RMT of the ESP32-C3, the ESP32-S3 and the classic ESP32 (domIOT).
 *
 * A transmission reads the channel's symbols from the RMT RAM (level and
 * duration, twice per word) and takes their time on the virtual clock: the
 * threshold events of the ping-pong mode come when that many symbols have gone
 * out, so the driver's interrupt refills the RAM as on the chip. A symbol with
 * a zero duration ends it. The whole transmission then goes to the bridge.
 *
 * The receive channels record pulses domIOT sends for their GPIO
 * (domiot_rmt_input), on the virtual clock: a symbol per two levels in the
 * channel's RAM, the threshold event every RX_LIM symbols (the driver's
 * ping-pong), and the end of a frame when the line stays idle longer than the
 * channel's idle threshold, with a zero duration after its last level. A frame
 * that starts while the channel does not receive is lost, as on the chip.
 *
 * The three chips share all this; DomiotRmtChip holds their register maps
 * (soc/rmt_reg.h of ESP-IDF). The classic ESP32 has eight channels that send or
 * receive, a clock per channel, one wrap bit for all and no ping-pong when it
 * receives.
 *
 * Not modelled: the carrier (and its demodulation), the input filter, loop
 * counts, the GDMA of the ESP32-S3's channels 3 and 7.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/misc/domiot_rmt.h"
#include "hw/misc/domiot_bridge.h"

#define TX_START        (1u << 0)
#define TX_MEM_RD_RST   (1u << 1)
#define TX_WRAP         (1u << 4)
#define TX_STOP         (1u << 7)
#define TX_DMA          (1u << 25)
#define RX_EN           (1u << 0)
#define RX_MEM_WR_RST   (1u << 1)
#define RX_MEM_WRAP     (1u << 13)

/* The classic ESP32's CONF1, which holds both directions' bits */
#define CLASSIC_RX_EN      (1u << 1)
#define CLASSIC_MEM_WR_RST (1u << 2)
#define CLASSIC_MEM_RD_RST (1u << 3)
#define CLASSIC_REF_APB    (1u << 17)
#define CLASSIC_APB_CONF   (0xf0 / 4)
#define CLASSIC_WRAP       (1u << 1)

static const DomiotRmtChip esp32c3_rmt_chip = {
    .blocks = 4, .block_words = 48, .tx_channels = 2, .rx_channels = 2, .rx_first = 2,
    .ram = 0x400,
    .tx_conf = 0x10, .tx_conf_step = 4,
    .rx_conf0 = 0x18, .rx_conf1 = 0x1c, .rx_conf_step = 8, .rx_status = 0x30,
    .int_raw = 0x38, .tx_lim = 0x58, .rx_lim = 0x60, .sys_conf = 0x68,
    .date = 0x74, .date_value = 0x2006231,
    .mem_size_mask = 7, .rx_mem_size_shift = 23,
    .rx_end = 2, .rx_err = 6, .rx_thr = 10,
};

static const DomiotRmtChip esp32s3_rmt_chip = {
    .blocks = 8, .block_words = 48, .tx_channels = 4, .rx_channels = 4, .rx_first = 4,
    .ram = 0x800,
    .tx_conf = 0x20, .tx_conf_step = 4,
    .rx_conf0 = 0x30, .rx_conf1 = 0x34, .rx_conf_step = 8, .rx_status = 0x60,
    .int_raw = 0x70, .tx_lim = 0xa0, .rx_lim = 0xb0, .sys_conf = 0xc0,
    .date = 0xcc, .date_value = 0x2101181,
    .mem_size_mask = 15, .rx_mem_size_shift = 24,
    .rx_end = 16, .rx_err = 20, .rx_thr = 24,
};

static const DomiotRmtChip esp32_rmt_chip = {
    .blocks = 8, .block_words = 64, .tx_channels = 8, .rx_channels = 8, .rx_first = 0,
    .ram = 0x800,
    .tx_conf = 0x24, .tx_conf_step = 8,         /* CONF1; CONF0 is shared */
    .rx_conf0 = 0x20, .rx_conf1 = 0x24, .rx_conf_step = 8, .rx_status = 0x60,
    .int_raw = 0xa0, .tx_lim = 0xd0,
    .date = 0xfc, .date_value = 0x16022600,
    .mem_size_mask = 15, .rx_mem_size_shift = 24,
    .classic = true,
};

#define CHIP(s)          (DOMIOT_RMT_GET_CLASS(s)->chip)
#define R_TX_CONF(ch)    ((c->tx_conf + c->tx_conf_step * (ch)) / 4)
#define R_RX_CONF0(r)    ((c->rx_conf0 + c->rx_conf_step * (r)) / 4)
#define R_RX_CONF1(r)    ((c->rx_conf1 + c->rx_conf_step * (r)) / 4)
#define R_RX_STATUS(r)   ((c->rx_status + 4 * (r)) / 4)
#define R_TX_LIM(ch)     ((c->tx_lim + 4 * (ch)) / 4)
#define R_RX_LIM(r)      ((c->rx_lim + 4 * (r)) / 4)
#define R_INT_RAW        (c->int_raw / 4)
#define R_INT_ST         (R_INT_RAW + 1)
#define R_INT_ENA        (R_INT_RAW + 2)
#define R_INT_CLR        (R_INT_RAW + 3)
#define INT_TX_END(ch)   (1u << (c->classic ? 3 * (ch) : (ch)))
#define INT_TX_THR(ch)   (1u << ((c->classic ? 24 : 8) + (ch)))
#define INT_RX_END(r)    (1u << (c->classic ? 3 * (r) + 1 : c->rx_end + (r)))
#define INT_RX_ERR(r)    (1u << (c->classic ? 3 * (r) + 2 : c->rx_err + (r)))
#define INT_RX_THR(r)    (1u << (c->rx_thr + (r)))      /* not on the classic ESP32 */

static void domiot_rmt_irq(DomiotRmtState *s)
{
    const DomiotRmtChip *c = CHIP(s);

    qemu_set_irq(s->irq, (s->regs[R_INT_RAW] & s->regs[R_INT_ENA]) != 0);
}

/* Nanoseconds per tick of a channel whose divider is @div */
static double domiot_rmt_div_ns(DomiotRmtState *s, int block, uint32_t div)
{
    const DomiotRmtChip *c = CHIP(s);
    uint32_t sclk_div = 1;
    double sclk_hz;

    if (c->classic) {
        /* APB, or the 1 MHz REF_TICK */
        sclk_hz = s->regs[R_TX_CONF(block)] & CLASSIC_REF_APB ? 80e6 : 1e6;
    } else {
        uint32_t sys = s->regs[c->sys_conf / 4];

        sclk_div = ((sys >> 4) & 0xff) + 1;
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
    }
    return 1e9 * sclk_div * (div ? div : 256) / sclk_hz;
}

static double domiot_rmt_tick_ns(DomiotRmtState *s, int ch)
{
    const DomiotRmtChip *c = CHIP(s);
    uint32_t div = c->classic ? s->regs[R_RX_CONF0(ch)] : s->regs[R_TX_CONF(ch)] >> 8;

    return domiot_rmt_div_ns(s, ch, div & 0xff);
}

static int domiot_rmt_blocks(DomiotRmtState *s, int ch)
{
    const DomiotRmtChip *c = CHIP(s);
    uint32_t size = c->classic ? s->regs[R_RX_CONF0(ch)] >> 24 : s->regs[R_TX_CONF(ch)] >> 16;

    return MAX(1, MIN(size & c->mem_size_mask, c->blocks - ch));
}

static bool domiot_rmt_wraps(DomiotRmtState *s, int ch)
{
    const DomiotRmtChip *c = CHIP(s);

    return c->classic ? s->regs[CLASSIC_APB_CONF] & CLASSIC_WRAP
                      : s->regs[R_TX_CONF(ch)] & TX_WRAP;
}

static void domiot_rmt_done(DomiotRmtState *s, int ch)
{
    const DomiotRmtChip *c = CHIP(s);
    DomiotRmtTx *tx = &s->tx[ch];
    uint64_t gpios = s->gpios ? s->gpios(ch) : 0;

    tx->busy = false;
    if (c->classic) {
        s->regs[R_TX_CONF(ch)] &= ~TX_START;
    }
    s->regs[R_INT_RAW] |= INT_TX_END(ch);
    domiot_rmt_irq(s);
    domiot_bridge_rmt(ch, gpios, domiot_rmt_tick_ns(s, ch),
                      (const uint32_t *)tx->symbols->data, tx->symbols->len);
}

/*
 * Send symbols until the next event (a threshold, the end); come back when
 * they have gone out on the virtual clock.
 */
static void domiot_rmt_step(DomiotRmtState *s, int ch)
{
    const DomiotRmtChip *c = CHIP(s);
    DomiotRmtTx *tx = &s->tx[ch];
    int first = ch * c->block_words;
    int words = domiot_rmt_blocks(s, ch) * c->block_words;
    uint32_t lim = s->regs[R_TX_LIM(ch)] & 0x1ff;
    bool wrap = domiot_rmt_wraps(s, ch);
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
              (int64_t)(ticks * domiot_rmt_tick_ns(s, ch)) + 1);
    if (end) {
        tx->sent = -1;          /* the timer ends it */
    }
}

static void domiot_rmt_tx_timer(void *opaque)
{
    DomiotRmtTx *tx = opaque;
    DomiotRmtState *s = tx->rmt;
    const DomiotRmtChip *c = CHIP(s);

    if (tx->sent < 0) {
        domiot_rmt_done(s, tx->ch);
        return;
    }
    s->regs[R_INT_RAW] |= INT_TX_THR(tx->ch);
    domiot_rmt_irq(s);
    domiot_rmt_step(s, tx->ch);
}

static void domiot_rmt_start(DomiotRmtState *s, int ch)
{
    DomiotRmtTx *tx = &s->tx[ch];

    timer_del(tx->timer);
    g_array_set_size(tx->symbols, 0);
    tx->sent = 0;
    domiot_rmt_step(s, ch);
}


/* --- Receive channels ---------------------------------------------------- */

static int domiot_rmt_rx_first(const DomiotRmtChip *c, int r)
{
    return (c->rx_first + r) * c->block_words;
}

static int domiot_rmt_rx_words(DomiotRmtState *s, int r)
{
    const DomiotRmtChip *c = CHIP(s);
    uint32_t size = s->regs[R_RX_CONF0(r)] >> c->rx_mem_size_shift;

    return MAX(1, MIN(size & c->mem_size_mask, c->blocks - c->rx_first - r)) * c->block_words;
}

static void domiot_rmt_rx_status(DomiotRmtState *s, int r)
{
    const DomiotRmtChip *c = CHIP(s);
    uint32_t mask = c->classic ? 0x3ff : 0x1ff;

    s->regs[R_RX_STATUS(r)] = (s->regs[R_RX_STATUS(r)] & ~mask) | (s->rx[r].pos & mask);
}

/* Does the channel record? */
static bool domiot_rmt_rx_on(DomiotRmtState *s, int r)
{
    const DomiotRmtChip *c = CHIP(s);

    return s->regs[R_RX_CONF1(r)] & (c->classic ? CLASSIC_RX_EN : RX_EN);
}

/* A symbol into the channel's RAM: RX_FULL (no wrap), RX_OK or RX_THR */
enum { RX_FULL, RX_OK, RX_THR };

static int domiot_rmt_rx_put(DomiotRmtState *s, int r, uint32_t word)
{
    const DomiotRmtChip *c = CHIP(s);
    DomiotRmtRx *rx = &s->rx[r];
    int first = domiot_rmt_rx_first(c, r);
    bool wrap = c->rx_lim && (s->regs[R_RX_CONF1(r)] & RX_MEM_WRAP);
    uint32_t lim = wrap ? s->regs[R_RX_LIM(r)] & 0x1ff : 0;

    if (rx->pos >= first + domiot_rmt_rx_words(s, r)) {
        if (!wrap) {
            s->regs[R_INT_RAW] |= INT_RX_ERR(r);
            return RX_FULL;
        }
        rx->pos = first;
    }
    s->ram[rx->pos++] = word;
    domiot_rmt_rx_status(s, r);
    if (lim && ++rx->since_thr >= lim) {
        rx->since_thr = 0;
        return RX_THR;          /* the caller raises it when it is due */
    }
    return RX_OK;
}

static uint32_t domiot_rmt_half(int level, uint64_t ticks)
{
    return (level ? 0x8000u : 0) | MIN(ticks, 0x7fffu);
}

/*
 * Record from the current pulse on: the pulses of a frame as symbols, a
 * threshold's worth at a time, up to the idle gap that ends it. The event (the
 * threshold, the end) comes when those pulses are over on the virtual clock,
 * so that the driver copies them out before the next ones.
 */
static void domiot_rmt_rx_step(DomiotRmtState *s, int r)
{
    const DomiotRmtChip *c = CHIP(s);
    DomiotRmtRx *rx = &s->rx[r];
    DomiotRmtPulse *p = (DomiotRmtPulse *)rx->pulses->data;
    guint n = rx->pulses->len;
    double tick = domiot_rmt_div_ns(s, c->rx_first + r, s->regs[R_RX_CONF0(r)] & 0xff);
    uint64_t idle_ns = (uint64_t)(((s->regs[R_RX_CONF0(r)] >> 8) &
                                   (c->classic ? 0xffff : 0x7fff)) * tick);
    int64_t t = rx->at;
    uint32_t half = 0;
    bool have_half = false;

    if (!rx->in_frame) {
        /* Skip idle gaps, and what comes while the channel does not record */
        bool on = domiot_rmt_rx_on(s, r);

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
        uint32_t h = domiot_rmt_half(p[rx->next].level, (uint64_t)(p[rx->next].ns / tick));
        int put;

        t += p[rx->next].ns;
        rx->next++;
        if (!have_half) {
            half = h;
            have_half = true;
            continue;
        }
        have_half = false;
        put = domiot_rmt_rx_put(s, r, half | h << 16);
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
        uint32_t end = domiot_rmt_half(idle_level, 0);

        domiot_rmt_rx_put(s, r, have_half ? (half | end << 16) : end);
    }
    rx->pending = INT_RX_END(r);
    rx->at = t;
    timer_mod(rx->timer, t);
}

/* The time of a pending event: raise it, then go on recording */
static void domiot_rmt_rx_timer(void *opaque)
{
    DomiotRmtRx *rx = opaque;
    DomiotRmtState *s = rx->rmt;
    const DomiotRmtChip *c = CHIP(s);
    int r = rx->r;
    uint32_t pending = rx->pending;

    rx->pending = 0;
    if (pending & INT_RX_END(r)) {
        /* the driver starts it again */
        s->regs[R_RX_CONF1(r)] &= ~(c->classic ? CLASSIC_RX_EN : RX_EN);
        rx->since_thr = 0;
        rx->in_frame = false;
    }
    if (pending) {
        s->regs[R_INT_RAW] |= pending;
        domiot_rmt_irq(s);
    }
    domiot_rmt_rx_step(s, r);
}

bool domiot_rmt_input(DomiotRmtState *s, int gpio, const int64_t *pulses, size_t n)
{
    const DomiotRmtChip *c = CHIP(s);
    bool any = false;

    for (int r = 0; r < c->rx_channels; r++) {
        DomiotRmtRx *rx = &s->rx[r];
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
            DomiotRmtPulse p = { (pulses[i] > 0) ^ inverted,
                                  pulses[i] > 0 ? pulses[i] : -pulses[i] };

            g_array_append_val(rx->pulses, p);
        }
        domiot_rmt_rx_step(s, r);
    }
    return any;
}

static uint64_t domiot_rmt_read(void *opaque, hwaddr addr, unsigned size)
{
    DomiotRmtState *s = DOMIOT_RMT(opaque);
    const DomiotRmtChip *c = CHIP(s);

    if (addr >= c->ram) {
        hwaddr i = (addr - c->ram) / 4;

        return i < c->blocks * c->block_words ? s->ram[i] : 0;
    }
    if (addr >= DOMIOT_RMT_MAX_REGS) {
        return 0;
    }
    if (addr / 4 == R_INT_ST) {
        return s->regs[R_INT_RAW] & s->regs[R_INT_ENA];
    }
    return addr == c->date ? c->date_value : s->regs[addr / 4];
}

static void domiot_rmt_rx_reset(DomiotRmtState *s, int r)
{
    s->rx[r].pos = domiot_rmt_rx_first(CHIP(s), r);
    s->rx[r].since_thr = 0;
    domiot_rmt_rx_status(s, r);
}

static void domiot_rmt_tx_abort(DomiotRmtState *s, int ch)
{
    timer_del(s->tx[ch].timer);
    s->tx[ch].busy = false;
}

/* The classic ESP32's CONF1: both directions of a channel */
static void domiot_rmt_classic_conf1(DomiotRmtState *s, int ch, uint32_t value)
{
    const DomiotRmtChip *c = CHIP(s);
    DomiotRmtTx *tx = &s->tx[ch];

    s->regs[R_TX_CONF(ch)] = value & ~(CLASSIC_MEM_RD_RST | CLASSIC_MEM_WR_RST);
    if (value & CLASSIC_MEM_RD_RST) {
        tx->pos = ch * c->block_words;
    }
    if (value & CLASSIC_MEM_WR_RST) {
        domiot_rmt_rx_reset(s, ch);
    }
    /* TX_START stays set while it sends: other bits change meanwhile */
    if ((value & TX_START) && !tx->busy) {
        domiot_rmt_start(s, ch);
    } else if (!(value & TX_START) && tx->busy) {
        domiot_rmt_tx_abort(s, ch);
    }
}

static void domiot_rmt_tx_conf(DomiotRmtState *s, int ch, uint32_t value)
{
    const DomiotRmtChip *c = CHIP(s);

    s->regs[R_TX_CONF(ch)] = value & ~(TX_START | TX_MEM_RD_RST | TX_STOP);
    if (value & TX_MEM_RD_RST) {
        s->tx[ch].pos = ch * c->block_words;
    }
    if (value & TX_STOP) {
        domiot_rmt_tx_abort(s, ch);
    }
    if (value & TX_START) {
        if (value & TX_DMA) {
            qemu_log_mask(LOG_UNIMP, "domiot.rmt: channel %d sends from the GDMA\n", ch);
        }
        domiot_rmt_start(s, ch);
    }
}

static void domiot_rmt_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    DomiotRmtState *s = DOMIOT_RMT(opaque);
    const DomiotRmtChip *c = CHIP(s);
    int r = addr / 4;

    if (addr >= c->ram) {
        hwaddr i = (addr - c->ram) / 4;

        if (i < c->blocks * c->block_words) {
            s->ram[i] = value;
        }
        return;
    }
    if (addr >= DOMIOT_RMT_MAX_REGS || addr == c->date || r == R_INT_RAW || r == R_INT_ST ||
        (r >= R_RX_STATUS(0) && r < R_RX_STATUS(c->rx_channels))) {
        return;
    }
    if (r == R_INT_CLR) {
        s->regs[R_INT_RAW] &= ~value;
        domiot_rmt_irq(s);
        return;
    }
    for (int ch = 0; ch < c->tx_channels; ch++) {
        if (r == R_TX_CONF(ch)) {
            if (c->classic) {
                domiot_rmt_classic_conf1(s, ch, value);
            } else {
                domiot_rmt_tx_conf(s, ch, value);
            }
            return;
        }
    }
    for (int rx = 0; rx < c->rx_channels; rx++) {
        if (r == R_RX_CONF1(rx)) {
            s->regs[r] = value & ~RX_MEM_WR_RST;
            if (value & RX_MEM_WR_RST) {
                domiot_rmt_rx_reset(s, rx);
            }
            return;
        }
    }
    s->regs[r] = value;
    if (r == R_INT_ENA) {
        domiot_rmt_irq(s);
    }
}

static const MemoryRegionOps domiot_rmt_ops = {
    .read = domiot_rmt_read,
    .write = domiot_rmt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void domiot_rmt_reset(DeviceState *dev)
{
    DomiotRmtState *s = DOMIOT_RMT(dev);
    const DomiotRmtChip *c = CHIP(s);

    memset(s->regs, 0, sizeof(s->regs));
    if (!c->classic) {
        s->regs[c->sys_conf / 4] = (1u << 24) | (1u << 4);  /* APB, divided by 2 */
    }
    for (int ch = 0; ch < c->tx_channels; ch++) {
        domiot_rmt_tx_abort(s, ch);
        g_array_set_size(s->tx[ch].symbols, 0);
        s->tx[ch].pos = ch * c->block_words;
        if (!c->classic) {
            s->regs[R_TX_CONF(ch)] = (1u << 16) | (2u << 8);  /* one block, divider 2 */
        }
    }
    for (int r = 0; r < c->rx_channels; r++) {
        DomiotRmtRx *rx = &s->rx[r];

        timer_del(rx->timer);
        g_array_set_size(rx->pulses, 0);
        rx->next = 0;
        rx->pending = 0;
        rx->in_frame = false;
        if (c->classic) {
            s->regs[R_RX_CONF0(r)] = (1u << 24) | (0x1000u << 8) | 2;   /* one block */
            s->regs[R_RX_CONF1(r)] = 1u << 5;                          /* owner: RX */
        } else {
            s->regs[R_RX_CONF0(r)] = (1u << c->rx_mem_size_shift) | (0x7fffu << 8) | 2;
            s->regs[R_RX_CONF1(r)] = 1u << 3;                          /* owner: RX */
        }
        domiot_rmt_rx_reset(s, r);
    }
    qemu_set_irq(s->irq, 0);
}

static void domiot_rmt_init(Object *obj)
{
    DomiotRmtState *s = DOMIOT_RMT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &domiot_rmt_ops, s, object_get_typename(obj), 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    for (int i = 0; i < DOMIOT_RMT_MAX_CHANNELS; i++) {
        s->tx[i].rmt = s;
        s->tx[i].ch = i;
        s->tx[i].symbols = g_array_new(false, false, sizeof(uint32_t));
        s->tx[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, domiot_rmt_tx_timer, &s->tx[i]);
        s->rx[i].rmt = s;
        s->rx[i].r = i;
        s->rx[i].pulses = g_array_new(false, false, sizeof(DomiotRmtPulse));
        s->rx[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, domiot_rmt_rx_timer, &s->rx[i]);
    }
}

static void domiot_rmt_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, domiot_rmt_reset);
}

static void domiot_rmt_chip_class_init(ObjectClass *klass, void *data)
{
    DOMIOT_RMT_CLASS(klass)->chip = data;
}

static const TypeInfo domiot_rmt_types[] = {
    {
        .name = TYPE_DOMIOT_RMT,
        .parent = TYPE_SYS_BUS_DEVICE,
        .abstract = true,
        .instance_size = sizeof(DomiotRmtState),
        .instance_init = domiot_rmt_init,
        .class_size = sizeof(DomiotRmtClass),
        .class_init = domiot_rmt_class_init,
    }, {
        .name = TYPE_ESP32C3_RMT,
        .parent = TYPE_DOMIOT_RMT,
        .class_init = domiot_rmt_chip_class_init,
        .class_data = (void *)&esp32c3_rmt_chip,
    }, {
        .name = TYPE_ESP32S3_RMT,
        .parent = TYPE_DOMIOT_RMT,
        .class_init = domiot_rmt_chip_class_init,
        .class_data = (void *)&esp32s3_rmt_chip,
    }, {
        .name = TYPE_ESP32_DOMIOT_RMT,
        .parent = TYPE_DOMIOT_RMT,
        .class_init = domiot_rmt_chip_class_init,
        .class_data = (void *)&esp32_rmt_chip,
    },
};

DEFINE_TYPES(domiot_rmt_types)
