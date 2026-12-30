/*
 * domIOT bridge: the orchestrator drives the machine over one socket, one JSON
 * object per line (ADR 0011 of domIOT, version 1).
 *
 *   -chardev socket,id=domiot,host=127.0.0.1,port=PORT,nodelay=on
 *   -object domiot-bridge,id=bridge,chardev=domiot
 *
 * domIOT listens; QEMU connects and says hello first:
 *
 *   {"msg":"hello","bridge":"domiot","version":1,"machine":"esp32c3-picsimlab",
 *    "features":["run_until","sleep","pins","serial","power","adc","i2c"]}
 *
 * The machine to domIOT, every time "t" in ns of the virtual clock:
 *   serial  {"t","uart","line","eol"}       a line the firmware wrote (eol false:
 *                                           unfinished when the machine stopped)
 *   wake    {"t","cause","pins","deep"}     the RTC woke the chip
 *   pin     {"t","gpio","level"}            an output pin changed
 *   pwm     {"t","channel","gpios","duty","freq"}
 *                                           an LEDC channel's duty (%) or
 *                                           frequency (Hz) changed; gpios is
 *                                           the mask of the pins it drives
 *   rmt     {"t","channel","gpios","tick_ns","symbols"}
 *                                           a transmission of the RMT ended:
 *                                           its symbols as in the RMT RAM (hex,
 *                                           4 bytes each, little-endian)
 *   power   {"t","cpu","radio"}             run|sleep, on|off
 *   uart    {"t","uart","data"}             bytes (hex) a raw UART sent, at most
 *                                           5 ms (virtual) after the first one
 *   i2c     {"t","bus","addr","data"}      the firmware wrote "data" (hex) to an
 *                                           I2C device that asked for reports
 *   stop    {"t","gate","sleep","wake_at","gpio_high","gpio_low"}
 *           the machine paused: at a time gate ("gate" counts the gates fired
 *           so far) or as the chip fell asleep (pause-on-sleep); every line,
 *           wake-up and pin change before the pause comes before it
 *   reply   {"id","value"} or {"id","error"}
 *   error   {"text"}                        a message without an id went wrong
 *
 * domIOT to the machine:
 *   hello      {"version"}
 *   setup      {"fast_idle","raw_uarts"}    and the serial lines go to the bridge;
 *                                           raw_uarts: UARTs sent as bytes
 *   uart_in    {"uart","data"}              bytes (hex) for a UART's receiver
 *   run_until  {"t"}                        arm the time gate at t (left out:
 *                                           keep it), then resume
 *   pin_in     {"gpio","level"}             drive an input pin
 *   adc_in     {"channel","raw"}            an ADC channel's raw reading: ADC1's
 *                                           channels, then ADC2's (from 8 on the
 *                                           ESP32, 10 on the S3, none on the C3)
 *   i2c_dev    {"bus","addr",...}           an I2C device the firmware can talk
 *                                           to (see "I2C devices" below)
 *   (the machine to domIOT also sends "spi" {"t","bus","data"}: each SPI
 *   master transaction's bytes)
 *   i2s_in     {"port","rate","data"}       16-bit mono samples (hex) for a
 *                                           microphone; the machine sends "i2s"
 *                                           {"t","port","rate","bits","channels",
 *                                           "data"} for what the firmware played
 *   uart_dev   {"uart","replies","delay_us","stream","period_ms"}
 *                                           a device on a UART, answered from
 *                                           a table: replies {"<hex the
 *                                           firmware sent>": "<hex>"}, the
 *                                           longest the sent bytes end with,
 *                                           delay_us after (1000 by default);
 *                                           stream (hex) every period_ms. A
 *                                           new message replaces the device
 *   rmt_in     {"gpio","pulses":[ns,...]}   pulses (positive high, negative
 *                                           low) for the RMT receive channel
 *                                           on that GPIO (domiot_rmt.c)
 *   spi_dev    {"type","cs","uid"}           an RC522 RFID reader whose chip
 *                                           select is GPIO cs, with a card of
 *                                           that UID (hex) or none (domiot_spi_dev.c)
 *   logic_dev  {"type",...}                 an HC-SR04, HX711, keypad, TM1637, pulses or
 *                                           a wave on the ADC (domiot_logic.c); a TM1637
 *                                           tells its digits in a "logic" message
 *   wire_dev   {"gpio","type",...}          a DS18B20 or DHT on a GPIO, played
 *                                           from the virtual clock (domiot_wire.c)
 *   query      {"id","what"}                clock | net_time | fired
 *   quit       {}
 *
 * I2C devices. The machine answers the firmware from tables domIOT sends, so
 * no transaction waits for the socket. An address without a device does not
 * acknowledge. An "i2c_dev" message adds or replaces the device at bus/addr:
 *   regs     hex, up to 256 bytes: a register device. The first byte of each
 *            write is the register pointer, the rest are written from it;
 *            reads start at pointer * stride and go on (BME280, INA219)
 *   stride   bytes per register, 1 by default (2 for INA219)
 *   replies  {"<hex of the last write>": "<hex>"}: a command device; a read
 *            returns the reply to the last write, else "default", then 0xff
 *            (AHT20, SHT31, BH1750). With regs: once that write is done, the
 *            reply's first byte is a register and the others go from it
 *            (BMP180: 0xF4 starts a measure, whose result is at 0xF6)
 *   default  hex
 *   latch    ["mask:match:init", ...] hex bytes: a one-byte write w with
 *            (w & mask) == match is kept; a command device's reply key is
 *            then the kept bytes and the last write, joined by dots, like
 *            "42.65.21" (BH1750: its MTreg halves, then the mode)
 *   report   true: send each write as an "i2c" message (SSD1306, settings)
 *   remove   true: no device at that address any more
 *
 * QMP keeps working beside the bridge, for debugging. The bridge closing ends
 * QEMU, as the orchestrator is gone.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qmp/qdict.h"
#include "qapi/qmp/qjson.h"
#include "qapi/qmp/qlist.h"
#include "qapi/qmp/qnum.h"
#include "qapi/qmp/qbool.h"
#include "qapi/qmp/qstring.h"
#include "qapi/qmp/qnull.h"
#include "qom/qom-qobject.h"
#include "qapi/qapi-commands-control.h"
#include "qapi/qapi-commands-misc.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "qom/object_interfaces.h"
#include "chardev/char-fe.h"
#include "hw/boards.h"
#include "sysemu/cpu-timers.h"
#include "sysemu/runstate.h"
#include "hw/misc/domiot_bridge.h"
#include "hw/misc/domiot_serial.h"
#include "hw/misc/domiot_logic.h"
#include "hw/misc/domiot_wire.h"
#include "hw/misc/domiot_spi_dev.h"

OBJECT_DECLARE_SIMPLE_TYPE(DomiotBridge, DOMIOT_BRIDGE)

#define DOMIOT_BRIDGE_PINS 64
#define DOMIOT_BRIDGE_MAX_LINE (64 * 1024)

struct DomiotBridge {
    Object parent_obj;
    char *chr_name;
    CharBackend chr;
    bool connected;
    GString *in;
    VMChangeStateEntry *vm_state;
    int8_t pins[DOMIOT_BRIDGE_PINS];
    bool cpu_running;
    bool radio_on;
};

static DomiotBridge *the_bridge;
static char *domiot_hex(const uint8_t *data, size_t len);
static void (*adc_handler)(int channel, int raw);
static int adc_channels;
static void (*i2s_handler)(int port, int rate, const int16_t *samples, size_t n,
                            Error **errp);

/* --- Sending ------------------------------------------------------------- */

static void domiot_bridge_send(DomiotBridge *b, QDict *msg)
{
    GString *json;

    if (b->connected) {
        json = qobject_to_json(QOBJECT(msg));
        g_string_append_c(json, '\n');
        qemu_chr_fe_write_all(&b->chr, (const uint8_t *)json->str, json->len);
        g_string_free(json, true);
    }
    qobject_unref(msg);
}

static QDict *domiot_bridge_msg(const char *kind)
{
    QDict *msg = qdict_new();

    qdict_put_str(msg, "msg", kind);
    return msg;
}

static QDict *domiot_bridge_event(const char *kind, int64_t t_ns)
{
    QDict *msg = domiot_bridge_msg(kind);

    qdict_put_int(msg, "t", t_ns);
    return msg;
}

static int64_t domiot_bridge_now(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

bool domiot_bridge_active(void)
{
    return the_bridge && the_bridge->connected;
}

bool domiot_bridge_serial(int uart, int64_t t_ns, const char *line, bool eol)
{
    QDict *msg;

    if (!domiot_bridge_active()) {
        return false;
    }
    msg = domiot_bridge_event("serial", t_ns);
    qdict_put_int(msg, "uart", uart);
    qdict_put_str(msg, "line", line);
    qdict_put_bool(msg, "eol", eol);
    domiot_bridge_send(the_bridge, msg);
    return true;
}

void domiot_bridge_uart(int uart, int64_t t_ns, const uint8_t *data, size_t len)
{
    QDict *msg;
    g_autofree char *hex = NULL;

    if (!domiot_bridge_active()) {
        return;
    }
    hex = g_malloc(len * 2 + 1);
    for (size_t i = 0; i < len; i++) {
        snprintf(hex + i * 2, 3, "%02x", data[i]);
    }
    msg = domiot_bridge_event("uart", t_ns);
    qdict_put_int(msg, "uart", uart);
    qdict_put_str(msg, "data", hex);
    domiot_bridge_send(the_bridge, msg);
}

void domiot_bridge_wake(const char *cause, uint64_t pins, bool deep, int64_t t_ns)
{
    QDict *msg;

    if (!domiot_bridge_active()) {
        return;
    }
    msg = domiot_bridge_event("wake", t_ns);
    qdict_put_str(msg, "cause", cause);
    qdict_put_int(msg, "pins", pins);
    qdict_put_bool(msg, "deep", deep);
    domiot_bridge_send(the_bridge, msg);
}

void domiot_bridge_pin(int gpio, int level)
{
    DomiotBridge *b = the_bridge;
    QDict *msg;

    level = !!level;
    if (!domiot_bridge_active() || gpio < 0 || gpio >= DOMIOT_BRIDGE_PINS ||
        b->pins[gpio] == level) {
        return;
    }
    b->pins[gpio] = level;
    domiot_spi_dev_pin(gpio, level);
    if (logic_on(gpio)) {
        return;     /* the part on it answers by itself: domIOT has no use for its edges */
    }
    msg = domiot_bridge_event("pin", domiot_bridge_now());
    qdict_put_int(msg, "gpio", gpio);
    qdict_put_int(msg, "level", level);
    domiot_bridge_send(b, msg);
}

#define DOMIOT_PWM_CHANNELS 28      /* the LEDC's 16, then the two MCPWMs' 6 each */

void domiot_bridge_pwm(int channel, uint64_t gpios, double duty, double freq)
{
    static double last_duty[DOMIOT_PWM_CHANNELS];
    static double last_freq[DOMIOT_PWM_CHANNELS];
    static uint64_t last_gpios[DOMIOT_PWM_CHANNELS];
    static bool known[DOMIOT_PWM_CHANNELS];
    QDict *msg;

    if (!domiot_bridge_active() || channel < 0 || channel >= DOMIOT_PWM_CHANNELS) {
        return;
    }
    if (known[channel] && last_duty[channel] == duty && last_freq[channel] == freq &&
        last_gpios[channel] == gpios) {
        return;
    }
    known[channel] = true;
    last_duty[channel] = duty;
    last_freq[channel] = freq;
    last_gpios[channel] = gpios;
    msg = domiot_bridge_event("pwm", domiot_bridge_now());
    qdict_put_int(msg, "channel", channel);
    qdict_put_int(msg, "gpios", gpios);
    qdict_put(msg, "duty", qnum_from_double(duty));
    qdict_put(msg, "freq", qnum_from_double(freq));
    domiot_bridge_send(the_bridge, msg);
}

void domiot_bridge_rmt(int channel, uint64_t gpios, double tick_ns,
                       const uint32_t *symbols, size_t count)
{
    QDict *msg;
    g_autofree char *hex = NULL;

    if (!domiot_bridge_active()) {
        return;
    }
    hex = domiot_hex((const uint8_t *)symbols, count * 4);
    msg = domiot_bridge_event("rmt", domiot_bridge_now());
    qdict_put_int(msg, "channel", channel);
    qdict_put_int(msg, "gpios", gpios);
    qdict_put(msg, "tick_ns", qnum_from_double(tick_ns));
    qdict_put_str(msg, "symbols", hex);
    domiot_bridge_send(the_bridge, msg);
}

void domiot_bridge_spi(int bus, const uint8_t *data, size_t len)
{
    QDict *msg;
    g_autofree char *hex = NULL;

    if (!domiot_bridge_active() || sdcard_selected()) {
        return;
    }
    hex = domiot_hex(data, len);
    msg = domiot_bridge_event("spi", domiot_bridge_now());
    qdict_put_int(msg, "bus", bus);
    qdict_put_str(msg, "data", hex);
    domiot_bridge_send(the_bridge, msg);
}

static void domiot_bridge_power(DomiotBridge *b)
{
    QDict *msg = domiot_bridge_event("power", domiot_bridge_now());

    qdict_put_str(msg, "cpu", b->cpu_running ? "run" : "sleep");
    qdict_put_str(msg, "radio", b->radio_on ? "on" : "off");
    domiot_bridge_send(b, msg);
}

void domiot_bridge_cpu(bool running)
{
    DomiotBridge *b = the_bridge;

    if (!domiot_bridge_active() || b->cpu_running == running) {
        return;
    }
    b->cpu_running = running;
    if (!running) {
        b->radio_on = false;  /* asleep, the radio is off */
    }
    domiot_bridge_power(b);
}

void domiot_bridge_radio(bool on)
{
    DomiotBridge *b = the_bridge;

    if (!domiot_bridge_active() || b->radio_on == on) {
        return;
    }
    b->radio_on = on;
    domiot_bridge_power(b);
}

static bool (*rmt_in_handler)(int gpio, const int64_t *pulses, size_t n);

void domiot_bridge_set_rmt_in_handler(bool (*in)(int gpio, const int64_t *pulses, size_t n))
{
    rmt_in_handler = in;
}

void domiot_bridge_set_adc_handler(void (*set)(int channel, int raw), int channels)
{
    adc_handler = set;
    adc_channels = channels;
}

void domiot_bridge_i2s(int port, int64_t t_ns, int rate, int bits, int channels,
                       const uint8_t *data, size_t len)
{
    QDict *msg;
    g_autofree char *hex = NULL;

    if (!domiot_bridge_active()) {
        return;
    }
    hex = domiot_hex(data, len);
    msg = domiot_bridge_event("i2s", t_ns);
    qdict_put_int(msg, "port", port);
    qdict_put_int(msg, "rate", rate);
    qdict_put_int(msg, "bits", bits);
    qdict_put_int(msg, "channels", channels);
    qdict_put_str(msg, "data", hex);
    domiot_bridge_send(the_bridge, msg);
}

void domiot_bridge_set_i2s_handler(void (*in)(int port, int rate, const int16_t *samples,
                                              size_t n, Error **errp))
{
    i2s_handler = in;
}

static void domiot_i2s_in(QDict *in, Error **errp)
{
    int64_t port = qdict_get_try_int(in, "port", 0);
    int64_t rate = qdict_get_try_int(in, "rate", 16000);
    const char *hex = qdict_get_try_str(in, "data");
    size_t n = hex ? strlen(hex) : 0;
    g_autofree int16_t *samples = g_new0(int16_t, n / 4 + 1);

    if (!i2s_handler) {
        error_setg(errp, "this machine has no I2S for the bridge");
        return;
    }
    if (!hex || n % 4) {
        error_setg(errp, "i2s_in needs \"data\": 16-bit samples, 4 hex digits each");
        return;
    }
    if (rate < 1000 || rate > 192000) {
        error_setg(errp, "i2s_in: a rate of %" PRId64 " Hz?", rate);
        return;
    }
    for (size_t i = 0; i < n / 4; i++) {
        unsigned int lo, hi;

        if (sscanf(hex + i * 4, "%2x%2x", &lo, &hi) != 2) {
            error_setg(errp, "i2s_in: \"data\" is not hex");
            return;
        }
        samples[i] = (int16_t)(lo | hi << 8);
    }
    i2s_handler(port, rate, samples, n / 4, errp);
}

/* --- Reading the machine's state -------------------------------------------- */

/* --- I2C devices ------------------------------------------------------------ */

#define DOMIOT_I2C_DEVS 32
#define DOMIOT_I2C_MAX_WRITE 4096

typedef struct DomiotI2cDev {
    bool used;
    uint8_t bus, addr;
    bool is_regs;
    uint8_t stride;
    uint8_t regs[256];
    GHashTable *replies;        /* hex of a write -> GBytes */
    GBytes *dflt;
    bool report;
    int latches;
    uint8_t latch_mask[4], latch_match[4], latched[4];
    /* the transaction under way */
    GByteArray *wr;
    bool writing;
    uint8_t ptr;
    GBytes *rd;
    size_t rd_pos;
    char *last;                 /* hex of the last complete write */
} DomiotI2cDev;

static DomiotI2cDev i2c_devs[DOMIOT_I2C_DEVS];

static DomiotI2cDev *domiot_i2c_find(int bus, int addr)
{
    for (int i = 0; i < DOMIOT_I2C_DEVS; i++) {
        if (i2c_devs[i].used && i2c_devs[i].bus == bus && i2c_devs[i].addr == addr) {
            return &i2c_devs[i];
        }
    }
    return NULL;
}

static char *domiot_hex(const uint8_t *data, size_t len)
{
    static const char digits[] = "0123456789abcdef";
    char *out = g_malloc(len * 2 + 1);

    for (size_t i = 0; i < len; i++) {
        out[2 * i] = digits[data[i] >> 4];
        out[2 * i + 1] = digits[data[i] & 15];
    }
    out[len * 2] = 0;
    return out;
}

static GBytes *domiot_unhex(const char *text, size_t max, Error **errp)
{
    size_t len = strlen(text);
    uint8_t *out;

    if (len % 2 || len / 2 > max) {
        error_setg(errp, "\"%s\": an even number of hex digits, at most %zu bytes",
                   text, max);
        return NULL;
    }
    out = g_malloc(len / 2 + 1);
    for (size_t i = 0; i < len / 2; i++) {
        int hi = g_ascii_xdigit_value(text[2 * i]);
        int lo = g_ascii_xdigit_value(text[2 * i + 1]);

        if (hi < 0 || lo < 0) {
            g_free(out);
            error_setg(errp, "\"%s\" is not hex", text);
            return NULL;
        }
        out[i] = hi << 4 | lo;
    }
    return g_bytes_new_take(out, len / 2);
}

#define DOMIOT_UART_MAX_REPLY 1024

/* "uart_dev" {"uart","replies","delay_us","stream","period_ms"}: see above */
static void domiot_uart_dev(QDict *in, Error **errp)
{
    int64_t uart = qdict_get_try_int(in, "uart", -1);
    QDict *replies = qdict_get_qdict(in, "replies");
    const char *stream = qdict_get_try_str(in, "stream");
    int64_t delay_us = qdict_get_try_int(in, "delay_us", 1000);
    int64_t period_ms = qdict_get_try_int(in, "period_ms", 0);
    GHashTable *table = NULL;
    GBytes *stream_bytes = NULL;

    if (delay_us < 0 || period_ms < 0) {
        error_setg(errp, "uart_dev: delay_us and period_ms are 0 or more");
        return;
    }
    if (replies) {
        const QDictEntry *e;

        table = g_hash_table_new_full(g_str_hash, g_str_equal, g_free,
                                      (GDestroyNotify)g_bytes_unref);
        for (e = qdict_first(replies); e; e = qdict_next(replies, e)) {
            QString *v = qobject_to(QString, qdict_entry_value(e));
            const char *key = qdict_entry_key(e);
            GBytes *b;

            if (!v || !*key || strlen(key) % 2) {
                error_setg(errp, "uart_dev: replies map hex requests to hex replies");
                g_hash_table_unref(table);
                return;
            }
            b = domiot_unhex(qstring_get_str(v), DOMIOT_UART_MAX_REPLY, errp);
            if (!b) {
                g_hash_table_unref(table);
                return;
            }
            g_hash_table_insert(table, g_ascii_strdown(key, -1), b);
        }
    }
    if (stream && !(stream_bytes = domiot_unhex(stream, DOMIOT_UART_MAX_REPLY, errp))) {
        if (table) {
            g_hash_table_unref(table);
        }
        return;
    }
    if (!domiot_serial_set_dev(uart, table, delay_us * SCALE_US, stream_bytes,
                               period_ms * SCALE_MS)) {
        error_setg(errp, "this machine has no UART %" PRId64, uart);
    }
}

static void domiot_i2c_clear(DomiotI2cDev *d)
{
    if (d->replies) {
        g_hash_table_destroy(d->replies);
        d->replies = NULL;
    }
    g_clear_pointer(&d->dflt, g_bytes_unref);
}

static void domiot_i2c_dev(QDict *in, Error **errp)
{
    int64_t bus = qdict_get_try_int(in, "bus", 0);
    int64_t addr = qdict_get_try_int(in, "addr", -1);
    const char *regs = qdict_get_try_str(in, "regs");
    const char *dflt = qdict_get_try_str(in, "default");
    QDict *replies = qdict_get_qdict(in, "replies");
    int64_t stride = qdict_get_try_int(in, "stride", 1);
    DomiotI2cDev *d;
    g_autoptr(GHashTable) table = NULL;
    g_autoptr(GBytes) regs_bytes = NULL;
    g_autoptr(GBytes) dflt_bytes = NULL;

    if (bus < 0 || bus > 1 || addr < 0 || addr > 127) {
        error_setg(errp, "i2c_dev: bus 0 or 1 and addr 0 to 127");
        return;
    }
    d = domiot_i2c_find(bus, addr);
    if (qdict_get_try_bool(in, "remove", false)) {
        if (d) {
            domiot_i2c_clear(d);
            d->used = false;
        }
        return;
    }
    if (stride < 1 || stride > 4) {
        error_setg(errp, "i2c_dev: stride 1 to 4");
        return;
    }
    if (regs && !(regs_bytes = domiot_unhex(regs, 256, errp))) {
        return;
    }
    if (dflt && !(dflt_bytes = domiot_unhex(dflt, DOMIOT_I2C_MAX_WRITE, errp))) {
        return;
    }
    QList *latch = qdict_get_qlist(in, "latch");
    int nlatch = 0;
    unsigned lm[4], lv[4], li[4];

    if (latch) {
        const QListEntry *le;

        QLIST_FOREACH_ENTRY(latch, le) {
            QString *v = qobject_to(QString, qlist_entry_obj(le));

            if (!v || nlatch == 4 ||
                sscanf(qstring_get_str(v), "%2x:%2x:%2x", &lm[nlatch], &lv[nlatch],
                       &li[nlatch]) != 3) {
                error_setg(errp, "i2c_dev: latch is at most 4 \"mask:match:init\" (hex)");
                return;
            }
            nlatch++;
        }
    }
    if (replies) {
        const QDictEntry *e;

        table = g_hash_table_new_full(g_str_hash, g_str_equal, g_free,
                                      (GDestroyNotify)g_bytes_unref);
        for (e = qdict_first(replies); e; e = qdict_next(replies, e)) {
            QString *v = qobject_to(QString, qdict_entry_value(e));
            GBytes *b;

            if (!v) {
                error_setg(errp, "i2c_dev: a reply is a hex string");
                return;
            }
            b = domiot_unhex(qstring_get_str(v), DOMIOT_I2C_MAX_WRITE, errp);
            if (!b) {
                return;
            }
            g_hash_table_insert(table, g_ascii_strdown(qdict_entry_key(e), -1), b);
        }
    }
    if (!d) {
        for (int i = 0; i < DOMIOT_I2C_DEVS && !d; i++) {
            if (!i2c_devs[i].used) {
                d = &i2c_devs[i];
                memset(d, 0, sizeof(*d));
            }
        }
        if (!d) {
            error_setg(errp, "i2c_dev: at most %d devices", DOMIOT_I2C_DEVS);
            return;
        }
        d->used = true;
        d->bus = bus;
        d->addr = addr;
        if (!d->wr) {
            d->wr = g_byte_array_new();
        }
    }
    domiot_i2c_clear(d);
    d->is_regs = regs_bytes != NULL;
    d->stride = stride;
    if (regs_bytes) {
        gsize n;
        const uint8_t *p = g_bytes_get_data(regs_bytes, &n);

        memset(d->regs, 0, sizeof(d->regs));
        memcpy(d->regs, p, n);
    }
    d->replies = g_steal_pointer(&table);
    d->dflt = g_steal_pointer(&dflt_bytes);
    d->report = qdict_get_try_bool(in, "report", false);
    if (nlatch != d->latches) {         /* a new set of latches starts afresh */
        for (int i = 0; i < nlatch; i++) {
            d->latched[i] = li[i];
        }
    }
    d->latches = nlatch;
    for (int i = 0; i < nlatch; i++) {
        d->latch_mask[i] = lm[i];
        d->latch_match[i] = lv[i];
    }
}

/* The key of a command device's reply: the latched bytes, then the last write */
static char *domiot_i2c_key(DomiotI2cDev *d)
{
    GString *key = g_string_new(NULL);

    for (int i = 0; i < d->latches; i++) {
        g_string_append_printf(key, "%02x.", d->latched[i]);
    }
    g_string_append(key, d->last ? d->last : "");
    return g_string_free(key, false);
}

static void domiot_i2c_end_write(DomiotI2cDev *d)
{
    if (!d->writing) {
        return;
    }
    d->writing = false;
    if (!d->wr->len) {
        return;
    }
    g_free(d->last);
    d->last = domiot_hex(d->wr->data, d->wr->len);
    for (int i = 0; d->wr->len == 1 && i < d->latches; i++) {
        if ((d->wr->data[0] & d->latch_mask[i]) == d->latch_match[i]) {
            d->latched[i] = d->wr->data[0];
        }
    }
    if (d->is_regs && d->replies) {
        GBytes *b = g_hash_table_lookup(d->replies, d->last);
        gsize n = 0;
        const uint8_t *p = b ? g_bytes_get_data(b, &n) : NULL;

        for (gsize i = 1; i < n; i++) {
            d->regs[(p[0] * d->stride + i - 1) & 0xff] = p[i];
        }
    }
    if (d->report && domiot_bridge_active()) {
        QDict *msg = domiot_bridge_event("i2c", domiot_bridge_now());

        qdict_put_int(msg, "bus", d->bus);
        qdict_put_int(msg, "addr", d->addr);
        qdict_put_str(msg, "data", d->last);
        domiot_bridge_send(the_bridge, msg);
    }
}

/*
 * The machine's I2C slave calls this (PICSimLab's callback): the low byte is
 * QEMU's i2c_event (START_RECV 0, START_SEND 1, START_SEND_ASYNC 2, FINISH 3,
 * NACK 4), 5 a byte written (in the high byte), 6 a byte read. A non-zero
 * answer to a start is a NACK.
 */
int domiot_bridge_i2c_event(uint8_t bus, uint8_t addr, uint16_t event)
{
    DomiotI2cDev *d = domiot_i2c_find(bus, addr);
    uint8_t data = event >> 8;

    if (!d) {
        return (event & 0xff) <= 2 ? 1 : 0xff;
    }
    switch (event & 0xff) {
    case 1: case 2:                                     /* start, write */
        domiot_i2c_end_write(d);
        g_byte_array_set_size(d->wr, 0);
        d->writing = true;
        return 0;
    case 0: {                                           /* start, read */
        domiot_i2c_end_write(d);
        g_clear_pointer(&d->rd, g_bytes_unref);
        d->rd_pos = 0;
        if (!d->is_regs) {
            g_autofree char *key = domiot_i2c_key(d);
            GBytes *b = d->replies ? g_hash_table_lookup(d->replies, key) : NULL;

            b = b ? b : d->dflt;
            d->rd = b ? g_bytes_ref(b) : NULL;
        }
        return 0;
    }
    case 3: case 4:                                     /* stop, nack */
        domiot_i2c_end_write(d);
        return 0;
    case 5:                                             /* a byte written */
        if (d->wr->len < DOMIOT_I2C_MAX_WRITE) {
            g_byte_array_append(d->wr, &data, 1);
        }
        if (d->is_regs) {
            if (d->wr->len == 1) {
                d->ptr = data;
            } else {
                d->regs[(d->ptr * d->stride + d->wr->len - 2) & 0xff] = data;
            }
        }
        return 0;
    case 6:                                             /* a byte read */
        if (d->is_regs) {
            return d->regs[(d->ptr * d->stride + d->rd_pos++) & 0xff];
        } else if (d->rd) {
            gsize n;
            const uint8_t *p = g_bytes_get_data(d->rd, &n);

            return d->rd_pos < n ? p[d->rd_pos++] : 0xff;
        }
        return 0xff;
    }
    return 0;
}

static Object *domiot_bridge_find(const char *path)
{
    return object_resolve_path(path, NULL);
}

static uint64_t domiot_bridge_fired(void)
{
    Object *gate = domiot_bridge_find("/machine/timegate");

    return gate ? object_property_get_uint(gate, "fired", NULL) : 0;
}

/* The machine paused: what it wrote so far, then why */
static void domiot_bridge_vm_state(void *opaque, bool running, RunState state)
{
    DomiotBridge *b = opaque;
    Object *rtc;
    QDict *msg;

    if (running || !b->connected || state == RUN_STATE_SHUTDOWN) {
        return;
    }
    domiot_serial_flush();
    msg = domiot_bridge_event("stop", domiot_bridge_now());
    qdict_put_int(msg, "gate", domiot_bridge_fired());
    rtc = domiot_bridge_find("/machine/rtccntl");
    if (rtc) {
        g_autofree char *sleep = object_property_get_str(rtc, "sleep-state", NULL);

        qdict_put_str(msg, "sleep", sleep ? sleep : "awake");
        qdict_put_int(msg, "wake_at", object_property_get_int(rtc, "wake-deadline-ns", NULL));
        qdict_put_int(msg, "gpio_high", object_property_get_uint(rtc, "wake-gpio-high", NULL));
        qdict_put_int(msg, "gpio_low", object_property_get_uint(rtc, "wake-gpio-low", NULL));
    }
    domiot_bridge_send(b, msg);
}

/* --- Messages from domIOT ------------------------------------------------------ */

static void domiot_bridge_answer(DomiotBridge *b, QDict *in, Error *err, QObject *value)
{
    QObject *id = qdict_get(in, "id");
    QDict *msg;

    if (!id) {
        if (err) {
            msg = domiot_bridge_msg("error");
            qdict_put_str(msg, "text", error_get_pretty(err));
            domiot_bridge_send(b, msg);
        }
        error_free(err);
        qobject_unref(value);
        return;
    }
    msg = domiot_bridge_msg("reply");
    qdict_put_obj(msg, "id", qobject_ref(id));
    if (err) {
        qdict_put_str(msg, "error", error_get_pretty(err));
        error_free(err);
        qobject_unref(value);
    } else {
        qdict_put_obj(msg, "value", value ? value : QOBJECT(qnull()));
    }
    domiot_bridge_send(b, msg);
}

static void domiot_bridge_set(const char *path, const char *prop, QObject *value,
                              Error **errp)
{
    Object *obj = domiot_bridge_find(path);

    if (!obj) {
        error_setg(errp, "this machine has no %s", path);
        return;
    }
    object_property_set_qobject(obj, prop, value, errp);
}

void domiot_bridge_drive(int gpio, bool level)
{
    QBool *value = qbool_from_bool(level);
    g_autofree char *prop = g_strdup_printf("gpio%d", gpio);

    domiot_bridge_set("/machine/gpio", prop, QOBJECT(value), NULL);
    qobject_unref(value);
}

void domiot_bridge_say(const char *format, ...)
{
    g_autofree char *text = NULL;
    QObject *msg;
    va_list args;

    if (!domiot_bridge_active()) {
        return;
    }
    va_start(args, format);
    text = g_strdup_vprintf(format, args);
    va_end(args);
    msg = qobject_from_json(text, &error_abort);
    domiot_bridge_send(the_bridge, qobject_to(QDict, msg));
}

static void domiot_bridge_handle(DomiotBridge *b, QDict *in)
{
    const char *kind = qdict_get_try_str(in, "msg");
    QObject *value = NULL;
    Error *err = NULL;

    if (!kind) {
        error_setg(&err, "a message without \"msg\"");
    } else if (!strcmp(kind, "hello")) {
        if (qdict_get_try_int(in, "version", -1) != DOMIOT_BRIDGE_VERSION) {
            error_setg(&err, "this emulator speaks bridge version %d",
                       DOMIOT_BRIDGE_VERSION);
        }
    } else if (!strcmp(kind, "setup")) {
        QBool *fast = qbool_from_bool(qdict_get_try_bool(in, "fast_idle", false));

        QList *raw = qdict_get_qlist(in, "raw_uarts");
        uint32_t uarts = 0;

        if (raw) {
            QListEntry *e;

            QLIST_FOREACH_ENTRY(raw, e) {
                QNum *n = qobject_to(QNum, qlist_entry_obj(e));
                int64_t u;

                if (n && qnum_get_try_int(n, &u) && u >= 0 && u < 32) {
                    uarts |= BIT(u);
                }
            }
        }
        domiot_serial_set_raw(uarts);
        domiot_serial_set_events(true);
        domiot_bridge_set("/machine/timegate", "fast-idle", QOBJECT(fast), &err);
        qobject_unref(fast);
    } else if (!strcmp(kind, "run_until")) {
        QObject *t = qdict_get(in, "t");

        if (t && qobject_type(t) != QTYPE_QNULL) {
            domiot_bridge_set("/machine/timegate", "deadline-ns", t, &err);
        }
        if (!err && !runstate_is_running()) {
            qmp_cont(&err);
        }
    } else if (!strcmp(kind, "pin_in")) {
        int64_t gpio = qdict_get_try_int(in, "gpio", -1);
        QBool *level = qbool_from_bool(qdict_get_try_int(in, "level", 0) != 0);
        g_autofree char *prop = g_strdup_printf("gpio%" PRId64, gpio);

        domiot_bridge_set("/machine/gpio", prop, QOBJECT(level), &err);
        qobject_unref(level);
    } else if (!strcmp(kind, "adc_in")) {
        int64_t channel = qdict_get_try_int(in, "channel", -1);
        int64_t raw = qdict_get_try_int(in, "raw", -1);

        if (!adc_handler) {
            error_setg(&err, "this machine has no ADC for the bridge");
        } else if (channel < 0 || channel >= adc_channels) {
            error_setg(&err, "no ADC channel %" PRId64 " (0 to %d)", channel,
                       adc_channels - 1);
        } else if (raw < 0 || raw > 4095) {
            error_setg(&err, "an ADC reading is 0 to 4095, not %" PRId64, raw);
        } else {
            adc_handler(channel, raw);
        }
    } else if (!strcmp(kind, "uart_in")) {
        int64_t uart = qdict_get_try_int(in, "uart", -1);
        const char *hex = qdict_get_try_str(in, "data");
        size_t n = hex ? strlen(hex) : 0;
        g_autofree uint8_t *bytes = g_malloc(n / 2 + 1);
        bool ok = hex && n % 2 == 0;

        for (size_t i = 0; ok && i < n / 2; i++) {
            unsigned int v;

            ok = sscanf(hex + i * 2, "%2x", &v) == 1;
            bytes[i] = v;
        }
        if (!ok) {
            error_setg(&err, "uart_in needs \"data\": an even number of hex digits");
        } else if (!domiot_serial_rx(uart, bytes, n / 2)) {
            error_setg(&err, "this machine has no UART %" PRId64, uart);
        }
    } else if (!strcmp(kind, "rmt_in")) {
        int64_t gpio = qdict_get_try_int(in, "gpio", -1);
        QList *list = qdict_get_qlist(in, "pulses");
        g_autofree int64_t *pulses = NULL;
        size_t n = 0;
        const QListEntry *e;
        bool ok = list != NULL;

        pulses = g_new0(int64_t, list ? qlist_size(list) : 1);
        for (e = list ? qlist_first(list) : NULL; e && ok; e = qlist_next(e)) {
            QNum *v = qobject_to(QNum, qlist_entry_obj(e));
            int64_t x;

            ok = v && qnum_get_try_int(v, &x) && x != 0;
            if (ok) {
                pulses[n++] = x;
            }
        }
        if (!ok) {
            error_setg(&err, "rmt_in needs \"pulses\": durations in ns, positive high, "
                       "negative low");
        } else if (!rmt_in_handler) {
            error_setg(&err, "this machine's RMT has no receive channels");
        } else if (!rmt_in_handler(gpio, pulses, n)) {
            error_setg(&err, "no RMT receive channel listens to GPIO%" PRId64, gpio);
        }
    } else if (!strcmp(kind, "spi_dev")) {
        domiot_spi_dev_msg(in, &err);
    } else if (!strcmp(kind, "uart_dev")) {
        domiot_uart_dev(in, &err);
    } else if (!strcmp(kind, "i2c_dev")) {
        domiot_i2c_dev(in, &err);
    } else if (!strcmp(kind, "wire_dev")) {
        domiot_wire_dev(in, &err);
    } else if (!strcmp(kind, "logic_dev")) {
        const char *wrong = logic_dev(in);

        if (wrong) {
            error_setg(&err, "%s", wrong);
        }
    } else if (!strcmp(kind, "i2s_in")) {
        domiot_i2s_in(in, &err);
    } else if (!strcmp(kind, "query")) {
        const char *what = qdict_get_try_str(in, "what");

        if (!what) {
            error_setg(&err, "query what?");
        } else if (!strcmp(what, "clock")) {
            value = QOBJECT(qnum_from_int(domiot_bridge_now()));
        } else if (!strcmp(what, "net_time")) {
            value = QOBJECT(qnum_from_int(cpu_virtual_clock_last_net_activity()));
        } else if (!strcmp(what, "fired")) {
            value = QOBJECT(qnum_from_uint(domiot_bridge_fired()));
        } else {
            error_setg(&err, "no such query: %s", what);
        }
    } else if (!strcmp(kind, "quit")) {
        qmp_quit(&err);
    } else {
        error_setg(&err, "unknown message \"%s\"", kind);
    }
    domiot_bridge_answer(b, in, err, value);
}

static void domiot_bridge_line(DomiotBridge *b, const char *line)
{
    Error *err = NULL;
    QObject *obj;
    QDict *in;

    if (!*line) {
        return;
    }
    obj = qobject_from_json(line, &err);
    in = obj ? qobject_to(QDict, obj) : NULL;
    if (!in) {
        QDict *msg = domiot_bridge_msg("error");

        qdict_put_str(msg, "text", err ? error_get_pretty(err) : "not a JSON object");
        domiot_bridge_send(b, msg);
        error_free(err);
        qobject_unref(obj);
        return;
    }
    domiot_bridge_handle(b, in);
    qobject_unref(in);
}

static int domiot_bridge_can_read(void *opaque)
{
    return 4096;
}

static void domiot_bridge_read(void *opaque, const uint8_t *buf, int size)
{
    DomiotBridge *b = opaque;
    char *nl;

    g_string_append_len(b->in, (const char *)buf, size);
    while ((nl = memchr(b->in->str, '\n', b->in->len))) {
        g_autofree char *line = g_strndup(b->in->str, nl - b->in->str);

        g_string_erase(b->in, 0, nl - b->in->str + 1);
        domiot_bridge_line(b, line);
    }
    if (b->in->len > DOMIOT_BRIDGE_MAX_LINE) {
        error_report("domiot-bridge: a line longer than %d bytes, dropped",
                     DOMIOT_BRIDGE_MAX_LINE);
        g_string_truncate(b->in, 0);
    }
}

static void domiot_bridge_hello(DomiotBridge *b)
{
    static const char *const features[] = {
        "run_until", "sleep", "pins", "serial", "power", "adc", "i2c", "pwm", "rmt", "wire", "spi",
        "uart", "i2s", "uart_dev", "spi_dev", "rmt_in", "logic", "sd",
        /* the parts' peripherals work on every machine, not on the C3's only */
        "all_chips",
    };
    QDict *msg = domiot_bridge_msg("hello");
    QList *list = qlist_new();
    MachineState *ms = current_machine;

    qdict_put_str(msg, "bridge", "domiot");
    qdict_put_int(msg, "version", DOMIOT_BRIDGE_VERSION);
    if (ms) {
        qdict_put_str(msg, "machine", MACHINE_GET_CLASS(ms)->name);
    }
    for (size_t i = 0; i < ARRAY_SIZE(features); i++) {
        qlist_append_str(list, features[i]);
    }
    qdict_put(msg, "features", list);
    domiot_bridge_send(b, msg);
}

static void domiot_bridge_event_cb(void *opaque, QEMUChrEvent event)
{
    DomiotBridge *b = opaque;

    switch (event) {
    case CHR_EVENT_OPENED:
        if (!b->connected) {
            b->connected = true;
            domiot_bridge_hello(b);
        }
        break;
    case CHR_EVENT_CLOSED:
        if (b->connected) {
            b->connected = false;
            /* The orchestrator is gone: nobody drives this machine any more */
            qemu_system_shutdown_request(SHUTDOWN_CAUSE_HOST_QMP_QUIT);
        }
        break;
    default:
        break;
    }
}

/* --- The object ------------------------------------------------------------------- */

static void domiot_bridge_complete(UserCreatable *uc, Error **errp)
{
    DomiotBridge *b = DOMIOT_BRIDGE(uc);
    Chardev *chr;

    if (the_bridge) {
        error_setg(errp, "there can be only one domiot-bridge");
        return;
    }
    if (!b->chr_name) {
        error_setg(errp, "domiot-bridge needs a chardev");
        return;
    }
    chr = qemu_chr_find(b->chr_name);
    if (!chr) {
        error_setg(errp, "domiot-bridge: no chardev '%s'", b->chr_name);
        return;
    }
    if (!qemu_chr_fe_init(&b->chr, chr, errp)) {
        return;
    }
    the_bridge = b;
    b->vm_state = qemu_add_vm_change_state_handler(domiot_bridge_vm_state, b);
    /*
     * The main loop of this fork polls a private GLib context, the main
     * thread's default (util/main-loop.c), not GLib's global one
     */
    qemu_chr_fe_set_handlers(&b->chr, domiot_bridge_can_read, domiot_bridge_read,
                             domiot_bridge_event_cb, NULL, b,
                             g_main_context_get_thread_default(), true);
}

static char *domiot_bridge_get_chardev(Object *obj, Error **errp)
{
    return g_strdup(DOMIOT_BRIDGE(obj)->chr_name);
}

static void domiot_bridge_set_chardev(Object *obj, const char *value, Error **errp)
{
    DomiotBridge *b = DOMIOT_BRIDGE(obj);

    if (qemu_chr_fe_backend_connected(&b->chr)) {
        error_setg(errp, "the bridge's chardev can no longer be changed");
        return;
    }
    g_free(b->chr_name);
    b->chr_name = g_strdup(value);
}

static void domiot_bridge_init(Object *obj)
{
    DomiotBridge *b = DOMIOT_BRIDGE(obj);

    b->in = g_string_new(NULL);
    b->cpu_running = true;
    memset(b->pins, -1, sizeof(b->pins));
}

static void domiot_bridge_finalize(Object *obj)
{
    DomiotBridge *b = DOMIOT_BRIDGE(obj);

    if (the_bridge == b) {
        the_bridge = NULL;
    }
    if (b->vm_state) {
        qemu_del_vm_change_state_handler(b->vm_state);
    }
    qemu_chr_fe_deinit(&b->chr, false);
    g_string_free(b->in, true);
    g_free(b->chr_name);
}

static bool domiot_bridge_can_be_deleted(UserCreatable *uc)
{
    return false;
}

static void domiot_bridge_class_init(ObjectClass *oc, void *data)
{
    UserCreatableClass *ucc = USER_CREATABLE_CLASS(oc);

    ucc->complete = domiot_bridge_complete;
    ucc->can_be_deleted = domiot_bridge_can_be_deleted;
    object_class_property_add_str(oc, "chardev", domiot_bridge_get_chardev,
                                  domiot_bridge_set_chardev);
    object_class_property_set_description(oc, "chardev",
        "The socket to the orchestrator (one JSON object per line)");
}

static const TypeInfo domiot_bridge_info = {
    .name = TYPE_DOMIOT_BRIDGE,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(DomiotBridge),
    .instance_init = domiot_bridge_init,
    .instance_finalize = domiot_bridge_finalize,
    .class_init = domiot_bridge_class_init,
    .interfaces = (InterfaceInfo[]) {
        { TYPE_USER_CREATABLE },
        { }
    },
};

static void domiot_bridge_register_types(void)
{
    type_register_static(&domiot_bridge_info);
}

type_init(domiot_bridge_register_types)
