/*
 * domIOT: every line the guest writes on a UART, as a QMP event stamped
 * with the virtual clock (DOMIOT_SERIAL, qapi/domiot.json).
 *
 * The lines travel in the same QMP stream as the STOP events, so the
 * orchestrator has every line written before a stop when the stop arrives,
 * with no waiting, and each line carries the exact virtual time at which it
 * was written, however far idle time or a deep sleep moved the clock since.
 * A line still unfinished when the machine stops is sent with eol=false and
 * its end follows in a later event.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "sysemu/runstate.h"
#include "qapi/qapi-events-domiot.h"
#include "hw/misc/domiot_serial.h"
#include "hw/misc/domiot_bridge.h"

#define DOMIOT_SERIAL_UARTS 8
#define DOMIOT_SERIAL_MAX_LINE 4096

typedef struct DomiotSerialLine {
    GString *text;
    int64_t start_ns;
} DomiotSerialLine;

/* Raw bytes are sent this long (virtual time) after the first one waiting */
#define DOMIOT_SERIAL_RAW_NS (5 * SCALE_MS)

/* A device's bytes reach the receiver at most this many per millisecond */
#define DOMIOT_SERIAL_DEV_STEP_NS SCALE_MS
#define DOMIOT_SERIAL_DEV_BYTES 16
#define DOMIOT_SERIAL_DEV_SEEN 512   /* hex digits of the last bytes sent */
#define DOMIOT_SERIAL_DEV_OUT 4096

typedef struct DomiotSerialPort {
    void (*receive)(void *opaque, const uint8_t *buf, int size);
    int (*can_receive)(void *opaque);
    void *opaque;
    GByteArray *raw;
    int64_t raw_start_ns;
    /* uart_dev: what the device answers, and what it streams */
    GHashTable *replies;
    int64_t delay_ns;
    GString *seen;
    GByteArray *out;
    QEMUTimer *out_timer;
    GBytes *stream;
    int64_t period_ns;
    QEMUTimer *stream_timer;
} DomiotSerialPort;

static bool events_on;
static uint32_t raw_uarts;
static DomiotSerialPort ports[DOMIOT_SERIAL_UARTS];
static QEMUTimer *raw_timer;
static DomiotSerialLine lines[DOMIOT_SERIAL_UARTS];
static VMChangeStateEntry *vm_state_entry;

static void domiot_serial_emit(int uart, bool eol)
{
    DomiotSerialLine *l = &lines[uart];

    if (eol && l->text->len && l->text->str[l->text->len - 1] == '\r') {
        g_string_truncate(l->text, l->text->len - 1);
    }
    /* With a domiot-bridge connected, the lines go to it (ADR 0011 of domIOT) */
    if (!domiot_bridge_serial(uart, l->start_ns, l->text->str, eol)) {
        qapi_event_send_domiot_serial(uart, l->start_ns, l->text->str, eol);
    }
    g_string_truncate(l->text, 0);
}

static void domiot_serial_raw_flush(void)
{
    for (int i = 0; i < DOMIOT_SERIAL_UARTS; i++) {
        DomiotSerialPort *p = &ports[i];

        if (p->raw && p->raw->len) {
            domiot_bridge_uart(i, p->raw_start_ns, p->raw->data, p->raw->len);
            g_byte_array_set_size(p->raw, 0);
        }
    }
}

static void domiot_serial_raw_timer(void *opaque)
{
    domiot_serial_raw_flush();
}

void domiot_serial_set_raw(uint32_t uarts)
{
    raw_uarts = uarts;
    if (uarts && !raw_timer) {
        raw_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, domiot_serial_raw_timer, NULL);
    }
}

void domiot_serial_register(int uart, void (*receive)(void *opaque, const uint8_t *buf,
                                                      int size),
                            int (*can_receive)(void *opaque), void *opaque)
{
    if (uart >= 0 && uart < DOMIOT_SERIAL_UARTS) {
        ports[uart].receive = receive;
        ports[uart].can_receive = can_receive;
        ports[uart].opaque = opaque;
    }
}

/* The device's bytes waiting, into the receiver as fast as it takes them */
static void domiot_serial_dev_out(void *opaque)
{
    DomiotSerialPort *p = opaque;
    int n;

    if (!p->out || !p->out->len || !p->receive) {
        return;
    }
    n = MIN(p->out->len, DOMIOT_SERIAL_DEV_BYTES);
    if (p->can_receive) {
        n = MIN(n, p->can_receive(p->opaque));
    }
    if (n > 0) {
        p->receive(p->opaque, p->out->data, n);
        g_byte_array_remove_range(p->out, 0, n);
    }
    if (p->out->len) {
        timer_mod_ns(p->out_timer,
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DOMIOT_SERIAL_DEV_STEP_NS);
    }
}

static void domiot_serial_dev_send(DomiotSerialPort *p, const uint8_t *data, size_t len,
                                   int64_t delay_ns)
{
    if (!len) {
        return;
    }
    if (p->out->len + len > DOMIOT_SERIAL_DEV_OUT) {
        return;   /* the firmware does not read: drop, like a real line */
    }
    g_byte_array_append(p->out, data, len);
    if (!timer_pending(p->out_timer)) {
        timer_mod_ns(p->out_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay_ns);
    }
}

static void domiot_serial_dev_stream(void *opaque)
{
    DomiotSerialPort *p = opaque;
    gsize len;
    const uint8_t *data;

    if (!p->stream || p->period_ns <= 0) {
        return;
    }
    data = g_bytes_get_data(p->stream, &len);
    domiot_serial_dev_send(p, data, len, 0);
    timer_mod_ns(p->stream_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + p->period_ns);
}

/* A byte the firmware sent to a device: answer when a request ends with it */
static void domiot_serial_dev_tx(DomiotSerialPort *p, uint8_t byte)
{
    static const char digits[] = "0123456789abcdef";
    GHashTableIter it;
    gpointer key, value;
    GBytes *best = NULL;
    size_t best_len = 0;

    g_string_append_c(p->seen, digits[byte >> 4]);
    g_string_append_c(p->seen, digits[byte & 15]);
    if (p->seen->len > DOMIOT_SERIAL_DEV_SEEN) {
        g_string_erase(p->seen, 0, p->seen->len - DOMIOT_SERIAL_DEV_SEEN);
    }
    g_hash_table_iter_init(&it, p->replies);
    while (g_hash_table_iter_next(&it, &key, &value)) {
        size_t len = strlen(key);

        if (len > best_len && g_str_has_suffix(p->seen->str, key)) {
            best = value;
            best_len = len;
        }
    }
    if (best) {
        gsize len;
        const uint8_t *data = g_bytes_get_data(best, &len);

        g_string_truncate(p->seen, 0);
        domiot_serial_dev_send(p, data, len, p->delay_ns);
    }
}

bool domiot_serial_set_dev(int uart, GHashTable *replies, int64_t delay_ns,
                           GBytes *stream, int64_t period_ns)
{
    DomiotSerialPort *p;

    if (uart < 0 || uart >= DOMIOT_SERIAL_UARTS || !ports[uart].receive) {
        if (replies) {
            g_hash_table_unref(replies);
        }
        if (stream) {
            g_bytes_unref(stream);
        }
        return false;
    }
    p = &ports[uart];
    if (!p->seen) {
        p->seen = g_string_new(NULL);
        p->out = g_byte_array_new();
        p->out_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, domiot_serial_dev_out, p);
        p->stream_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, domiot_serial_dev_stream, p);
    }
    if (p->replies) {
        g_hash_table_unref(p->replies);
    }
    p->replies = replies;
    p->delay_ns = MAX(delay_ns, 0);
    g_clear_pointer(&p->stream, g_bytes_unref);
    p->stream = stream;
    if (stream && period_ns > 0) {
        /* A new period starts now; a stream only refreshed keeps its rhythm */
        if (!timer_pending(p->stream_timer) || period_ns != p->period_ns) {
            timer_mod_ns(p->stream_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
    } else {
        timer_del(p->stream_timer);
    }
    p->period_ns = period_ns;
    return true;
}

bool domiot_serial_rx(int uart, const uint8_t *buf, int size)
{
    if (uart < 0 || uart >= DOMIOT_SERIAL_UARTS || !ports[uart].receive) {
        return false;
    }
    ports[uart].receive(ports[uart].opaque, buf, size);
    return true;
}

void domiot_serial_flush(void)
{
    if (!events_on) {
        return;
    }
    domiot_serial_raw_flush();
    for (int i = 0; i < DOMIOT_SERIAL_UARTS; i++) {
        if (lines[i].text && lines[i].text->len) {
            domiot_serial_emit(i, false);
        }
    }
}

/* The machine stops: what it wrote so far must come before the STOP event */
static void domiot_serial_vm_state(void *opaque, bool running, RunState state)
{
    if (!running) {
        domiot_serial_flush();
    }
}

void domiot_serial_set_events(bool on)
{
    if (on && !vm_state_entry) {
        vm_state_entry = qemu_add_vm_change_state_handler(domiot_serial_vm_state,
                                                          NULL);
    }
    if (!on) {
        for (int i = 0; i < DOMIOT_SERIAL_UARTS; i++) {
            if (lines[i].text) {
                g_string_truncate(lines[i].text, 0);
            }
        }
    }
    events_on = on;
}

bool domiot_serial_events(void)
{
    return events_on;
}

void domiot_serial_tx(int uart, uint8_t byte)
{
    DomiotSerialLine *l;

    if (uart < 0 || uart >= DOMIOT_SERIAL_UARTS) {
        return;
    }
    if (ports[uart].replies) {
        domiot_serial_dev_tx(&ports[uart], byte);
    }
    if (!events_on) {
        return;
    }
    if (raw_uarts & BIT(uart)) {
        DomiotSerialPort *p = &ports[uart];

        if (!p->raw) {
            p->raw = g_byte_array_new();
        }
        if (!p->raw->len) {
            p->raw_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            timer_mod_ns(raw_timer, p->raw_start_ns + DOMIOT_SERIAL_RAW_NS);
        }
        g_byte_array_append(p->raw, &byte, 1);
        if (p->raw->len >= DOMIOT_SERIAL_MAX_LINE) {
            domiot_serial_raw_flush();
        }
        return;
    }
    if (byte == '\0') {
        return;
    }
    l = &lines[uart];
    if (!l->text) {
        l->text = g_string_new(NULL);
    }
    if (!l->text->len) {
        l->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
    if (byte == '\n') {
        domiot_serial_emit(uart, true);
        return;
    }
    g_string_append_c(l->text, byte);
    if (l->text->len >= DOMIOT_SERIAL_MAX_LINE) {
        domiot_serial_emit(uart, false);
    }
}
