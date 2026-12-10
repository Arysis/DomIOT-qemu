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

static bool events_on;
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

void domiot_serial_flush(void)
{
    if (!events_on) {
        return;
    }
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

    if (!events_on || uart < 0 || uart >= DOMIOT_SERIAL_UARTS || byte == '\0') {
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
