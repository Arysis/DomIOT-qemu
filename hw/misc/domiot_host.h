/*
 * domIOT: what domiot_logic.c and domiot_sdcard.c ask of QEMU. In domIOT's own emulators,
 * emulators/common/domiot.h gives them the same.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef DOMIOT_HOST_H
#define DOMIOT_HOST_H

#include "qapi/qmp/qdict.h"
#include "qemu/timer.h"
#include "hw/misc/domiot_bridge.h"

#define US 1000LL
#define MS 1000000LL
#define GPIOS 64
#define LEN(a) ((int)ARRAY_SIZE(a))

typedef QDict Json;

typedef struct {
    uint8_t *data;
    size_t len;
} Bytes;

typedef struct Timer {
    void (*fire)(void *arg);
    void *arg;
    QEMUTimer *timer;
} Timer;

static inline int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static inline void timer_fired(void *opaque)
{
    Timer *t = opaque;

    t->fire(t->arg);
}

static inline void timer_set(Timer *t, int64_t at_ns)
{
    if (!t->timer) {
        t->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, timer_fired, t);
    }
    timer_mod_ns(t->timer, at_ns);
}

static inline void timer_stop(Timer *t)
{
    if (t->timer) {
        timer_del(t->timer);
    }
}

static inline bool pin_exists(int64_t gpio)
{
    return gpio >= 0 && gpio < 49;      /* the ESP32-S3's GPIO0 to 48 */
}

static inline void pin_drive(int gpio, bool level)
{
    domiot_bridge_drive(gpio, level);
}

#define say domiot_bridge_say

static inline int64_t json_int(const Json *in, const char *key, int64_t otherwise)
{
    return qdict_get_try_int(in, key, otherwise);
}

static inline const char *json_text(const Json *in, const char *key)
{
    return qdict_get_try_str(in, key);
}

static inline bool bytes_unhex(Bytes *b, const char *hex)
{
    size_t n = strlen(hex) / 2;

    b->data = g_realloc(b->data, n + 1);
    b->len = 0;
    for (size_t i = 0; i < n; i++) {
        int high = g_ascii_xdigit_value(hex[2 * i]);
        int low = g_ascii_xdigit_value(hex[2 * i + 1]);

        if (high < 0 || low < 0) {
            return false;
        }
        b->data[b->len++] = high << 4 | low;
    }
    return strlen(hex) % 2 == 0;
}

#endif
