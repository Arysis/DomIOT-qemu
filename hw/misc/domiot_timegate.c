/*
 * domIOT time gate: stop the machine at an exact virtual time.
 *
 *   { "execute": "qom-set", "arguments": { "path": "/machine/timegate",
 *     "property": "deadline-ns", "value": 1800000000000 } }
 *
 * When QEMU_CLOCK_VIRTUAL reaches deadline-ns the machine pauses, which sends
 * the QMP STOP event, and "fired" is incremented; "cont" resumes it. This is
 * how the orchestrator owns time: it lets the firmware run up to its next
 * scenario event and never past it. With -icount the stop happens on the
 * exact instruction, also with "sleep=on": idle warps are clamped to the
 * gate, and the clock is held until the machine has really stopped. A deep
 * sleep skipped by the ESP32-C3 RTC also stops at the earliest gate.
 * deadline-ns = -1 disarms the gate; "clock-ns" reads the virtual clock.
 *
 * "fast-idle" (off by default) and "net-quiet-ms" (250) choose how idle time
 * passes with -icount sleep=on: at once while the guest's network is quiet,
 * in real time while it talks to the host (system/cpu-timers.c).
 * "net-activity-ns" reads the virtual clock at the guest's last network
 * packet (-1 before the first): the time to give a message the guest sent.
 * "serial-events" (off by default) sends every line the guest writes on a
 * UART as a DOMIOT_SERIAL QMP event (hw/misc/domiot_serial.c).
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/queue.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "sysemu/cpu-timers.h"
#include "sysemu/runstate.h"
#include "hw/core/cpu.h"
#include "hw/misc/domiot_timegate.h"
#include "hw/misc/domiot_serial.h"

OBJECT_DECLARE_SIMPLE_TYPE(DomiotTimeGate, DOMIOT_TIMEGATE)

struct DomiotTimeGate {
    Object parent_obj;
    QEMUTimer *timer;
    int64_t deadline_ns;
    uint32_t fired;
    QTAILQ_ENTRY(DomiotTimeGate) next;
};

static QTAILQ_HEAD(, DomiotTimeGate) gates = QTAILQ_HEAD_INITIALIZER(gates);

int64_t domiot_timegate_next_deadline(void)
{
    DomiotTimeGate *g;
    int64_t best = -1;

    QTAILQ_FOREACH(g, &gates, next) {
        if (g->deadline_ns >= 0 && (best < 0 || g->deadline_ns < best)) {
            best = g->deadline_ns;
        }
    }
    return best;
}

static void domiot_timegate_update_limit(void)
{
    cpu_virtual_clock_set_limit(domiot_timegate_next_deadline());
}

void domiot_stop_machine(void)
{
    CPUState *cpu;

    /* No idle warp may move the clock until the main loop has stopped */
    cpu_virtual_clock_hold();
    if (current_cpu) {
        /*
         * A vCPU thread, with the BQL: with TCG round robin every vCPU runs on this
         * thread, so marking them all stopped keeps the next ones from running.
         */
        CPU_FOREACH(cpu) {
            cpu->stop = true;
            cpu_exit(cpu);
        }
    }
    /* From a vCPU thread this stops the CPU at once and asks the main loop */
    vm_stop(RUN_STATE_PAUSED);
}

static void domiot_timegate_cb(void *opaque)
{
    DomiotTimeGate *g = opaque;

    g->deadline_ns = -1;
    domiot_timegate_update_limit();
    g->fired++;
    domiot_stop_machine();
}

static void domiot_timegate_get_deadline(Object *obj, Visitor *v, const char *name,
                                         void *opaque, Error **errp)
{
    DomiotTimeGate *g = DOMIOT_TIMEGATE(obj);
    int64_t value = g->deadline_ns;

    visit_type_int64(v, name, &value, errp);
}

static void domiot_timegate_set_deadline(Object *obj, Visitor *v, const char *name,
                                         void *opaque, Error **errp)
{
    DomiotTimeGate *g = DOMIOT_TIMEGATE(obj);
    int64_t value, now;

    if (!visit_type_int64(v, name, &value, errp)) {
        return;
    }
    if (value < 0) {
        g->deadline_ns = -1;
        timer_del(g->timer);
        domiot_timegate_update_limit();
        return;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (value <= now) {
        error_setg(errp, "deadline %" PRId64 " ns is not after the virtual clock (%"
                   PRId64 " ns)", value, now);
        return;
    }
    g->deadline_ns = value;
    timer_mod_ns(g->timer, value);
    domiot_timegate_update_limit();
}

static void domiot_timegate_get_fired(Object *obj, Visitor *v, const char *name,
                                      void *opaque, Error **errp)
{
    uint32_t value = DOMIOT_TIMEGATE(obj)->fired;

    visit_type_uint32(v, name, &value, errp);
}

static void domiot_timegate_get_clock(Object *obj, Visitor *v, const char *name,
                                      void *opaque, Error **errp)
{
    int64_t value = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    visit_type_int64(v, name, &value, errp);
}

static bool domiot_timegate_get_fast_idle(Object *obj, Error **errp)
{
    return cpu_virtual_clock_fast_idle();
}

static void domiot_timegate_set_fast_idle(Object *obj, bool value, Error **errp)
{
    cpu_virtual_clock_set_fast_idle(value);
}

static void domiot_timegate_get_net_quiet(Object *obj, Visitor *v, const char *name,
                                          void *opaque, Error **errp)
{
    int64_t value = cpu_virtual_clock_net_quiet_ms();

    visit_type_int64(v, name, &value, errp);
}

static void domiot_timegate_set_net_quiet(Object *obj, Visitor *v, const char *name,
                                          void *opaque, Error **errp)
{
    int64_t value;

    if (!visit_type_int64(v, name, &value, errp)) {
        return;
    }
    if (value < 0) {
        error_setg(errp, "net-quiet-ms must be 0 or more");
        return;
    }
    cpu_virtual_clock_set_net_quiet_ms(value);
}

static void domiot_timegate_get_net_activity(Object *obj, Visitor *v, const char *name,
                                             void *opaque, Error **errp)
{
    int64_t value = cpu_virtual_clock_last_net_activity();

    visit_type_int64(v, name, &value, errp);
}

static bool domiot_timegate_get_serial_events(Object *obj, Error **errp)
{
    return domiot_serial_events();
}

static void domiot_timegate_set_serial_events(Object *obj, bool value, Error **errp)
{
    domiot_serial_set_events(value);
}

static void domiot_timegate_init(Object *obj)
{
    DomiotTimeGate *g = DOMIOT_TIMEGATE(obj);

    g->deadline_ns = -1;
    g->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, domiot_timegate_cb, g);
    QTAILQ_INSERT_TAIL(&gates, g, next);
}

static void domiot_timegate_finalize(Object *obj)
{
    DomiotTimeGate *g = DOMIOT_TIMEGATE(obj);

    QTAILQ_REMOVE(&gates, g, next);
    timer_free(g->timer);
    domiot_timegate_update_limit();
}

static void domiot_timegate_class_init(ObjectClass *oc, void *data)
{
    object_class_property_add(oc, "deadline-ns", "int",
                              domiot_timegate_get_deadline,
                              domiot_timegate_set_deadline, NULL, NULL);
    object_class_property_set_description(oc, "deadline-ns",
        "Pause the machine when the virtual clock reaches this time (ns), -1 = off");
    object_class_property_add(oc, "fired", "uint32",
                              domiot_timegate_get_fired, NULL, NULL, NULL);
    object_class_property_add(oc, "clock-ns", "int",
                              domiot_timegate_get_clock, NULL, NULL, NULL);
    object_class_property_add_bool(oc, "fast-idle", domiot_timegate_get_fast_idle,
                                   domiot_timegate_set_fast_idle);
    object_class_property_set_description(oc, "fast-idle",
        "With -icount sleep=on, idle time passes at once unless the network was "
        "active in the last net-quiet-ms of real time");
    object_class_property_add(oc, "net-quiet-ms", "int",
                              domiot_timegate_get_net_quiet,
                              domiot_timegate_set_net_quiet, NULL, NULL);
    object_class_property_add(oc, "net-activity-ns", "int",
                              domiot_timegate_get_net_activity, NULL, NULL, NULL);
    object_class_property_set_description(oc, "net-activity-ns",
        "Virtual clock (ns) at the guest's last network packet, -1 before the first");
    object_class_property_add_bool(oc, "serial-events",
                                   domiot_timegate_get_serial_events,
                                   domiot_timegate_set_serial_events);
    object_class_property_set_description(oc, "serial-events",
        "Send each line written on a UART as a DOMIOT_SERIAL QMP event");
}

static const TypeInfo domiot_timegate_info = {
    .name = TYPE_DOMIOT_TIMEGATE,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(DomiotTimeGate),
    .instance_init = domiot_timegate_init,
    .instance_finalize = domiot_timegate_finalize,
    .class_init = domiot_timegate_class_init,
};

static void domiot_timegate_register_types(void)
{
    type_register_static(&domiot_timegate_info);
}

type_init(domiot_timegate_register_types)
