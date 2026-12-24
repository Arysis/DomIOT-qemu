/*
 * domIOT: the MCPWM of the ESP32 and the ESP32-S3, for the bridge.
 *
 * ESP32Servo drives its servos with it on the ESP32-S3. The registers are kept, and
 * each change of what a generator's pin does is sent as a "pwm" message, like the
 * LEDC's: the duty and the frequency are worked out from the timer, the comparators
 * and the generator's actions over one period.
 *
 * Not played: the shadow registers (a new value counts at once), the synchronisation,
 * the dead time, the carrier, the faults, the capture and the interrupts.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "hw/misc/domiot_bridge.h"
#include "hw/misc/domiot_mcpwm.h"

#define MCPWM_CLOCK_HZ 160000000.0          /* PLL_F160M */
#define MCPWM_FIRST_CHANNEL 16              /* on the bridge: after the LEDC's */

#define R_CLK_CFG 0x00
#define R_TIMER_CFG0(t) (0x04 + 0x10 * (t)) /* prescale 7:0, period 23:8 */
#define R_TIMER_CFG1(t) (0x08 + 0x10 * (t)) /* start 2:0, mode 4:3 */
#define R_OPERATOR_TIMERSEL 0x38
#define R_OPERATOR 0x3c                     /* the first operator's registers */
#define OPERATOR_SIZE 0x38
#define R_TSTMP(o, c) (R_OPERATOR + OPERATOR_SIZE * (o) + 0x04 + 4 * (c))
#define R_FORCE(o) (R_OPERATOR + OPERATOR_SIZE * (o) + 0x10)
#define R_ACTIONS(o, g) (R_OPERATOR + OPERATOR_SIZE * (o) + 0x14 + 4 * (g))

enum { MODE_FREEZE, MODE_UP, MODE_DOWN, MODE_UP_DOWN };
enum { KEEP, LOW, HIGH, TOGGLE };
/* Where an event's action is in a generator's register; counting down, 12 bits up */
enum { ON_ZERO = 0, ON_PERIOD = 2, ON_A = 4, ON_B = 6, COUNTING_DOWN = 12 };

static uint32_t reg(DomiotMcpwmState *s, hwaddr addr)
{
    return s->regs[addr / 4];
}

typedef struct Event {
    uint32_t at;
    int action;
} Event;

static int by_time(const void *a, const void *b)
{
    const Event *x = a, *y = b;

    return x->at < y->at ? -1 : x->at > y->at;
}

/* A generator's duty (%) over one cycle of its timer */
static double domiot_mcpwm_duty(DomiotMcpwmState *s, int op, int gen, int mode,
                                uint32_t period, uint32_t cycle)
{
    uint32_t actions = reg(s, R_ACTIONS(op, gen));
    Event events[8];
    int n = 0;
    int level = 0;
    uint32_t high = 0;

#define ADD(when, shift) \
    events[n++] = (Event) { (when), extract32(actions, (shift), 2) }
    if (mode != MODE_DOWN) {
        ADD(0, ON_ZERO);
        for (int c = 0; c < 2; c++) {
            uint32_t at = extract32(reg(s, R_TSTMP(op, c)), 0, 16);
            if (at <= period) {
                ADD(at, c ? ON_B : ON_A);
            }
        }
        if (mode == MODE_UP) {
            ADD(period, ON_PERIOD);
        }
    }
    if (mode != MODE_UP) {
        uint32_t top = mode == MODE_DOWN ? 0 : period;

        ADD(top, COUNTING_DOWN + ON_PERIOD);
        for (int c = 0; c < 2; c++) {
            uint32_t at = extract32(reg(s, R_TSTMP(op, c)), 0, 16);
            if (at <= period) {
                ADD(top + period - at, COUNTING_DOWN + (c ? ON_B : ON_A));
            }
        }
        if (mode == MODE_DOWN) {
            ADD(period, COUNTING_DOWN + ON_ZERO);
        }
    }
#undef ADD
    /* A stable order: at the same time, the one added last decides */
    for (int i = 0; i < n; i++) {
        events[i].at = events[i].at * 8 + i;
    }
    qsort(events, n, sizeof(Event), by_time);
    /* The first turn finds the level the cycle starts with, the second one counts */
    for (int turn = 0; turn < 2; turn++) {
        uint32_t now = 0;

        high = 0;
        for (int i = 0; i <= n; i++) {
            uint32_t at = i < n ? MIN(events[i].at / 8, cycle) : cycle;

            high += level ? at - now : 0;
            now = at;
            if (i < n && events[i].action != KEEP) {
                level = events[i].action == TOGGLE ? !level : events[i].action == HIGH;
            }
        }
    }
    return 100.0 * high / cycle;
}

static void domiot_mcpwm_report(DomiotMcpwmState *s)
{
    for (int g = 0; g < DOMIOT_MCPWM_GENERATORS; g++) {
        int op = g / 2;
        int timer = extract32(reg(s, R_OPERATOR_TIMERSEL), 2 * op, 2);
        uint64_t gpios = s->gpios(s->unit, g);
        uint32_t cfg0, cfg1, period, cycle;
        int mode, forced;
        double duty = 0, freq;

        if (timer > 2 || !gpios) {
            continue;
        }
        cfg0 = reg(s, R_TIMER_CFG0(timer));
        cfg1 = reg(s, R_TIMER_CFG1(timer));
        period = extract32(cfg0, 8, 16);
        mode = extract32(cfg1, 3, 2);
        if (mode == MODE_FREEZE || !period) {
            continue;
        }
        cycle = mode == MODE_UP_DOWN ? 2 * period : period + 1;
        freq = MCPWM_CLOCK_HZ / (extract32(reg(s, R_CLK_CFG), 0, 8) + 1) /
               (extract32(cfg0, 0, 8) + 1) / cycle;
        forced = extract32(reg(s, R_FORCE(op)), 6 + 2 * (g % 2), 2);
        /* start: 0 and 1 stop the timer at zero or at its period */
        if (forced == LOW || forced == HIGH) {
            duty = forced == HIGH ? 100 : 0;
        } else if (extract32(cfg1, 0, 3) >= 2) {
            duty = domiot_mcpwm_duty(s, op, g % 2, mode, period, cycle);
        }
        domiot_bridge_pwm(MCPWM_FIRST_CHANNEL + DOMIOT_MCPWM_GENERATORS * s->unit + g,
                          gpios, duty, freq);
    }
}

static uint64_t domiot_mcpwm_read(void *opaque, hwaddr addr, unsigned int size)
{
    return reg(opaque, addr);
}

static void domiot_mcpwm_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    DomiotMcpwmState *s = opaque;

    s->regs[addr / 4] = value;
    domiot_mcpwm_report(s);
}

static const MemoryRegionOps domiot_mcpwm_ops = {
    .read = domiot_mcpwm_read,
    .write = domiot_mcpwm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void domiot_mcpwm_reset(DeviceState *dev)
{
    DomiotMcpwmState *s = DOMIOT_MCPWM(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void domiot_mcpwm_init(Object *obj)
{
    DomiotMcpwmState *s = DOMIOT_MCPWM(obj);

    memory_region_init_io(&s->iomem, obj, &domiot_mcpwm_ops, s, TYPE_DOMIOT_MCPWM,
                          sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static void domiot_mcpwm_class_init(ObjectClass *klass, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), domiot_mcpwm_reset);
}

static const TypeInfo domiot_mcpwm_info = {
    .name = TYPE_DOMIOT_MCPWM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(DomiotMcpwmState),
    .instance_init = domiot_mcpwm_init,
    .class_init = domiot_mcpwm_class_init,
};

static void domiot_mcpwm_register_types(void)
{
    type_register_static(&domiot_mcpwm_info);
}

type_init(domiot_mcpwm_register_types)
