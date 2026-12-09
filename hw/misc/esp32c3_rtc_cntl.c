/*
 * ESP32-C3 RTC CNTL
 *
 * Copyright (c) 2023 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/misc/esp32c3_rtc_cntl.h"
#include "hw/timer/esp32c3_timg.h"
#include "hw/core/cpu.h"
#include "sysemu/runstate.h"
#include "sysemu/cpus.h"
#include "sysemu/cpu-timers.h"
#include "qapi/visitor.h"
#include "qapi/qapi-events-domiot.h"
#include "hw/misc/domiot_timegate.h"
#include "hw/misc/domiot_bridge.h"
#include "migration/vmstate.h"
#include "trace.h"


#define RTCCNTL_DEBUG     0
#define RTCCNTL_WARNING   0


static void esp32c3_reset_request(void *opaque, int n, int level)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(opaque);
    /* Make sure the "reset reason" is correct */
    assert(n < ESP32C3_COUNT_RESET);

    if (level) {
        s->reason = n;
        qemu_irq_raise(s->cpu_reset);
    }
}


/*
 * domIOT: deep and light sleep.
 *
 * ESP-IDF programs the RTC timer alarm (SLP_TIMER0/1, in RTC slow clock
 * ticks), the wake-up sources (WAKEUP_STATE), the GPIO wake-up pins
 * (GPIO_WAKEUP, GPIO0 to GPIO5 on the C3), then sets STATE0.SLEEP_EN.
 * DIG_PWC.DG_WRAP_PD_EN tells a deep sleep (the digital core is powered down
 * and restarts with reset reason DEEPSLEEP_RESET) from a light sleep (the CPU
 * waits for INT_RAW.SLP_WAKEUP and carries on).
 *
 * There is one clock: the RTC time is QEMU_CLOCK_VIRTUAL. While the chip
 * sleeps the CPU is halted and a timer waits for the RTC alarm.
 *
 * - sleep-mode=jump (default) skips the sleep at once: QEMU_CLOCK_VIRTUAL
 *   itself jumps to the alarm, so every device sees the same time. It never
 *   jumps past an armed domiot-timegate: the machine pauses there and the
 *   orchestrator can change a pin before it resumes. Needs -icount or no
 *   icount at all, not icount align=on.
 * - sleep-mode=wait lets the virtual clock run (in real time with
 *   -icount sleep=on) until the alarm or a wake-up pin.
 * - pause-on-sleep=on pauses the machine as it falls asleep (QMP STOP event):
 *   the orchestrator reads sleep-state, wake-deadline-ns, wake-gpio-high and
 *   wake-gpio-low, arms a gate or sets a pin, then sends "cont".
 * - each wake-up sends a DOMIOT_WAKE event (cause, pins, virtual time), and
 *   the wake-cause property keeps the last cause.
 *
 * A pin set from QMP (qom-set /machine/gpio gpio5 true) wakes the chip when
 * it is enabled at that level; a wake-up pin already at its level ends the
 * sleep at once.
 */

#define ESP32C3_RTC_GPIO_WAKEUP_PINS   6
#define ESP32C3_RTC_GPIO_TRIG_EN       BIT(2)
#define ESP32C3_RTC_TIMER_TRIG_EN      BIT(3)
#define ESP32C3_RTC_GPIO_INT_LOW_LEVEL  4
#define ESP32C3_RTC_GPIO_INT_HIGH_LEVEL 5

static int64_t esp32c3_rtc_now_ns(ESP32C3RtcCntlState *s)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/* One RTC tick is one RC_SLOW period, a whole number of ns (esp32c3_timg.h) */
static uint64_t esp32c3_rtc_ns_to_ticks(int64_t ns)
{
    return ns / ESP32C3_RC_SLOW_PERIOD_NS;
}

static int64_t esp32c3_rtc_ticks_to_ns(uint64_t ticks)
{
    return ticks * ESP32C3_RC_SLOW_PERIOD_NS;
}

static bool esp32c3_rtc_jump_mode(ESP32C3RtcCntlState *s)
{
    return s->sleep_mode == NULL || strcmp(s->sleep_mode, "wait") != 0;
}

/* Masks of the GPIO0-5 pins enabled to wake the chip at a high or low level */
static uint32_t esp32c3_rtc_gpio_enabled(ESP32C3RtcCntlState *s, uint32_t type)
{
    uint32_t pins = 0;

    if (!(s->wakeup_state >> R_RTC_CNTL_RTC_WAKEUP_STATE_RTC_WAKEUP_ENA_SHIFT
          & ESP32C3_RTC_GPIO_TRIG_EN)) {
        return 0;
    }
    for (int n = 0; n < ESP32C3_RTC_GPIO_WAKEUP_PINS; n++) {
        if (((s->gpio_wakeup >> (31 - n)) & 1) &&
            ((s->gpio_wakeup >> (23 - 3 * n)) & 7) == type) {
            pins |= BIT(n);
        }
    }
    return pins;
}

/* Bit mask of the enabled wake-up pins that are at their wake-up level */
static uint32_t esp32c3_rtc_gpio_wake_pins(ESP32C3RtcCntlState *s)
{
    uint32_t levels;

    if (s->gpio == NULL) {
        return 0;
    }
    levels = s->gpio->gpio_in;
    return (esp32c3_rtc_gpio_enabled(s, ESP32C3_RTC_GPIO_INT_HIGH_LEVEL) & levels) |
           (esp32c3_rtc_gpio_enabled(s, ESP32C3_RTC_GPIO_INT_LOW_LEVEL) & ~levels);
}

/* Time until the RTC alarm in ns, or -1 when the timer cannot wake the chip */
static int64_t esp32c3_rtc_timer_delay_ns(ESP32C3RtcCntlState *s)
{
    const uint32_t ena = s->wakeup_state >> R_RTC_CNTL_RTC_WAKEUP_STATE_RTC_WAKEUP_ENA_SHIFT;
    uint64_t target;
    int64_t now_ns, target_ns;

    if (!(ena & ESP32C3_RTC_TIMER_TRIG_EN) ||
        !FIELD_EX32(s->slp_timer1, RTC_CNTL_RTC_SLP_TIMER1, RTC_MAIN_TIMER_ALARM_EN)) {
        return -1;
    }
    target = ((uint64_t)FIELD_EX32(s->slp_timer1, RTC_CNTL_RTC_SLP_TIMER1, SLP_VAL_HI) << 32)
             | s->slp_timer0;
    /* The hardware fires when the counter reaches the target, that is at the
     * start of tick `target`, not a whole number of ticks after now. */
    now_ns = esp32c3_rtc_now_ns(s);
    target_ns = esp32c3_rtc_ticks_to_ns(target);
    return target_ns > now_ns ? target_ns - now_ns : 0;
}

static void esp32c3_rtc_wake(ESP32C3RtcCntlState *s, uint32_t cause, uint32_t pins)
{
    if (!s->sleeping) {
        return;
    }
    s->sleeping = false;
    s->arm_on_resume = false;
    s->wake_deadline_ns = -1;
    timer_del(s->wake_timer);
    s->wakeup_cause = cause;
    s->gpio_wakeup = (s->gpio_wakeup & ~R_RTC_CNTL_RTC_CNTL_GPIO_WAKEUP_RTC_GPIO_WAKEUP_STATUS_MASK)
                     | pins;
    s->state0 &= ~R_RTC_CNTL_RTC_STATE0_SLEEP_EN_MASK;
    trace_esp32c3_rtc_wake(cause == ESP32C3_RTC_TIMER_TRIG_EN ? "timer" : "gpio", pins,
                           esp32c3_rtc_now_ns(s) / 1000);
    /* domIOT: the orchestrator writes the wake-up into its timeline */
    qapi_event_send_domiot_wake(cause == ESP32C3_RTC_TIMER_TRIG_EN ? DOMIOT_WAKE_CAUSE_TIMER
                                                                   : DOMIOT_WAKE_CAUSE_GPIO,
                                pins, s->deep_sleep, esp32c3_rtc_now_ns(s));
    domiot_bridge_wake(cause == ESP32C3_RTC_TIMER_TRIG_EN ? "timer" : "gpio", pins,
                       s->deep_sleep, esp32c3_rtc_now_ns(s));
    domiot_bridge_cpu(true);

    if (s->deep_sleep) {
        /* The digital core restarts; RTC registers and RTC memory are kept */
        esp32c3_reset_request(s, ESP32C3_DEEPSLEEP_RESET, 1);
    } else {
        /* Light sleep: the CPU carries on where it stopped */
        CPUState *cpu = first_cpu;

        s->int_raw |= R_RTC_CNTL_INT_RAW_RTC_SLP_WAKEUP_INT_RAW_MASK;
        if (cpu) {
            cpu->halted = 0;
            qemu_cpu_kick(cpu);
        }
    }
}

static void esp32c3_rtc_wake_timer_cb(void *opaque)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(opaque);
    esp32c3_rtc_wake(s, ESP32C3_RTC_TIMER_TRIG_EN, 0);
}

void esp32c3_rtc_cntl_gpio_changed(void *opaque, int n, int level)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(opaque);
    uint32_t pins;

    if (!s->sleeping || n >= ESP32C3_RTC_GPIO_WAKEUP_PINS) {
        return;
    }
    pins = esp32c3_rtc_gpio_wake_pins(s);
    if (pins) {
        esp32c3_rtc_wake(s, ESP32C3_RTC_GPIO_TRIG_EN, pins);
    }
}

/*
 * Jump mode: move the virtual clock to the RTC alarm, or to the earliest
 * time gate if it comes first. Expired timers fire on their next run.
 */
static void esp32c3_rtc_jump(ESP32C3RtcCntlState *s)
{
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    const int64_t gate = domiot_timegate_next_deadline();
    int64_t target = s->wake_deadline_ns;

    if (gate > now && (target < 0 || gate < target)) {
        target = gate;
    }
    if (target > now) {
        cpu_virtual_clock_jump(target - now);
    }
}

/* Start waiting for the wake-up: arm the RTC alarm, then jump if allowed */
static void esp32c3_rtc_arm(ESP32C3RtcCntlState *s)
{
    if (s->wake_deadline_ns >= 0) {
        timer_mod_ns(s->wake_timer, s->wake_deadline_ns);
    }
    if (!esp32c3_rtc_jump_mode(s)) {
        return;
    }
    if (icount_enabled() && icount_align_option) {
        if (!s->jump_warned) {
            warn_report("domiot: sleep-mode=jump is not possible with -icount align=on, "
                        "the chip sleeps in real time");
            s->jump_warned = true;
        }
        return;
    }
    esp32c3_rtc_jump(s);
}

/* The machine resumes after a pause: carry on with a sleep in progress */
static void esp32c3_rtc_vm_state_change(void *opaque, bool running, RunState state)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(opaque);

    if (!running || !s->sleeping) {
        return;
    }
    if (s->arm_on_resume) {
        s->arm_on_resume = false;
        esp32c3_rtc_arm(s);
    } else if (esp32c3_rtc_jump_mode(s) && !(icount_enabled() && icount_align_option)) {
        /* Stopped at a time gate: jump on to the alarm or the next gate */
        esp32c3_rtc_jump(s);
    }
}

static void esp32c3_rtc_sleep_start(ESP32C3RtcCntlState *s)
{
    const uint32_t pins = esp32c3_rtc_gpio_wake_pins(s);
    const int64_t delay = esp32c3_rtc_timer_delay_ns(s);

    s->sleeping = true;
    s->deep_sleep = FIELD_EX32(s->dig_pwc, RTC_CNTL_DIG_PWC, DG_WRAP_PD_EN);
    s->wake_deadline_ns = delay < 0 ? -1 : esp32c3_rtc_now_ns(s) + delay;
    trace_esp32c3_rtc_sleep(s->deep_sleep ? "deep" : "light", delay < 0 ? -1 : delay / 1000,
                            esp32c3_rtc_gpio_enabled(s, ESP32C3_RTC_GPIO_INT_HIGH_LEVEL),
                            esp32c3_rtc_gpio_enabled(s, ESP32C3_RTC_GPIO_INT_LOW_LEVEL),
                            esp32c3_rtc_jump_mode(s) ? "jump" : "wait",
                            s->pause_on_sleep ? ", pause" : "");
    if (!s->deep_sleep) {
        warn_report_once("domiot: light sleep is not supported yet: the digital GPIO "
                         "wake-up is not emulated and it has no test");
    }

    domiot_bridge_cpu(false);
    if (pins) {
        /* A wake-up pin is already at its level: the chip wakes up at once */
        esp32c3_rtc_wake(s, ESP32C3_RTC_GPIO_TRIG_EN, pins);
        return;
    }
    if (delay < 0 && !(s->wakeup_state >> R_RTC_CNTL_RTC_WAKEUP_STATE_RTC_WAKEUP_ENA_SHIFT
                       & ESP32C3_RTC_GPIO_TRIG_EN)) {
        trace_esp32c3_rtc_sleep_forever();
    }
    /* Halt the CPU until the alarm or a wake-up pin */
    if (current_cpu) {
        current_cpu->halted = 1;
        cpu_exit(current_cpu);
    }
    if (s->pause_on_sleep) {
        /* Let the orchestrator look first; arm when it resumes the machine */
        s->arm_on_resume = true;
        cpu_virtual_clock_hold();
        vm_stop(RUN_STATE_PAUSED);
        return;
    }
    esp32c3_rtc_arm(s);
}

/* Read-only properties for the orchestrator */
static char *esp32c3_rtc_get_sleep_state(Object *obj, Error **errp)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(obj);

    return g_strdup(!s->sleeping ? "awake" : s->deep_sleep ? "deep-sleep" : "light-sleep");
}

static void esp32c3_rtc_get_deadline(Object *obj, Visitor *v, const char *name,
                                     void *opaque, Error **errp)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(obj);
    int64_t value = s->sleeping ? s->wake_deadline_ns : -1;

    visit_type_int64(v, name, &value, errp);
}

/* The cause of the last wake-up: "timer", "gpio", or "none" since power-on */
static char *esp32c3_rtc_get_wake_cause(Object *obj, Error **errp)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(obj);

    switch (s->wakeup_cause) {
    case ESP32C3_RTC_TIMER_TRIG_EN:
        return g_strdup(DomiotWakeCause_str(DOMIOT_WAKE_CAUSE_TIMER));
    case ESP32C3_RTC_GPIO_TRIG_EN:
        return g_strdup(DomiotWakeCause_str(DOMIOT_WAKE_CAUSE_GPIO));
    default:
        return g_strdup("none");
    }
}

static void esp32c3_rtc_get_time(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    int64_t value = esp32c3_rtc_now_ns(ESP32C3_RTC_CNTL(obj));

    visit_type_int64(v, name, &value, errp);
}

static void esp32c3_rtc_get_gpio(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(obj);
    uint32_t value = esp32c3_rtc_gpio_enabled(s, (uintptr_t)opaque);

    visit_type_uint32(v, name, &value, errp);
}


static uint64_t esp32c3_rtc_cntl_read(void* opaque, hwaddr addr, unsigned int size)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(opaque);
    uint64_t r = 0;

    switch(addr) {
        case A_RTC_CNTL_RTC_OPTIONS0:
            r = s->options0;
            break;
        case A_RTC_CNTL_RTC_RESET_STATE:
            r = s->reason;
            break;
        case A_RTC_CNTL_RTC_SLP_TIMER0:
            r = s->slp_timer0;
            break;
        case A_RTC_CNTL_RTC_SLP_TIMER1:
            r = s->slp_timer1;
            break;
        case A_RTC_CNTL_RTC_TIME_LOW0:
            r = s->time_low0;
            break;
        case A_RTC_CNTL_RTC_TIME_HIGH0:
            r = s->time_high0;
            break;
        case A_RTC_CNTL_RTC_STATE0:
            r = s->state0;
            break;
        case A_RTC_CNTL_RTC_WAKEUP_STATE:
            r = s->wakeup_state;
            break;
        case A_RTC_CNTL_RTC_SLP_REJECT_CONF:
            r = s->slp_reject_conf;
            break;
        case A_RTC_CNTL_INT_ENA_RTC:
            r = s->int_ena;
            break;
        case A_RTC_CNTL_INT_RAW_RTC:
            r = s->int_raw;
            break;
        case A_RTC_CNTL_INT_ST_RTC:
            r = s->int_raw & s->int_ena;
            break;
        case A_RTC_CNTL_DIG_PWC:
            r = s->dig_pwc;
            break;
        case A_RTC_CNTL_RTC_SLP_WAKEUP_CAUSE:
            r = s->wakeup_cause;
            break;
        case A_RTC_CNTL_RTC_CNTL_GPIO_WAKEUP:
            r = s->gpio_wakeup;
            break;

        case A_RTC_CNTL_RTC_STORE0:
        case A_RTC_CNTL_RTC_STORE1:
        case A_RTC_CNTL_RTC_STORE2:
        case A_RTC_CNTL_RTC_STORE3:
            r = s->scratch_reg[(addr - A_RTC_CNTL_RTC_STORE0) / 4];
            break;

        case A_RTC_CNTL_RTC_STORE4:
        case A_RTC_CNTL_RTC_STORE5:
        case A_RTC_CNTL_RTC_STORE6:
        case A_RTC_CNTL_RTC_STORE7:
            r = s->scratch_reg[(addr - A_RTC_CNTL_RTC_STORE4) / 4 + 4];
            break;
        default:
#if RTCCNTL_WARNING
            /* Other registers are not supported yet */
            warn_report("[RTCCNTL] Unsupported read to %08lx", addr);
#endif
            break;
    }

    return r;
}


static void esp32c3_rtc_cntl_write(void* opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(opaque);
    const uint32_t c_value = value;

    switch(addr) {
        case A_RTC_CNTL_RTC_OPTIONS0:
            CLEAR_BIT(value, R_RTC_CNTL_RTC_OPTIONS0_SW_SYS_RST_SHIFT);
            CLEAR_BIT(value, R_RTC_CNTL_RTC_OPTIONS0_SW_PROCPU_RST_SHIFT);
            s->options0 = value;
            /* Check if we have to reset the CPU/machine */
            if (FIELD_EX32(c_value, RTC_CNTL_RTC_OPTIONS0, SW_SYS_RST)) {
                esp32c3_reset_request(opaque, ESP32C3_RTC_SW_SYS_RESET, 1);
            } else if (FIELD_EX32(c_value, RTC_CNTL_RTC_OPTIONS0, SW_PROCPU_RST)) {
                esp32c3_reset_request(opaque, ESP32C3_RTC_SW_CPU_RESET, 1);
            }
            break;

        case A_RTC_CNTL_RTC_STORE0:
        case A_RTC_CNTL_RTC_STORE1:
        case A_RTC_CNTL_RTC_STORE2:
        case A_RTC_CNTL_RTC_STORE3:
            s->scratch_reg[(addr - A_RTC_CNTL_RTC_STORE0) / 4] = value;
            break;

        case A_RTC_CNTL_RTC_SLP_TIMER0:
            s->slp_timer0 = value;
            break;
        case A_RTC_CNTL_RTC_SLP_TIMER1:
            s->slp_timer1 = value;
            break;
        case A_RTC_CNTL_RTC_TIME_UPDATE:
            if (FIELD_EX32(c_value, RTC_CNTL_RTC_TIME_UPDATE, RTC_TIME_UPDATE)) {
                const uint64_t ticks = esp32c3_rtc_ns_to_ticks(esp32c3_rtc_now_ns(s));
                s->time_low0 = (uint32_t)ticks;
                s->time_high0 = (ticks >> 32) & 0xffff;
            }
            break;
        case A_RTC_CNTL_RTC_STATE0:
            s->state0 = c_value & ~(R_RTC_CNTL_RTC_STATE0_SLEEP_EN_MASK |
                                    R_RTC_CNTL_RTC_STATE0_RTC_SLP_REJECT_CAUSE_CLR_MASK);
            if (FIELD_EX32(c_value, RTC_CNTL_RTC_STATE0, SLEEP_EN) && !s->sleeping) {
                s->state0 |= R_RTC_CNTL_RTC_STATE0_SLEEP_EN_MASK;
                esp32c3_rtc_sleep_start(s);
            }
            break;
        case A_RTC_CNTL_RTC_WAKEUP_STATE:
            s->wakeup_state = value;
            break;
        case A_RTC_CNTL_RTC_SLP_REJECT_CONF:
            s->slp_reject_conf = value;
            break;
        case A_RTC_CNTL_INT_ENA_RTC:
            s->int_ena = value;
            break;
        case A_RTC_CNTL_INT_ENA_RTC_W1TS:
            s->int_ena |= value;
            break;
        case A_RTC_CNTL_INT_ENA_RTC_W1TC:
            s->int_ena &= ~value;
            break;
        case A_RTC_CNTL_INT_CLR_RTC:
            s->int_raw &= ~value;
            break;
        case A_RTC_CNTL_DIG_PWC:
            s->dig_pwc = value;
            break;
        case A_RTC_CNTL_RTC_CNTL_GPIO_WAKEUP: {
            const uint32_t status_mask = R_RTC_CNTL_RTC_CNTL_GPIO_WAKEUP_RTC_GPIO_WAKEUP_STATUS_MASK;
            uint32_t status = s->gpio_wakeup & status_mask;
            if (FIELD_EX32(c_value, RTC_CNTL_RTC_CNTL_GPIO_WAKEUP, RTC_GPIO_WAKEUP_STATUS_CLR)) {
                status = 0;
            }
            s->gpio_wakeup = (c_value & ~status_mask &
                              ~R_RTC_CNTL_RTC_CNTL_GPIO_WAKEUP_RTC_GPIO_WAKEUP_STATUS_CLR_MASK)
                             | status;
            break;
        }

        case A_RTC_CNTL_RTC_STORE4:
        case A_RTC_CNTL_RTC_STORE5:
        case A_RTC_CNTL_RTC_STORE6:
        case A_RTC_CNTL_RTC_STORE7:
            s->scratch_reg[(addr - A_RTC_CNTL_RTC_STORE4) / 4 + 4] = value;
            break;

        default:
#if RTCCNTL_WARNING
            /* Other registers are not supported yet */
            warn_report("[RTCCNTL] Unsupported write to %08lx (%08lx)", addr, value);
#endif
            break;
    }
}


static const MemoryRegionOps esp_rtc_cntl_ops = {
    .read =  esp32c3_rtc_cntl_read,
    .write = esp32c3_rtc_cntl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};


static void esp32c3_rtc_cntl_reset_hold(Object *obj, ResetType type)
{
    static bool first_boot = true;
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(obj);
    s->options0 = 0;

    /*
     * domIOT: a reset that is not the wake-up (watchdog, brownout, QMP
     * system_reset) also ends a sleep, or the next sleep request is ignored.
     */
    s->sleeping = false;
    s->arm_on_resume = false;
    s->wake_deadline_ns = -1;
    s->state0 &= ~R_RTC_CNTL_RTC_STATE0_SLEEP_EN_MASK;
    if (s->wake_timer) {
        timer_del(s->wake_timer);
    }

    if (first_boot) {
        s->reason = ESP32C3_POWERON_RESET;
        first_boot = false;
    }

    qemu_irq_lower(s->cpu_reset);
}


static void esp32c3_rtc_cntl_realize(DeviceState *dev, Error **errp)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(dev);

    if (s->sleep_mode && strcmp(s->sleep_mode, "jump") != 0 &&
        strcmp(s->sleep_mode, "wait") != 0) {
        error_setg(errp, "sleep-mode must be \"jump\" or \"wait\", not \"%s\"",
                   s->sleep_mode);
        return;
    }
    s->vm_state = qemu_add_vm_change_state_handler(esp32c3_rtc_vm_state_change, s);
    esp32c3_rtc_cntl_reset_hold(OBJECT(dev), RESET_TYPE_COLD);
}


static void esp32c3_rtc_cntl_init(Object *obj)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    s->wake_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, esp32c3_rtc_wake_timer_cb, s);
    s->wake_deadline_ns = -1;

    /* domIOT: what the orchestrator reads when the chip falls asleep */
    object_property_add_str(obj, "sleep-state", esp32c3_rtc_get_sleep_state, NULL);
    object_property_add_str(obj, "wake-cause", esp32c3_rtc_get_wake_cause, NULL);
    object_property_add(obj, "wake-deadline-ns", "int", esp32c3_rtc_get_deadline,
                        NULL, NULL, NULL);
    object_property_add(obj, "wake-gpio-high", "uint32", esp32c3_rtc_get_gpio, NULL, NULL,
                        (void *)(uintptr_t)ESP32C3_RTC_GPIO_INT_HIGH_LEVEL);
    object_property_add(obj, "wake-gpio-low", "uint32", esp32c3_rtc_get_gpio, NULL, NULL,
                        (void *)(uintptr_t)ESP32C3_RTC_GPIO_INT_LOW_LEVEL);
    object_property_add(obj, "rtc-time-ns", "int", esp32c3_rtc_get_time, NULL, NULL, NULL);

    memory_region_init_io(&s->iomem, obj, &esp_rtc_cntl_ops, s,
                          TYPE_ESP32C3_RTC_CNTL, ESP32C3_RTC_CNTL_IO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);

    /* Initialize ESP32C3_COUNT_RESET input lines, each representing a reset source (reason) */
    qdev_init_gpio_in(DEVICE(s), esp32c3_reset_request, ESP32C3_COUNT_RESET);
    /* Initialize the GPIO that will notify the CPU to reset itself */
    qdev_init_gpio_out_named(DEVICE(s), &s->cpu_reset, ESP32C3_RTC_CPU_RESET_GPIO, 1);
}


/*
 * domIOT: the state of the RTC domain, for snapshots (savevm/loadvm) and migration.
 * A sleep in progress, its alarm and the registers the firmware reads on wake-up
 * survive; a snapshot taken while the machine is paused at a sleep resumes there.
 */
static int esp32c3_rtc_cntl_pre_save(void *opaque)
{
    ESP32C3RtcCntlState *s = opaque;

    s->vmstate_reason = s->reason;
    return 0;
}

static int esp32c3_rtc_cntl_post_load(void *opaque, int version_id)
{
    ESP32C3RtcCntlState *s = opaque;

    s->reason = s->vmstate_reason;
    return 0;
}

static const VMStateDescription esp32c3_rtc_cntl_vmstate = {
    .name = "esp32c3.rtc_cntl",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = esp32c3_rtc_cntl_pre_save,
    .post_load = esp32c3_rtc_cntl_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(options0, ESP32C3RtcCntlState),
        VMSTATE_UINT32_ARRAY(scratch_reg, ESP32C3RtcCntlState,
                             ESP32C3_RTC_CNTL_SCRATCH_REG_COUNT),
        VMSTATE_UINT32(vmstate_reason, ESP32C3RtcCntlState),
        VMSTATE_UINT32(slp_timer0, ESP32C3RtcCntlState),
        VMSTATE_UINT32(slp_timer1, ESP32C3RtcCntlState),
        VMSTATE_UINT32(state0, ESP32C3RtcCntlState),
        VMSTATE_UINT32(time_low0, ESP32C3RtcCntlState),
        VMSTATE_UINT32(time_high0, ESP32C3RtcCntlState),
        VMSTATE_UINT32(wakeup_state, ESP32C3RtcCntlState),
        VMSTATE_UINT32(slp_reject_conf, ESP32C3RtcCntlState),
        VMSTATE_UINT32(int_ena, ESP32C3RtcCntlState),
        VMSTATE_UINT32(int_raw, ESP32C3RtcCntlState),
        VMSTATE_UINT32(dig_pwc, ESP32C3RtcCntlState),
        VMSTATE_UINT32(wakeup_cause, ESP32C3RtcCntlState),
        VMSTATE_UINT32(gpio_wakeup, ESP32C3RtcCntlState),
        VMSTATE_BOOL(arm_on_resume, ESP32C3RtcCntlState),
        VMSTATE_BOOL(sleeping, ESP32C3RtcCntlState),
        VMSTATE_BOOL(deep_sleep, ESP32C3RtcCntlState),
        VMSTATE_INT64(wake_deadline_ns, ESP32C3RtcCntlState),
        VMSTATE_TIMER_PTR(wake_timer, ESP32C3RtcCntlState),
        VMSTATE_END_OF_LIST()
    },
};

static Property esp32c3_rtc_cntl_properties[] = {
    /* domIOT: "jump" (default) or "wait", see the sleep comment above.
     * -global driver=misc.esp32c3.rtc_cntl,property=sleep-mode,value=wait */
    DEFINE_PROP_STRING("sleep-mode", ESP32C3RtcCntlState, sleep_mode),
    /* domIOT: pause the machine as the chip falls asleep, see above */
    DEFINE_PROP_BOOL("pause-on-sleep", ESP32C3RtcCntlState, pause_on_sleep, false),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32c3_rtc_cntl_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, esp32c3_rtc_cntl_properties);

    rc->phases.hold = esp32c3_rtc_cntl_reset_hold;
    dc->realize = esp32c3_rtc_cntl_realize;
    dc->vmsd = &esp32c3_rtc_cntl_vmstate;
}


static const TypeInfo esp32c3_rtc_cntl_info = {
    .name = TYPE_ESP32C3_RTC_CNTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32C3RtcCntlState),
    .instance_init = esp32c3_rtc_cntl_init,
    .class_init = esp32c3_rtc_cntl_class_init
};


static void esp32c3_rtc_cntl_register_types(void)
{
    type_register_static(&esp32c3_rtc_cntl_info);
}


type_init(esp32c3_rtc_cntl_register_types)
