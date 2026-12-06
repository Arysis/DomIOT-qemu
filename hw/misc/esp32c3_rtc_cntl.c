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
 * In "jump" mode, the default, the time asleep is skipped at once and added
 * to the RTC time, so a 6 h sleep costs nothing; a wake-up pin already at its
 * level ends the sleep immediately. In "wait" mode the CPU halts and the
 * virtual clock runs: the RTC alarm or a pin set from the monitor
 * (qom-set /machine/gpio gpio2 true) ends the sleep.
 */

#define ESP32C3_RTC_GPIO_WAKEUP_PINS   6
#define ESP32C3_RTC_GPIO_TRIG_EN       BIT(2)
#define ESP32C3_RTC_TIMER_TRIG_EN      BIT(3)
#define ESP32C3_RTC_GPIO_INT_LOW_LEVEL  4
#define ESP32C3_RTC_GPIO_INT_HIGH_LEVEL 5

static int64_t esp32c3_rtc_now_ns(ESP32C3RtcCntlState *s)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->sleep_offset_ns;
}

static uint64_t esp32c3_rtc_ns_to_ticks(int64_t ns)
{
    return muldiv64(ns, ESP32C3_RC_SLOW_FREQ, NANOSECONDS_PER_SECOND);
}

static int64_t esp32c3_rtc_ticks_to_ns(uint64_t ticks)
{
    return muldiv64(ticks, NANOSECONDS_PER_SECOND, ESP32C3_RC_SLOW_FREQ);
}

static bool esp32c3_rtc_jump_mode(ESP32C3RtcCntlState *s)
{
    return s->sleep_mode == NULL || strcmp(s->sleep_mode, "wait") != 0;
}

/* Bit mask of the GPIO0-5 pins that are enabled and at their wake-up level */
static uint32_t esp32c3_rtc_gpio_wake_pins(ESP32C3RtcCntlState *s)
{
    uint32_t pins = 0;

    if (!(s->wakeup_state >> R_RTC_CNTL_RTC_WAKEUP_STATE_RTC_WAKEUP_ENA_SHIFT
          & ESP32C3_RTC_GPIO_TRIG_EN) || s->gpio == NULL) {
        return 0;
    }
    for (int n = 0; n < ESP32C3_RTC_GPIO_WAKEUP_PINS; n++) {
        const bool enabled = (s->gpio_wakeup >> (31 - n)) & 1;
        const uint32_t type = (s->gpio_wakeup >> (23 - 3 * n)) & 7;
        const bool level = (s->gpio->gpio_in >> n) & 1;
        if (enabled && ((type == ESP32C3_RTC_GPIO_INT_HIGH_LEVEL && level) ||
                        (type == ESP32C3_RTC_GPIO_INT_LOW_LEVEL && !level))) {
            pins |= BIT(n);
        }
    }
    return pins;
}

/* Time until the RTC alarm in ns, or -1 when the timer cannot wake the chip */
static int64_t esp32c3_rtc_timer_delay_ns(ESP32C3RtcCntlState *s)
{
    const uint32_t ena = s->wakeup_state >> R_RTC_CNTL_RTC_WAKEUP_STATE_RTC_WAKEUP_ENA_SHIFT;
    uint64_t target, now;

    if (!(ena & ESP32C3_RTC_TIMER_TRIG_EN) ||
        !FIELD_EX32(s->slp_timer1, RTC_CNTL_RTC_SLP_TIMER1, RTC_MAIN_TIMER_ALARM_EN)) {
        return -1;
    }
    target = ((uint64_t)FIELD_EX32(s->slp_timer1, RTC_CNTL_RTC_SLP_TIMER1, SLP_VAL_HI) << 32)
             | s->slp_timer0;
    now = esp32c3_rtc_ns_to_ticks(esp32c3_rtc_now_ns(s));
    return target > now ? esp32c3_rtc_ticks_to_ns(target - now) : 0;
}

static void esp32c3_rtc_wake(ESP32C3RtcCntlState *s, uint32_t cause, uint32_t pins)
{
    if (!s->sleeping) {
        return;
    }
    s->sleeping = false;
    timer_del(s->wake_timer);
    s->wakeup_cause = cause;
    s->gpio_wakeup = (s->gpio_wakeup & ~R_RTC_CNTL_RTC_CNTL_GPIO_WAKEUP_RTC_GPIO_WAKEUP_STATUS_MASK)
                     | pins;
    s->state0 &= ~R_RTC_CNTL_RTC_STATE0_SLEEP_EN_MASK;
    fprintf(stderr, "domiot: wake cause=%s pins=0x%02x rtc_time_us=%" PRId64 "\n",
            cause == ESP32C3_RTC_TIMER_TRIG_EN ? "timer" : "gpio", pins,
            esp32c3_rtc_now_ns(s) / 1000);

    if (s->deep_sleep) {
        /* The digital core restarts; RTC registers and RTC memory are kept */
        esp32c3_reset_request(s, ESP32C3_DEEPSLEEP_RESET, 1);
    } else {
        s->int_raw |= R_RTC_CNTL_INT_RAW_RTC_SLP_WAKEUP_INT_RAW_MASK;
        if (current_cpu == NULL) {
            /* Woken by the timer or the monitor: let the CPU run again */
            CPUState *cpu = first_cpu;
            if (cpu) {
                cpu->halted = 0;
                qemu_cpu_kick(cpu);
            }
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

static void esp32c3_rtc_sleep_start(ESP32C3RtcCntlState *s)
{
    const uint32_t pins = esp32c3_rtc_gpio_wake_pins(s);
    const int64_t delay = esp32c3_rtc_timer_delay_ns(s);

    s->sleeping = true;
    s->deep_sleep = FIELD_EX32(s->dig_pwc, RTC_CNTL_DIG_PWC, DG_WRAP_PD_EN);
    fprintf(stderr, "domiot: %s sleep, timer=%s%" PRId64 " us, gpio wake-up=0x%02x, mode=%s\n",
            s->deep_sleep ? "deep" : "light", delay < 0 ? "off " : "", delay < 0 ? 0 : delay / 1000,
            (s->gpio_wakeup >> 26) & 0x3f, esp32c3_rtc_jump_mode(s) ? "jump" : "wait");

    if (pins) {
        /* A wake-up pin is already at its level: the chip wakes up at once */
        esp32c3_rtc_wake(s, ESP32C3_RTC_GPIO_TRIG_EN, pins);
        return;
    }
    if (esp32c3_rtc_jump_mode(s) && delay >= 0) {
        s->sleep_offset_ns += delay;
        esp32c3_rtc_wake(s, ESP32C3_RTC_TIMER_TRIG_EN, 0);
        return;
    }
    if (delay < 0 && !(s->wakeup_state >> R_RTC_CNTL_RTC_WAKEUP_STATE_RTC_WAKEUP_ENA_SHIFT
                       & ESP32C3_RTC_GPIO_TRIG_EN)) {
        fprintf(stderr, "domiot: no wake-up source, the chip sleeps forever\n");
    }
    /* Wait: halt the CPU until the alarm or a wake-up pin */
    if (delay >= 0) {
        timer_mod_ns(s->wake_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay);
    }
    if (current_cpu) {
        current_cpu->halted = 1;
        cpu_exit(current_cpu);
    }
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

    if (first_boot) {
        s->reason = ESP32C3_POWERON_RESET;
        first_boot = false;
    }

    qemu_irq_lower(s->cpu_reset);
}


static void esp32c3_rtc_cntl_realize(DeviceState *dev, Error **errp)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(dev);
    esp32c3_rtc_cntl_reset_hold(OBJECT(dev), RESET_TYPE_COLD);
    (void) s;
}


static void esp32c3_rtc_cntl_init(Object *obj)
{
    ESP32C3RtcCntlState *s = ESP32C3_RTC_CNTL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    s->wake_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, esp32c3_rtc_wake_timer_cb, s);

    memory_region_init_io(&s->iomem, obj, &esp_rtc_cntl_ops, s,
                          TYPE_ESP32C3_RTC_CNTL, ESP32C3_RTC_CNTL_IO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);

    /* Initialize ESP32C3_COUNT_RESET input lines, each representing a reset source (reason) */
    qdev_init_gpio_in(DEVICE(s), esp32c3_reset_request, ESP32C3_COUNT_RESET);
    /* Initialize the GPIO that will notify the CPU to reset itself */
    qdev_init_gpio_out_named(DEVICE(s), &s->cpu_reset, ESP32C3_RTC_CPU_RESET_GPIO, 1);
}


static Property esp32c3_rtc_cntl_properties[] = {
    /* domIOT: "jump" (default) or "wait", see the sleep comment above.
     * -global driver=misc.esp32c3.rtc_cntl,property=sleep-mode,value=wait */
    DEFINE_PROP_STRING("sleep-mode", ESP32C3RtcCntlState, sleep_mode),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32c3_rtc_cntl_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, esp32c3_rtc_cntl_properties);

    rc->phases.hold = esp32c3_rtc_cntl_reset_hold;
    dc->realize = esp32c3_rtc_cntl_realize;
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
