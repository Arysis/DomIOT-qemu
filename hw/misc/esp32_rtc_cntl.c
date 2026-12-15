/*
 * ESP32 RTC_CNTL (RTC block controller) device
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/crc32c.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/misc/esp32_reg.h"
#include "hw/misc/esp32_rtc_cntl.h"
#include "hw/gpio/esp32_gpio.h"
#include "hw/core/cpu.h"
#include "sysemu/runstate.h"
#include "sysemu/cpus.h"
#include "sysemu/cpu-timers.h"
#include "qapi/visitor.h"
#include "qapi/qapi-events-domiot.h"
#include "hw/misc/domiot_timegate.h"
#include "hw/misc/domiot_bridge.h"

#define ESP32_RTC_PAD_POLL_NS (1 * SCALE_MS)

static const uint8_t esp32_rtc_io_gpio[ESP32_RTC_IO_COUNT] = {
    36, 37, 38, 39, 34, 35, 25, 26, 33, 32, 4, 0, 2, 15, 13, 12, 14, 27,
};

static void esp32_rtc_update_cpu_stall(Esp32RtcCntlState* s);
static void esp32_rtc_update_clk(Esp32RtcCntlState* s);
static void esp32_rtc_sleep(Esp32RtcCntlState* s);
static uint32_t esp32_rtc_pad_wakeups(Esp32RtcCntlState* s, uint32_t *ext1_pads);
static uint32_t esp32_rtc_mem_crc(Esp32RtcCntlState* s);

static uint64_t esp32_rtc_cntl_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    uint64_t r = 0;
    switch (addr) {
    case A_RTC_CNTL_OPTIONS0:
        r = s->options0_reg;
        break;
    case A_RTC_CNTL_SLP_TIMER0:
        r = s->slp_timer0_reg;
        break;
    case A_RTC_CNTL_SLP_TIMER1:
        r = s->slp_timer1_reg;
        break;
    case A_RTC_CNTL_TIME_UPDATE:
        r = R_RTC_CNTL_TIME_UPDATE_VALID_MASK;
        break;
    case A_RTC_CNTL_TIME0:
        r = s->time_reg & UINT32_MAX;
        break;
    case A_RTC_CNTL_TIME1:
        r = s->time_reg >> 32;
        break;
    case A_RTC_CNTL_STATE0:
        r = s->state0_reg;
        break;

    case A_RTC_CNTL_RESET_STATE:
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, RESET_CAUSE_PROCPU, s->reset_cause[0]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, RESET_CAUSE_APPCPU, s->reset_cause[1]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, PROCPU_STAT_VECTOR_SEL, s->stat_vector_sel[0]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, APPCPU_STAT_VECTOR_SEL, s->stat_vector_sel[1]);
        break;
    case A_RTC_CNTL_WAKEUP_STATE:
        r = FIELD_DP32(r, RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA, s->wakeup_ena);
        r = FIELD_DP32(r, RTC_CNTL_WAKEUP_STATE, WAKEUP_CAUSE, s->wakeup_cause);
        break;

    case A_RTC_CNTL_STORE0:
    case A_RTC_CNTL_STORE1:
    case A_RTC_CNTL_STORE2:
    case A_RTC_CNTL_STORE3:
        r = s->scratch_reg[(addr - A_RTC_CNTL_STORE0) / 4];
        break;

    case A_RTC_CNTL_EXT_WAKEUP_CONF:
        r = s->ext_wakeup_conf_reg;
        break;

    case A_RTC_CNTL_CLK_CONF:
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, SOC_CLK_SEL, s->soc_clk);
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, FAST_CLK_RTC_SEL, s->rtc_fastclk);
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, ANA_CLK_RTC_SEL, s->rtc_slowclk);
        break;

    case A_RTC_CNTL_DIG_PWC:
        r = s->dig_pwc_reg;
        break;

    case A_RTC_CNTL_SW_CPU_STALL:
        r = s->sw_cpu_stall_reg;
        break;

    case A_RTC_CNTL_STORE4:
    case A_RTC_CNTL_STORE5:
    case A_RTC_CNTL_STORE6:
    case A_RTC_CNTL_STORE7:
        r = s->scratch_reg[(addr - A_RTC_CNTL_STORE4) / 4 + 4];
        break;

    case A_RTC_CNTL_EXT_WAKEUP1:
        r = FIELD_DP32(r, RTC_CNTL_EXT_WAKEUP1, SEL, s->ext_wakeup1_sel);
        break;
    case A_RTC_CNTL_EXT_WAKEUP1_STATUS:
        r = s->ext_wakeup1_status;
        break;

    case A_RTC_CNTL_MEM_CONF:
        r = FIELD_DP32(s->mem_conf_reg, RTC_CNTL_MEM_CONF, CRC_FINISH, s->mem_crc_finish);
        break;
    case A_RTC_CNTL_MEM_CRC_RES:
        r = s->mem_crc;
        break;
    }
    return r;
}

static void esp32_rtc_cntl_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    switch (addr) {
    case A_RTC_CNTL_OPTIONS0:
        if (value & R_RTC_CNTL_OPTIONS0_SW_SYS_RESET_MASK) {
            s->reset_cause[0] = ESP32_SW_SYS_RESET;
            s->reset_cause[1] = ESP32_SW_SYS_RESET;
            qemu_irq_pulse(s->dig_reset_req);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_SYS_RESET_MASK);
        }
        if (value & R_RTC_CNTL_OPTIONS0_SW_APPCPU_RESET_MASK) {
            s->reset_cause[1] = ESP32_SW_CPU_RESET;
            qemu_irq_pulse(s->cpu_reset_req[1]);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_APPCPU_RESET_MASK);
        }
        if (value & R_RTC_CNTL_OPTIONS0_SW_PROCPU_RESET_MASK) {
            s->reset_cause[0] = ESP32_SW_CPU_RESET;
            qemu_irq_pulse(s->cpu_reset_req[0]);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_PROCPU_RESET_MASK);
        }
        s->options0_reg = value;
        esp32_rtc_update_cpu_stall(s);
        break;

    case A_RTC_CNTL_SLP_TIMER0:
        s->slp_timer0_reg = value;
        break;
    case A_RTC_CNTL_SLP_TIMER1:
        s->slp_timer1_reg = value;
        break;

    case A_RTC_CNTL_TIME_UPDATE:
        if (value & R_RTC_CNTL_TIME_UPDATE_UPDATE_MASK) {
            s->time_reg = muldiv64(
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->time_base_ns,
                s->rtc_slowclk_freq, NANOSECONDS_PER_SECOND);
        }
        break;

    case A_RTC_CNTL_STATE0:
        s->state0_reg = value;
        if (FIELD_EX32(value, RTC_CNTL_STATE0, SLEEP_EN) && !s->sleeping) {
            esp32_rtc_sleep(s);
        }
        break;

    case A_RTC_CNTL_RESET_STATE:
        s->stat_vector_sel[0] = FIELD_EX32(value, RTC_CNTL_RESET_STATE,
                                           PROCPU_STAT_VECTOR_SEL);
        s->stat_vector_sel[1] = FIELD_EX32(value, RTC_CNTL_RESET_STATE,
                                           APPCPU_STAT_VECTOR_SEL);
        break;
    case A_RTC_CNTL_WAKEUP_STATE:
        s->wakeup_ena = FIELD_EX32(value, RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA);
        break;

    case A_RTC_CNTL_STORE0:
    case A_RTC_CNTL_STORE1:
    case A_RTC_CNTL_STORE2:
    case A_RTC_CNTL_STORE3:
        s->scratch_reg[(addr - A_RTC_CNTL_STORE0) / 4] = value;
        break;

    case A_RTC_CNTL_EXT_WAKEUP_CONF:
        s->ext_wakeup_conf_reg = value;
        break;

    case A_RTC_CNTL_CLK_CONF:
        s->soc_clk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, SOC_CLK_SEL);
        s->rtc_fastclk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, FAST_CLK_RTC_SEL);
        s->rtc_slowclk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, ANA_CLK_RTC_SEL);
        esp32_rtc_update_clk(s);
        break;

    case A_RTC_CNTL_DIG_PWC:
        s->dig_pwc_reg = value;
        break;

    case A_RTC_CNTL_SW_CPU_STALL:
        s->sw_cpu_stall_reg = value;
        esp32_rtc_update_cpu_stall(s);
        break;

    case A_RTC_CNTL_STORE4:
    case A_RTC_CNTL_STORE5:
    case A_RTC_CNTL_STORE6:
    case A_RTC_CNTL_STORE7:
        s->scratch_reg[(addr - A_RTC_CNTL_STORE4) / 4 + 4] = value;
        break;

    case A_RTC_CNTL_EXT_WAKEUP1:
        s->ext_wakeup1_sel = FIELD_EX32(value, RTC_CNTL_EXT_WAKEUP1, SEL);
        if (FIELD_EX32(value, RTC_CNTL_EXT_WAKEUP1, STATUS_CLR)) {
            s->ext_wakeup1_status = 0;
        }
        break;

    case A_RTC_CNTL_MEM_CONF:
        s->mem_conf_reg = FIELD_DP32(value, RTC_CNTL_MEM_CONF, CRC_FINISH, 0);
        s->mem_crc_finish = FIELD_EX32(value, RTC_CNTL_MEM_CONF, CRC_START);
        if (s->mem_crc_finish) {
            s->mem_crc = esp32_rtc_mem_crc(s);
        }
        break;
    }
}

static uint64_t esp32_rtc_io_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    return s->rtc_io_ext_wakeup0_reg;
}

static void esp32_rtc_io_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    s->rtc_io_ext_wakeup0_reg = value & R_RTC_IO_EXT_WAKEUP0_SEL_MASK;
}

static void esp32_rtc_update_cpu_stall(Esp32RtcCntlState* s)
{
    uint32_t procpu_stall = (FIELD_EX32(s->sw_cpu_stall_reg, RTC_CNTL_SW_CPU_STALL, PROCPU_C1) << 2) |
                            (FIELD_EX32(s->options0_reg, RTC_CNTL_OPTIONS0, SW_STALL_PROCPU_C0));

    uint32_t appcpu_stall = (FIELD_EX32(s->sw_cpu_stall_reg, RTC_CNTL_SW_CPU_STALL, APPCPU_C1) << 2) |
                            (FIELD_EX32(s->options0_reg, RTC_CNTL_OPTIONS0, SW_STALL_APPCPU_C0));

    const uint32_t stall_magic_val = 0x86;

    s->cpu_stall_state[0] = procpu_stall == stall_magic_val || s->sleeping;
    s->cpu_stall_state[1] = appcpu_stall == stall_magic_val || s->sleeping;

    qemu_set_irq(s->cpu_stall_req[0], s->cpu_stall_state[0]);
    qemu_set_irq(s->cpu_stall_req[1], s->cpu_stall_state[1]);
}

static uint32_t esp32_rtc_mem_crc(Esp32RtcCntlState* s)
{
    uint64_t size = s->fast_mem ? memory_region_size(s->fast_mem) : 0;
    uint64_t start = FIELD_EX32(s->mem_conf_reg, RTC_CNTL_MEM_CONF, CRC_ADDR) * 4;
    uint64_t length = FIELD_EX32(s->mem_conf_reg, RTC_CNTL_MEM_CONF, CRC_LEN) * 4;

    if (start >= size) {
        return 0;
    }
    length = MIN(length, size - start);
    return crc32c(0xffffffff, (uint8_t *)memory_region_get_ram_ptr(s->fast_mem) + start, length);
}

static bool esp32_rtc_pad_level(Esp32RtcCntlState* s, int channel)
{
    int n = esp32_rtc_io_gpio[channel];
    return n < 32 ? (s->gpio->gpio_in >> n) & 1 : (s->gpio->gpio_in1 >> (n - 32)) & 1;
}

static uint32_t esp32_rtc_pad_wakeups(Esp32RtcCntlState* s, uint32_t *ext1_pads)
{
    uint32_t cause = 0;

    if (s->wakeup_ena & ESP32_RTC_EXT0_TRIG_EN) {
        int channel = FIELD_EX32(s->rtc_io_ext_wakeup0_reg, RTC_IO_EXT_WAKEUP0, SEL);
        bool level = FIELD_EX32(s->ext_wakeup_conf_reg, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP0_LV);
        if (channel < ESP32_RTC_IO_COUNT && esp32_rtc_pad_level(s, channel) == level) {
            cause |= ESP32_RTC_EXT0_TRIG_EN;
        }
    }
    if ((s->wakeup_ena & ESP32_RTC_EXT1_TRIG_EN) && s->ext_wakeup1_sel) {
        bool any_high = FIELD_EX32(s->ext_wakeup_conf_reg, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP1_LV);
        uint32_t high = 0;
        for (int channel = 0; channel < ESP32_RTC_IO_COUNT; channel++) {
            if ((s->ext_wakeup1_sel & BIT(channel)) && esp32_rtc_pad_level(s, channel)) {
                high |= BIT(channel);
            }
        }
        if (any_high ? high != 0 : high == 0) {
            cause |= ESP32_RTC_EXT1_TRIG_EN;
            *ext1_pads = any_high ? high : s->ext_wakeup1_sel;
        }
    }
    return cause;
}

/* GPIO numbers of the RTC pads in a mask of pads */
static uint64_t esp32_rtc_pads_to_gpios(uint32_t pads)
{
    uint64_t gpios = 0;

    for (int channel = 0; channel < ESP32_RTC_IO_COUNT; channel++) {
        if (pads & BIT(channel)) {
            gpios |= BIT_ULL(esp32_rtc_io_gpio[channel]);
        }
    }
    return gpios;
}

/*
 * domIOT: the GPIOs enabled to wake the chip at a high (or low) level.
 * ext1 "all low" needs every selected pad low; it is reported as the low mask.
 */
static uint64_t esp32_rtc_wake_gpios(Esp32RtcCntlState *s, bool high)
{
    uint64_t gpios = 0;

    if (s->wakeup_ena & ESP32_RTC_EXT0_TRIG_EN) {
        int channel = FIELD_EX32(s->rtc_io_ext_wakeup0_reg, RTC_IO_EXT_WAKEUP0, SEL);
        bool level = FIELD_EX32(s->ext_wakeup_conf_reg, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP0_LV);

        if (channel < ESP32_RTC_IO_COUNT && level == high) {
            gpios |= BIT_ULL(esp32_rtc_io_gpio[channel]);
        }
    }
    if (s->wakeup_ena & ESP32_RTC_EXT1_TRIG_EN) {
        bool any_high = FIELD_EX32(s->ext_wakeup_conf_reg, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP1_LV);

        if (any_high == high) {
            gpios |= esp32_rtc_pads_to_gpios(s->ext_wakeup1_sel);
        }
    }
    return gpios;
}

static bool esp32_rtc_jump_mode(Esp32RtcCntlState *s)
{
    return s->sleep_mode == NULL || strcmp(s->sleep_mode, "wait") != 0;
}

static void esp32_rtc_wakeup(Esp32RtcCntlState* s, uint32_t cause, uint64_t pins)
{
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    const bool by_timer = cause & ESP32_RTC_TIMER_TRIG_EN;

    timer_del(&s->wakeup_timer);
    timer_del(&s->pad_timer);
    s->sleeping = false;
    s->arm_on_resume = false;
    s->wake_deadline_ns = -1;
    s->wake_pins = pins;
    s->state0_reg = FIELD_DP32(s->state0_reg, RTC_CNTL_STATE0, SLEEP_EN, 0);
    s->wakeup_cause = cause;
    /* domIOT: the orchestrator writes the wake-up into its timeline */
    qapi_event_send_domiot_wake(by_timer ? DOMIOT_WAKE_CAUSE_TIMER : DOMIOT_WAKE_CAUSE_GPIO,
                                pins, true, now);
    domiot_bridge_wake(by_timer ? "timer" : "gpio", pins, true, now);
    domiot_bridge_cpu(true);
    esp32_rtc_update_cpu_stall(s);
    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        s->reset_cause[i] = ESP32_DEEPSLEEP_RESET;
    }
    qemu_irq_pulse(s->dig_reset_req);
}

/* A wake-up pad at its level ends the sleep; true if it did */
static bool esp32_rtc_check_pads(Esp32RtcCntlState *s)
{
    uint32_t ext1_pads = 0;
    uint32_t cause;
    uint64_t pins = 0;

    if (!s->sleeping || !s->gpio) {
        return false;
    }
    cause = esp32_rtc_pad_wakeups(s, &ext1_pads);
    if (!cause) {
        return false;
    }
    s->ext_wakeup1_status = ext1_pads;
    if (cause & ESP32_RTC_EXT0_TRIG_EN) {
        int channel = FIELD_EX32(s->rtc_io_ext_wakeup0_reg, RTC_IO_EXT_WAKEUP0, SEL);

        pins |= BIT_ULL(esp32_rtc_io_gpio[channel]);
    }
    pins |= esp32_rtc_pads_to_gpios(ext1_pads);
    esp32_rtc_wakeup(s, cause, pins);
    return true;
}

static void esp32_rtc_wakeup_timer_cb(void *opaque)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);

    if (s->sleeping) {
        esp32_rtc_wakeup(s, ESP32_RTC_TIMER_TRIG_EN, 0);
    }
}

/* Waiting in real time: poll the pads, as the hardware samples them */
static void esp32_rtc_pad_timer_cb(void *opaque)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);

    if (!esp32_rtc_check_pads(s) && s->sleeping) {
        timer_mod(&s->pad_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ESP32_RTC_PAD_POLL_NS);
    }
}

/* domIOT: a pin set from QMP or the bridge wakes the chip at once */
void esp32_rtc_cntl_gpio_changed(void *opaque, int n, int level)
{
    esp32_rtc_check_pads(ESP32_RTC_CNTL(opaque));
}

/* Jump mode: move the virtual clock to the alarm, or to an earlier time gate */
static void esp32_rtc_jump(Esp32RtcCntlState *s)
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

/* Start waiting for the wake-up: arm the alarm, then jump if allowed */
static void esp32_rtc_arm(Esp32RtcCntlState *s)
{
    if (s->wake_deadline_ns >= 0) {
        timer_mod(&s->wakeup_timer, s->wake_deadline_ns);
    }
    if (!esp32_rtc_jump_mode(s) || (icount_enabled() && icount_align_option)) {
        if (esp32_rtc_jump_mode(s) && !s->jump_warned) {
            warn_report("domiot: sleep-mode=jump is not possible with -icount align=on, "
                        "the chip sleeps in real time");
            s->jump_warned = true;
        }
        /* Pins only change from outside: still poll them, as before domIOT */
        if (s->gpio && (s->wakeup_ena & (ESP32_RTC_EXT0_TRIG_EN | ESP32_RTC_EXT1_TRIG_EN))) {
            timer_mod(&s->pad_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ESP32_RTC_PAD_POLL_NS);
        }
        return;
    }
    esp32_rtc_jump(s);
}

/* The machine resumes after a pause: carry on with a sleep in progress */
static void esp32_rtc_vm_state_change(void *opaque, bool running, RunState state)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);

    if (!running || !s->sleeping || esp32_rtc_check_pads(s)) {
        return;
    }
    if (s->arm_on_resume) {
        s->arm_on_resume = false;
        esp32_rtc_arm(s);
    } else if (esp32_rtc_jump_mode(s) && !(icount_enabled() && icount_align_option)) {
        /* Stopped at a time gate: jump on to the alarm or the next gate */
        esp32_rtc_jump(s);
    }
}

static void esp32_rtc_sleep(Esp32RtcCntlState* s)
{
    if (!FIELD_EX32(s->dig_pwc_reg, RTC_CNTL_DIG_PWC, DG_WRAP_PD_EN)) {
        qemu_log_mask(LOG_UNIMP, "%s: light sleep is not modelled\n", __func__);
        return;
    }
    s->sleeping = true;
    s->wake_deadline_ns = -1;
    if (s->wakeup_ena & ESP32_RTC_TIMER_TRIG_EN) {
        uint64_t ticks = ((uint64_t)FIELD_EX32(s->slp_timer1_reg, RTC_CNTL_SLP_TIMER1, SLP_VAL_HI) << 32) |
                         s->slp_timer0_reg;
        s->wake_deadline_ns = s->time_base_ns +
                              muldiv64(ticks, NANOSECONDS_PER_SECOND, s->rtc_slowclk_freq);
    }
    esp32_rtc_update_cpu_stall(s);
    domiot_bridge_cpu(false);
    if (esp32_rtc_check_pads(s)) {
        /* A wake-up pin is already at its level */
        return;
    }
    if (s->pause_on_sleep) {
        /* Let the orchestrator look first; arm when it resumes the machine */
        s->arm_on_resume = true;
        if (current_cpu) {
            cpu_exit(current_cpu);
        }
        cpu_virtual_clock_hold();
        vm_stop(RUN_STATE_PAUSED);
        return;
    }
    esp32_rtc_arm(s);
}

/* Read-only properties for the orchestrator */
static char *esp32_rtc_get_sleep_state(Object *obj, Error **errp)
{
    return g_strdup(ESP32_RTC_CNTL(obj)->sleeping ? "deep-sleep" : "awake");
}

static char *esp32_rtc_get_wake_cause(Object *obj, Error **errp)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);

    if (s->wakeup_cause & ESP32_RTC_TIMER_TRIG_EN) {
        return g_strdup(DomiotWakeCause_str(DOMIOT_WAKE_CAUSE_TIMER));
    }
    if (s->wakeup_cause & (ESP32_RTC_EXT0_TRIG_EN | ESP32_RTC_EXT1_TRIG_EN)) {
        return g_strdup(DomiotWakeCause_str(DOMIOT_WAKE_CAUSE_GPIO));
    }
    return g_strdup("none");
}

static void esp32_rtc_get_deadline(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);
    int64_t value = s->sleeping ? s->wake_deadline_ns : -1;

    visit_type_int64(v, name, &value, errp);
}

static void esp32_rtc_get_gpio(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);
    uint64_t value = s->sleeping ? esp32_rtc_wake_gpios(s, opaque != NULL) : 0;

    visit_type_uint64(v, name, &value, errp);
}

static void esp32_rtc_get_time(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);
    int64_t value = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->time_base_ns;

    visit_type_int64(v, name, &value, errp);
}

static void esp32_rtc_update_clk(Esp32RtcCntlState* s)
{
    const uint32_t slowclk_freq[] = {150000, 32768, 8000000/256};
    const uint32_t fastclk_freq[] = {s->xtal_apb_freq / 4, 8000000};
    s->rtc_slowclk_freq = slowclk_freq[s->rtc_slowclk];
    s->rtc_fastclk_freq = fastclk_freq[s->rtc_fastclk];
    qemu_irq_pulse(s->clk_update);
}

static const MemoryRegionOps esp32_rtc_cntl_ops = {
    .read =  esp32_rtc_cntl_read,
    .write = esp32_rtc_cntl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static const MemoryRegionOps esp32_rtc_io_ops = {
    .read =  esp32_rtc_io_read,
    .write = esp32_rtc_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_rtc_cntl_reset_hold(Object *obj, ResetType type)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);

    s->time_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    timer_del(&s->wakeup_timer);
    timer_del(&s->pad_timer);
    s->sleeping = false;
    s->arm_on_resume = false;
    s->wake_deadline_ns = -1;
    s->slp_timer0_reg = 0;
    s->slp_timer1_reg = 0;
    s->state0_reg = 0;
    s->wakeup_ena = 0;
    s->wakeup_cause = 0;
    s->ext_wakeup_conf_reg = 0;
    s->dig_pwc_reg = 0;
    s->ext_wakeup1_sel = 0;
    s->ext_wakeup1_status = 0;
    s->rtc_io_ext_wakeup0_reg = 0;
    s->mem_conf_reg = 0;
    s->mem_crc = 0;
    s->mem_crc_finish = false;
    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        s->reset_cause[i] = ESP32_POWERON_RESET;
    }
}

static void esp32_rtc_cntl_reset_exit(Object *obj, ResetType type)
{
    esp32_rtc_update_cpu_stall(ESP32_RTC_CNTL(obj));
}

static void esp32_rtc_cntl_realize(DeviceState *dev, Error **errp)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(dev);

    if (s->sleep_mode && strcmp(s->sleep_mode, "jump") != 0 &&
        strcmp(s->sleep_mode, "wait") != 0) {
        error_setg(errp, "sleep-mode must be \"jump\" or \"wait\", not \"%s\"",
                   s->sleep_mode);
        return;
    }
    s->vm_state = qemu_add_vm_change_state_handler(esp32_rtc_vm_state_change, s);
}

static void esp32_rtc_cntl_init(Object *obj)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_rtc_cntl_ops, s,
                          TYPE_ESP32_RTC_CNTL, ESP32_RTC_CNTL_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    memory_region_init_io(&s->rtc_io_iomem, obj, &esp32_rtc_io_ops, s,
                          TYPE_ESP32_RTC_CNTL ".rtc_io", 4);
    sysbus_init_mmio(sbd, &s->rtc_io_iomem);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->wakeup_timer, QEMU_CLOCK_VIRTUAL, esp32_rtc_wakeup_timer_cb, s);
    timer_init_ns(&s->pad_timer, QEMU_CLOCK_VIRTUAL, esp32_rtc_pad_timer_cb, s);
    s->wake_deadline_ns = -1;

    /* domIOT: what the orchestrator reads when the chip falls asleep */
    object_property_add_str(obj, "sleep-state", esp32_rtc_get_sleep_state, NULL);
    object_property_add_str(obj, "wake-cause", esp32_rtc_get_wake_cause, NULL);
    object_property_add(obj, "wake-deadline-ns", "int", esp32_rtc_get_deadline,
                        NULL, NULL, NULL);
    object_property_add(obj, "wake-gpio-high", "uint64", esp32_rtc_get_gpio, NULL, NULL,
                        (void *)1);
    object_property_add(obj, "wake-gpio-low", "uint64", esp32_rtc_get_gpio, NULL, NULL,
                        NULL);
    object_property_add(obj, "rtc-time-ns", "int", esp32_rtc_get_time, NULL, NULL, NULL);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->dig_reset_req, ESP32_RTC_DIG_RESET_GPIO, 1);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->cpu_reset_req[0], ESP32_RTC_CPU_RESET_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->cpu_stall_req[0], ESP32_RTC_CPU_STALL_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->clk_update, ESP32_RTC_CLK_UPDATE_GPIO, 1);

    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        s->reset_cause[i] = ESP32_POWERON_RESET;
        s->stat_vector_sel[i] = true;
    }

    s->rtc_slowclk = ESP32_SLOW_CLK_RC;
    s->rtc_fastclk = ESP32_FAST_CLK_8M;
    s->soc_clk = ESP32_SOC_CLK_XTAL;
    s->xtal_apb_freq = 40000000;
    s->pll_apb_freq = 80000000;
    esp32_rtc_update_clk(s);
}

static Property esp32_rtc_cntl_properties[] = {
    DEFINE_PROP_LINK("gpio", Esp32RtcCntlState, gpio, TYPE_ESP32_GPIO, Esp32GpioState *),
    DEFINE_PROP_LINK("fast-mem", Esp32RtcCntlState, fast_mem, TYPE_MEMORY_REGION, MemoryRegion *),
    /* domIOT: "jump" skips a sleep at once (to a time gate if earlier), "wait" sleeps */
    DEFINE_PROP_STRING("sleep-mode", Esp32RtcCntlState, sleep_mode),
    /* domIOT: pause the machine when the chip falls asleep, so domIOT looks first */
    DEFINE_PROP_BOOL("pause-on-sleep", Esp32RtcCntlState, pause_on_sleep, false),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_rtc_cntl_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = esp32_rtc_cntl_reset_hold;
    rc->phases.exit = esp32_rtc_cntl_reset_exit;
    dc->realize = esp32_rtc_cntl_realize;
    device_class_set_props(dc, esp32_rtc_cntl_properties);
}

static const TypeInfo esp32_rtc_cntl_info = {
    .name = TYPE_ESP32_RTC_CNTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32RtcCntlState),
    .instance_init = esp32_rtc_cntl_init,
    .class_init = esp32_rtc_cntl_class_init
};

static void esp32_rtc_cntl_register_types(void)
{
    type_register_static(&esp32_rtc_cntl_info);
}

type_init(esp32_rtc_cntl_register_types)
