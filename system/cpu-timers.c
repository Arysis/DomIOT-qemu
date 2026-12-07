/*
 * QEMU System Emulator
 *
 * Copyright (c) 2003-2008 Fabrice Bellard
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "sysemu/cpus.h"
#include "qemu/main-loop.h"
#include "qemu/option.h"
#include "qemu/seqlock.h"
#include "sysemu/replay.h"
#include "sysemu/runstate.h"
#include "hw/core/cpu.h"
#include "sysemu/cpu-timers.h"
#include "sysemu/cpu-timers-internal.h"

/* clock and ticks */

static int64_t cpu_get_ticks_locked(void)
{
    int64_t ticks = timers_state.cpu_ticks_offset;
    if (timers_state.cpu_ticks_enabled) {
        ticks += cpu_get_host_ticks();
    }

    if (timers_state.cpu_ticks_prev > ticks) {
        /* Non increasing ticks may happen if the host uses software suspend. */
        timers_state.cpu_ticks_offset += timers_state.cpu_ticks_prev - ticks;
        ticks = timers_state.cpu_ticks_prev;
    }

    timers_state.cpu_ticks_prev = ticks;
    return ticks;
}

/*
 * return the time elapsed in VM between vm_start and vm_stop.
 * cpu_get_ticks() uses units of the host CPU cycle counter.
 */
int64_t cpu_get_ticks(void)
{
    int64_t ticks;

    qemu_spin_lock(&timers_state.vm_clock_lock);
    ticks = cpu_get_ticks_locked();
    qemu_spin_unlock(&timers_state.vm_clock_lock);
    return ticks;
}

int64_t cpu_get_clock_locked(void)
{
    int64_t time;

    time = timers_state.cpu_clock_offset;
    if (timers_state.cpu_ticks_enabled) {
        time += get_clock();
    }

    return time;
}

/*
 * Return the monotonic time elapsed in VM, i.e.,
 * the time between vm_start and vm_stop
 */
int64_t cpu_get_clock(void)
{
    int64_t ti;
    unsigned start;

    do {
        start = seqlock_read_begin(&timers_state.vm_clock_seqlock);
        ti = cpu_get_clock_locked();
    } while (seqlock_read_retry(&timers_state.vm_clock_seqlock, start));

    return ti;
}

/*
 * domIOT: forget the idle warp that "-icount sleep=on" may have started.
 * When it is accounted, that warp adds the real time the vCPUs spent idle
 * since it started, so the clock would end up a few microseconds past the
 * exact time the orchestrator asked for. Caller holds the BQL.
 */
static void cpu_virtual_clock_drop_warp(void)
{
    if (!icount_enabled() || !timers_state.icount_warp_timer) {
        return;
    }
    timer_del(timers_state.icount_warp_timer);
    seqlock_write_lock(&timers_state.vm_clock_seqlock,
                       &timers_state.vm_clock_lock);
    timers_state.vm_clock_warp_start = -1;
    seqlock_write_unlock(&timers_state.vm_clock_seqlock,
                         &timers_state.vm_clock_lock);
}

/*
 * domIOT: between a stop request made at an exact virtual time (time gate,
 * pause on sleep) and the moment the main loop really stops the machine, an
 * idle vCPU would let icount warp the clock: by the real time that passes
 * with sleep=on, or straight to the next timer with sleep=off. Holding the
 * clock forbids those warps; the hold ends when the machine runs again.
 */
static bool virtual_clock_held;

/*
 * domIOT: the earliest time gate, -1 if none. With "-icount sleep=on" an idle
 * warp adds the real time that passed, which is always a little more than
 * the time left until the next timer: the gate would fire tens of
 * microseconds late. icount clamps its warps to this limit instead.
 */
static int64_t virtual_clock_limit = -1;

void cpu_virtual_clock_set_limit(int64_t ns)
{
    virtual_clock_limit = ns;
}

int64_t cpu_virtual_clock_limit(void)
{
    return virtual_clock_limit;
}

/*
 * domIOT: fast idle. With "-icount sleep=on" an idle vCPU lets the virtual
 * clock follow real time. That is right while the guest waits for a service
 * on the host (an MQTT broker answers in real time), and a waste otherwise:
 * a delay(), the FreeRTOS idle task between two ticks. With fast idle on,
 * idle time passes at once, as with sleep=off, unless the guest's network
 * (QEMU's user network) carried a packet in the last net_quiet_ns of real
 * time. The orchestrator turns it on with the time gate's "fast-idle"
 * property.
 */
static bool fast_idle;
static int64_t net_quiet_ns = 250 * SCALE_MS;
static int64_t last_net_activity = INT64_MIN / 2;     /* QEMU_CLOCK_REALTIME */
static int64_t last_net_activity_vclock = -1;         /* QEMU_CLOCK_VIRTUAL */
static QEMUTimer *net_quiet_timer;

/*
 * The network has just become quiet: look again at the idle vCPU, which may
 * be in a real-time warp towards a far deadline (a tickless guest).
 */
static void net_quiet_cb(void *opaque)
{
    if (icount_enabled() && replay_mode == REPLAY_MODE_NONE) {
        icount_start_warp_timer();
    }
}

void cpu_virtual_clock_set_fast_idle(bool on)
{
    if (on && !net_quiet_timer) {
        net_quiet_timer = timer_new_ns(QEMU_CLOCK_REALTIME, net_quiet_cb, NULL);
    }
    fast_idle = on;
}

bool cpu_virtual_clock_fast_idle(void)
{
    return fast_idle;
}

void cpu_virtual_clock_set_net_quiet_ms(int64_t ms)
{
    net_quiet_ns = ms * SCALE_MS;
}

int64_t cpu_virtual_clock_net_quiet_ms(void)
{
    return net_quiet_ns / SCALE_MS;
}

/* A packet to or from the guest's user network. Caller holds the BQL. */
void cpu_virtual_clock_net_activity(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);

    qatomic_set_i64(&last_net_activity, now);
    qatomic_set_i64(&last_net_activity_vclock, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    if (fast_idle && net_quiet_timer) {
        timer_mod_ns(net_quiet_timer, now + net_quiet_ns + 1);
    }
}

int64_t cpu_virtual_clock_last_net_activity(void)
{
    return qatomic_read_i64(&last_net_activity_vclock);
}

bool cpu_virtual_clock_idle_warps_now(void)
{
    return fast_idle && qemu_clock_get_ns(QEMU_CLOCK_REALTIME)
                        - qatomic_read_i64(&last_net_activity) > net_quiet_ns;
}

void cpu_virtual_clock_hold(void)
{
    virtual_clock_held = true;
    cpu_virtual_clock_drop_warp();
}

bool cpu_virtual_clock_is_held(void)
{
    return virtual_clock_held;
}

/*
 * domIOT: advance QEMU_CLOCK_VIRTUAL at once by @delta ns, as if the machine
 * had been idle for that long. Every device and timer sees the same jump, so
 * there is still a single virtual clock; timers whose deadline is passed fire
 * on their next run. Used to skip an ESP32-C3 deep sleep. Caller holds the BQL.
 */
void cpu_virtual_clock_jump(int64_t delta)
{
    if (delta <= 0) {
        return;
    }
    /* The jump lands on an exact time: no idle warp on top of it */
    cpu_virtual_clock_drop_warp();
    seqlock_write_lock(&timers_state.vm_clock_seqlock,
                       &timers_state.vm_clock_lock);
    if (icount_enabled()) {
        qatomic_set_i64(&timers_state.qemu_icount_bias,
                        timers_state.qemu_icount_bias + delta);
    } else {
        timers_state.cpu_clock_offset += delta;
    }
    seqlock_write_unlock(&timers_state.vm_clock_seqlock,
                         &timers_state.vm_clock_lock);
    qemu_clock_notify(QEMU_CLOCK_VIRTUAL);
}

/*
 * enable cpu_get_ticks()
 * Caller must hold BQL which serves as mutex for vm_clock_seqlock.
 */
void cpu_enable_ticks(void)
{
    /* domIOT: the machine runs again, icount may warp the clock again */
    virtual_clock_held = false;
    seqlock_write_lock(&timers_state.vm_clock_seqlock,
                       &timers_state.vm_clock_lock);
    if (!timers_state.cpu_ticks_enabled) {
        timers_state.cpu_ticks_offset -= cpu_get_host_ticks();
        timers_state.cpu_clock_offset -= get_clock();
        timers_state.cpu_ticks_enabled = 1;
    }
    seqlock_write_unlock(&timers_state.vm_clock_seqlock,
                       &timers_state.vm_clock_lock);
}

/*
 * disable cpu_get_ticks() : the clock is stopped. You must not call
 * cpu_get_ticks() after that.
 * Caller must hold BQL which serves as mutex for vm_clock_seqlock.
 */
void cpu_disable_ticks(void)
{
    seqlock_write_lock(&timers_state.vm_clock_seqlock,
                       &timers_state.vm_clock_lock);
    if (timers_state.cpu_ticks_enabled) {
        timers_state.cpu_ticks_offset += cpu_get_host_ticks();
        timers_state.cpu_clock_offset = cpu_get_clock_locked();
        timers_state.cpu_ticks_enabled = 0;
    }
    seqlock_write_unlock(&timers_state.vm_clock_seqlock,
                         &timers_state.vm_clock_lock);
}

static bool icount_state_needed(void *opaque)
{
    return icount_enabled();
}

static bool warp_timer_state_needed(void *opaque)
{
    TimersState *s = opaque;
    return s->icount_warp_timer != NULL;
}

static bool adjust_timers_state_needed(void *opaque)
{
    TimersState *s = opaque;
    return s->icount_rt_timer != NULL;
}

static bool icount_shift_state_needed(void *opaque)
{
    return icount_enabled() == ICOUNT_ADAPTATIVE;
}

/*
 * Subsection for warp timer migration is optional, because may not be created
 */
static const VMStateDescription icount_vmstate_warp_timer = {
    .name = "timer/icount/warp_timer",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = warp_timer_state_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(vm_clock_warp_start, TimersState),
        VMSTATE_TIMER_PTR(icount_warp_timer, TimersState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription icount_vmstate_adjust_timers = {
    .name = "timer/icount/timers",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = adjust_timers_state_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(icount_rt_timer, TimersState),
        VMSTATE_TIMER_PTR(icount_vm_timer, TimersState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription icount_vmstate_shift = {
    .name = "timer/icount/shift",
    .version_id = 2,
    .minimum_version_id = 2,
    .needed = icount_shift_state_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_INT16(icount_time_shift, TimersState),
        VMSTATE_INT64(last_delta, TimersState),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * This is a subsection for icount migration.
 */
static const VMStateDescription icount_vmstate_timers = {
    .name = "timer/icount",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = icount_state_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(qemu_icount_bias, TimersState),
        VMSTATE_INT64(qemu_icount, TimersState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &icount_vmstate_warp_timer,
        &icount_vmstate_adjust_timers,
        &icount_vmstate_shift,
        NULL
    }
};

static const VMStateDescription vmstate_timers = {
    .name = "timer",
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(cpu_ticks_offset, TimersState),
        VMSTATE_UNUSED(8),
        VMSTATE_INT64_V(cpu_clock_offset, TimersState, 2),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &icount_vmstate_timers,
        NULL
    }
};

static void do_nothing(CPUState *cpu, run_on_cpu_data unused)
{
}

void qemu_timer_notify_cb(void *opaque, QEMUClockType type)
{
    if (!icount_enabled() || type != QEMU_CLOCK_VIRTUAL) {
        qemu_notify_event();
        return;
    }

    if (qemu_in_vcpu_thread()) {
        /*
         * A CPU is currently running; kick it back out to the
         * tcg_cpu_exec() loop so it will recalculate its
         * icount deadline immediately.
         */
        qemu_cpu_kick(current_cpu);
    } else if (first_cpu) {
        /*
         * qemu_cpu_kick is not enough to kick a halted CPU out of
         * qemu_tcg_wait_io_event.  async_run_on_cpu, instead,
         * causes cpu_thread_is_idle to return false.  This way,
         * handle_icount_deadline can run.
         * If we have no CPUs at all for some reason, we don't
         * need to do anything.
         */
        async_run_on_cpu(first_cpu, do_nothing, RUN_ON_CPU_NULL);
    }
}

TimersState timers_state;

/* initialize timers state and the cpu throttle for convenience */
void cpu_timers_init(void)
{
    seqlock_init(&timers_state.vm_clock_seqlock);
    qemu_spin_init(&timers_state.vm_clock_lock);
    vmstate_register(NULL, 0, &vmstate_timers, &timers_state);
}
