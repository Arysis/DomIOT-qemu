#!/usr/bin/env python3
"""domIOT: register tests of the ESP32-C3 RTC controller, without firmware.

QEMU runs with the qtest accelerator: no CPU executes, the test writes the
registers the way ESP-IDF does and moves the virtual clock itself, so each test
takes milliseconds and is exactly repeatable.

  timer         a deep sleep with the RTC alarm wakes the chip at the alarm, to the ns,
                and sends DOMIOT_WAKE (cause timer) with that time
  ticks         RTC time is a whole number of RC_SLOW periods of 7350 ns
  calibration   the slow clock calibration is exact (no 60 ppm error)
  gpio          a wake-up pin set from QMP ends the sleep and is reported, also as
                DOMIOT_WAKE (cause gpio, the pin) and in the wake-cause property
  reset         a reset during a sleep ends it, and the next sleep works
  snapshot      a sleep in progress survives migration to a file and back
  serial        each UART line comes as a DOMIOT_SERIAL QMP event with the virtual
                time of its first byte, an unfinished line before the STOP event

Usage: rtc_registers_test.py QEMU [TEST...]
Extra QEMU arguments can be given in DOMIOT_QEMU_ARGS (for example -L dir).
"""

import json
import os
import shlex
import socket
import subprocess
import sys
import tempfile
import time

RTC = 0x60008000
SLP_TIMER0 = RTC + 0x04
SLP_TIMER1 = RTC + 0x08
TIME_UPDATE = RTC + 0x0C
TIME_LOW0 = RTC + 0x10
TIME_HIGH0 = RTC + 0x14
STATE0 = RTC + 0x18
WAKEUP_STATE = RTC + 0x3C
DIG_PWC = RTC + 0x88
WAKEUP_CAUSE = RTC + 0xF8
GPIO_WAKEUP = RTC + 0x110
UART0_FIFO = 0x60000000
UART1_FIFO = 0x60010000
TIMG0_RTCCALICFG = 0x6001F068
TIMG0_RTCCALICFG1 = 0x6001F06C

SLEEP_EN = 1 << 31
DEEP = 1 << 31  # DIG_PWC.DG_WRAP_PD_EN: the digital core is powered down
ALARM_EN = 1 << 16
GPIO_TRIG = 1 << 2
TIMER_TRIG = 1 << 3
PERIOD_NS = 7350  # one RC_SLOW tick
HIGH_LEVEL = 5


class QTest:
    """One QEMU under qtest, with its QMP monitor."""

    def __init__(self, qemu, *extra):
        self.dir = tempfile.mkdtemp(prefix="domiot-qtest-")
        qtest_path = os.path.join(self.dir, "qtest.sock")
        qmp_path = os.path.join(self.dir, "qmp.sock")
        server = socket.socket(socket.AF_UNIX)
        server.bind(qtest_path)
        server.listen(1)
        cmd = [
            qemu, "-M", "esp32c3-picsimlab", "-display", "none", "-accel", "qtest",
            "-qtest", f"unix:{qtest_path}", "-qtest-log", "none", "-qmp", f"unix:{qmp_path},server=on,wait=off",
            "-global", "driver=misc.esp32c3.rtc_cntl,property=sleep-mode,value=wait",
            *extra, *shlex.split(os.environ.get("DOMIOT_QEMU_ARGS", "")),
        ]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL)
        server.settimeout(30)
        self.qtest, _ = server.accept()
        server.close()
        self.qtestf = self.qtest.makefile("rw")
        for _ in range(100):
            if os.path.exists(qmp_path):
                break
            time.sleep(0.05)
        self.qmp = socket.socket(socket.AF_UNIX)
        self.qmp.connect(qmp_path)
        self.qmpf = self.qmp.makefile("rw")
        self.qmpf.readline()
        self.events = []
        self.qmp_cmd("qmp_capabilities")

    def _qtest(self, line):
        self.qtestf.write(line + "\n")
        self.qtestf.flush()
        while True:
            reply = self.qtestf.readline().split()
            if not reply:
                raise AssertionError(f"QEMU closed the qtest socket after {line!r}")
            if reply[0] == "OK":
                return reply[1:]
            if reply[0] == "FAIL":
                raise AssertionError(f"qtest {line!r}: {reply}")
            # "IRQ raise ..." lines are asynchronous: skip them

    def write(self, addr, value):
        self._qtest(f"writel 0x{addr:x} 0x{value:x}")

    def read(self, addr):
        return int(self._qtest(f"readl 0x{addr:x}")[0], 16)

    def step(self, ns):
        """Move the virtual clock by ns; return the new time."""
        return int(self._qtest(f"clock_step {ns}")[0])

    def now(self):
        return self.step(0)

    def qmp_cmd(self, execute, **arguments):
        self.qmpf.write(json.dumps({"execute": execute, "arguments": arguments}) + "\n")
        self.qmpf.flush()
        while True:
            msg = json.loads(self.qmpf.readline())
            if "event" in msg:
                self.events.append(msg)
                continue
            if "error" in msg:
                raise AssertionError(f"QMP {execute}: {msg['error']}")
            return msg["return"]

    def rtc(self, prop):
        return self.qmp_cmd("qom-get", path="/machine/rtccntl", property=prop)

    def take_events(self):
        """The QMP events received so far: a command's reply comes after them."""
        self.qmp_cmd("query-status")
        events, self.events = self.events, []
        return [(e["event"], e.get("data", {})) for e in events]

    def uart_write(self, fifo, text, step_ns=0):
        for byte in text.encode():
            self.write(fifo, byte)
            if step_ns:
                self.step(step_ns)

    def close(self):
        self.proc.kill()
        self.proc.wait()

    # ESP-IDF's steps ---------------------------------------------------------------
    def ticks(self):
        self.write(TIME_UPDATE, 1 << 31)
        return self.read(TIME_LOW0) | (self.read(TIME_HIGH0) & 0xFFFF) << 32

    def deep_sleep(self, alarm_ticks=None, wake_high_pins=0):
        triggers = 0
        if alarm_ticks is not None:
            self.write(SLP_TIMER0, alarm_ticks & 0xFFFFFFFF)
            self.write(SLP_TIMER1, ALARM_EN | (alarm_ticks >> 32))
            triggers |= TIMER_TRIG
        if wake_high_pins:
            config = 0
            for pin in range(6):
                if wake_high_pins & (1 << pin):
                    config |= 1 << (31 - pin) | HIGH_LEVEL << (23 - 3 * pin)
            self.write(GPIO_WAKEUP, config)
            triggers |= GPIO_TRIG
        self.write(WAKEUP_STATE, triggers << 15)
        self.write(DIG_PWC, DEEP)
        self.write(STATE0, SLEEP_EN)


def test_timer(qemu):
    q = QTest(qemu)
    try:
        q.step(1_000_000)
        alarm = q.ticks() + 1000
        q.deep_sleep(alarm_ticks=alarm)
        assert q.rtc("sleep-state") == "deep-sleep", q.rtc("sleep-state")
        deadline = q.rtc("wake-deadline-ns")
        assert deadline == alarm * PERIOD_NS, (deadline, alarm * PERIOD_NS)
        q.step(deadline - q.now() - 1)
        assert q.rtc("sleep-state") == "deep-sleep", "woke up 1 ns early"
        assert q.rtc("wake-cause") == "none", q.rtc("wake-cause")
        assert q.take_events() == [], "an event before the wake-up"
        q.step(1)
        assert q.rtc("sleep-state") == "awake", "not awake at the alarm"
        assert q.read(WAKEUP_CAUSE) & TIMER_TRIG, hex(q.read(WAKEUP_CAUSE))
        wakes = [d for e, d in q.take_events() if e == "DOMIOT_WAKE"]
        assert wakes == [{"cause": "timer", "pins": 0, "deep": True, "clock-ns": deadline}], wakes
        assert q.rtc("wake-cause") == "timer", q.rtc("wake-cause")
        print("OK: the RTC alarm wakes the chip at its exact time, and says so", flush=True)
    finally:
        q.close()


def test_ticks(qemu):
    q = QTest(qemu)
    try:
        for ns in (7349, 1, 7350 * 1000 - 7351, 3_600_000_000_000):
            q.step(ns)
            assert q.ticks() == q.now() // PERIOD_NS, (q.now(), q.ticks())
        print("OK: RTC time counts whole periods of 7350 ns", flush=True)
    finally:
        q.close()


def test_calibration(qemu):
    q = QTest(qemu)
    try:
        for cycles in (10, 1024, 3000):
            # CLK_SEL = 0 (RC_SLOW), MAX = cycles, START
            q.write(TIMG0_RTCCALICFG, cycles << 16 | 1 << 31)
            xtal = q.read(TIMG0_RTCCALICFG1) >> 7
            assert xtal == cycles * 294, (cycles, xtal)
        print("OK: slow clock calibration is exact (294 XTAL cycles per tick)", flush=True)
    finally:
        q.close()


def test_gpio(qemu):
    q = QTest(qemu)
    try:
        q.deep_sleep(wake_high_pins=1 << 5)
        assert q.rtc("wake-gpio-high") == 1 << 5, q.rtc("wake-gpio-high")
        q.step(10_000_000)
        assert q.rtc("sleep-state") == "deep-sleep"
        when = q.now()
        q.qmp_cmd("qom-set", path="/machine/gpio", property="gpio5", value=True)
        assert q.rtc("sleep-state") == "awake"
        assert q.read(WAKEUP_CAUSE) & GPIO_TRIG, hex(q.read(WAKEUP_CAUSE))
        assert q.read(GPIO_WAKEUP) & 0x3F == 1 << 5, hex(q.read(GPIO_WAKEUP))
        wakes = [d for e, d in q.take_events() if e == "DOMIOT_WAKE"]
        assert wakes == [{"cause": "gpio", "pins": 1 << 5, "deep": True, "clock-ns": when}], wakes
        assert q.rtc("wake-cause") == "gpio", q.rtc("wake-cause")
        print("OK: a wake-up pin set from QMP ends the sleep and is reported", flush=True)
    finally:
        q.close()


def test_reset(qemu):
    q = QTest(qemu)
    try:
        q.deep_sleep(alarm_ticks=q.ticks() + 10**6)
        q.qmp_cmd("system_reset")
        q.step(1)
        assert q.rtc("sleep-state") == "awake", q.rtc("sleep-state")
        assert q.rtc("wake-deadline-ns") == -1
        q.deep_sleep(alarm_ticks=q.ticks() + 100)
        assert q.rtc("sleep-state") == "deep-sleep", "the sleep after a reset was ignored"
        print("OK: a reset ends a sleep and the next one works", flush=True)
    finally:
        q.close()


def test_snapshot(qemu):
    state = os.path.join(tempfile.mkdtemp(prefix="domiot-state-"), "state")
    q = QTest(qemu)
    try:
        q.step(5_000_000)
        alarm = q.ticks() + 5000
        q.deep_sleep(alarm_ticks=alarm, wake_high_pins=1 << 3)
        deadline = q.rtc("wake-deadline-ns")
        q.qmp_cmd("migrate", uri=f"file:{state}")
        for _ in range(200):
            status = q.qmp_cmd("query-migrate").get("status")
            if status in ("completed", "failed"):
                break
            time.sleep(0.05)
        assert status == "completed", status
    finally:
        q.close()
    r = QTest(qemu, "-incoming", f"file:{state}")
    try:
        for _ in range(200):
            if r.qmp_cmd("query-status")["status"] != "inmigrate":
                break
            time.sleep(0.05)
        assert r.rtc("sleep-state") == "deep-sleep", r.rtc("sleep-state")
        assert r.rtc("wake-deadline-ns") == deadline
        assert r.rtc("wake-gpio-high") == 1 << 3
        r.qmp_cmd("cont")
        r.step(deadline - r.now())
        assert r.rtc("sleep-state") == "awake", "the restored alarm did not fire"
        assert r.read(WAKEUP_CAUSE) & TIMER_TRIG
        print("OK: a sleep in progress survives a snapshot", flush=True)
    finally:
        r.close()


def test_serial(qemu):
    q = QTest(qemu)
    try:
        q.uart_write(UART0_FIFO, "off\n")
        assert q.take_events() == [], "events before serial-events was turned on"
        q.qmp_cmd("qom-set", path="/machine/timegate", property="serial-events", value=True)
        start = q.step(1_000_000)
        q.uart_write(UART0_FIFO, "[domiot] wake=gpio\r\n", step_ns=1000)
        q.uart_write(UART1_FIFO, "uart1\n")
        events = q.take_events()
        assert events == [
            ("DOMIOT_SERIAL", {"uart": 0, "clock-ns": start, "line": "[domiot] wake=gpio",
                               "eol": True}),
            ("DOMIOT_SERIAL", {"uart": 1, "clock-ns": q.now(), "line": "uart1", "eol": True}),
        ], events
        # Unfinished when the machine stops: sent before STOP, the end comes later
        before = q.now()
        q.uart_write(UART0_FIFO, "going to sl")
        q.qmp_cmd("stop")
        events = q.take_events()
        assert events == [
            ("DOMIOT_SERIAL", {"uart": 0, "clock-ns": before, "line": "going to sl",
                               "eol": False}),
            ("STOP", {}),
        ], events
        q.qmp_cmd("cont")
        q.step(500)
        q.uart_write(UART0_FIFO, "eep\n")
        events = [e for e in q.take_events() if e[0] == "DOMIOT_SERIAL"]
        assert events == [
            ("DOMIOT_SERIAL", {"uart": 0, "clock-ns": before + 500, "line": "eep",
                               "eol": True}),
        ], events
        q.qmp_cmd("qom-set", path="/machine/timegate", property="serial-events", value=False)
        q.uart_write(UART0_FIFO, "quiet\n")
        assert q.take_events() == [], "events after serial-events was turned off"
        print("OK: UART lines come as QMP events, stamped with the virtual clock", flush=True)
    finally:
        q.close()


TESTS = {
    "timer": test_timer,
    "ticks": test_ticks,
    "calibration": test_calibration,
    "gpio": test_gpio,
    "reset": test_reset,
    "snapshot": test_snapshot,
    "serial": test_serial,
}


def main():
    qemu = sys.argv[1]
    for name in sys.argv[2:] or list(TESTS):
        print(f"=== {name}", flush=True)
        TESTS[name](qemu)


if __name__ == "__main__":
    main()
