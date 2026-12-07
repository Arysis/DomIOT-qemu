#!/usr/bin/env python3
"""domIOT: end-to-end sleep tests on the ESP32-C3 machine.

Boots the mailbox firmware of the domIOT repository (examples/boite-aux-lettres)
and checks:

  jump          6 h timer deep sleeps are skipped at once, on the one virtual
                clock, and the battery report goes out after each of them.
  orchestrated  pause-on-sleep and the time gate: the machine pauses as the chip
                falls asleep and at an exact virtual time chosen by the test,
                which then opens the mail flap. Also checks the firmware fix for
                the wake-up loop: a flap left open is not armed again.
  wait          real-time sleep, the flap opened from QMP wakes the chip.
  lost-event    the broker is down when mail arrives: the event is kept in RTC
                memory and sent 15 minutes later (needs DOMIOT_BROKER_STOP and
                DOMIOT_BROKER_START, shell commands; skipped otherwise).
  determinism   two closed runs (no access to the host, -seed, icount
                sleep=off) print exactly the same bytes.

Usage: mailbox_sleep_test.py QEMU FLASH_BIN EFUSE_BIN [TEST...]
Extra QEMU arguments can be given in DOMIOT_QEMU_ARGS.
"""

import json
import os
import queue
import shlex
import socket
import subprocess
import sys
import tempfile
import threading
import time

PIN_DOOR = 3
PIN_FLAP = 5
SIX_HOURS_NS = 6 * 3600 * 10**9
MINUTE_NS = 60 * 10**9


class Machine:
    def __init__(self, qemu, flash, efuse, sleep_mode="jump", pause_on_sleep=False,
                 icount_sleep=True, network=True, seed=None, echo=True):
        self.dir = tempfile.mkdtemp(prefix="domiot-")
        self.qmp_path = os.path.join(self.dir, "qmp.sock")
        cmd = [
            # "mon:" matters: a plain stdio serial stays silent when stdin is not a tty
            qemu, "-M", "esp32c3-picsimlab", "-display", "none", "-serial", "mon:stdio",
            "-icount", f"shift=3,align=off,sleep={'on' if icount_sleep else 'off'}",
            "-drive", f"file={flash},if=mtd,format=raw,snapshot=on",
            "-drive", f"file={efuse},if=none,format=raw,id=efuse,snapshot=on",
            "-global", "driver=nvram.esp32c3.efuse,property=drive,value=efuse",
            "-global", "driver=timer.esp32c3.timg,property=wdt_disable,value=true",
            "-global", f"driver=misc.esp32c3.rtc_cntl,property=sleep-mode,value={sleep_mode}",
            "-global", "driver=misc.esp32c3.rtc_cntl,property=pause-on-sleep,"
                       f"value={'on' if pause_on_sleep else 'off'}",
            "-qmp", f"unix:{self.qmp_path},server=on,wait=off",
            # The RTC reports each sleep and wake-up as trace events (off by default)
            "-trace", "esp32c3_rtc_*",
        ]
        nic = "user,model=esp32c3_wifi,net=192.168.4.0/24"
        # A closed run: DHCP works, the host (and its broker) cannot be reached
        cmd += ["-nic", nic if network else nic + ",restrict=on"]
        if seed is not None:
            cmd += ["-seed", str(seed)]
        # For example "-L dir" when the ROM files are not next to the binary
        cmd += shlex.split(os.environ.get("DOMIOT_QEMU_ARGS", ""))
        self.echo = echo
        if echo:
            print("$", " ".join(cmd), flush=True)
        self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT)
        self.lines = queue.Queue()
        self.output = []
        threading.Thread(target=self._read, daemon=True).start()
        self.qmp = None
        self.events = queue.Queue()
        self.replies = queue.Queue()

    def _read(self):
        for raw in self.proc.stdout:
            line = raw.decode("utf-8", "replace").rstrip()
            if self.echo:
                print("  |", line, flush=True)
            self.output.append(line)
            self.lines.put(line)

    def expect(self, text, timeout=120, forbid=None):
        """Wait for a serial line containing text; fail on a line containing forbid."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=1)
            except queue.Empty:
                if self.proc.poll() is not None:
                    raise AssertionError(f"QEMU exited while waiting for {text!r}")
                continue
            if forbid and forbid in line:
                raise AssertionError(f"unexpected {line!r} while waiting for {text!r}")
            if text in line:
                return line
        raise AssertionError(f"timeout waiting for {text!r}")

    # QMP ---------------------------------------------------------------------------
    def _qmp_read(self):
        for raw in self.qmpf:
            msg = json.loads(raw)
            (self.events if "event" in msg else self.replies).put(msg)

    def qmp_cmd(self, execute, **arguments):
        if self.qmp is None:
            for _ in range(100):
                if os.path.exists(self.qmp_path):
                    break
                time.sleep(0.1)
            self.qmp = socket.socket(socket.AF_UNIX)
            self.qmp.connect(self.qmp_path)
            self.qmpf = self.qmp.makefile("rw")
            self.qmpf.readline()  # greeting
            threading.Thread(target=self._qmp_read, daemon=True).start()
            self.qmp_cmd("qmp_capabilities")
        self.qmpf.write(json.dumps({"execute": execute, "arguments": arguments}) + "\n")
        self.qmpf.flush()
        reply = self.replies.get(timeout=30)
        if "error" in reply:
            raise AssertionError(f"QMP {execute}: {reply['error']}")
        return reply["return"]

    def wait_event(self, name, timeout=120):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                event = self.events.get(timeout=1)
            except queue.Empty:
                if self.proc.poll() is not None:
                    raise AssertionError(f"QEMU exited while waiting for event {name}")
                continue
            if event["event"] == name:
                return event
        raise AssertionError(f"timeout waiting for QMP event {name}")

    def get(self, path, prop):
        return self.qmp_cmd("qom-get", path=path, property=prop)

    def rtc(self, prop):
        return self.get("/machine/rtccntl", prop)

    def set_pin(self, pin, level):
        self.qmp_cmd("qom-set", path="/machine/gpio", property=f"gpio{pin}", value=level)

    def set_gate(self, deadline_ns):
        self.qmp_cmd("qom-set", path="/machine/timegate", property="deadline-ns",
                     value=deadline_ns)

    def clock(self):
        return self.get("/machine/timegate", "clock-ns")

    def resume(self):
        self.qmp_cmd("cont")

    def close(self):
        self.proc.kill()
        self.proc.wait()


def test_jump(qemu, flash, efuse):
    m = Machine(qemu, flash, efuse, "jump")
    try:
        m.expect("[domiot] wake=demarrage")
        assert m.expect("[domiot] wifi=").endswith("wifi=full")
        m.expect("[domiot] discovery=ok")  # Home Assistant MQTT discovery, at start-up
        m.expect("[domiot] mqtt=ok")
        previous_us = 0
        for _ in range(2):
            line = m.expect("[domiot] sleep=")
            asked_us = int(line.split("sleep=", 1)[1].split()[0]) * 10**6
            m.expect("[domiot] deep sleep")
            line = m.expect("esp32c3_rtc_sleep deep sleep")
            fell_asleep = time.monotonic()
            timer_us = int(line.split("timer=", 1)[1].split()[0])
            # The RTC alarm the firmware sets must match what it asked, to a few ms
            # (the 60 ppm calibration error made 6 h last 21601.29 s)
            error_ppm = (timer_us - asked_us) / asked_us * 1e6
            assert abs(timer_us - asked_us) < 5000, f"{timer_us} us for {asked_us}: {error_ppm:.1f} ppm"
            line = m.expect("esp32c3_rtc_wake cause=timer")
            # Skipping 6 h must take no real time: a periodic timer that replays each
            # missed period (the SYSTIMER tick did, 1000 per simulated second) costs
            # about 27 s here
            skipped_in = time.monotonic() - fell_asleep
            assert skipped_in < 3.0, f"6 h of deep sleep took {skipped_in:.1f} s of real time"
            rtc_us = int(line.rsplit("rtc_time_us=", 1)[1])
            assert rtc_us - previous_us > 21500 * 10**6, f"slept only {rtc_us - previous_us} us"
            previous_us = rtc_us
            m.expect("[domiot] wake=minuterie")
            m.expect("[domiot] event=batterie")
            # Channel, access point and addresses kept in RTC memory: no scan, no DHCP
            line = m.expect("[domiot] wifi=")
            assert line.endswith("wifi=fast"), line
            m.expect("[domiot] mqtt=ok")
            print(f"   RTC alarm {timer_us} us for {asked_us} us asked ({error_ppm:+.2f} ppm), skipped in {skipped_in:.2f} s")
        print("OK: two 6 h timer deep sleeps skipped on the virtual clock, alarm exact, "
              "fast Wi-Fi reconnection", flush=True)
    finally:
        m.close()


def _asleep(m):
    """Wait for the pause at the start of a sleep and return the RTC state."""
    m.wait_event("STOP")
    assert m.rtc("sleep-state") == "deep-sleep", m.rtc("sleep-state")
    return m.rtc("wake-deadline-ns"), m.rtc("wake-gpio-high"), m.clock()


def test_orchestrated(qemu, flash, efuse):
    m = Machine(qemu, flash, efuse, "jump", pause_on_sleep=True)
    try:
        m.qmp_cmd("query-status")  # connect early, so that no STOP event is missed
        m.expect("[domiot] mqtt=ok")
        deadline, high, now = _asleep(m)
        assert high == (1 << PIN_FLAP) | (1 << PIN_DOOR), hex(high)
        assert abs(deadline - now - SIX_HOURS_NS) < MINUTE_NS, (deadline - now) / 1e9

        # The orchestrator lets 30 minutes pass, not more: the gate stops the jump
        gate = now + 30 * MINUTE_NS
        m.set_gate(gate)
        m.resume()
        m.wait_event("STOP")
        assert m.clock() == gate, f"stopped at {m.clock()}, gate {gate}"
        assert m.get("/machine/timegate", "fired") == 1
        assert m.rtc("sleep-state") == "deep-sleep"

        # Mail drops in at that exact time; the flap stays open afterwards
        m.set_pin(PIN_FLAP, True)
        m.expect(f"esp32c3_rtc_wake cause=gpio pins=0x{1 << PIN_FLAP:02x}")
        m.resume()
        m.expect("[domiot] wake=gpio")
        m.expect("[domiot] event=courrier")
        m.expect("[domiot] mqtt=ok")
        m.expect("[domiot] sleep=600 gpio_mask=0x08 open=1")
        deadline, high, now = _asleep(m)
        # The wake-up loop fix: the open flap is not armed, only the door
        assert high == 1 << PIN_DOOR, hex(high)
        assert deadline - now == 600 * 10**9 or abs(deadline - now - 600 * 10**9) < 10**9

        # The flap closes; 10 minutes later the chip checks again, sends nothing
        m.set_pin(PIN_FLAP, False)
        m.resume()
        m.expect("[domiot] wake=minuterie pending=0x00")
        m.expect("[domiot] sleep=", forbid="[domiot] event=")  # nothing to send
        deadline, high, now = _asleep(m)
        assert high == (1 << PIN_FLAP) | (1 << PIN_DOOR), hex(high)
        print("OK: pause on sleep, exact time gate, GPIO wake-up, no wake-up loop", flush=True)
    finally:
        m.close()


def test_wait(qemu, flash, efuse):
    m = Machine(qemu, flash, efuse, "wait")
    try:
        m.expect("[domiot] wake=demarrage")
        m.expect("esp32c3_rtc_sleep deep sleep")
        time.sleep(1)
        m.set_pin(PIN_FLAP, True)  # mail drops in: the flap closes the reed switch
        m.expect(f"esp32c3_rtc_wake cause=gpio pins=0x{1 << PIN_FLAP:02x}")
        m.expect("[domiot] event=courrier")
        m.set_pin(PIN_FLAP, False)
        m.expect("esp32c3_rtc_sleep deep sleep")
        print("OK: GPIO wake-up from a real-time deep sleep", flush=True)
    finally:
        m.close()


def test_lost_event(qemu, flash, efuse):
    stop, start = os.environ.get("DOMIOT_BROKER_STOP"), os.environ.get("DOMIOT_BROKER_START")
    if not (stop and start):
        print("SKIP: lost-event needs DOMIOT_BROKER_STOP and DOMIOT_BROKER_START", flush=True)
        return
    m = Machine(qemu, flash, efuse, "jump", pause_on_sleep=True)
    try:
        m.qmp_cmd("query-status")
        m.expect("[domiot] mqtt=ok")
        _asleep(m)
        subprocess.run(stop, shell=True, check=True)
        try:
            m.set_pin(PIN_FLAP, True)
            m.resume()
            m.expect("[domiot] event=courrier")
            m.expect("[domiot] mqtt=echec")
            m.set_pin(PIN_FLAP, False)
            m.expect("[domiot] sleep=900")  # first retry after 15 minutes
            _asleep(m)
        finally:
            subprocess.run(start, shell=True, check=True)
        time.sleep(2)
        m.resume()
        m.expect("[domiot] wake=minuterie")
        m.expect("[domiot] event=courrier")
        line = m.expect("MQTT OK")
        assert '"courriers":1' in line and '"echecs":1' in line, line
        print("OK: mail kept in RTC memory while the broker was down, sent 15 min later",
              flush=True)
    finally:
        m.close()


def _closed_run(qemu, flash, efuse):
    m = Machine(qemu, flash, efuse, "jump", icount_sleep=False, network=False, seed=42,
                echo=False)
    try:
        for _ in range(3):
            m.expect("[domiot] deep sleep", timeout=180)
        m.expect("esp32c3_rtc_wake cause=timer", timeout=60)
        time.sleep(0.5)
        return list(m.output)
    finally:
        m.close()


def test_determinism(qemu, flash, efuse):
    first = _closed_run(qemu, flash, efuse)
    second = _closed_run(qemu, flash, efuse)
    n = min(len(first), len(second))
    for i in range(n):
        if first[i] != second[i]:
            raise AssertionError(f"runs differ at line {i}:\n  {first[i]!r}\n  {second[i]!r}")
    print(f"OK: two closed runs print the same {n} lines", flush=True)


TESTS = {
    "jump": test_jump,
    "orchestrated": test_orchestrated,
    "wait": test_wait,
    "lost-event": test_lost_event,
    "determinism": test_determinism,
}


def main():
    qemu, flash, efuse = sys.argv[1:4]
    names = sys.argv[4:] or list(TESTS)
    for name in names:
        print(f"=== {name}", flush=True)
        TESTS[name](qemu, flash, efuse)


if __name__ == "__main__":
    main()
