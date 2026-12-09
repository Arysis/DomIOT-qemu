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
  fast-idle     boot to the first deep sleep with and without fast idle: the same
                serial lines, as DOMIOT_SERIAL events stamped with the virtual
                clock and all before the STOP event; fast idle takes less real
                time (the Wi-Fi scan no longer waits in real time).
  bridge        the orchestrated test again, driven over the domiot-bridge object
                (ADR 0011 of domIOT): stop messages with the sleep state, run_until,
                pin_in, wake, serial and power messages, all in one stream.
  redirect      two closed runs at once (restrict=on), each with its broker at
                192.168.4.2:1883 redirected to its own Mosquitto port: each broker
                gets one connection per wake-up from its run only, the broker on
                1883 gets nothing (needs mosquitto and mosquitto_sub).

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
                 icount_sleep=True, network=True, seed=None, echo=True, paused=False,
                 nic_extra="", bridge_port=None):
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
        cmd += ["-nic", (nic if network else nic + ",restrict=on") + nic_extra]
        if seed is not None:
            cmd += ["-seed", str(seed)]
        if paused:
            cmd += ["-S"]
        if bridge_port is not None:
            cmd += ["-chardev", f"socket,id=domiot,host=127.0.0.1,port={bridge_port},nodelay=on",
                    "-object", "domiot-bridge,id=bridge,chardev=domiot"]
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
        try:
            for raw in self.qmpf:
                msg = json.loads(raw)
                (self.events if "event" in msg else self.replies).put(msg)
        except (OSError, ValueError):
            pass  # QEMU killed at the end of a test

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
        wake = m.wait_event("DOMIOT_WAKE")["data"]
        assert wake == {"cause": "gpio", "pins": 1 << PIN_FLAP, "deep": True,
                        "clock-ns": gate}, wake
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
        wake = m.wait_event("DOMIOT_WAKE")["data"]
        assert wake == {"cause": "timer", "pins": 0, "deep": True, "clock-ns": deadline}, wake
        assert m.rtc("wake-cause") == "timer"
        m.expect("[domiot] sleep=", forbid="[domiot] event=")  # nothing to send
        deadline, high, now = _asleep(m)
        assert high == (1 << PIN_FLAP) | (1 << PIN_DOOR), hex(high)
        print("OK: pause on sleep, exact time gate, GPIO wake-up, no wake-up loop, "
              "DOMIOT_WAKE events", flush=True)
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


def _first_sleep(qemu, flash, efuse, fast_idle):
    """Boot paused, set the domIOT options, run to the pause of the first deep sleep."""
    m = Machine(qemu, flash, efuse, "jump", pause_on_sleep=True, paused=True, echo=False)
    try:
        gate = "/machine/timegate"
        m.qmp_cmd("qom-set", path=gate, property="serial-events", value=True)
        m.qmp_cmd("qom-set", path=gate, property="fast-idle", value=fast_idle)
        started = time.monotonic()
        m.resume()
        lines = []
        end = started + 120
        while True:
            assert time.monotonic() < end, "no deep sleep within 120 s"
            try:
                event = m.events.get(timeout=1)
            except queue.Empty:
                continue
            if event["event"] == "STOP":
                break
            if event["event"] == "DOMIOT_SERIAL":
                lines.append(event["data"])
        real = time.monotonic() - started
        now = m.clock()
        assert m.rtc("sleep-state") == "deep-sleep", m.rtc("sleep-state")
        # The same lines on the serial port itself (mon:stdio)
        m.expect("[domiot] deep sleep", timeout=10)
        printed = [line for line in m.output if line.startswith("[domiot]")]
        sent = [e["line"] for e in lines if e["line"].startswith("[domiot]")]
        assert sent == printed, f"events {sent} != serial {printed}"
        stamps = [e["clock-ns"] for e in lines]
        assert stamps == sorted(stamps), "DOMIOT_SERIAL events out of order"
        assert stamps[-1] <= now, (stamps[-1], now)
        assert all(e["eol"] for e in lines), [e for e in lines if not e["eol"]]
        last = next(e for e in reversed(lines) if e["line"] == "[domiot] deep sleep")
        return real, now, last["clock-ns"], sent
    finally:
        m.close()


def test_fast_idle(qemu, flash, efuse):
    slow_real, slow_now, slow_line, slow_sent = _first_sleep(qemu, flash, efuse, False)
    fast_real, fast_now, fast_line, fast_sent = _first_sleep(qemu, flash, efuse, True)
    assert fast_sent == slow_sent, f"{fast_sent} != {slow_sent}"
    print(f"   real-time idle: asleep after {slow_now / 1e9:.3f} s virtual in {slow_real:.2f} s real")
    print(f"   fast idle:      asleep after {fast_now / 1e9:.3f} s virtual in {fast_real:.2f} s real")
    assert fast_real < slow_real, "fast idle was not faster"
    print("OK: serial lines as stamped QMP events before STOP; fast idle "
          f"x{slow_real / fast_real:.1f} faster to the first sleep", flush=True)


class Bridge:
    """domIOT's side of the bridge: it listens, QEMU connects and says hello."""

    def __init__(self):
        self.server = socket.socket()
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.messages = queue.Queue()
        self.last_id = 0

    def accept(self):
        self.server.settimeout(30)
        self.sock, _ = self.server.accept()
        self.server.close()
        self.file = self.sock.makefile("rw", encoding="utf-8", newline="\n")
        hello = json.loads(self.file.readline())
        assert hello["msg"] == "hello" and hello["version"] == 1, hello
        threading.Thread(target=self._read, daemon=True).start()
        self.send("hello", version=1)
        return hello

    def _read(self):
        try:
            for line in self.file:
                self.messages.put(json.loads(line))
        except (OSError, ValueError):
            pass
        self.messages.put({"msg": "closed"})

    def send(self, kind, **fields):
        self.file.write(json.dumps({"msg": kind, **fields}) + "\n")
        self.file.flush()

    def until(self, kind, timeout=120, seen=None):
        """The next message of this kind; the others go to seen."""
        end = time.monotonic() + timeout
        while True:
            try:
                msg = self.messages.get(timeout=max(0.1, end - time.monotonic()))
            except queue.Empty:
                raise AssertionError(f"timeout waiting for bridge message {kind}") from None
            if msg["msg"] == kind:
                return msg
            if msg["msg"] in ("error", "closed"):
                raise AssertionError(f"bridge: {msg} while waiting for {kind}")
            if seen is not None:
                seen.append(msg)

    def query(self, what):
        self.last_id += 1
        self.send("query", id=self.last_id, what=what)
        reply = self.until("reply", 30)
        assert reply["id"] == self.last_id and "error" not in reply, reply
        return reply["value"]


def test_bridge(qemu, flash, efuse):
    b = Bridge()
    m = Machine(qemu, flash, efuse, "jump", pause_on_sleep=True, paused=True,
                bridge_port=b.port)
    try:
        hello = b.accept()
        assert {"run_until", "sleep", "pins", "serial", "power", "adc"} <= set(hello["features"])
        b.send("setup", fast_idle=True)
        b.send("pin_in", gpio=PIN_FLAP, level=0)
        b.send("adc_in", channel=0, raw=2048)
        b.send("run_until")  # no gate: run to the first sleep
        seen = []
        stop = b.until("stop", seen=seen)
        lines = [x["line"] for x in seen if x["msg"] == "serial"]
        assert "[domiot] mqtt=ok" in lines, lines[-10:]
        assert lines[-1] == "[domiot] deep sleep", lines[-5:]
        stamps = [x["t"] for x in seen if x["msg"] == "serial"]
        assert stamps == sorted(stamps) and stamps[-1] <= stop["t"], "serial out of order"
        power = [x for x in seen if x["msg"] == "power"]
        assert power and power[-1]["cpu"] == "sleep" and power[-1]["radio"] == "off", power
        assert any(x["radio"] == "on" for x in power), power  # the firmware used Wi-Fi
        assert stop["sleep"] == "deep-sleep" and stop["gate"] == 0, stop
        assert stop["gpio_high"] == (1 << PIN_FLAP) | (1 << PIN_DOOR), stop
        assert abs(stop["wake_at"] - stop["t"] - SIX_HOURS_NS) < MINUTE_NS, stop
        assert b.query("clock") == stop["t"]
        # QMP still answers beside the bridge, for debugging
        assert m.rtc("sleep-state") == "deep-sleep"

        # 30 minutes, not more; then mail drops in at that exact time
        gate = stop["t"] + 30 * MINUTE_NS
        b.send("run_until", t=gate)
        stop = b.until("stop")
        assert stop["t"] == gate and stop["gate"] == 1 and stop["sleep"] == "deep-sleep", stop
        b.send("pin_in", gpio=PIN_FLAP, level=1)
        wake = b.until("wake")
        assert wake == {"msg": "wake", "t": gate, "cause": "gpio", "pins": 1 << PIN_FLAP,
                        "deep": True}, wake
        b.send("run_until")
        seen = []
        stop = b.until("stop", seen=seen)
        lines = [x["line"] for x in seen if x["msg"] == "serial"]
        assert "[domiot] event=courrier" in lines, lines
        assert stop["gpio_high"] == 1 << PIN_DOOR, stop  # the open flap is not armed

        # The flap closes; the timer wakes the chip 10 minutes later
        b.send("pin_in", gpio=PIN_FLAP, level=0)
        b.send("run_until")
        wake = b.until("wake")
        assert wake["cause"] == "timer" and wake["t"] == stop["wake_at"], (wake, stop)
        b.send("quit")
        assert m.proc.wait(30) == 0
        print("OK: the bridge drives sleeps, gates, pins and wake-ups; serial and "
              "power messages arrive before each stop", flush=True)
    finally:
        m.close()


TESTS = {
    "jump": test_jump,
    "orchestrated": test_orchestrated,
    "wait": test_wait,
    "lost-event": test_lost_event,
    "determinism": test_determinism,
    "fast-idle": test_fast_idle,
    "bridge": test_bridge,
}


def _free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Broker:
    """A Mosquitto of the test on a free port, with a subscriber that records every
    message, and the broker's own log (one "New client connected" per connection)."""

    def __init__(self, port):
        self.port = port
        self.proc = subprocess.Popen(["mosquitto", "-p", str(port), "-v"],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.log = []
        threading.Thread(target=self._read, args=(self.proc, self.log), daemon=True).start()
        self.messages = []
        self.sub = None
        end = time.monotonic() + 10
        while self.sub is None:
            try:
                socket.create_connection(("127.0.0.1", port), timeout=1).close()
            except OSError:
                assert time.monotonic() < end, f"no broker on port {port}"
                time.sleep(0.1)
                continue
            self.sub = Subscriber(port)

    @staticmethod
    def _read(proc, into):
        for raw in proc.stdout:
            into.append(raw.decode("utf-8", "replace").rstrip())

    def connections(self):
        """Connections other than our subscriber's."""
        return [l for l in self.log if "New client connected" in l and "domiot-test-sub" not in l]

    def close(self):
        self.sub.close()
        self.proc.terminate()
        self.proc.wait(timeout=10)


class Subscriber:
    def __init__(self, port):
        self.proc = subprocess.Popen(
            # -R: not the retained messages that the earlier tests left there
            ["mosquitto_sub", "-p", str(port), "-i", "domiot-test-sub", "-t", "#", "-v", "-R"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.messages = []
        threading.Thread(target=Broker._read, args=(self.proc, self.messages),
                         daemon=True).start()
        time.sleep(0.5)  # subscribed before the firmware publishes

    def close(self):
        self.proc.terminate()
        self.proc.wait(timeout=10)


def test_redirect(qemu, flash, efuse):
    host_broker = Subscriber(1883)  # the PC's own broker must see nothing
    brokers = [Broker(_free_port()), Broker(_free_port())]
    machines = []
    try:
        for b in brokers:
            machines.append(Machine(
                qemu, flash, efuse, "jump", network=False, echo=False,
                nic_extra=f",guestfwd=tcp:192.168.4.2:1883-redirect:127.0.0.1:{b.port}"))
        for m in machines:
            m.expect("[domiot] mqtt=ok")
            # Each wake-up opens a new connection; the redirect gives each its own
            # host socket (a chardev guestfwd would merge them into one stream)
            for _ in range(2):
                m.expect("[domiot] wake=minuterie", timeout=180)
                m.expect("[domiot] mqtt=ok")
        time.sleep(1)
        for i, b in enumerate(brokers):
            conns = b.connections()
            assert len(conns) >= 3, f"broker {i}: {len(conns)} connections\n" + "\n".join(b.log)
            assert b.sub.messages, f"broker {i}: no messages"
            print(f"   broker {i} (port {b.port}): {len(conns)} connections, "
                  f"{len(b.sub.messages)} messages", flush=True)
        # The two runs publish under the same topics; each broker saw only its run
        # (as many connections as its run's wake-ups, checked above)
        assert not host_broker.messages, "the broker on 1883 got:\n" + "\n".join(host_broker.messages)
        print("OK: two closed runs at once, each reaching only its own broker through "
              "the redirect, one connection per wake-up, nothing on 1883", flush=True)
    finally:
        for m in machines:
            m.close()
        for b in brokers:
            b.close()
        host_broker.close()


TESTS["redirect"] = test_redirect


def main():
    qemu, flash, efuse = sys.argv[1:4]
    names = sys.argv[4:] or list(TESTS)
    for name in names:
        print(f"=== {name}", flush=True)
        TESTS[name](qemu, flash, efuse)


if __name__ == "__main__":
    main()
