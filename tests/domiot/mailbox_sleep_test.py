#!/usr/bin/env python3
"""domIOT: end-to-end deep sleep test on the ESP32-C3 machine.

Boots the mailbox firmware of the domIOT repository (examples/boite-aux-lettres)
and checks that:

  1. "jump" mode: the 6 h timer deep sleep is skipped at once and the chip
     wakes up with ESP_SLEEP_WAKEUP_TIMER, twice in a row;
  2. "wait" mode: while the chip sleeps, setting GPIO2 (the mail flap) from
     QMP wakes it up with ESP_SLEEP_WAKEUP_GPIO and the firmware reports mail.

Usage: mailbox_sleep_test.py QEMU FLASH_BIN EFUSE_BIN
"""

import json
import os
import queue
import socket
import subprocess
import sys
import tempfile
import threading
import time

# esp_sleep_wakeup_cause_t (ESP-IDF 5.x)
WAKEUP_TIMER = 4
WAKEUP_GPIO = 7


class Machine:
    def __init__(self, qemu, flash, efuse, sleep_mode):
        self.dir = tempfile.mkdtemp(prefix="domiot-")
        self.qmp_path = os.path.join(self.dir, "qmp.sock")
        cmd = [
            # "mon:" matters: a plain stdio serial stays silent when stdin is not a tty
            qemu, "-M", "esp32c3-picsimlab", "-display", "none", "-serial", "mon:stdio",
            "-icount", "shift=3,align=off,sleep=on",
            "-drive", f"file={flash},if=mtd,format=raw",
            "-drive", f"file={efuse},if=none,format=raw,id=efuse",
            "-global", "driver=nvram.esp32c3.efuse,property=drive,value=efuse",
            "-global", "driver=timer.esp32c3.timg,property=wdt_disable,value=true",
            "-global", f"driver=misc.esp32c3.rtc_cntl,property=sleep-mode,value={sleep_mode}",
            "-nic", "user,model=esp32c3_wifi,net=192.168.4.0/24",
            "-qmp", f"unix:{self.qmp_path},server=on,wait=off",
        ]
        print("$", " ".join(cmd), flush=True)
        self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT)
        self.lines = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()
        self.qmp = None

    def _read(self):
        for raw in self.proc.stdout:
            line = raw.decode("utf-8", "replace").rstrip()
            print("  |", line, flush=True)
            self.lines.put(line)

    def expect(self, text, timeout=120):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=1)
            except queue.Empty:
                if self.proc.poll() is not None:
                    raise AssertionError(f"QEMU exited while waiting for {text!r}")
                continue
            if text in line:
                return line
        raise AssertionError(f"timeout waiting for {text!r}")

    def qmp_cmd(self, execute, **arguments):
        if self.qmp is None:
            self.qmp = socket.socket(socket.AF_UNIX)
            self.qmp.connect(self.qmp_path)
            self.qmpf = self.qmp.makefile("rw")
            self.qmpf.readline()  # greeting
            self.qmp_cmd("qmp_capabilities")
        self.qmpf.write(json.dumps({"execute": execute, "arguments": arguments}) + "\n")
        self.qmpf.flush()
        while True:
            reply = json.loads(self.qmpf.readline())
            if "return" in reply or "error" in reply:
                if "error" in reply:
                    raise AssertionError(f"QMP {execute}: {reply['error']}")
                return reply["return"]

    def set_pin(self, pin, level):
        self.qmp_cmd("qom-set", path="/machine/gpio", property=f"gpio{pin}", value=level)

    def close(self):
        self.proc.kill()
        self.proc.wait()


def test_jump(qemu, flash, efuse):
    m = Machine(qemu, flash, efuse, "jump")
    try:
        m.expect("[domiot] cause de réveil = 0")
        for i in range(2):
            m.expect("[domiot] deep sleep")
            m.expect("domiot: deep sleep")
            m.expect("domiot: wake cause=timer")
            m.expect(f"[domiot] cause de réveil = {WAKEUP_TIMER}")
            m.expect("[domiot] événement = batterie")
        print("OK: timer deep sleep skipped twice", flush=True)
    finally:
        m.close()


def test_wait_gpio(qemu, flash, efuse):
    m = Machine(qemu, flash, efuse, "wait")
    try:
        m.expect("[domiot] cause de réveil = 0")
        m.expect("domiot: deep sleep")
        time.sleep(1)
        m.set_pin(2, True)  # mail drops in: the flap closes the reed switch
        m.expect("domiot: wake cause=gpio pins=0x04")
        m.expect(f"[domiot] cause de réveil = {WAKEUP_GPIO}")
        m.expect("[domiot] événement = courrier")
        m.set_pin(2, False)
        m.expect("domiot: deep sleep")
        print("OK: GPIO wake-up from deep sleep", flush=True)
    finally:
        m.close()


def main():
    qemu, flash, efuse = sys.argv[1:4]
    test_jump(qemu, flash, efuse)
    test_wait_gpio(qemu, flash, efuse)


if __name__ == "__main__":
    main()
