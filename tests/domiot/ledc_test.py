#!/usr/bin/env python3
"""domIOT: the ESP32-C3's LEDC registers read back what the driver wrote, without
firmware. ESP-IDF's ledc_get_freq() reads the clock in LEDC_CONF and aborts when it is
none of the three it knows: Arduino's tone() and ledcReadFreq() crashed on the 0 they got.

Usage: ledc_test.py QEMU_RISCV32 (with DOMIOT_QEMU_ARGS=-L pc-bios)
"""

import os
import shlex
import socket
import subprocess
import sys

LEDC = 0x60019000
TIMER0_CONF, CONF = LEDC + 0xA0, LEDC + 0xD0
CLOCK_ON = 1 << 31


class Qtest:
    def __init__(self, sock):
        self.f = sock.makefile("rw", encoding="ascii", newline="\n")

    def cmd(self, line):
        self.f.write(line + "\n")
        self.f.flush()
        while True:
            reply = self.f.readline().strip()
            if not reply.startswith("IRQ"):
                break
        assert reply.startswith("OK"), (line, reply)
        return reply[3:]

    def writel(self, addr, value):
        self.cmd(f"writel 0x{addr:x} 0x{value:x}")

    def readl(self, addr):
        return int(self.cmd(f"readl 0x{addr:x}"), 16)


def main():
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(30)
    proc = subprocess.Popen([
        sys.argv[1], "-M", "esp32c3-picsimlab", "-accel", "qtest", "-display", "none",
        "-monitor", "none", "-serial", "null",
        "-qtest", f"tcp:127.0.0.1:{server.getsockname()[1]}", "-qtest-log", "/dev/null",
        *shlex.split(os.environ.get("DOMIOT_QEMU_ARGS", "")),
    ], stdin=subprocess.DEVNULL)
    try:
        sock, _ = server.accept()
        sock.settimeout(30)
        q = Qtest(sock)
        for clock in (1, 2, 3):  # APB, RC_FAST, XTAL
            q.writel(CONF, CLOCK_ON | clock)
            assert q.readl(CONF) == CLOCK_ON | clock, hex(q.readl(CONF))
        timer = 10 | 19118 << 4  # 523 Hz on 10 bits from the 40 MHz crystal
        q.writel(TIMER0_CONF, timer)
        assert q.readl(TIMER0_CONF) == timer, hex(q.readl(TIMER0_CONF))
        print("OK: LEDC: the clock and the timer read back", flush=True)
    finally:
        proc.kill()


if __name__ == "__main__":
    main()
