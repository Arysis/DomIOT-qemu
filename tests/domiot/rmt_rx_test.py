#!/usr/bin/env python3
"""domIOT: pulses for the ESP32-C3 RMT's receive channels ("rmt_in"), without
firmware.

QEMU runs the ESP32-C3 under qtest: this script sets receive channel 0 (the
RMT's channel 2) as ESP-IDF 5.5's rmt_rx does (1 us ticks, a 10 ms idle
threshold, one RAM block, ping-pong at 24 symbols), routes GPIO4 to it through
the GPIO matrix, inverted as for an infrared receiver, and plays the driver's
interrupt by hand while the bridge sends an NEC frame twice:

  - nothing is recorded while the channel does not receive;
  - the threshold event comes after 24 symbols, once they are over on the
    virtual clock, and the end event after the frame, with a zero duration
    after its last level;
  - the 34 symbols copied out are the frame's levels and durations;
  - a GPIO no receive channel listens to is refused.

Usage: rmt_rx_test.py QEMU_RISCV32 (with DOMIOT_QEMU_ARGS=-L pc-bios)
"""

import json
import os
import shlex
import socket
import subprocess
import sys

GPIO = 0x60004000
FUNC_IN_SEL = GPIO + 0x154
RMT = 0x60016000
RAM = RMT + 0x400
CH2CONF0, CH2CONF1, CH2STATUS = RMT + 0x18, RMT + 0x1C, RMT + 0x30
INT_RAW, INT_CLR, RX_LIM, SYS_CONF = RMT + 0x38, RMT + 0x44, RMT + 0x60, RMT + 0x68
RMT_SIG_IN0 = 51
RX_END, RX_THR = 1 << 2, 1 << 10
PIN = 4
BASE = 2 * 48  # channel 2's RAM, in words
US = 1000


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

    def step(self, ns):
        self.cmd(f"clock_step {ns}")


def listen():
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(30)
    return server, server.getsockname()[1]


def nec(address, command):
    """An NEC frame as the receiver's line carries it: mark high, space low."""
    pulses = [9000 * US, -4500 * US]
    data = address | (address ^ 0xFF) << 8 | command << 16 | (command ^ 0xFF) << 24
    for i in range(32):
        pulses += [560 * US, -(1690 if data >> i & 1 else 560) * US]
    return pulses + [560 * US]


def main():
    bridge_server, bridge_port = listen()
    qtest_server, qtest_port = listen()
    proc = subprocess.Popen([
        sys.argv[1], "-M", "esp32c3-picsimlab", "-accel", "qtest", "-display", "none",
        "-monitor", "none", "-serial", "null",
        "-qtest", f"tcp:127.0.0.1:{qtest_port}", "-qtest-log", "/dev/null",
        "-chardev", f"socket,id=domiot,host=127.0.0.1,port={bridge_port},nodelay=on",
        "-object", "domiot-bridge,id=bridge,chardev=domiot",
        *shlex.split(os.environ.get("DOMIOT_QEMU_ARGS", "")),
    ], stdin=subprocess.DEVNULL)
    try:
        bsock, _ = bridge_server.accept()
        qsock, _ = qtest_server.accept()
        bsock.settimeout(30)
        qsock.settimeout(30)
        bridge = bsock.makefile("rw", encoding="utf-8", newline="\n")
        q = Qtest(qsock)
        ids = iter(range(1, 1000))

        def send(kind, **fields):
            i = next(ids)
            bridge.write(json.dumps({"msg": kind, "id": i, **fields}) + "\n")
            bridge.flush()
            while True:
                reply = json.loads(bridge.readline())
                if reply.get("id") == i:
                    return reply

        hello = json.loads(bridge.readline())
        assert "rmt_in" in hello["features"], hello
        bridge.write(json.dumps({"msg": "hello", "version": 1}) + "\n")
        bridge.flush()

        # The receiver's line idles high and pulls low for a mark: inverted
        frame = [-p for p in nec(0x00, 0x45)]
        assert "error" in send("rmt_in", gpio=PIN, pulses=frame)  # not routed yet

        q.writel(FUNC_IN_SEL + 4 * RMT_SIG_IN0, PIN | 1 << 5 | 1 << 6)
        q.writel(SYS_CONF, 1 << 24)                        # APB, 80 MHz
        q.writel(CH2CONF0, 80 | 10000 << 8 | 1 << 23)       # 1 us, 10 ms idle, 1 block
        q.writel(RX_LIM, 24)
        q.writel(CH2CONF1, 1 << 1 | 1 << 3 | 1 << 13)      # reset, owner HW, wrap

        # Not receiving: the frame is lost
        assert "value" in send("rmt_in", gpio=PIN, pulses=frame)
        q.step(100_000_000)
        assert q.readl(INT_RAW) & (RX_END | RX_THR) == 0
        assert q.readl(CH2STATUS) & 0x1FF == BASE

        def receive():
            """The driver's rmt_receive and its interrupt: the symbols."""
            q.writel(CH2CONF1, 1 << 1 | 1 << 3 | 1 << 13)
            q.writel(CH2CONF1, 1 | 1 << 3 | 1 << 13)
            assert "value" in send("rmt_in", gpio=PIN, pulses=frame)
            words, mem_off, t = [], 0, 0
            while True:
                q.step(1_000_000)
                t += 1
                raw = q.readl(INT_RAW)
                if raw & RX_THR:
                    due = sum(abs(p) for p in frame[: 2 * (len(words) + 24)]) / 1e6
                    assert due <= t <= due + 1, f"the threshold came at {t} ms, not {due}"
                    words += [q.readl(RAM + 4 * (BASE + mem_off + i)) for i in range(24)]
                    mem_off = 24 - mem_off
                    q.writel(INT_CLR, RX_THR)
                if raw & RX_END:
                    offset = (q.readl(CH2STATUS) & 0x1FF) - BASE
                    want = offset - mem_off if offset >= mem_off else mem_off - offset
                    words += [q.readl(RAM + 4 * (BASE + mem_off + i)) for i in range(want)]
                    q.writel(INT_CLR, RX_END)
                    assert not q.readl(CH2CONF1) & 1, "RX_EN still on after the end"
                    return words, t
                assert t < 200, "no end"

        for _ in range(2):
            words, t = receive()
            assert len(words) == 34, len(words)
            halves = [(w >> s & 0x8000, w >> s & 0x7FFF) for w in words for s in (0, 16)]
            assert halves[0] == (0x8000, 9000) and halves[1] == (0, 4500), halves[:2]
            bits = 0
            for i in range(32):
                mark, space = halves[2 + 2 * i], halves[3 + 2 * i]
                assert mark == (0x8000, 560), (i, mark)
                bits |= (space[1] > 1000) << i
            assert bits == 0xBA45FF00, hex(bits)
            assert halves[66] == (0x8000, 560) and halves[67][1] == 0, halves[66:]
            length_ms = sum(abs(p) for p in frame) / 1e6
            assert length_ms <= t <= length_ms + 1, f"the end came at {t} ms, not {length_ms}"

        reply = send("rmt_in", gpio=7, pulses=frame)
        assert "GPIO7" in reply["error"], reply
        assert "error" in send("rmt_in", gpio=PIN, pulses=[100, 0])
        print("OK: RMT receive: routing, lost frames, ping-pong threshold, end, NEC symbols",
              flush=True)
    finally:
        proc.kill()


if __name__ == "__main__":
    main()
