#!/usr/bin/env python3
"""domIOT: the parts that answer the pins at once ("logic_dev") and the microSD card
("spi_dev" of type "sd"), without firmware.

QEMU runs the ESP32-S3 under qtest: this script moves its GPIOs and steps the virtual
clock as a program does, while the domiot-bridge describes the parts:

  - an HC-SR04's echo lasts what was asked, or 38 ms with nothing in front of it;
  - an HX711 gives its 24 bits on the clock, then the next ones 100 ms later;
  - a pressed key joins its row to its column, and no other;
  - a TM1637 acknowledges its bytes and tells its digits;
  - pulses come at the frequency asked, and stop;
  - a microSD card starts, reads and writes sectors of its image.

Usage: logic_test.py QEMU_XTENSA
"""

import json
import os
import subprocess
import sys
import tempfile

from rc522_test import (CMD, DOUTDIN, GPIO, MS_DLEN, SPI2, USER, USR, USR_MISO, USR_MOSI, W0,
                        Qtest, listen)

US, MS = 1000, 1000000
SET, CLEAR, ENABLE, DISABLE, IN = 0x08, 0x0C, 0x24, 0x28, 0x3C
CS = 10


def main():
    bridge_server, bridge_port = listen()
    qtest_server, qtest_port = listen()
    proc = subprocess.Popen([
        sys.argv[1], "-M", "esp32s3", "-accel", "qtest", "-display", "none", "-monitor", "none",
        "-serial", "null", "-qtest", f"tcp:127.0.0.1:{qtest_port}", "-qtest-log", "/dev/null",
        "-chardev", f"socket,id=domiot,host=127.0.0.1,port={bridge_port},nodelay=on",
        "-object", "domiot-bridge,id=bridge,chardev=domiot",
    ], stdin=subprocess.DEVNULL)
    image = tempfile.NamedTemporaryFile(delete=False)
    try:
        bsock, _ = bridge_server.accept()
        qsock, _ = qtest_server.accept()
        bsock.settimeout(30)
        qsock.settimeout(30)
        bridge = bsock.makefile("rw", encoding="utf-8", newline="\n")
        q = Qtest(qsock)
        ids = iter(range(1, 1000))
        told = []

        def send(kind, **fields):
            i = next(ids)
            bridge.write(json.dumps({"msg": kind, "id": i, **fields}) + "\n")
            bridge.flush()
            while True:
                msg = json.loads(bridge.readline())
                if msg.get("msg") == "reply" and msg.get("id") == i:
                    return msg
                told.append(msg)

        def part(**fields):
            reply = send("logic_dev", **fields)
            assert "error" not in reply, reply

        def drive(pin, level):
            q.writel(GPIO + (SET if level else CLEAR), 1 << pin)
            q.writel(GPIO + ENABLE, 1 << pin)

        def free(pin):
            q.writel(GPIO + DISABLE, 1 << pin)

        def read(pin):
            return q.readl(GPIO + IN) >> pin & 1

        def step(ns):
            return int(q.cmd(f"clock_step {ns}"))

        def wait(pin, level, most):
            for n in range(most // (10 * US)):
                if read(pin) == level:
                    return n * 10 * US
                step(10 * US)
            raise AssertionError(f"GPIO{pin} never went to {level}")

        hello = json.loads(bridge.readline())
        assert {"logic", "sd"} <= set(hello["features"]), hello
        send("hello", version=1)
        # qtest's clock only moves while a timer is armed: the time gate, far away
        send("run_until", t=10**15)

        # An application that sets the CPU's clock waits for the PLL's calibration
        assert q.readl(0x6000E040) >> 24 & 1

        part(type="hcsr04", trig=1, echo=2, echo_ns=3 * MS)
        for asked in (3 * MS, 0):
            part(type="hcsr04", trig=1, echo=2, echo_ns=asked)
            assert read(2) == 0
            drive(1, 1)
            step(10 * US)
            drive(1, 0)
            wait(2, 1, 1 * MS)
            lasted = wait(2, 0, 40 * MS)
            assert abs(lasted - (asked or 38 * MS)) <= 20 * US, lasted

        for value in (84213, -5):
            part(type="hx711", sck=3, dout=4, value=value)
            drive(3, 0)
            wait(4, 0, 500 * MS)
            bits = 0
            for n in range(25):
                drive(3, 1)
                step(US)
                bits = bits << 1 | read(4)
                drive(3, 0)
                step(US)
            assert bits == ((value & 0xFFFFFF) << 1 | 1), bin(bits)

        rows, cols = (5, 6), (7, 8)
        for pressed in (None, (0, 1), (1, 0)):
            keys = "" if pressed is None else "%x%x" % pressed
            part(type="keypad", rows=bytes(rows).hex(), cols=bytes(cols).hex(), pressed=keys)
            for c, col in enumerate(cols):
                drive(col, 0)
                got = [read(row) for row in rows]
                assert got == [int((r, c) != pressed) for r in range(2)], (pressed, c, got)
                free(col)

        clk, dio = 11, 12
        part(type="tm1637", clk=clk, dio=dio)

        def line(pin, level):            # open drain, as Arduino's libraries do
            (free if level else lambda p: drive(p, 0))(pin)
            step(5 * US)

        def write(*data):
            line(dio, 0)
            for byte in data:
                for i in range(8):
                    line(clk, 0)
                    line(dio, byte >> i & 1)
                    line(clk, 1)
                line(clk, 0)
                line(dio, 1)
                line(clk, 1)
                assert read(dio) == 0, "no acknowledgment"
                line(clk, 0)
            line(dio, 0)
            line(clk, 1)
            line(dio, 1)

        write(0x40)
        write(0xC0, 0x06, 0xDB, 0x4F, 0x66)
        write(0x8C)
        send("query", what="clock")
        shown = [m for m in told if m["msg"] == "logic"][-1]
        assert (shown["digits"], shown["control"]) == ("06db4f660000", 12), shown
        assert not any(m["msg"] == "pin" for m in told), "edges that domIOT has no use for"

        part(type="pulses", gpio=13, mhz=100 * 1000)
        wait(13, 1, 20 * MS)
        assert abs(wait(13, 0, 20 * MS) - 5 * MS) <= 20 * US
        part(type="pulses", gpio=13, mhz=0)
        step(50 * MS)
        assert read(13) == 0
        assert "error" in send("logic_dev", type="laser")

        with image:
            image.truncate(4 << 20)
            image.seek(3 * 512)
            image.write(bytes(range(256)) * 2)
        assert "error" not in send("spi_dev", type="sd", cs=CS, path=image.name)
        drive(CS, 1)

        def spi(data):
            q.writel(SPI2 + USER, USR_MOSI | USR_MISO | DOUTDIN)
            answer = b""
            for at in range(0, len(data), 64):
                chunk = data[at:at + 64]
                q.writel(SPI2 + MS_DLEN, len(chunk) * 8 - 1)
                padded = chunk + bytes(-len(chunk) % 4)
                for i in range(0, len(padded), 4):
                    q.writel(SPI2 + W0 + i, int.from_bytes(padded[i:i + 4], "little"))
                q.writel(SPI2 + CMD, USR)
                got = b"".join(q.readl(SPI2 + W0 + i).to_bytes(4, "little")
                               for i in range(0, len(padded), 4))
                answer += got[:len(chunk)]
            return answer

        def command(n, arg=0, more=0):
            got = spi(bytes([0x40 | n]) + arg.to_bytes(4, "big") + b"\x95" + b"\xff" * (2 + more))
            return got[7:]

        q.writel(GPIO + CLEAR, 1 << CS)
        assert command(0)[0] == 1
        assert command(8, 0x1AA, 4) == b"\x01\x00\x00\x01\xaa"
        for _ in range(4):
            command(55)
            ready = command(41, 0x40000000)[0]
        assert ready == 0 and command(58, 0, 4)[1] == 0xC0
        block = command(17, 3, 520)
        start = block.index(0xFE) + 1
        assert block[start:start + 512] == bytes(range(256)) * 2
        assert command(24, 5)[0] == 0
        reply = spi(b"\xff\xfe" + b"domIOT!!" * 64 + b"\xff\xff" + b"\xff" * 4)
        assert reply[-4] & 0x1F == 5, reply[-4:]
        with open(image.name, "rb") as f:
            f.seek(5 * 512)
            assert f.read(512) == b"domIOT!!" * 64
        assert command(17, 1 << 20)[0] != 0, "a sector past the end"
        print("OK: HC-SR04, HX711, keypad, TM1637, pulses, microSD card", flush=True)
    finally:
        proc.kill()
        proc.wait()
        os.unlink(image.name)


if __name__ == "__main__":
    main()
