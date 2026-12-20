#!/usr/bin/env python3
"""domIOT: a device on a UART answered from a table ("uart_dev"), without firmware.

QEMU runs the ESP32-S3 under qtest: this script writes UART1's TX FIFO as a
firmware would, steps the virtual clock and reads the RX FIFO:

  - a Modbus request gets its reply delay_us after its last byte;
  - the longest request the bytes sent end with wins (a Nextion's "connect"
    over its generic acknowledgement), and bytes before it do not matter;
  - an unknown request gets nothing;
  - a stream (a GPS's sentences) comes every period_ms, as fast as the RX FIFO
    takes it, longer than the FIFO;
  - a new uart_dev replaces the device; UART 3 does not exist.

Usage: uart_dev_test.py QEMU_XTENSA
"""

import json
import socket
import subprocess
import sys

UART1 = 0x60010000
FIFO, STATUS = 0x00, 0x1C
MS = 10**6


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


def main():
    bridge_server, bridge_port = listen()
    qtest_server, qtest_port = listen()
    proc = subprocess.Popen([
        sys.argv[1], "-M", "esp32s3", "-accel", "qtest", "-display", "none", "-monitor", "none",
        "-serial", "null", "-qtest", f"tcp:127.0.0.1:{qtest_port}", "-qtest-log", "/dev/null",
        "-chardev", f"socket,id=domiot,host=127.0.0.1,port={bridge_port},nodelay=on",
        "-object", "domiot-bridge,id=bridge,chardev=domiot",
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
                msg = json.loads(bridge.readline())
                if msg.get("msg") == "reply" and msg.get("id") == i:
                    return msg

        hello = json.loads(bridge.readline())
        assert "uart_dev" in hello["features"], hello
        bridge.write(json.dumps({"msg": "hello", "version": 1}) + "\n")
        bridge.flush()

        def tx(data):
            for b in data:
                q.writel(UART1 + FIFO, b)

        def rx():
            n = q.readl(UART1 + STATUS) & 0x3FF
            return bytes(q.readl(UART1 + FIFO) & 0xFF for _ in range(n))

        modbus = "010400000000a7c9fe"  # not a real CRC: the table's key is what counts
        reply = "0104" + "02" + "08fc"
        assert "value" in send("uart_dev", uart=1, delay_us=2000,
                               replies={modbus: reply, "ffffff": "01ffffff",
                                        "636f6e6e656374ffffff": "636f6d6f6bffffff"})
        tx(bytes.fromhex("55aa" + modbus))         # noise first, then the request
        q.step(1 * MS)
        assert rx() == b"", "replied before delay_us"
        q.step(2 * MS)
        assert rx() == bytes.fromhex(reply)

        tx(b"connect\xff\xff\xff")                 # the longest key wins
        q.step(3 * MS)
        assert rx() == b"comok\xff\xff\xff"
        tx(b"page 0\xff\xff\xff")
        q.step(3 * MS)
        assert rx() == b"\x01\xff\xff\xff"
        tx(b"unknown")
        q.step(5 * MS)
        assert rx() == b""

        # A stream longer than the FIFO, every 100 ms
        sentence = b"$GPGGA,120000.00,4500.000,N,00030.000,E,1,08,1.0,50.0,M,0.0,M,,*47\r\n"
        stream = sentence * 3
        assert "value" in send("uart_dev", uart=1, stream=stream.hex(), period_ms=100)
        got = b""
        for _ in range(40):
            q.step(1 * MS)
            got += rx()
        assert got == stream, got
        q.step(100 * MS)
        got = b""
        for _ in range(40):
            q.step(1 * MS)
            got += rx()
        assert got == stream, "the stream did not come again"

        # The new device has no replies: the request gets nothing
        tx(bytes.fromhex(modbus))
        q.step(3 * MS)
        assert rx() == b""

        assert send("uart_dev", uart=3, replies={})["error"] == "this machine has no UART 3"
        print("OK: uart_dev replies, longest key, stream, replace", flush=True)
    finally:
        proc.kill()


if __name__ == "__main__":
    main()
