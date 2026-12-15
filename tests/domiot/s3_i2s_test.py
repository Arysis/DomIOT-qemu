#!/usr/bin/env python3
"""domIOT: the ESP32-S3's I2S on the GDMA and the domiot-bridge, without firmware.

QEMU runs under qtest: this script plays the firmware's driver (ESP-IDF's i2s_std
on circular GDMA links, every descriptor an EOF) by writing the registers and the
memory itself, and moves the virtual clock.

  - TX: 16 kHz, 16-bit mono. What the descriptors hold comes out as "i2s"
    messages (0.1 s each, rate/bits/channels from the registers), the GDMA
    raises OUT_EOF and points SUC_EOF_DESC at the last descriptor sent;
  - RX: samples queued with "i2s_in" at 8 kHz fill the IN descriptors at 16 kHz
    (each sample twice), then silence; each descriptor is marked done (length,
    suc_eof, owner back to the CPU) with IN_SUC_EOF raised.

Usage: s3_i2s_test.py QEMU_XTENSA
"""

import json
import socket
import struct
import subprocess
import sys

MS = 10**6

GDMA = 0x6003F000
IN, OUT = 0x000, 0x060
CONF1, INT_RAW, INT_ENA, LINK, SUC_EOF_DESC, PERI_SEL = 0x04, 0x08, 0x10, 0x20, 0x28, 0x48
IN_LINK_START, OUT_LINK_START = 1 << 22, 1 << 21
I2S = 0x6000F000
RX_CONF, TX_CONF, RX_CONF1, TX_CONF1 = 0x20, 0x24, 0x28, 0x2C
RX_CLKM, TX_CLKM, RX_TDM, TX_TDM = 0x30, 0x34, 0x50, 0x54
START, UPDATE = 1 << 2, 1 << 8

DESC = 0x3FC90000          # descriptors, 12 bytes each
BUF = 0x3FC91000           # buffers, 0x400 apart
SIZE = 640                 # 20 ms of 16 kHz, 16-bit mono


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

    def write(self, addr, data):
        self.cmd(f"write 0x{addr:x} {len(data)} 0x{data.hex()}")

    def read(self, addr, size):
        return bytes.fromhex(self.cmd(f"read 0x{addr:x} {size}")[2:])

    def step(self, ns):
        self.cmd(f"clock_step {ns}")


def listen():
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(30)
    return server, server.getsockname()[1]


def descriptor(size, length, buf, nxt, eof=True, owner=True):
    word = size | length << 12 | int(eof) << 30 | int(owner) << 31
    return struct.pack("<III", word, buf, nxt)


def i2s_16k_mono(q, conf1, clkm, tdm):
    q.writel(I2S + clkm, 2 << 27 | 1 << 26 | 39)            # PLL 160 MHz / 39
    q.writel(I2S + conf1, 15 << 24 | 15 << 13 | 7 << 7)     # 16-bit slots and data, BCK / 8
    q.writel(I2S + tdm, 1 << 16 | 1)                        # 2 slots, slot 0 in the DMA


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

        def send(kind, **fields):
            bridge.write(json.dumps({"msg": kind, **fields}) + "\n")
            bridge.flush()

        hello = json.loads(bridge.readline())
        assert hello["machine"] == "esp32s3" and "i2s" in hello["features"], hello
        send("hello", version=1)
        assert q.readl(I2S + 0x80) == 0x2009070

        # --- TX: three circular descriptors of a ramp, 0.1 s of play ---------
        chunks = []
        for i in range(3):
            samples = [(i * 1000 + k) & 0x7FFF for k in range(SIZE // 2)]
            chunks.append(struct.pack(f"<{len(samples)}h", *samples))
            q.write(BUF + i * 0x400, chunks[i])
            q.write(DESC + i * 12, descriptor(SIZE, SIZE, BUF + i * 0x400, DESC + (i + 1) % 3 * 12))
        q.writel(GDMA + OUT + PERI_SEL, 3)                       # I2S0
        q.writel(GDMA + OUT + INT_ENA, 0x2)                      # OUT_EOF
        q.writel(GDMA + OUT + LINK, OUT_LINK_START | (DESC & 0xFFFFF))
        i2s_16k_mono(q, TX_CONF1, TX_CLKM, TX_TDM)
        q.writel(I2S + TX_CONF, UPDATE)
        assert q.readl(I2S + TX_CONF) & UPDATE == 0, "UPDATE must clear"
        q.writel(I2S + TX_CONF, START)
        q.step(101 * MS)
        msg = json.loads(bridge.readline())
        assert msg["msg"] == "i2s" and msg["port"] == 0, msg
        assert (msg["rate"], msg["bits"], msg["channels"]) == (16000, 16, 1), msg
        expected = b"".join(chunks[i % 3] for i in range(5))
        assert bytes.fromhex(msg["data"]) == expected, "TX bytes differ"
        assert 0 <= msg["t"] < 2 * MS, msg["t"]
        assert q.readl(GDMA + OUT + INT_RAW) & 0x3 == 0x3, "OUT_DONE and OUT_EOF"
        assert q.readl(GDMA + OUT + SUC_EOF_DESC) == DESC + 24, hex(q.readl(GDMA + OUT + SUC_EOF_DESC))
        q.writel(I2S + TX_CONF, 0)                               # stop: the rest is flushed
        msg = json.loads(bridge.readline())
        assert msg["msg"] == "i2s" and len(bytes.fromhex(msg["data"])) == SIZE, msg

        # --- RX: 8 kHz samples, read at 16 kHz -------------------------------
        said = list(range(1, 161)) # 160 samples at 8 kHz = 320 at 16 kHz = 1 descriptor
        send("i2s_in", id=1, port=0, rate=8000, data=struct.pack(f"<{len(said)}h", *said).hex())
        assert json.loads(bridge.readline()) == {"msg": "reply", "id": 1, "value": None}
        for i in range(2):
            q.write(DESC + 0x100 + i * 12, descriptor(SIZE, 0, BUF + 0x2000 + i * 0x400,
                                                      DESC + 0x100 + (1 - i) * 12, eof=False))
        q.writel(GDMA + 0xC0 + IN + PERI_SEL, 3)                 # channel 1, I2S0
        q.writel(GDMA + 0xC0 + IN + LINK, IN_LINK_START | ((DESC + 0x100) & 0xFFFFF))
        i2s_16k_mono(q, RX_CONF1, RX_CLKM, RX_TDM)
        q.writel(I2S + RX_CONF, START)
        q.step(21 * MS)
        word, _, _ = struct.unpack("<III", q.read(DESC + 0x100, 12))
        assert (word >> 12) & 0xFFF == SIZE and word >> 30 & 1 and not word >> 31, hex(word)
        got = struct.unpack(f"<{SIZE // 2}h", q.read(BUF + 0x2000, SIZE))
        assert list(got) == [s for s in said for _ in range(2)], got[:8]
        got = struct.unpack(f"<{SIZE // 2}h", q.read(BUF + 0x2400, SIZE))
        assert not any(got), "silence once the queue is empty"
        assert q.readl(GDMA + 0xC0 + IN + INT_RAW) & 0x3 == 0x3, "IN_DONE and IN_SUC_EOF"
        assert q.readl(GDMA + 0xC0 + IN + SUC_EOF_DESC) == DESC + 0x100 + 12
        print("s3_i2s_test: OK")
    finally:
        proc.kill()
        proc.wait()


if __name__ == "__main__":
    main()
