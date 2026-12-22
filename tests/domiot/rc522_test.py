#!/usr/bin/env python3
"""domIOT: an RC522 RFID reader on SPI ("spi_dev"), without firmware.

QEMU runs the ESP32-S3 under qtest: this script plays the MFRC522 driver's
register reads and writes on GPSPI2 (full duplex from W0), with the reader's
chip select on GPIO5, while the domiot-bridge puts a card on it:

  - nothing answers while the chip select is high (0xFF);
  - VersionReg reads 0x92;
  - with no card, REQA times out (TimerIRq);
  - with a card: REQA gets ATQA 04 00, the anticollision its UID and BCC,
    SELECT its SAK 08 and a CRC that CalcCRC agrees with;
  - a card halted (HLTA) ignores REQA and answers WUPA.

Usage: rc522_test.py QEMU_XTENSA
"""

import json
import socket
import subprocess
import sys

GPIO = 0x60004000
SPI2 = 0x60024000
CMD, USER, MS_DLEN, W0 = 0x00, 0x10, 0x1C, 0x98
USR, USR_MOSI, USR_MISO, DOUTDIN = 1 << 24, 1 << 27, 1 << 28, 1 << 0
CS = 5

CommandReg, ComIrqReg, DivIrqReg, ErrorReg = 0x01, 0x04, 0x05, 0x06
FIFODataReg, FIFOLevelReg, ControlReg, BitFramingReg = 0x09, 0x0A, 0x0C, 0x0D
CRCResultRegH, CRCResultRegL, VersionReg = 0x21, 0x22, 0x37
IDLE, CALC_CRC, TRANSCEIVE = 0x0, 0x3, 0xC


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


def listen():
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(30)
    return server, server.getsockname()[1]


def crc_a(data):
    crc = 0x6363
    for byte in data:
        b = (byte ^ crc) & 0xFF
        b = (b ^ (b << 4)) & 0xFF
        crc = (crc >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4)
    return crc & 0xFFFF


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
        assert "spi_dev" in hello["features"], hello
        bridge.write(json.dumps({"msg": "hello", "version": 1}) + "\n")
        bridge.flush()
        assert "value" in send("spi_dev", type="rc522", cs=CS, uid="")

        q.writel(GPIO + 0x24, 1 << CS)       # ENABLE_W1TS: CS is an output
        q.writel(GPIO + 0x08, 1 << CS)       # high: not selected

        def xfer(data):
            q.writel(GPIO + 0x0C, 1 << CS)   # CS low
            q.writel(SPI2 + USER, USR_MOSI | USR_MISO | DOUTDIN)
            q.writel(SPI2 + MS_DLEN, len(data) * 8 - 1)
            padded = bytes(data) + bytes(-len(data) % 4)
            for i in range(0, len(padded), 4):
                q.writel(SPI2 + W0 + i, int.from_bytes(padded[i:i + 4], "little"))
            q.writel(SPI2 + CMD, USR)
            q.writel(GPIO + 0x08, 1 << CS)   # CS high
            words = b"".join(q.readl(SPI2 + W0 + i).to_bytes(4, "little")
                             for i in range(0, len(padded), 4))
            return words[:len(data)]

        def read(reg):
            return xfer([0x80 | reg << 1, 0])[1]

        def one(byte, miso=True):
            """A byte in its own transaction, CS staying low (ESPHome's SPI)."""
            q.writel(SPI2 + USER, USR_MOSI | (USR_MISO | DOUTDIN if miso else 0))
            q.writel(SPI2 + MS_DLEN, 7)
            q.writel(SPI2 + W0, byte)
            q.writel(SPI2 + CMD, USR)
            return q.readl(SPI2 + W0) & 0xFF

        def read_fifo_like_esphome(n):
            """ESPHome's rc522_spi: the address alone (write only), then the
            address again for each byte but the last, then 0."""
            address = 0x80 | FIFODataReg << 1
            q.writel(GPIO + 0x0C, 1 << CS)
            one(address, miso=False)
            values = [one(address) for _ in range(n - 1)] + [one(0)]
            q.writel(GPIO + 0x08, 1 << CS)
            return bytes(values)

        def write(reg, *values):
            xfer([reg << 1, *values])

        def transceive(data, bits=0):
            write(CommandReg, IDLE)
            write(ComIrqReg, 0x7F)
            write(FIFOLevelReg, 0x80)
            write(FIFODataReg, *data)
            write(CommandReg, TRANSCEIVE)
            write(BitFramingReg, 0x80 | bits)
            irq = read(ComIrqReg)
            if irq & 0x01:
                return None
            assert irq & 0x30, hex(irq)
            n = read(FIFOLevelReg)
            return bytes(read(FIFODataReg) for _ in range(n))

        # Not selected: the line idles high
        q.writel(SPI2 + USER, USR_MOSI | USR_MISO | DOUTDIN)
        q.writel(SPI2 + MS_DLEN, 15)
        q.writel(SPI2 + W0, 0x00EE)
        q.writel(SPI2 + CMD, USR)
        assert q.readl(SPI2 + W0) & 0xFFFF == 0xFFFF

        assert read(VersionReg) == 0x92
        assert transceive([0x26], bits=7) is None, "REQA answered with no card"

        assert "value" in send("spi_dev", type="rc522", cs=CS, uid="DEADBEEF")
        assert transceive([0x26], bits=7) == bytes([0x04, 0x00])
        uid = transceive([0x93, 0x20])
        assert uid == bytes.fromhex("deadbeef") + bytes([0xDE ^ 0xAD ^ 0xBE ^ 0xEF]), uid.hex()

        select = [0x93, 0x70, *uid]
        write(CommandReg, IDLE)
        write(DivIrqReg, 0x04)
        write(FIFOLevelReg, 0x80)
        write(FIFODataReg, *select)
        write(CommandReg, CALC_CRC)
        assert read(DivIrqReg) & 0x04
        crc = read(CRCResultRegL) | read(CRCResultRegH) << 8
        assert crc == crc_a(select), (hex(crc), hex(crc_a(select)))
        sak = transceive(select + [crc & 0xFF, crc >> 8])
        assert sak[0] == 0x08 and sak[1] | sak[2] << 8 == crc_a(sak[:1]), sak.hex()

        halt = [0x50, 0x00]
        c = crc_a(halt)
        assert transceive(halt + [c & 0xFF, c >> 8]) is None
        assert transceive([0x26], bits=7) is None, "a halted card answered REQA"
        assert transceive([0x52], bits=7) == bytes([0x04, 0x00]), "WUPA"

        # ESPHome's way: one byte a transaction, and the address alone write only
        write(CommandReg, IDLE)
        write(FIFOLevelReg, 0x80)
        write(FIFODataReg, 0x93, 0x20)
        write(CommandReg, TRANSCEIVE)
        write(BitFramingReg, 0x80)
        assert read(FIFOLevelReg) == 5
        got = read_fifo_like_esphome(5)
        assert got[:4] == bytes.fromhex("deadbeef"), got.hex()

        assert send("spi_dev", type="mfrc", cs=CS, uid="")["error"].startswith("spi_dev")
        print("OK: RC522 registers, REQA/anticollision/SELECT/HLTA/WUPA, CalcCRC", flush=True)
    finally:
        proc.kill()


if __name__ == "__main__":
    main()
