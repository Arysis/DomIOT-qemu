#!/usr/bin/env python3
"""domIOT: the ESP32-S3's GPIO interrupts and GPSPI2, without firmware.

QEMU runs under qtest: this script plays ESP-IDF's GPIO driver on the S3's own
register map (soc/gpio_reg.h of ESP-IDF 5.5) while the domiot-bridge moves the
pins, as a button would:

  - GPIO_PINn at 0x74, the matrix at 0x154 (in) and 0x554 (out) keep what is
    written;
  - a falling edge on GPIO4, its interrupt enabled for the CPU (bit 13), sets
    GPIO_PCPU_INT and GPIO_STATUS and raises the GPIO interrupt source; writing
    GPIO_STATUS_W1TC lowers it;
  - a low-level interrupt stays while its pin is held low;
  - a rising edge on GPIO38 sets GPIO_PCPU_INT1;
  - after a reset, the PLL runs at 480 MHz as on the chip (PLL_FREQ_SEL is 1), and its
    calibration is over: ESP-IDF aborts on 240 MHz out of a PLL at 320 MHz;
  - GPSPI2 (a screen's bus): a command byte and data from W0, then data from
    the GDMA channel tied to SPI2, come out as "spi" messages on bus 2, with
    TRANS_DONE; LSB first is bit 25 of CTRL on the S3.

Usage: s3_gpio_test.py QEMU_XTENSA
"""

import json
import socket
import struct
import subprocess
import sys

GPIO = 0x60004000
STATUS, STATUS_W1TC, STATUS1, STATUS1_W1TC = 0x44, 0x4C, 0x50, 0x58
PCPU_INT, PCPU_INT1 = 0x5C, 0x68
FALLING, RISING, LOW = 2, 1, 4
INT_ENA = 1 << 13

CPU_PER_CONF, PLL_480 = 0x600C0010, 1 << 2
ANA_CONF0, BBPLL_CAL_DONE = 0x6000E040, 1 << 24

SPI2 = 0x60024000
CMD, ADDR, CTRL, USER, USER1, USER2, MS_DLEN = 0x00, 0x04, 0x08, 0x10, 0x14, 0x18, 0x1C
DMA_CONF, DMA_INT_ENA, DMA_INT_RAW, W0 = 0x30, 0x34, 0x3C, 0x98
USR, USR_COMMAND, USR_MOSI, DMA_TX_ENA, TRANS_DONE = 1 << 24, 1 << 31, 1 << 27, 1 << 28, 1 << 12
GDMA, OUT, LINK, PERI_SEL, OUT_LINK_START = 0x6003F000, 0x060, 0x20, 0x48, 1 << 21
DESC, BUF = 0x3FC90000, 0x3FC91000


def pin(n):
    return GPIO + 0x74 + 4 * n


class Qtest:
    def __init__(self, sock):
        self.f = sock.makefile("rw", encoding="ascii", newline="\n")
        self.irq = None

    def cmd(self, line):
        self.f.write(line + "\n")
        self.f.flush()
        while True:
            reply = self.f.readline().strip()
            if not reply.startswith("IRQ"):
                break
            self.irq = reply.split()[1] == "raise"
        assert reply.startswith("OK"), (line, reply)
        return reply[3:]

    def writel(self, addr, value):
        self.cmd(f"writel 0x{addr:x} 0x{value:x}")

    def readl(self, addr):
        return int(self.cmd(f"readl 0x{addr:x}"), 16)

    def write(self, addr, data):
        self.cmd(f"write 0x{addr:x} {len(data)} 0x{data.hex()}")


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

        def level(gpio, value):
            i = next(ids)
            bridge.write(json.dumps({"msg": "pin_in", "id": i, "gpio": gpio, "level": value}) + "\n")
            bridge.flush()
            while True:
                msg = json.loads(bridge.readline())
                if msg.get("msg") == "reply":
                    assert msg["id"] == i, msg
                    return
            # other messages (pins seen) are skipped

        hello = json.loads(bridge.readline())
        assert hello["machine"] == "esp32s3", hello
        bridge.write(json.dumps({"msg": "hello", "version": 1}) + "\n")
        bridge.flush()
        q.cmd("irq_intercept_out /machine/gpio sysbus-irq")

        # Registers where ESP-IDF writes them
        q.writel(GPIO + 0x154 + 4 * 10, 0x84)          # FUNC10_IN_SEL_CFG
        q.writel(GPIO + 0x554 + 4 * 48, 0x100)         # FUNC48_OUT_SEL_CFG
        assert q.readl(GPIO + 0x154 + 4 * 10) == 0x84
        assert q.readl(GPIO + 0x554 + 4 * 48) == 0x100

        # Falling edge on GPIO4 (a button to ground with a pull-up)
        level(4, 1)
        q.writel(pin(4), FALLING << 7 | INT_ENA)
        assert q.readl(pin(4)) == FALLING << 7 | INT_ENA
        assert q.readl(GPIO + PCPU_INT) == 0
        level(4, 0)
        assert q.readl(GPIO + PCPU_INT) == 1 << 4, hex(q.readl(GPIO + PCPU_INT))
        assert q.readl(GPIO + STATUS) & (1 << 4)
        assert q.irq is True, "the GPIO interrupt source was not raised"
        q.writel(GPIO + STATUS_W1TC, 1 << 4)
        assert q.readl(GPIO + PCPU_INT) == 0
        assert q.irq is False, "the GPIO interrupt source stayed up"
        level(4, 1)
        assert q.readl(GPIO + PCPU_INT) == 0, "a rising edge on a falling-edge pin"

        # A low level stays while the pin is held low
        level(5, 1)
        q.writel(pin(5), LOW << 7 | INT_ENA)
        level(5, 0)
        q.writel(GPIO + STATUS_W1TC, 1 << 5)
        assert q.readl(GPIO + PCPU_INT) == 1 << 5
        assert q.irq is True
        level(5, 1)
        q.writel(GPIO + STATUS_W1TC, 1 << 5)
        assert q.readl(GPIO + PCPU_INT) == 0
        assert q.irq is False

        # GPIO38: the second bank
        level(38, 0)
        q.writel(pin(38), RISING << 7 | INT_ENA)
        level(38, 1)
        assert q.readl(GPIO + PCPU_INT1) == 1 << 6, hex(q.readl(GPIO + PCPU_INT1))
        assert q.readl(GPIO + STATUS1) & (1 << 6)
        q.writel(GPIO + STATUS1_W1TC, 1 << 6)
        assert q.readl(GPIO + PCPU_INT1) == 0

        # Not enabled for the CPU: no interrupt
        level(6, 1)
        q.writel(pin(6), FALLING << 7)
        level(6, 0)
        assert q.readl(GPIO + PCPU_INT) == 0
        def spi_message():
            while True:
                msg = json.loads(bridge.readline())
                if msg.get("msg") == "spi":
                    return msg

        # Output pins go to the bridge (a screen's CS and D/C), GPIO47 too
        def pin_message():
            while True:
                msg = json.loads(bridge.readline())
                if msg.get("msg") == "pin":
                    return msg["gpio"], msg["level"]

        q.writel(GPIO + 0x24, 1 << 5)            # ENABLE_W1TS: GPIO5 is an output, low
        assert pin_message() == (5, 0)
        q.writel(GPIO + 0x08, 1 << 5)            # OUT_W1TS: high
        assert pin_message() == (5, 1)
        q.writel(GPIO + 0x0C, 1 << 5)            # OUT_W1TC: low, the screen is selected
        assert pin_message() == (5, 0)
        q.writel(GPIO + 0x14, 1 << 15)           # OUT1_W1TS: GPIO47 high
        q.writel(GPIO + 0x30, 1 << 15)           # ENABLE1_W1TS: then an output
        assert pin_message() == (47, 1)

        assert q.readl(CPU_PER_CONF) == PLL_480, "the PLL is not at 480 MHz"
        assert q.readl(ANA_CONF0) & BBPLL_CAL_DONE

        # GPSPI2 from W0: command 0x2C (a screen's "write memory") and 4 bytes
        assert q.readl(SPI2 + 0xF0) != 0, "no GPSPI2 at 0x60024000"
        q.writel(SPI2 + DMA_INT_ENA, TRANS_DONE)
        q.writel(SPI2 + USER, USR_COMMAND | USR_MOSI)
        q.writel(SPI2 + USER2, 7 << 28 | 0x2C)
        q.writel(SPI2 + MS_DLEN, 4 * 8 - 1)
        q.writel(SPI2 + W0, 0x44332211)
        q.writel(SPI2 + CMD, USR)
        msg = spi_message()
        assert msg["bus"] == 2 and msg["data"] == "2c11223344", msg
        assert q.readl(SPI2 + CMD) & USR == 0
        assert q.readl(SPI2 + DMA_INT_RAW) & TRANS_DONE

        # LSB first (CTRL bit 25 on the S3)
        q.writel(SPI2 + USER, USR_MOSI)
        q.writel(SPI2 + CTRL, 1 << 25)
        q.writel(SPI2 + MS_DLEN, 7)
        q.writel(SPI2 + W0, 0x01)
        q.writel(SPI2 + CMD, USR)
        assert spi_message()["data"] == "80"
        q.writel(SPI2 + CTRL, 0)

        # From the GDMA: 300 bytes of a picture, out channel 0 tied to SPI2
        picture = bytes(i & 0xFF for i in range(300))
        q.write(BUF, picture)
        q.write(DESC, struct.pack("<III", 300 | 300 << 12 | 1 << 30 | 1 << 31, BUF, 0))
        q.writel(GDMA + OUT + PERI_SEL, 0)
        q.writel(GDMA + OUT + LINK, (DESC & 0xFFFFF) | OUT_LINK_START)
        q.writel(SPI2 + DMA_CONF, DMA_TX_ENA)
        q.writel(SPI2 + MS_DLEN, 300 * 8 - 1)
        q.writel(SPI2 + CMD, USR)
        assert spi_message()["data"] == picture.hex()
        print("s3 gpio and spi: OK")
    finally:
        proc.kill()
        proc.wait()


if __name__ == "__main__":
    main()
