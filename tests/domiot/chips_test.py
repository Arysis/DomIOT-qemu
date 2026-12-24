#!/usr/bin/env python3
"""domIOT: the parts' peripherals work the same on the ESP32-C3, the ESP32-S3 and the
classic ESP32, without firmware.

QEMU runs each chip under qtest: this script writes the registers as ESP-IDF's drivers
do, at each chip's addresses, and checks what reaches the bridge, or comes from it:

  - LEDC: a channel's duty, frequency and pin ("pwm"); its clock reads back;
  - MCPWM on the S3 and the classic ESP32: the same, from its timers and generators;
  - ADC: the sample of a channel ("adc_in"), on both units;
  - a DHT ("wire_dev") on a pin, above GPIO31 where the chip has some: its 40 bits;
  - RMT: a transmission's symbols, tick and pins ("rmt"), with a refill in the middle,
    and an NEC frame received ("rmt_in");
  - I2C: a register device written then read ("i2c_dev") on each bus, at 0x48 too;
    an address without a device does not acknowledge;
  - SPI on the classic ESP32: what HSPI and VSPI send ("spi"), from the registers and
    from a DMA list, and an idle line that reads 0xFF.

Usage: chips_test.py QEMU CHIP... (esp32c3, esp32s3, esp32)
Extra QEMU arguments can be given in DOMIOT_QEMU_ARGS.
"""

import json
import os
import shlex
import socket
import struct
import subprocess
import sys

US = 1000

CHIPS = {
    "esp32c3": {
        "machine": "esp32c3-picsimlab",
        "gpio": 0x60004000, "in_sel": 0x154, "out_sel": 0x554, "sel_bits": 5, "pin": 4,
        "ledc": 0x60019000, "ledc_ch": 5, "ledc_ch_at": 0x64, "ledc_timer": 0xA0,
        "ledc_conf": 0xD0, "ledc_sig": 45, "ledc_div": 4,
        "rmt": 0x60016000, "rmt_ram": 0x400, "rmt_words": 48, "rmt_tx": 1, "rmt_rx": 0,
        "rmt_rx_block": 2, "rmt_out": 51, "rmt_in": 51, "rmt_int": 0x38, "rmt_txlim": 0x58,
        "rmt_txconf": 0x10, "rmt_rxconf": 0x18, "rmt_status": 0x30, "rmt_sys": 0x68,
        "rmt_rxsize": 23, "rmt_txthr": 8, "rmt_rxend": 2,
        "i2c": [0x60013000], "i2c_ops": (6, 1, 3, 2),
    },
    "esp32s3": {
        "machine": "esp32s3",
        "gpio": 0x60004000, "in_sel": 0x154, "out_sel": 0x554, "sel_bits": 6, "pin": 40,
        "ledc": 0x60019000, "ledc_ch": 7, "ledc_ch_at": 0x8C, "ledc_timer": 0xA0,
        "ledc_conf": 0xD0, "ledc_sig": 73, "ledc_div": 4,
        "rmt": 0x60016000, "rmt_ram": 0x800, "rmt_words": 48, "rmt_tx": 3, "rmt_rx": 1,
        "rmt_rx_block": 5, "rmt_out": 81, "rmt_in": 81, "rmt_int": 0x70, "rmt_txlim": 0xA0,
        "rmt_txconf": 0x20, "rmt_rxconf": 0x30, "rmt_status": 0x60, "rmt_sys": 0xC0,
        "rmt_rxsize": 24, "rmt_txthr": 8, "rmt_rxend": 16,
        "i2c": [0x60013000, 0x60027000], "i2c_ops": (6, 1, 3, 2),
        "mcpwm": [(0x6001E000, 160), (0x6002C000, 166)],
    },
    "esp32": {
        "machine": "esp32-picsimlab",
        "gpio": 0x3FF44000, "in_sel": 0x130, "out_sel": 0x530, "sel_bits": 6, "pin": 33,
        "ledc": 0x3FF59000, "ledc_ch": 9, "ledc_ch_at": 0xB4, "ledc_timer": 0x160,
        "ledc_conf": 0x190, "ledc_sig": 71, "ledc_div": 5,
        "rmt": 0x3FF56000, "rmt_ram": 0x800, "rmt_words": 64, "rmt_tx": 2, "rmt_rx": 6,
        "rmt_rx_block": 6, "rmt_out": 87, "rmt_in": 83, "rmt_int": 0xA0, "rmt_txlim": 0xD0,
        "i2c": [0x3FF53000, 0x3FF67000], "i2c_ops": (0, 1, 2, 3),
        "mcpwm": [(0x3FF5E000, 32), (0x3FF6C000, 108)],
    },
}


class Machine:
    """QEMU under qtest, and the bridge."""

    def __init__(self, qemu, chip):
        self.c = CHIPS[chip]
        servers = [self.listen(), self.listen()]
        ports = [s.getsockname()[1] for s in servers]
        self.proc = subprocess.Popen([
            qemu, "-M", self.c["machine"], "-accel", "qtest", "-display", "none",
            "-monitor", "none", "-serial", "null",
            "-qtest", f"tcp:127.0.0.1:{ports[1]}", "-qtest-log", "/dev/null",
            "-chardev", f"socket,id=domiot,host=127.0.0.1,port={ports[0]},nodelay=on",
            "-object", "domiot-bridge,id=bridge,chardev=domiot",
            *shlex.split(os.environ.get("DOMIOT_QEMU_ARGS", "")),
        ], stdin=subprocess.DEVNULL)
        try:
            socks = [s.accept()[0] for s in servers]
        except TimeoutError:
            self.proc.kill()
            raise AssertionError(f"{chip}: QEMU did not connect") from None
        for sock in socks:
            sock.settimeout(30)
        self.bridge = socks[0].makefile("rw", encoding="utf-8", newline="\n")
        self.qtest = socks[1].makefile("rw", encoding="ascii", newline="\n")
        self.events, self.ids = [], 0
        hello = json.loads(self.bridge.readline())
        assert hello["msg"] == "hello" and "all_chips" in hello["features"], hello
        self.bridge.write('{"msg": "hello", "version": 1}\n')
        # qtest's clock only moves while a timer is armed: the time gate, far away
        self.tell("run_until", t=10**15)

    @staticmethod
    def listen():
        server = socket.socket()
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        server.settimeout(30)
        return server

    def send(self, kind, **fields):
        """A message to the bridge and its reply; what came before goes to events."""
        self.ids += 1
        self.bridge.write(json.dumps({"msg": kind, "id": self.ids, **fields}) + "\n")
        self.bridge.flush()
        while True:
            msg = json.loads(self.bridge.readline())
            if msg.get("id") == self.ids:
                return msg
            self.events.append(msg)

    def tell(self, kind, **fields):
        reply = self.send(kind, **fields)
        assert "error" not in reply, reply

    def take(self, kind):
        """The events of a kind since the last call; the others are forgotten."""
        self.send("query", what="clock")
        found = [e for e in self.events if e["msg"] == kind]
        self.events = []
        return found

    def cmd(self, line):
        self.qtest.write(line + "\n")
        self.qtest.flush()
        while True:
            reply = self.qtest.readline().strip()
            if not reply.startswith("IRQ"):
                break
        assert reply.startswith("OK"), (line, reply)
        return reply[3:]

    def write(self, addr, value):
        self.cmd(f"writel 0x{addr:x} 0x{value & 0xFFFFFFFF:x}")

    def read(self, addr):
        return int(self.cmd(f"readl 0x{addr:x}"), 16)

    def step(self, ns):
        self.cmd(f"clock_step {ns}")


def ledc(m):
    c = m.c
    base, ch, at = c["ledc"], c["ledc_ch"], c["ledc_ch_at"]
    m.write(c["gpio"] + c["out_sel"] + 4 * c["pin"], c["ledc_sig"] + ch)
    m.write(base + c["ledc_conf"], 1)  # APB, 80 MHz
    assert m.read(base + c["ledc_conf"]) & 3 == 1
    divider = 80_000_000 * 256 // (5000 * 1024)
    m.write(base + c["ledc_timer"] + 8, 10 | divider << c["ledc_div"] | 1 << 25)  # timer 1
    m.write(base + at, 1 | 1 << 2)  # timer 1, output on
    m.write(base + at + 8, (1023 // 4) << 4)
    pwm = m.take("pwm")
    assert len(pwm) == 1, pwm
    want = {"channel": ch, "gpios": 1 << c["pin"], "freq": 5000}
    assert {k: pwm[0][k] for k in want} == want, pwm
    assert abs(pwm[0]["duty"] - 25) < 0.5, pwm
    m.write(c["gpio"] + c["out_sel"] + 4 * c["pin"], 0x100)


def mcpwm(m):
    """What the legacy driver writes for a servo at 50 Hz (ESP32Servo on the S3)."""
    c = m.c
    if "mcpwm" not in c:
        return  # the C3 has none
    for unit, (base, signal) in enumerate(c["mcpwm"]):
        m.write(c["gpio"] + c["out_sel"] + 4 * c["pin"], signal + 3)  # generator 1B
        m.write(base, 15)  # 160 MHz / 16
        m.write(base + 0x38, 0 | 1 << 2 | 2 << 4)  # each operator on its timer
        m.write(base + 0x14, 9 | 19999 << 8)  # 1 MHz, 20 ms
        m.write(base + 0x7C, 1500)  # comparator B
        m.write(base + 0x8C, 2 | 1 << 6)  # high at zero, low at B
        m.write(base + 0x18, 2 | 1 << 3)  # started, counting up
        m.write(base + 0x7C, 2000)
        pwm = m.take("pwm")
        want = {"channel": 16 + 6 * unit + 3, "gpios": 1 << c["pin"]}
        assert all({k: p[k] for k in want} == want for p in pwm), pwm
        assert [round(p["duty"], 3) for p in pwm[-2:]] == [7.5, 10], pwm
        assert abs(pwm[-1]["freq"] - 50) < 0.01, pwm
        m.write(base + 0x18, 2 | 3 << 3)  # up and down: low from B to B
        m.write(base + 0x8C, 1 << 6 | 2 << 18)
        pwm = m.take("pwm")
        assert abs(pwm[-1]["duty"] - 10) < 0.01 and abs(pwm[-1]["freq"] - 25) < 0.01, pwm
    m.write(c["gpio"] + c["out_sel"] + 4 * c["pin"], 0x100)


def adc(m):
    chip = m.c["machine"]
    m.tell("adc_in", channel=3, raw=2345)
    if chip.startswith("esp32c3"):
        m.write(0x60040020, 1 << 31 | 1 << 29 | 3 << 25)
        assert m.read(0x6004002C) & 0xFFF == 2345
        return
    if chip == "esp32-picsimlab":  # calibrated in the eFuse: 1100 mV
        assert m.read(0x3FF5A010) >> 8 & 0x1F == 0x10
    # SENS: a unit's register holds the pads, the start bit, "done" and the sample
    unit1, unit2, first2 = ((0x3FF48854, 0x3FF48894, 8) if chip == "esp32-picsimlab"
                            else (0x6000880C, 0x60008830, 10))
    m.tell("adc_in", channel=first2 + 7, raw=678)
    for reg, channel, raw in ((unit1, 3, 2345), (unit2, 7, 678), (unit1, 4, 0)):
        m.write(reg, 1 << 31 | 1 << 18 | 1 << (19 + channel))
        m.write(reg, m.read(reg) & ~(1 << 17))
        m.write(reg, m.read(reg) | 1 << 17)
        got = m.read(reg)
        assert got >> 16 & 1 and got & 0xFFFF == raw, (hex(reg), channel, hex(got))


def dht(m):
    gpio, pin = m.c["gpio"], m.c["pin"]
    high, bit = pin >= 32, 1 << pin % 32
    enable_set, enable_clear = (gpio + 0x30, gpio + 0x34) if high else (gpio + 0x24, gpio + 0x28)
    out_clear, level = (gpio + 0x18, gpio + 0x40) if high else (gpio + 0x0C, gpio + 0x3C)
    data = "028c00e573"
    m.tell("wire_dev", gpio=pin, type="dht", data=data)
    m.write(out_clear, bit)
    m.write(enable_set, bit)
    m.step(1000 * US)
    assert not m.read(level) & bit, "the start signal does not pull the line low"
    m.write(enable_clear, bit)
    levels = []
    for _ in range(1100):
        m.step(5 * US)
        levels.append(bool(m.read(level) & bit))
    runs = []  # the lengths of the high levels
    for before, now in zip([False, *levels], levels, strict=False):
        if now and not before:
            runs.append(0)
        if now:
            runs[-1] += 5
    bits = "".join("1" if r > 45 else "0" for r in runs[2:42])  # after the wait and the "ready"
    assert len(bits) == 40 and f"{int(bits, 2):010x}" == data, (bits, runs)


def rmt_regs(m):
    c = m.c
    base = c["rmt"]
    raw = base + c["rmt_int"]
    return base, raw, raw + 12


def rmt_tx(m):
    c, ch = m.c, m.c["rmt_tx"]
    base, raw, clear = rmt_regs(m)
    ram = base + c["rmt_ram"] + 4 * ch * c["rmt_words"]
    m.write(c["gpio"] + c["out_sel"] + 4 * c["pin"], c["rmt_out"] + ch)
    symbols = [0x8000 | (20 + i) | (40 + i) << 16 for i in range(c["rmt_words"] + 10)] + [0]
    half = c["rmt_words"] // 2
    m.write(base + c["rmt_txlim"] + 4 * ch, half)
    if c["machine"] == "esp32-picsimlab":
        conf1 = base + 0x24 + 8 * ch
        m.write(base + 0xF0, 3)  # RAM access, wrap
        m.write(base + 0x20 + 8 * ch, 8 | 1 << 24)  # 100 ns ticks, one block
        start, end_bit, thr_bit = 1 | 1 << 17, 1 << 3 * ch, 1 << 24 + ch
        reset = 1 << 3 | 1 << 17
    else:
        conf1 = base + c["rmt_txconf"] + 4 * ch
        m.write(base + c["rmt_sys"], 1 << 24)
        reset = 1 << 1 | 1 << 4 | 8 << 8 | 1 << 16
        start, end_bit, thr_bit = 1 | 1 << 4 | 8 << 8 | 1 << 16, 1 << ch, 1 << c["rmt_txthr"] + ch
    for i in range(c["rmt_words"]):
        m.write(ram + 4 * i, symbols[i])
    m.write(conf1, reset)
    m.write(conf1, start)
    sent, at = c["rmt_words"], 0
    for _ in range(100):
        m.step(100 * US)
        status = m.read(raw)
        if status & thr_bit:  # the driver's refill of the half that has gone out
            m.write(clear, thr_bit)
            for i in range(half):
                m.write(ram + 4 * (at + i), symbols[sent + i] if sent + i < len(symbols) else 0)
            sent, at = sent + half, half - at
        if status & end_bit:
            break
    else:
        raise AssertionError("the transmission does not end")
    m.write(clear, end_bit)
    if c["machine"] == "esp32-picsimlab":
        assert not m.read(conf1) & 1, "TX_START still set after the end"
    rmt = m.take("rmt")
    assert len(rmt) == 1, rmt
    assert rmt[0]["channel"] == ch and rmt[0]["gpios"] == 1 << c["pin"], rmt
    assert abs(rmt[0]["tick_ns"] - 100) < 0.01, rmt
    got = struct.unpack(f"<{len(rmt[0]['symbols']) // 8}I", bytes.fromhex(rmt[0]["symbols"]))
    assert list(got) == symbols, "not the symbols sent"
    m.write(c["gpio"] + c["out_sel"] + 4 * c["pin"], 0x100)


def rmt_rx(m):
    c, r = m.c, m.c["rmt_rx"]
    base, raw, clear = rmt_regs(m)
    block = c["rmt_rx_block"] * c["rmt_words"]
    invert, matrix = 1 << c["sel_bits"], 1 << c["sel_bits"] + 1
    m.write(c["gpio"] + c["in_sel"] + 4 * (c["rmt_in"] + r), c["pin"] | invert | matrix)
    if c["machine"] == "esp32-picsimlab":
        conf0, conf1 = base + 0x20 + 8 * r, base + 0x24 + 8 * r
        status, end_bit, size = base + 0x60 + 4 * r, 1 << 3 * r + 1, 24
        reset, enable = 1 << 2 | 1 << 5 | 1 << 17, 1 << 1 | 1 << 5 | 1 << 17
    else:
        conf0, conf1 = base + c["rmt_rxconf"] + 8 * r, base + c["rmt_rxconf"] + 4 + 8 * r
        status, end_bit, size = base + c["rmt_status"] + 4 * r, 1 << c["rmt_rxend"] + r, c["rmt_rxsize"]
        reset, enable = 1 << 1 | 1 << 3, 1 | 1 << 3
        m.write(base + c["rmt_sys"], 1 << 24)
    m.write(conf0, 80 | 12000 << 8 | 1 << size)  # 1 us ticks, 12 ms idle, one block
    m.write(conf1, reset)
    m.write(conf1, enable)
    frame = [-9000, 4500]
    for i in range(32):
        frame += [-560, 1690 if 0xBA45FF00 >> i & 1 else 560]
    frame.append(-560)
    m.tell("rmt_in", gpio=c["pin"], pulses=[p * US for p in frame])
    for _ in range(200):
        m.step(1000 * US)
        if m.read(raw) & end_bit:
            break
    else:
        raise AssertionError("no end of frame")
    m.write(clear, end_bit)
    assert (m.read(status) & 0x3FF) - block == 34, hex(m.read(status))
    words = [m.read(base + c["rmt_ram"] + 4 * (block + i)) for i in range(34)]
    halves = [(w >> s & 0x8000 != 0, w >> s & 0x7FFF) for w in words for s in (0, 16)]
    assert halves[:67] == [(p < 0, abs(p)) for p in frame], halves[:6]
    assert halves[67][1] == 0, halves[67]


def i2c(m):
    start, wr, rd, stop = m.c["i2c_ops"]

    def run(base, commands, data):
        m.write(base + 0x24, 0xFFFFFFFF)  # INT_CLR
        m.write(base + 0x18, 3 << 12)  # both FIFOs empty
        m.write(base + 0x18, 0)
        for byte in data:
            m.write(base + 0x1C, byte)
        for i, (op, length) in enumerate(commands):
            m.write(base + 0x58 + 4 * i, op << 11 | (op == wr) << 8 | length)
        m.write(base + 0x04, 1 << 4 | 1 << 5)
        return m.read(base + 0x20)  # INT_RAW

    for bus, base in enumerate(m.c["i2c"]):
        addr = 0x48  # an ADS1115's: no other device may answer there
        m.tell("i2c_dev", bus=bus, addr=addr, regs="00" * 16 + "abcdef",
               replies={"051234": "207788"})  # this write sets registers 0x20 and 0x21
        raw = run(base, [(start, 0), (wr, 2), (stop, 0)], [0x47 << 1, 0])
        assert raw & 1 << 10, f"bus {bus}: an absent device acknowledged"
        raw = run(base, [(start, 0), (wr, 4), (stop, 0)], [addr << 1, 0x05, 0x12, 0x34])
        assert raw & 1 << 7 and not raw & 1 << 10, (bus, hex(raw))
        for reg, want in ((0x05, [0x12, 0x34]), (0x10, [0xAB, 0xCD]), (0x20, [0x77, 0x88])):
            raw = run(base, [(start, 0), (wr, 2), (start, 0), (wr, 1), (rd, 2), (stop, 0)],
                      [addr << 1, reg, addr << 1 | 1])
            assert raw & 1 << 7 and not raw & 1 << 10, (bus, hex(raw))
            got = [m.read(base + 0x1C) & 0xFF for _ in range(2)]
            assert got == want, (bus, reg, got)


def spi(m):
    if m.c["machine"] != "esp32-picsimlab":
        return  # their GPSPI2 has its own tests
    for bus, base in ((2, 0x3FF64000), (3, 0x3FF65000)):
        def go(user, dlen, base=base):
            m.write(base + 0x1C, user)
            m.write(base + 0x28, dlen * 8 - 1)
            m.write(base + 0x2C, dlen * 8 - 1)
            m.write(base, 1 << 18)
            assert not m.read(base) & 1 << 18

        # full duplex, from the registers, as Arduino's SPI.transfer()
        m.write(base + 0x80, 0x04030201)
        m.write(base + 0x84, 0x05)
        go(1 << 27 | 1 << 28 | 1, 5)
        assert m.read(base + 0x80) == 0xFFFFFFFF, "an idle line reads 0xFF"
        # a command and an address first, half duplex
        m.write(base + 0x24, 7 << 28 | 0x9F)
        m.write(base + 0x20, 23 << 26)
        m.write(base + 0x04, 0x11223300)
        m.write(base + 0x80, 0x0000AA55)
        go(1 << 31 | 1 << 30 | 1 << 27, 2)
        # a DMA list of two buffers: their sizes are rounded up, their lengths count
        m.write(0x3FFB0000, 0x64636261)
        m.write(0x3FFB0004, 0x00000065)
        m.write(0x3FFB0008, 0x00006766)
        m.write(0x3FFB0100, 8 | 5 << 12 | 1 << 31)
        m.write(0x3FFB0104, 0x3FFB0000)
        m.write(0x3FFB0108, 0x3FFB0110)
        m.write(0x3FFB0110, 4 | 2 << 12 | 3 << 30)
        m.write(0x3FFB0114, 0x3FFB0008)
        m.write(0x3FFB0118, 0)
        m.write(base + 0x104, 1 << 29 | 0xB0100)
        go(1 << 27, 7)
        # then the registers again: the list was for one transaction
        m.write(base + 0x80, 0x77)
        go(1 << 27, 1)
        got = [(e["bus"], e["data"]) for e in m.take("spi")]
        assert got == [(bus, d) for d in ("0102030405", "9f11223355aa", "61626364656667", "77")], got


def main():
    for chip in sys.argv[2:]:
        m = Machine(sys.argv[1], chip)
        try:
            for check in (ledc, mcpwm, adc, dht, rmt_tx, rmt_rx, i2c, spi):
                try:
                    check(m)
                except AssertionError as e:
                    raise AssertionError(f"{chip}, {check.__name__}: {e}") from None
            print(f"OK: {chip}: LEDC, MCPWM, ADC, single-wire, RMT both ways, I2C, SPI", flush=True)
        finally:
            m.proc.kill()


if __name__ == "__main__":
    main()
