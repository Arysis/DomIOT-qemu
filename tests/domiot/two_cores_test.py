#!/usr/bin/env python3
"""domIOT: a line that one core bit-bangs keeps its timing while the other core works.

QEMU runs the two cores in turns under -icount, and the clock advances during both
turns. This script puts a loop that pulses a DS18B20's line on core 1, with core 0
in a busy loop, and reads the longest time between two pulses: a 1-Wire slot
bears a few microseconds, not a turn of hundreds of them. The cycle counter also has to
run at the frequency that core 0 sets on the ESP32-S3.

Usage: two_cores_test.py QEMU CHIP... (esp32s3, esp32)
Extra QEMU arguments can be given in DOMIOT_QEMU_ARGS.
"""

import json
import os
import shlex
import socket
import struct
import subprocess
import sys
import tempfile
import time

PIN = 4
RUN_MS = 20
MAX_GAP_US = 5

# The word before the code is the address of: the GPIO registers, the pin's bit, the
# longest gap (cycles), the pulses
#         l32r a1, .-4
#         l32i a2, a1, 0;   l32i a3, a1, 4;   movi a5, 0;   movi a9, 0;   movi a10, 100
#         rsr.ccount a6
#   loop: s32i a3, a2, 0x24          the pin drives 0
#         s32i a3, a2, 0x28          and lets go
#         rsr.ccount a7;  sub a8, a7, a6;  mov.n a6, a7;  addi a9, a9, 1
#         bne a9, a10, 2f;  movi a5, 0       the first 100 do not count
#   2:    bgeu a5, a8, 1f;  mov.n a5, a8
#   1:    s32i a5, a1, 8;  s32i a9, a1, 12;  j loop
PULSES = bytes.fromhex(
    "11ffff22210032210152a00092a000a2a06460ea0332620932620a70ea036087c06d0792"
    "c901a7990252a00087b5015d0852610292610386f6ff"
)
# Core 0: starts core 1's clock on the classic ESP32 (DPORT_APPCPU_CTRL_B), and works
#         .word 0x3FF00000;  l32r a2, .-4;  movi a3, 1;  s32i a3, a2, 0x30
#   here: j here
START = bytes.fromhex("0000f03f21ffff32a00132620c06ffff")
# The same on the ESP32-S3, but it sets the CPU's clock to 240 MHz (SYSTEM_CPU_PER_CONF)
#         .word 0x600C0010;  l32r a2, .-4;  movi a3, 2;  s32i a3, a2, 0
FASTER = bytes.fromhex("10000c6021ffff32a00232620006ffff")

CHIPS = {
    "esp32s3": {
        "machine": "esp32s3", "code": 0x40380000,
        "data": 0x3FCA0000, "gpio": 0x60004000, "start": FASTER, "mhz": 240,
    },
    "esp32": {
        "machine": "esp32-picsimlab", "code": 0x40080000,
        "data": 0x3FFB0000, "gpio": 0x3FF44000, "start": START, "mhz": 40,
    },
}


class Gdb:
    """QEMU's gdb stub: memory and registers, nothing else."""

    def __init__(self, sock):
        self.sock = sock

    def ask(self, text):
        self.sock.sendall(f"${text}#{sum(text.encode()) & 0xFF:02x}".encode())
        return self.answer()

    def answer(self):
        data = b""
        while not (b"$" in data and data[-3:-2] == b"#"):
            got = self.sock.recv(4096)
            assert got, "QEMU closed gdb's connection"
            data += got
        self.sock.sendall(b"+")
        return data[data.index(b"$") + 1:-3].decode()

    def ok(self, text):
        reply = self.ask(text)
        assert reply == "OK", (text, reply)

    def write(self, addr, data):
        self.ok(f"M{addr:x},{len(data):x}:{data.hex()}")

    def words(self, addr, n):
        return struct.unpack(f"<{n}I", bytes.fromhex(self.ask(f"m{addr:x},{4 * n:x}")))


def listen():
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(30)
    return server, server.getsockname()[1]


def longest_gap(qemu, chip, tmp):
    c = CHIPS[chip]
    flash = os.path.join(tmp, "flash.bin")
    with open(flash, "wb") as f:
        f.write(b"\xff" * (4 << 20))
    free, gdb_port = listen()
    free.close()
    server, port = listen()
    proc = subprocess.Popen([
        qemu, "-M", c["machine"], "-S", "-display", "none", "-serial", "null",
        "-monitor", "none", "-icount", "shift=3,align=off,sleep=on", "-nic", "none",
        "-drive", f"file={flash},if=mtd,format=raw,snapshot=on",
        "-gdb", f"tcp:127.0.0.1:{gdb_port}",
        "-chardev", f"socket,id=domiot,host=127.0.0.1,port={port},nodelay=on",
        "-object", "domiot-bridge,id=bridge,chardev=domiot",
        *shlex.split(os.environ.get("DOMIOT_QEMU_ARGS", "")),
    ], stdin=subprocess.DEVNULL)
    try:
        sock = server.accept()[0]
        sock.settimeout(30)
        bridge = sock.makefile("rw", encoding="utf-8", newline="\n")

        def tell(kind, **fields):
            bridge.write(json.dumps({"msg": kind, "id": 1, **fields}) + "\n")
            bridge.flush()
            while (msg := json.loads(bridge.readline())).get("id") != 1:
                pass
            assert "error" not in msg, msg

        bridge.readline()
        bridge.write('{"msg": "hello", "version": 1}\n')
        tell("wire_dev", gpio=PIN, type="ds18b20", rom="28ff641e0f0000a8", temp_raw=342)

        for _ in range(50):
            try:
                gdb = Gdb(socket.create_connection(("127.0.0.1", gdb_port), timeout=30))
                break
            except OSError:
                time.sleep(0.1)
        gdb.write(c["data"], struct.pack("<4I", c["gpio"], 1 << PIN, 0, 0))
        gdb.write(c["code"], struct.pack("<I", c["data"]) + PULSES)
        gdb.write(c["code"] + 0x100, c["start"])
        for core, pc in ((1, c["code"] + 0x104), (2, c["code"] + 4)):
            gdb.ok(f"Hg{core}")
            gdb.ok(f"P0={struct.pack('<I', pc).hex()}")  # register 0 is the PC
        # RUN_MS of virtual time, then the machine pauses
        bridge.write(json.dumps({"msg": "run_until", "t": RUN_MS * 1000000}) + "\n")
        bridge.flush()
        while json.loads(bridge.readline())["msg"] != "stop":
            pass
        _, _, cycles, pulses = gdb.words(c["data"], 4)
        gdb.ok("Hg2")
        ccount = struct.unpack("<I", bytes.fromhex(gdb.ask("p7")))[0]   # a6
        return cycles, pulses, ccount
    finally:
        proc.kill()
        proc.wait()


def main():
    qemu, chips = sys.argv[1], sys.argv[2:]
    for chip in chips:
        with tempfile.TemporaryDirectory() as tmp:
            cycles, pulses, ccount = longest_gap(qemu, chip, tmp)
        gap = cycles / CHIPS[chip]["mhz"]
        mhz = ccount / (RUN_MS * 1000)
        assert pulses > 1000, f"{chip}: core 1 did not run ({pulses} pulses)"
        assert gap <= MAX_GAP_US, f"{chip}: a gap of {gap:.0f} us between two pulses"
        assert abs(mhz - CHIPS[chip]["mhz"]) < 2, f"{chip}: CCOUNT runs at {mhz:.1f} MHz"
        print(f"{chip}: at most {gap:.1f} us between {pulses} pulses, OK")


if __name__ == "__main__":
    main()
