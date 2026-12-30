#!/usr/bin/env python3
"""domIOT: the ESP32-C3's cycle counter runs at the frequency of its clock registers.

A small loop sets the CPU's clock to 160 MHz, or leaves it at 80, and reads the counter
for 20 ms of virtual time.

Usage: c3_cycles_test.py QEMU_RISCV32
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

from two_cores_test import Gdb, listen

CODE = 0x40380000
RUN_MS = 20


def program(period):
    return struct.pack(
        "<5I",
        0x600C0537,                     # lui a0, 0x600c0        SYSTEM's registers
        0x00000593 | period << 20,      # li a1, period
        0x00B52423,                     # sw a1, 8(a0)           SYSTEM_CPU_PER_CONF
        0x7E202673,                     # 1: csrr a2, 0x7e2      the cycles
        0xFFDFF06F)                     # j 1b


def megahertz(qemu, period, flash):
    free, gdb_port = listen()
    free.close()
    server, port = listen()
    proc = subprocess.Popen([
        qemu, "-M", "esp32c3-picsimlab", "-S", "-display", "none", "-serial", "null",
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
        bridge.readline()
        bridge.write('{"msg": "hello", "version": 1}\n')
        bridge.flush()
        for _ in range(50):
            try:
                gdb = Gdb(socket.create_connection(("127.0.0.1", gdb_port), timeout=30))
                break
            except OSError:
                time.sleep(0.1)
        gdb.write(CODE, program(period))
        gdb.ok(f"P20={struct.pack('<I', CODE).hex()}")  # register 32 is the PC
        bridge.write(json.dumps({"msg": "run_until", "t": RUN_MS * 1000000}) + "\n")
        bridge.flush()
        while json.loads(bridge.readline())["msg"] != "stop":
            pass
        cycles = struct.unpack("<I", bytes.fromhex(gdb.ask("pc")))[0]  # a2
        return cycles / (RUN_MS * 1000)
    finally:
        proc.kill()
        proc.wait()


def main():
    with tempfile.TemporaryDirectory() as tmp:
        flash = os.path.join(tmp, "flash.bin")
        with open(flash, "wb") as f:
            f.write(b"\xff" * (4 << 20))
        for period, asked in ((0, 80), (1, 160)):
            mhz = megahertz(sys.argv[1], period, flash)
            assert abs(mhz - asked) < 2, f"the counter runs at {mhz:.1f} MHz, not {asked}"
            print(f"OK: {asked} MHz")


if __name__ == "__main__":
    main()
