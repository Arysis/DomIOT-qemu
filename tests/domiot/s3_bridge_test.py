#!/usr/bin/env python3
"""domIOT: the ESP32-S3 (esp32s3) on the domiot-bridge, without firmware.

An empty flash: the ROM prints its banner and complains for ever, which is
enough to check that the machine has what domIOT drives, as on the C3:

  - QEMU says hello with the machine esp32s3;
  - /machine/gpio takes pin_in on GPIO0..39;
  - the network is OpenCores Ethernet (open_eth), as for ESPHome's OPENETH;
  - the time gate stops the machine at the exact time, and the stop carries
    what it is now (no sleep for this machine yet);
  - a raw UART sends the ROM's bytes as they are; uart_in feeds UART0 to 2.

Usage: s3_bridge_test.py QEMU_XTENSA
Extra QEMU arguments can be given in DOMIOT_QEMU_ARGS.
"""

import json
import os
import shlex
import socket
import subprocess
import sys
import tempfile

SECOND = 10**9


def start(qemu):
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    port = server.getsockname()[1]
    folder = tempfile.mkdtemp(prefix="domiot-s3-")
    flash = os.path.join(folder, "flash.bin")
    with open(flash, "wb") as f:
        f.write(b"\xff" * (4 << 20))
    cmd = [
        qemu, "-M", "esp32s3", "-S", "-display", "none", "-serial", os.environ.get("DOMIOT_SERIAL", "null"),
        "-monitor", "none", "-icount", "shift=3,align=off,sleep=on", "-nic", "user,model=open_eth",
        "-drive", f"file={flash},if=mtd,format=raw,snapshot=on",
        "-chardev", f"socket,id=domiot,host=127.0.0.1,port={port},nodelay=on",
        "-object", "domiot-bridge,id=bridge,chardev=domiot",
    ]
    cmd += shlex.split(os.environ.get("DOMIOT_QEMU_ARGS", ""))
    proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL)
    server.settimeout(30)
    try:
        sock, _ = server.accept()
    except TimeoutError:
        proc.kill()
        raise AssertionError("QEMU did not connect to the bridge") from None
    finally:
        server.close()
    sock.settimeout(30)
    return proc, sock, sock.makefile("rw", encoding="utf-8", newline="\n")


def send(f, kind, **fields):
    f.write(json.dumps({"msg": kind, **fields}) + "\n")
    f.flush()


def read(f):
    return json.loads(f.readline())


def main():
    proc, sock, f = start(sys.argv[1])
    try:
        hello = read(f)
        assert hello["msg"] == "hello" and hello["machine"] == "esp32s3", hello
        assert {"run_until", "sleep", "pins", "serial", "uart"} <= set(hello["features"]), hello
        send(f, "hello", version=1)

        send(f, "pin_in", id=1, gpio=33, level=1)
        assert read(f) == {"msg": "reply", "id": 1, "value": None}
        send(f, "pin_in", id=2, gpio=39, level=1)
        assert read(f) == {"msg": "reply", "id": 2, "value": None}

        send(f, "setup", fast_idle=True, raw_uarts=[0])
        send(f, "run_until", t=SECOND * 32 // 100)
        raw, msg = b"", read(f)
        while msg["msg"] in ("uart", "pin", "power", "serial", "wake"):
            if msg["msg"] == "uart":
                assert msg["uart"] == 0 and msg["t"] <= SECOND * 32 // 100, msg
                raw += bytes.fromhex(msg["data"])
            msg = read(f)
        assert msg["msg"] == "stop", msg
        assert SECOND * 32 // 100 <= msg["t"] < SECOND * 32 // 100 + 1000, msg
        assert msg["gate"] == 1, msg
        assert raw.startswith(b"ESP-ROM:esp32s3"), raw[:60]

        for uart in (0, 1, 2):
            send(f, "uart_in", id=10 + uart, uart=uart, data="1341")
            assert read(f) == {"msg": "reply", "id": 10 + uart, "value": None}
        send(f, "uart_in", id=13, uart=3, data="00")
        assert read(f)["error"] == "this machine has no UART 3"

        send(f, "quit")
        assert proc.wait(30) == 0
        print("OK: ESP32-S3 hello, pins, time gate, raw UART, uart_in", flush=True)
    finally:
        if proc.poll() is None:
            proc.kill()


if __name__ == "__main__":
    main()
