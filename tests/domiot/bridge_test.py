#!/usr/bin/env python3
"""domIOT: the domiot-bridge object without firmware (ADR 0011 of domIOT).

An empty flash: the ROM prints its banner and "invalid header" lines for ever,
which is enough to check the protocol itself:

  - QEMU connects and says hello first (version 1, the machine, the features);
  - queries answer with their id; a message without an id that fails comes
    back as an error message; unknown messages and bad JSON are errors too;
  - setup turns the serial lines into serial messages stamped with the clock;
  - run_until arms the time gate and resumes: the stop message comes at the
    exact time, after every serial line written before it;
  - pin_in and adc_in are checked (GPIO number, ADC channel and 0..4095);
  - i2c_dev checks its tables (address, hex, size, stride) and can remove;
  - wire_dev takes a DS18B20 or a DHT on a GPIO and checks them;
  - quit ends QEMU, and so does closing the socket.

Usage: bridge_test.py QEMU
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
    folder = tempfile.mkdtemp(prefix="domiot-bridge-")
    flash, efuse = os.path.join(folder, "flash.bin"), os.path.join(folder, "efuse.bin")
    with open(flash, "wb") as f:
        f.write(b"\xff" * (4 << 20))
    with open(efuse, "wb") as f:
        f.write(bytes(1024))
    cmd = [
        qemu, "-M", "esp32c3-picsimlab", "-S", "-display", "none", "-serial", "null",
        "-monitor", "none", "-icount", "shift=3,align=off,sleep=on", "-nic", "none",
        "-drive", f"file={flash},if=mtd,format=raw,snapshot=on",
        "-drive", f"file={efuse},if=none,format=raw,id=efuse,snapshot=on",
        "-global", "driver=nvram.esp32c3.efuse,property=drive,value=efuse",
        "-global", "driver=timer.esp32c3.timg,property=wdt_disable,value=true",
        "-chardev", f"socket,id=domiot,host=127.0.0.1,port={port},nodelay=on",
        "-object", "domiot-bridge,id=bridge,chardev=domiot",
    ]
    # For example "-L dir" when the ROM files are not next to the binary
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


def read(f, skip_serial=True, seen=None):
    while True:
        msg = json.loads(f.readline())
        if msg["msg"] == "serial" and skip_serial:
            if seen is not None:
                seen.append(msg)
            continue
        return msg


def main():
    qemu = sys.argv[1]
    proc, sock, f = start(qemu)
    try:
        hello = read(f)
        assert hello["msg"] == "hello" and hello["bridge"] == "domiot", hello
        assert hello["version"] == 1 and hello["machine"] == "esp32c3-picsimlab", hello
        assert {"run_until", "sleep", "pins", "serial", "power", "adc", "i2c", "pwm", "rmt", "wire",
                "spi", "uart"} <= set(hello["features"])
        send(f, "hello", version=1)

        send(f, "query", id=1, what="clock")
        assert read(f) == {"msg": "reply", "id": 1, "value": 0}
        send(f, "query", id="two", what="net_time")
        assert read(f) == {"msg": "reply", "id": "two", "value": -1}
        send(f, "query", id=3, what="time of day")
        assert read(f)["error"] == "no such query: time of day"
        send(f, "hello", version=2)
        assert read(f) == {"msg": "error", "text": "this emulator speaks bridge version 1"}
        send(f, "teleport")
        assert read(f) == {"msg": "error", "text": 'unknown message "teleport"'}
        f.write("{not json\n")
        f.flush()
        assert read(f)["msg"] == "error"

        send(f, "pin_in", id=4, gpio=3, level=1)
        assert read(f) == {"msg": "reply", "id": 4, "value": None}
        send(f, "pin_in", id=5, gpio=99, level=1)
        assert "error" in read(f)
        send(f, "adc_in", id=6, channel=4, raw=4095)
        assert read(f) == {"msg": "reply", "id": 6, "value": None}
        send(f, "adc_in", id=7, channel=5, raw=1)
        assert read(f)["error"] == "no ADC channel 5 (0 to 4)"
        send(f, "adc_in", id=8, channel=0, raw=4096)
        assert read(f)["error"] == "an ADC reading is 0 to 4095, not 4096"

        send(f, "i2c_dev", id=10, addr=0x76, regs="60" * 256)
        assert read(f) == {"msg": "reply", "id": 10, "value": None}
        send(f, "i2c_dev", id=11, addr=0x38, replies={"AC3300": "1c8000000000ff"},
             default="1c", report=True)
        assert read(f) == {"msg": "reply", "id": 11, "value": None}
        send(f, "i2c_dev", id=12, addr=0x40, regs="0000", stride=2)
        assert read(f) == {"msg": "reply", "id": 12, "value": None}
        send(f, "i2c_dev", id=13, addr=128, regs="00")
        assert "addr 0 to 127" in read(f)["error"]
        send(f, "i2c_dev", id=14, addr=0x77, regs="00" * 257)
        assert "at most 256 bytes" in read(f)["error"]
        send(f, "i2c_dev", id=15, addr=0x77, regs="0g")
        assert read(f)["error"] == '"0g" is not hex'
        send(f, "i2c_dev", id=16, addr=0x77, regs="00", stride=5)
        assert read(f)["error"] == "i2c_dev: stride 1 to 4"
        send(f, "i2c_dev", id=18, addr=0x23, replies={"42.65.21": "1234"},
             latch=["e0:40:42", "e0:60:65"])
        assert read(f) == {"msg": "reply", "id": 18, "value": None}
        send(f, "i2c_dev", id=19, addr=0x23, latch=["e0:40"])
        assert "latch is at most 4" in read(f)["error"]
        send(f, "i2c_dev", id=17, addr=0x40, remove=True)
        assert read(f) == {"msg": "reply", "id": 17, "value": None}

        send(f, "wire_dev", id=20, gpio=4, type="ds18b20", rom="28ff641e0f0000a8", temp_raw=342)
        assert read(f) == {"msg": "reply", "id": 20, "value": None}
        send(f, "wire_dev", id=21, gpio=5, type="dht", data="028c00e571")
        assert read(f) == {"msg": "reply", "id": 21, "value": None}
        send(f, "wire_dev", id=22, gpio=5, type="ds18b20", rom="28")
        assert "needs its rom" in read(f)["error"]
        send(f, "wire_dev", id=23, gpio=49, type="dht", data="0000000000")
        assert read(f)["error"] == "wire_dev: a gpio 0 to 48"

        send(f, "setup", fast_idle=True)
        send(f, "run_until", t=SECOND // 100)
        seen = []
        stop = read(f, seen=seen)
        assert stop["msg"] == "stop", stop
        # The gate stops the machine on the instruction that reaches it
        assert SECOND // 100 <= stop["t"] < SECOND // 100 + 1000, stop
        assert stop["gate"] == 1 and stop["sleep"] == "awake" and stop["wake_at"] == -1, stop
        assert seen and seen[0]["line"].startswith("ESP-ROM:esp32c3"), seen[:3]
        assert all(s["t"] <= stop["t"] for s in seen), "a serial line after the stop"
        assert [s["t"] for s in seen] == sorted(s["t"] for s in seen)
        send(f, "query", id=9, what="fired")
        assert read(f) == {"msg": "reply", "id": 9, "value": 1}
        send(f, "run_until", t=1)
        assert read(f)["msg"] == "error"  # a gate in the past
        send(f, "run_until", t=stop["t"] + SECOND // 100)
        assert read(f)["msg"] == "stop"
        send(f, "quit")
        assert proc.wait(30) == 0
        sock.close()
        print("OK: hello, queries, errors, pins, ADC, I2C tables, serial lines, time gate, quit",
              flush=True)

        # The orchestrator goes away: QEMU ends with it
        # A raw UART: its bytes as they are, in uart messages; uart_in feeds it
        proc, sock, f = start(qemu)
        read(f)
        send(f, "setup", raw_uarts=[0])
        send(f, "run_until", t=SECOND // 100)
        raw, msg = b"", read(f, skip_serial=False)
        while msg["msg"] == "uart":
            assert msg["uart"] == 0 and msg["t"] <= SECOND // 100, msg
            raw += bytes.fromhex(msg["data"])
            msg = read(f, skip_serial=False)
        assert msg["msg"] == "stop", msg
        assert raw.startswith(b"ESP-ROM:esp32c3") and b"\r\n" in raw, raw[:40]
        send(f, "uart_in", id=30, uart=0, data="1341")
        assert read(f) == {"msg": "reply", "id": 30, "value": None}
        send(f, "uart_in", id=31, uart=7, data="00")
        assert read(f)["error"] == "this machine has no UART 7"
        send(f, "uart_in", id=32, uart=0, data="134")
        assert "even number of hex digits" in read(f)["error"]
        send(f, "quit")
        assert proc.wait(30) == 0
        sock.close()
        print("OK: raw UART bytes and uart_in", flush=True)

        proc, sock, f = start(qemu)
        read(f)
        f.close()  # the socket closes with its last file
        sock.close()
        assert proc.wait(30) == 0
        print("OK: closing the bridge ends QEMU", flush=True)
    finally:
        if proc.poll() is None:
            proc.kill()


if __name__ == "__main__":
    main()
