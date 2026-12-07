#!/usr/bin/env python3
"""Before/after checks for the fixes proposed to lcgamboa/qemu.

Usage: before_after.py QEMU CHECK
  qtest        -qtest answers "clock_step 1000"            (fix: main-loop context)
  incoming     -incoming file: restores a saved machine     (fix: main-loop context)
  seed         two runs with -seed 42 read the same RNG values (fix: seeded random)
  calibration  RC_SLOW calibration over 1024 cycles (XTAL count) (fix: 64-bit count)

Prints one line "RESULT <check> <value>"; never fails by itself. Extra QEMU
arguments come from QEMU_ARGS (for example "-L pc-bios").
Works on Linux and Windows (TCP sockets only).
"""
import json, os, shlex, socket, subprocess, sys, tempfile, time

QEMU = sys.argv[1]
CHECK = sys.argv[2]
EXTRA = shlex.split(os.environ.get("QEMU_ARGS", ""), posix=os.name != "nt")
BASE = [QEMU, "-M", "esp32c3-picsimlab", "-display", "none", "-serial", "none", *EXTRA]


def listener():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    s.listen(1)
    s.settimeout(30)
    return s, s.getsockname()[1]


class QTest:
    def __init__(self, *extra):
        srv, port = listener()
        self.proc = subprocess.Popen(
            [*BASE, "-accel", "qtest", "-qtest", f"tcp:127.0.0.1:{port}", "-qtest-log", "none", *extra],
            stdin=subprocess.DEVNULL)
        try:
            self.sock, _ = srv.accept()
        except OSError:
            self.sock = None
        srv.close()
        if self.sock:
            self.sock.settimeout(10)
            self.f = self.sock.makefile("rw", newline="\n")

    def cmd(self, line):
        """Return the reply words, or None if QEMU does not answer within 10 s."""
        if not self.sock:
            return None
        try:
            self.f.write(line + "\n")
            self.f.flush()
            while True:
                words = self.f.readline().split()
                if not words:
                    return None
                if words[0] in ("OK", "FAIL"):
                    return words
        except OSError:
            return None

    def close(self):
        self.proc.kill()
        self.proc.wait()


class Qmp:
    def __init__(self, *extra):
        srv, port = listener()
        self.proc = subprocess.Popen(
            [*BASE, "-S", "-qmp", f"tcp:127.0.0.1:{port}", *extra], stdin=subprocess.DEVNULL)
        self.sock, _ = srv.accept()
        srv.close()
        self.sock.settimeout(20)
        self.f = self.sock.makefile("rw", newline="\n")
        self.f.readline()
        self.cmd("qmp_capabilities")

    def cmd(self, execute, **arguments):
        self.f.write(json.dumps({"execute": execute, "arguments": arguments}) + "\n")
        self.f.flush()
        while True:
            msg = json.loads(self.f.readline())
            if "return" in msg or "error" in msg:
                return msg

    def close(self):
        self.proc.kill()
        self.proc.wait()


def result(value):
    print(f"RESULT {CHECK} {value}", flush=True)


if CHECK == "qtest":
    q = QTest()
    reply = q.cmd("clock_step 1000")
    q.close()
    result("answers" if reply and reply[0] == "OK" else "no-answer")

elif CHECK == "incoming":
    state = os.path.join(tempfile.mkdtemp(), "state")
    a = Qmp()
    a.cmd("migrate", uri=f"file:{state}")
    for _ in range(100):
        if a.cmd("query-migrate")["return"].get("status") in ("completed", "failed"):
            break
        time.sleep(0.1)
    a.close()
    b = Qmp("-incoming", f"file:{state}")
    status = "?"
    for _ in range(50):
        status = b.cmd("query-status")["return"]["status"]
        if status != "inmigrate":
            break
        time.sleep(0.2)
    b.close()
    result("restored" if status != "inmigrate" else "stuck-in-inmigrate")

elif CHECK == "seed":
    RNG = 0x600260B0
    runs = []
    for i in range(2):
        q = QTest("-seed", "42")
        runs.append([q.cmd(f"readl 0x{RNG:x}") for _ in range(3)])
        q.close()
        time.sleep(1.5)  # the old code seeds with time(NULL), in seconds
    print("run 1:", runs[0], "\nrun 2:", runs[1])
    if not all(r and r[0] == "OK" for run in runs for r in run):
        result("no-answer")  # qtest is not served: nothing to compare
    else:
        result("same" if runs[0] == runs[1] else "different")

elif CHECK == "calibration":
    CFG, CFG1 = 0x6001F068, 0x6001F06C
    q = QTest()
    q.cmd(f"writel 0x{CFG:x} 0x{(1024 << 16) | (1 << 31):x}")  # RC_SLOW, 1024 cycles, start
    reply = q.cmd(f"readl 0x{CFG1:x}")
    q.close()
    result(int(reply[1], 16) >> 7 if reply else "no-answer")
