"""Hardware test of the Papilio OS wb commands through machine mode.

Load tests/hw/fpga into the FPGA (SRAM is enough), flash tests/hw/os_plugin, then:
    python tests/hw/os_plugin/wb_os_test.py COM10
Needs pyserial. Exits 1 on any failure.
"""
import json, sys, time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM10"
PREFIX = "@papilio "
ser = serial.Serial(PORT, 115200, timeout=0.2)
ser.dtr = False
ser.rts = False
fails = 0
_id = 0

def call(line, wait=2.5):
    global _id
    _id += 1
    ser.write((PREFIX + json.dumps({"id": _id, "op": "call", "line": line}) + "\n").encode())
    end = time.time() + wait
    while time.time() < end:
        l = ser.readline().decode("utf-8", "replace").rstrip("\r\n")
        if l.startswith(PREFIX):
            d = json.loads(l[len(PREFIX):])
            if d.get("id") == _id:
                return d
    return None

def check(name, cond, detail=""):
    global fails
    print(("PASS " if cond else "FAIL ") + name + ("" if cond else "  " + str(detail)))
    if not cond:
        fails += 1

def out(r):
    return r["output"] if r else ""

for _ in range(25):  # opening the port can reboot the board; wishboneInit then waits ~4 s for the FPGA
    r = call("wb ready", wait=1)
    if r:
        break
check("wb ready", r and r["ok"] and "initialised" in out(r), r)

# 8-bit registers in slot 0
r = call("wb write 0 0xA5"); check("write 8-bit", r and r["ok"] and "0x0000 [8] <= 0xA5" in out(r), r)
r = call("wb read 0");       check("read 8-bit", r and "0x0000 [8] = 0xA5 (165)" in out(r), r)
r = call("wb write 3 7 8");  check("write with explicit width", r and r["ok"], r)
r = call("wb read 3 8");     check("read with explicit width", r and "= 0x07 (7)" in out(r), r)
r = call("wb dump 0 8")
check("dump 8 bytes (burst)", r and r["ok"] and "0x0000: A5" in out(r), r)

# BRAM on the extended tier, 32-bit and byte access
r = call("wb write 0x2000 0xDEADBEEF 32"); check("write 32-bit", r and r["ok"], r)
r = call("wb read 0x2000 32");              check("read 32-bit", r and "0xDEADBEEF" in out(r), r)
r = call("wb read 0x2000 8");               check("same word, byte view", r and r["ok"], r)
r = call("wb write 0x2010 0xBEEF 16");      check("write 16-bit", r and r["ok"], r)
r = call("wb read 0x2010 16");              check("read 16-bit", r and "0xBEEF" in out(r), r)
r = call("wb write 0x2020 0xABCDEF 24");    check("write 24-bit", r and r["ok"], r)
r = call("wb read 0x2020 24");              check("read 24-bit", r and "0xABCDEF" in out(r), r)
r = call("wb dump 0x2000 4 32");            check("dump 4 words (32-bit)", r and r["ok"] and "DEADBEEF" in out(r), r)

# Refusals
r = call("wb read 0x10000");            check("address above 0xFFFF refused", r and "above 0xFFFF" in out(r), r)
r = call("wb read 0 12");               check("bad width refused", r and "width must be" in out(r), r)
r = call("wb write 0 0x1FF");           check("value too big refused", r and "does not fit" in out(r), r)
r = call("wb dump 0 0");                check("count 0 refused", r and "count must be" in out(r), r)
r = call("wb dump 0 257");              check("count 257 refused", r and "count must be" in out(r), r)
r = call("wb dump 0xFFF8 8 32");        check("range past 0xFFFF refused", r and "past 0xFFFF" in out(r), r)
r = call("wb read zz");                 check("bad address refused", r and "bad address" in out(r), r)
r = call("wb read");                    check("missing argument", r and r["status"] == "bad_args", r)

# RGB LED plugin through machine mode
r = call("rgbled setrgb 25 0 25");      check("rgbled setrgb (purple)", r and r["ok"], r)
g = call("wb read 0x0100 8"); rd = call("wb read 0x0101 8"); b = call("wb read 0x0102 8")
check("LED registers hold green 0, red 25, blue 25 (purple)",
      g and rd and b and "= 0x00 " in out(g) and "= 0x19 " in out(rd) and "= 0x19 " in out(b), (g, rd, b))

print("RESULT:", "PASS" if fails == 0 else "FAIL (%d)" % fails)
sys.exit(1 if fails else 0)
