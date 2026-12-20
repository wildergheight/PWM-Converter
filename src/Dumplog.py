#!/usr/bin/env python3
"""Pull the flash log off the cart as CSV.

Usage:  python dump_log.py COM5 [out.csv]        (pip install pyserial)

Power the cart's ESP32 from USB with the tag OFF (dump only runs while the
cart is BRAKING). Opening the port resets most ESP32 boards, which is fine:
the log lives in flash. After saving, send 'erase' to clear it, e.g.
    python dump_log.py COM5 --erase
"""
import sys, time, serial

port = sys.argv[1]
erase = "--erase" in sys.argv
out = next((a for a in sys.argv[2:] if not a.startswith("--")), "cartlog.csv")

# Best effort: don't toggle DTR/RTS on open, which resets most ESP32 boards
# (a reset throws away any log rows still in RAM). Not every USB chip/OS honors it.
ser = serial.Serial()
ser.port, ser.baudrate, ser.timeout = port, 115200, 10
ser.dtr = False
ser.rts = False
ser.open()
time.sleep(1)
ser.reset_input_buffer()
ser.write(b"erase\n" if erase else b"dump\n")

if erase:
    print(ser.readline().decode(errors="ignore").strip())
    sys.exit()

rows, started, other = 0, False, []
with open(out, "w", newline="") as f:
    while True:
        line = ser.readline().decode(errors="ignore")
        if not line:
            print("timeout -- no log header received.")
            if other:
                print("The cart said instead:")
                for l in other[-8:]:
                    print("   ", l.strip())
            else:
                print("The cart said nothing. Wrong port, or the firmware has no 'dump' command?")
            break
        if line.startswith("# FLOG"):
            started = True
        if not started:
            if line.startswith("LOG:"):
                other.append(line)
            continue
        f.write(line.rstrip("\r\n") + "\n")
        rows += 1
        if line.startswith("# END"):
            break
print(f"saved {rows} lines to {out}  (load with pandas.read_csv(..., comment='#'))")
