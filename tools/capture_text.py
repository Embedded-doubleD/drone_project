import sys, time, serial
port, seconds, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
ser = serial.serial_for_url(port, baudrate=115200, timeout=0.5)
t0, n = time.time(), 0
with open(out, "w", encoding="utf-8") as f:
    while time.time() - t0 < seconds:
        raw = ser.readline()
        if raw:
            f.write(f"[{time.time()-t0:7.2f}] {raw.decode('ascii','replace').rstrip()}\n")
            f.flush(); n += 1
ser.close(); print(n, "lineas en", out)