# SPDX-License-Identifier: MIT
"""blast_nofilter.py, AN0025 section 5.3. Usage: python blast_nofilter.py <controller serial> <N> <dynamic address>

No-spike-filter blast: N I3C SDR private writes at 12.5 MHz with the PIC (I3C1 module as
legacy I2C target at 0x2A) on the bus. argv: ctl N da. PIC counters are 16-bit, so they are read and
cleared every CHUNK transfers and summed here."""
import pycosmicsdk as p, sys, time
ctl, N, da = sys.argv[1], int(sys.argv[2]), int(sys.argv[3], 0)
CHUNK = 5000
d = p.Device.open(serial=ctl); c = d.i3c()
def counters():
    for k in range(5):
        try: r = c.legacy_i2c_read(0x2A, 8); return [r[i] | r[i + 1] << 8 for i in (0, 2, 4, 6)]
        except p.CosmicError: time.sleep(0.5)
    return None
def clear():
    for k in range(5):
        try: c.legacy_i2c_write(0x2A, b"\x00"); time.sleep(0.2); return True
        except p.CosmicError: time.sleep(0.5)
    return False
data = bytes([0x2A << 1, 0x55, 0xAA, 0x54, 0xFF, 0x00, 0x2A, 0xD5])
tot = [0, 0, 0, 0]; ok = nack = other = 0; lost = 0; t0 = time.time(); done = 0
clear()
while done < N:
    n = min(CHUNK, N - done)
    for i in range(n):
        try: c.sdr_write(da, data); ok += 1
        except p.CosmicError as e:
            if "NACK" in str(e): nack += 1
            else:
                other += 1
                if other <= 3: print("other:", str(e)[:100], flush=True)
    done += n
    time.sleep(0.2)
    v = counters()
    if v is None: lost += 1
    else: tot = [a + b - (1 if k == 1 else 0) for k, (a, b) in enumerate(zip(tot, v))]  # minus our own read
    clear()
    print("%7d/%d %4.0f s | ok %d nack %d other %d | PIC sadr %d start %d rstart %d err %d | unreadable chunks %d"
          % (done, N, time.time() - t0, ok, nack, other, *tot, lost), flush=True)
d.close()
