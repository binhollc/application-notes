# SPDX-License-Identifier: MIT
"""one_legacy_read.py: one legacy read of the AN0014 target at 0x2A.

    python one_legacy_read.py <stretch_us> <on|off>

Sets the target stretch, sets stretch-tolerant mode on or off, reads 4 bytes, prints the result.
Used for the current measurement of AN0025 section 5.6."""
import pycosmicsdk as p, sys, time
us, mode = int(sys.argv[1]), sys.argv[2]
s = [x.serial_number for x in p.list_devices() if x.model == p.DeviceModel.SUPERNOVA][0]
d = p.Device.open(serial=s); i = d.i3c()
try: i.set_voltage(3300)
except p.CosmicError: i.use_external_voltage()
kw = dict(push_pull_rate=p.I3cPushPullRate.PUSH_PULL_5_MHZ_DC_50, open_drain_rate=p.I3cOpenDrainRate.OPEN_DRAIN_1_MHZ, i2c_open_drain_rate=p.I2cOpenDrainRate.STANDARD_MODE)
try: i.initialize(**kw)
except p.CosmicError: i.configure(**kw)
i.enable_i2c_clock_stretching(100000); i.legacy_i2c_write(0x2A, bytes([0xF0, us & 0xFF, us >> 8])); time.sleep(0.05)
if mode == "off": i.disable_i2c_clock_stretching()
time.sleep(0.5); t = time.monotonic()
try: r = i.legacy_i2c_read(0x2A, 4).hex()
except p.CosmicError as e: r = e.status_code.name
print(f"{us} us {mode}: {r} in {1000*(time.monotonic()-t):.1f} ms", flush=True)
try: d.close()
except Exception: pass
