"""p3t1755.py: read an NXP P3T1755 temperature sensor over I3C with a Binho Supernova.

    python p3t1755.py --serial SERIAL scan              # ENTDAA: every I3C target on the bus
    python p3t1755.py --serial SERIAL legacy            # I2C read at the static address
    python p3t1755.py --serial SERIAL info              # SETDASA, then PID/BCR/DCR/GETSTATUS
    python p3t1755.py --serial SERIAL read --count 10   # temperature over I3C
    python p3t1755.py --serial SERIAL alert --rounds 20 # over-/under-temperature IBIs
    python p3t1755.py --serial SERIAL rates --count 100 # every push-pull rate

Exit status 0 when every check passed.
"""

import argparse
import queue
import sys
import time

import pycosmicsdk as p
from pycosmicsdk.notifications import I3cIbiNotification

STATIC, DYNAMIC = 0x48, 0x10
TEMP, CONF, TLOW, THIGH = 0x00, 0x01, 0x02, 0x03
CONF_TM = 0x02  # Conf bit 1: interrupt mode
RATES = {
    "3.125": p.I3cPushPullRate.PUSH_PULL_3_125_MHZ_DC_31_25,
    "5": p.I3cPushPullRate.PUSH_PULL_5_MHZ_DC_50,
    "7.5": p.I3cPushPullRate.PUSH_PULL_7_5_MHZ_DC_45,
    "10": p.I3cPushPullRate.PUSH_PULL_10_MHZ_DC_40,
    "12.5": p.I3cPushPullRate.PUSH_PULL_12_5_MHZ_DC_50,
}


def celsius(raw: bytes) -> float:
    """Convert a Temp, TLOW or THIGH register (12-bit two's complement, left aligned) to °C."""
    return (int.from_bytes(raw[:2], "big", signed=True) >> 4) * 0.0625


def raw(c: float) -> bytes:
    """Convert °C to the register format."""
    return ((round(c / 0.0625) & 0xFFF) << 4).to_bytes(2, "big")


class Sensor:
    """One Supernova controller and the P3T1755 at DYNAMIC."""

    def __init__(self, serial, mv, rate):
        self.dev = p.Device.open(serial=serial)
        self.ctl = self.dev.i3c()
        try:
            self.ctl.set_voltage(mv)
        except p.CosmicError as e:
            if e.status_code != p.StatusCode.FW_EXTERNAL_VOLTAGE_DETECTED:
                raise
            self.ctl.use_external_voltage()
        self.ibis = queue.Queue()
        self.dev.subscribe(I3cIbiNotification, self.ibis.put)
        self.rate(rate)

    def rate(self, rate):
        kw = dict(push_pull_rate=RATES[rate], open_drain_rate=p.I3cOpenDrainRate.OPEN_DRAIN_1_MHZ,
                  i2c_open_drain_rate=p.I2cOpenDrainRate.FAST_MODE)
        try:
            self.ctl.initialize(**kw)
        except p.CosmicError as e:
            if e.status_code != p.StatusCode.FW_INTERFACE_ALREADY_INITIALIZED:
                raise
            self.ctl.configure(**kw)

    def assign(self):
        """Clear every dynamic address, then give the sensor DYNAMIC from its static address."""
        self.ctl.ccc.rstdaa()
        self.ctl.ccc.setdasa(static=STATIC, dynamic=DYNAMIC)
        self.ctl.set_target_configuration(
            DYNAMIC, p.I3cTargetConfiguration(ibi_request=True, daa_use_setdasa=True))

    def read(self, reg, n=2):
        return self.ctl.sdr_read(DYNAMIC, n, subaddress=bytes([reg]))

    def write(self, reg, data):
        self.ctl.sdr_write(DYNAMIC, data, subaddress=bytes([reg]))

    def limits(self, low, high):
        """Move both limits, in the order that keeps TLOW below THIGH in between."""
        if celsius(raw(low)) > celsius(self.read(THIGH)):  # signed: bytes order breaks below 0 °C
            self.write(THIGH, raw(high))
            self.write(TLOW, raw(low))
        else:
            self.write(TLOW, raw(low))
            self.write(THIGH, raw(high))

    def restore(self, conf, tlow, thigh):
        """Disable IBIs and put back the register values read before the test."""
        self.ctl.ccc.disec_direct(DYNAMIC, p.I3cEvent.IBI)
        self.write(CONF, conf)
        self.limits(celsius(tlow), celsius(thigh))

    def ibi(self, timeout):
        try:
            return self.ibis.get(timeout=timeout)
        except queue.Empty:
            return None


def cmd_scan(s, a):
    targets = s.ctl.init_bus()
    for t in targets:
        print(f"DA 0x{t.dynamic_address:02X} PID {bytes(t.pid).hex()} BCR 0x{t.bcr:02X} DCR 0x{t.dcr:02X}")
    return bool(targets)


def cmd_legacy(s, a):
    s.ctl.ccc.rstdaa()
    t = s.ctl.legacy_i2c_read(STATIC, 2, subaddress=bytes([TEMP]))
    conf = s.ctl.legacy_i2c_read(STATIC, 1, subaddress=bytes([CONF]))
    print(f"I2C 0x{STATIC:02X}: Temp {t.hex(' ')} = {celsius(t):.4f} °C, Conf 0x{conf[0]:02X}")
    return True


def cmd_info(s, a):
    s.assign()
    cc = s.ctl.ccc
    pid = cc.getpid(DYNAMIC)
    print(f"SETDASA 0x{STATIC:02X} -> 0x{DYNAMIC:02X}")
    print(f"PID {pid.hex(' ')}  manufacturer 0x{int.from_bytes(pid, 'big') >> 33:03X}"
          f"  part 0x{pid[2] << 8 | pid[3]:04X}  static address 0x{((pid[4] << 8 | pid[5]) & 0xFFF) >> 1:02X}")
    print(f"BCR 0x{cc.getbcr(DYNAMIC):02X}  DCR 0x{cc.getdcr(DYNAMIC):02X}"
          f"  GETSTATUS {cc.getstatus(DYNAMIC).hex(' ')}")
    return True


def cmd_read(s, a):
    s.assign()
    for _ in range(a.count):
        t = s.read(TEMP)
        print(f"{celsius(t):.4f} °C  ({t.hex(' ')})")
        time.sleep(a.period)
    return True


def cmd_alert(s, a):
    s.assign()
    saved = s.read(CONF, 1), s.read(TLOW), s.read(THIGH)
    over, under = [], []
    try:
        # Below TLOW on entry, interrupt mode raises an alert at once: take it, clear it, start clean.
        s.write(CONF, bytes([saved[0][0] | CONF_TM]))
        s.ctl.ccc.enec_direct(DYNAMIC, p.I3cEvent.IBI)
        entry = s.ibi(0.5)
        print(f"entering interrupt mode below TLOW: {'1 IBI' if entry else 'no IBI'}")
        s.read(TEMP)
        while s.ibi(0.3):
            pass
        for _ in range(a.rounds):
            now = celsius(s.read(TEMP))
            for lo, hi, got in ((now - 10, now - 5, over), (now + 5, now + 10, under)):
                # Latency as the host sees it: from before the limit writes to the IBI
                # notification in Python, USB and host scheduling included.
                t0 = time.monotonic()
                s.limits(lo, hi)
                ev = s.ibi(2)
                got.append(ev and ev.accepted and ev.address == DYNAMIC and (time.monotonic() - t0) * 1000)
                s.read(TEMP)  # any register read clears the alert in interrupt mode
        extra = 0
        while s.ibi(0.3):
            extra += 1
        s.ctl.ccc.disec_direct(DYNAMIC, p.I3cEvent.IBI)
        now = celsius(s.read(TEMP))
        s.limits(now - 10, now - 5)
        quiet = s.ibi(1.5) is None
    finally:
        s.restore(*saved)
    for name, got in (("over THIGH", over), ("under TLOW", under)):
        ms = [g for g in got if g]
        print(f"{name}: {len(ms)}/{a.rounds} IBIs, {min(ms, default=0):.0f}-{max(ms, default=0):.0f} ms after the limit write")
    if a.verbose:
        print("over ", [round(g) if g else None for g in over])
        print("under", [round(g) if g else None for g in under])
    print(f"unexpected IBIs {extra}, none after DISEC: {quiet}")
    return len([g for g in over + under if g]) == 2 * a.rounds and extra == 0 and quiet


def cmd_rates(s, a):
    ok = True
    for r in RATES:
        try:
            s.rate(r)
        except p.CosmicError as e:
            print(f"{r:>5} MHz: refused, {e.status_code.name}")
            continue
        s.assign()
        temps = [celsius(s.read(TEMP)) for _ in range(a.count)]
        good = sum(-40 <= t <= 125 and abs(t - temps[0]) < 1 for t in temps)
        print(f"{r:>5} MHz: {good}/{a.count} plausible reads, {min(temps):.4f} to {max(temps):.4f} °C")
        ok &= good == a.count
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--serial", required=True)
    ap.add_argument("--voltage", type=int, default=3300, help="bus voltage, mV")
    ap.add_argument("--rate", choices=RATES, default="12.5", help="push-pull rate, MHz")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("scan")
    sub.add_parser("legacy")
    sub.add_parser("info")
    r = sub.add_parser("read")
    r.add_argument("--count", type=int, default=10)
    r.add_argument("--period", type=float, default=0.5, help="seconds between reads")
    al = sub.add_parser("alert")
    al.add_argument("--rounds", type=int, default=20)
    al.add_argument("--verbose", action="store_true", help="print every latency")
    sub.add_parser("rates").add_argument("--count", type=int, default=100)
    a = ap.parse_args()
    s = Sensor(a.serial, a.voltage, a.rate)
    try:
        ok = globals()["cmd_" + a.cmd](s, a)
    finally:
        s.dev.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
