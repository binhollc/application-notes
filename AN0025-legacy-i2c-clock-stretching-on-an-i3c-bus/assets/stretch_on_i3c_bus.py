#!/usr/bin/env python3
"""stretch_on_i3c_bus.py: a clock-stretching I2C target on a live I3C bus.

Bench: adapter C (Supernova, I3C controller) + adapter T (Supernova in I3C target
mode, i3c_target_emu.py) + the AN0014 PIC18F16Q20 stretch target at 0x2A, all on
one SDA/SCL pair with the scope on SCL and SDA (analog). Each subcommand is one
scenario of AN0025 section 5; take the scope capture while it runs.

    python stretch_on_i3c_bus.py --controller C --target T sdr --stretch-us 10000
    python stretch_on_i3c_bus.py --controller C --target T ccc
    python stretch_on_i3c_bus.py --controller C --target T legacy --stretch-us 2000
    python stretch_on_i3c_bus.py --controller C --target T soak --seconds 30

sdr     S1: I3C private writes/reads at each push-pull rate; data must match and
        the PIC must still answer afterwards (it never saw its address)
ccc     S2/S3: RSTDAA + ENTDAA + GETPID rounds (all start with 7E)
legacy  S6: legacy reads of the PIC with stretch mode off, then on (AN0014)
soak    S5/S7: SDR traffic for N seconds; reset the PIC or force SCL by hand

Exit status 0 when every round passed, 1 otherwise.
"""
import argparse
import random
import sys
import time
import pycosmicsdk as p

from i3c_target_emu import RATES, Pair, say

PIC = 0x2A
CFG_MARKER, READ_FILL = 0xF0, 0xA5   # AN0014 reference target protocol


def stretch_mode(ctl, on, khz=100):
    if on:
        ctl.enable_i2c_clock_stretching(khz * 1000)
    else:
        ctl.disable_i2c_clock_stretching()


NO_MODE = False   # --no-stretch-mode: no SCL pull-up; PIC must be at stretch 0 (fresh reset)


def set_pic_stretch(ctl, us):
    if NO_MODE:
        ctl.legacy_i2c_write(PIC, bytes([CFG_MARKER, us & 0xFF, us >> 8]))
        time.sleep(0.01)
        return
    stretch_mode(ctl, True)
    try:
        ctl.legacy_i2c_write(PIC, bytes([CFG_MARKER, us & 0xFF, us >> 8]))
        time.sleep(0.01)   # the PIC restarts its I2C peripheral at STOP
    finally:
        stretch_mode(ctl, False)


def pic_alive(ctl):
    if NO_MODE:
        return None   # the PIC UART (one line per STOP) is the witness here
    stretch_mode(ctl, True)
    try:
        return ctl.legacy_i2c_read(PIC, 4) == bytes([READ_FILL]) * 4
    except p.CosmicError:
        return False
    finally:
        stretch_mode(ctl, False)


def sdr_round(pair, rng, n=32):
    data = rng.randbytes(n)
    try:
        pair.ctl.sdr_write(pair.da, data, subaddress=b"\x00\x00")
        time.sleep(0.002)
        return pair.ctl.sdr_read(pair.da, n, subaddress=b"\x00\x00", allow_short=False) == data
    except p.CosmicError as e:
        say(f"  {e.status_code.name}")
        return False


def cmd_sdr(args, pair, rng):
    bad = 0
    for rate in args.rates:
        pair.arm(rate)
        set_pic_stretch(pair.ctl, args.stretch_us)
        ok = sum(sdr_round(pair, rng) for _ in range(args.rounds))
        alive = pic_alive(pair.ctl)
        bad += (args.rounds - ok) + (alive is False)
        say(f"S1 {rate} MHz: {ok}/{args.rounds} SDR rounds correct, PIC answers after: {alive}")
    return bad


def cmd_ccc(args, pair, rng):
    set_pic_stretch(pair.ctl, args.stretch_us)
    ok = 0
    for _ in range(args.rounds):
        try:
            pair.ctl.ccc.rstdaa()
            table = pair.ctl.init_bus()
            ok += any(pair.ctl.ccc.getpid(t.dynamic_address) == bytes(t.pid) for t in table)
        except p.CosmicError as e:
            say(f"  {e.status_code.name}")
    alive = pic_alive(pair.ctl)
    say(f"S2/S3: {ok}/{args.rounds} RSTDAA+ENTDAA+GETPID rounds correct, PIC answers after: {alive}")
    return (args.rounds - ok) + (alive is False)


def cmd_legacy(args, pair, rng):
    set_pic_stretch(pair.ctl, args.stretch_us)
    bad = 0
    for on in (False, True):
        stretch_mode(pair.ctl, on)
        ok, errs = 0, {}
        for _ in range(args.rounds):
            try:
                ok += pair.ctl.legacy_i2c_read(PIC, 16) == bytes([READ_FILL]) * 16
            except p.CosmicError as e:
                errs[e.status_code.name] = errs.get(e.status_code.name, 0) + 1
        stretch_mode(pair.ctl, False)
        say(f"S6 stretch mode {'on ' if on else 'off'}: {ok}/{args.rounds} reads correct {errs or ''}")
        bad += 0 if on is False else args.rounds - ok   # off is expected to fail; it is the capture
    set_pic_stretch(pair.ctl, 0)
    return bad


def cmd_soak(args, pair, rng):
    set_pic_stretch(pair.ctl, args.stretch_us)
    say(f"soak {args.seconds} s: reset the PIC or force SCL now")
    n = ok = 0
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        n += 1
        ok += sdr_round(pair, rng)
    say(f"S5/S7: {ok}/{n} SDR rounds correct, PIC answers after: {pic_alive(pair.ctl)}")
    return n - ok


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--controller", required=True)
    ap.add_argument("--target", required=True)
    ap.add_argument("--voltage", type=int, default=3300, help="bus voltage, mV")
    ap.add_argument("--rate", choices=RATES, default="12.5", help="push-pull clock, MHz")
    ap.add_argument("--rates", nargs="+", choices=RATES, default=["5", "12.5"], help="sdr only")
    ap.add_argument("--stretch-us", type=int, default=10000, help="PIC stretch after its address")
    ap.add_argument("--rounds", type=int, default=100)
    ap.add_argument("--seconds", type=float, default=30, help="soak only")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-stretch-mode", action="store_true",
                    help="no SCL pull-up: configure the PIC without AN0014 mode (PIC freshly reset)")
    ap.add_argument("cmd", choices=["sdr", "ccc", "legacy", "soak"])
    args = ap.parse_args(argv)
    global NO_MODE
    NO_MODE = args.no_stretch_mode
    say(f"stretch_on_i3c_bus, pycosmicsdk {p.__version__}")
    pair = Pair(args)
    try:
        pair.arm(args.rate)
        bad = globals()["cmd_" + args.cmd](args, pair, random.Random(args.seed))
        return 0 if bad == 0 else 1
    finally:
        pair.close()


if __name__ == "__main__":
    sys.exit(main())
