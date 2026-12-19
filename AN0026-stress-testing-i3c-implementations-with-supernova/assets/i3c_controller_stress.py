#!/usr/bin/env python3
"""i3c_controller_stress.py: a Supernova in I3C target mode stresses an I3C controller.

Supplied with AN0026. Reuses the Pair wiring of i3c_target_emu.py: adapter T emulates the target,
adapter C stands in for the controller under test. Each subcommand does
something legal per the I3C spec that is hard for controller firmware:

    ibi-flood   back-to-back IBIs with payload, as fast as the host can raise them
    hotjoin     RSTDAA + Hot-Join over and over; the new DA must answer
    churn       re-initialize the target with a random MRL/MWL each round;
                the controller must re-read GETMRL/GETMWL and honour them
    early-end   controller reads more than MRL; the target ends the read early
                with the T-bit, the controller must accept the short read
    maxlen      reads and writes of exactly MRL/MWL bytes

    python i3c_controller_stress.py --controller SER --target SER --rate 12.5 ibi-flood --rounds 1000

Exit status 0 when every round passed, 1 otherwise.
Wiring: both I3C HV ports joined SDA-SDA, SCL-SCL, GND-GND, pull-ups on both lines.
"""
import argparse
import queue
import random
import sys
import time

import pycosmicsdk as p

from i3c_target_emu import DCR, MEMORY, PID, RATES, STATIC, Pair, say


def reconfigure(pair, mrl, mwl):
    pair.tgt.configure(memory_layout=pair.layout, pid=PID, bcr=pair.bcr, dcr=DCR,
                       static_address=STATIC, max_write_length=mwl, max_read_length=mrl)


def cmd_ibi_flood(args, pair, rng):
    pair.ctl.set_target_configuration(
        pair.da, p.I3cTargetConfiguration(ibi_request=True, daa_use_entdaa=True))
    sent = []
    t0 = time.monotonic()
    for n in range(args.rounds):
        payload = n.to_bytes(2, "big") + rng.randbytes(args.payload)
        pair.tgt.request_ibi(0xA5, payload)
        sent.append(bytes([0xA5]) + payload)
    elapsed = time.monotonic() - t0
    seen = []
    deadline = time.monotonic() + 2.0
    while len(seen) < len(sent) and time.monotonic() < deadline:
        try:
            seen.append(bytes(pair.ibis.get(timeout=0.2).payload))
        except queue.Empty:
            pass
    bad = sum(1 for s in sent if s not in seen)
    say(f"IBI flood: {args.rounds} raised in {elapsed:.2f} s "
        f"({args.rounds / elapsed:.0f}/s), {len(sent) - bad}/{len(sent)} delivered, "
        f"in order: {seen == sent[:len(seen)]}")
    return bad


def cmd_hotjoin(args, pair, rng):
    bad = 0
    for n in range(1, args.rounds + 1):
        pair.ctl.ccc.rstdaa()
        pair.drain_target()
        pair.tgt.request_hot_join()
        try:
            hj = pair.hjs.get(timeout=2.0)
            ok = pair.ctl.ccc.getpid(hj.dynamic_address) == PID
        except (queue.Empty, p.CosmicError):
            ok = False
        bad += not ok
        if not ok:
            say(f"  round {n}: rejoin failed")
    say(f"Hot-Join storm: {args.rounds - bad}/{args.rounds} rejoined")
    return bad


def cmd_churn(args, pair, rng):
    bad = 0
    for n in range(1, args.rounds + 1):
        mrl, mwl = rng.randint(8, MEMORY), rng.randint(8, MEMORY)
        reconfigure(pair, mrl, mwl)
        got = (pair.ctl.ccc.getmrl(pair.da).max_read_length, pair.ctl.ccc.getmwl(pair.da))
        if got != (mrl, mwl):
            bad += 1
            say(f"  round {n}: set MRL/MWL {mrl}/{mwl}, controller read {got}")
    say(f"MRL/MWL churn: {args.rounds - bad}/{args.rounds} reported correctly")
    return bad


def cmd_early_end(args, pair, rng):
    bad = 0
    image = rng.randbytes(MEMORY)
    pair.tgt.write_memory(0, image)
    for n in range(1, args.rounds + 1):
        mrl = rng.randint(1, 255)
        reconfigure(pair, mrl, MEMORY)
        asked = rng.randint(mrl + 1, 256)
        got = pair.ctl.sdr_read(pair.da, asked, subaddress=b"\x00\x00", allow_short=True)
        ok = got == image[:len(got)] and len(got) <= mrl
        bad += not ok
        if not ok:
            say(f"  round {n}: MRL {mrl}, asked {asked}, got {len(got)} B "
                f"{'(data mismatch)' if got != image[:len(got)] else ''}")
    say(f"T-bit early end: {args.rounds - bad}/{args.rounds} short reads accepted and correct")
    return bad


def cmd_maxlen(args, pair, rng):
    bad = 0
    reconfigure(pair, MEMORY, MEMORY)
    n_w = MEMORY - 2   # the 2-byte subaddress counts against MWL: 1022 data bytes fill a 1024-byte write
    for n in range(1, args.rounds + 1):
        data = rng.randbytes(n_w)
        pair.ctl.sdr_write(pair.da, data, subaddress=b"\x00\x00")
        time.sleep(0.01)
        ok_w = pair.tgt.read_memory(0, n_w) == data
        ok_r = pair.ctl.sdr_read(pair.da, MEMORY, subaddress=b"\x00\x00", allow_short=False)[:n_w] == data
        bad += not (ok_w and ok_r)
        if not (ok_w and ok_r):
            say(f"  round {n}: write {'ok' if ok_w else 'BAD'}, read {'ok' if ok_r else 'BAD'}")
    say(f"max length (write {n_w} B + 2 B subaddress = MWL, read {MEMORY} B = MRL): {args.rounds - bad}/{args.rounds} rounds clean")
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--controller", required=True)
    ap.add_argument("--target", required=True)
    ap.add_argument("--voltage", type=int, default=3300, help="I3C bus voltage, mV")
    ap.add_argument("--rate", choices=RATES, default="12.5", help="push-pull clock, MHz")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--rounds", type=int, default=100)
    ap.add_argument("--payload", type=int, default=4, help="ibi-flood: bytes after MDB + seq")
    ap.add_argument("cmd", choices=["ibi-flood", "hotjoin", "churn", "early-end", "maxlen"])
    args = ap.parse_args(argv)
    say(f"i3c_controller_stress, pycosmicsdk {p.__version__}")
    pair = Pair(args)
    try:
        pair.arm(args.rate)
        bad = globals()["cmd_" + args.cmd.replace("-", "_")](args, pair, random.Random(args.seed))
        return 0 if bad == 0 else 1
    finally:
        pair.close()


if __name__ == "__main__":
    sys.exit(main())
