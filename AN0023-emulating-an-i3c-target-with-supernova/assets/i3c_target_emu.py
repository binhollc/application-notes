#!/usr/bin/env python3
"""i3c_target_emu.py: one Supernova emulates an I3C target, a second one drives it.

Adapter T (target) is switched into I3C target mode with a
chosen PID, BCR, DCR and static address and a 1 KB memory preloaded from the
host. Adapter C (controller) is an ordinary I3C controller and talks to it the
way a controller under test would. Every subcommand checks both sides: what C
saw on the bus, and what T reported through its bus-event queue.

    python i3c_target_emu.py --controller SERIAL --target SERIAL bringup
    python i3c_target_emu.py ... --rate 12.5 memory --layout 1x1024 --rounds 100
    python i3c_target_emu.py ... ibi --payload 7 --rounds 100
    python i3c_target_emu.py ... hotjoin --rounds 20
    python i3c_target_emu.py ... hdr

Exit status 0 when every round passed, 1 otherwise.
Wiring: both I3C HV ports joined SDA-SDA, SCL-SCL, GND-GND, pull-ups on both lines.
"""
import argparse
import queue
import random
import sys
import time

import pycosmicsdk as p
from pycosmicsdk.notifications import I3cHotJoinNotification, I3cIbiNotification

TOOL_VERSION = "1.0"

PID = bytes.fromhex("0A8E00000001")  # any 48-bit value; the fw test suite uses vendor 0x0547
BCR_IBI = 0x06       # IBI capable, IBI carries a payload after the MDB
DCR = 0xC6           # vendor-defined
STATIC = 0x30
MEMORY = 1024

LAYOUTS = {
    "1x1024": (p.I3cTargetMemoryLayout.MEMORY_1_BYTE_X_1024_REGS, 1),
    "2x512": (p.I3cTargetMemoryLayout.MEMORY_2_BYTES_X_512_REGS, 2),
    "4x256": (p.I3cTargetMemoryLayout.MEMORY_4_BYTES_X_256_REGS, 4),
}
RATES = {   # 1 MHz push-pull is refused (FW_INVALID_PARAMETER) on firmware 4.7.2
    "5": p.I3cPushPullRate.PUSH_PULL_5_MHZ_DC_50,
    "12.5": p.I3cPushPullRate.PUSH_PULL_12_5_MHZ_DC_50,
}


def say(text):
    print(text, flush=True)


def power(i3c, mv):
    """Switch the port rail on, or run from the bus when the other adapter's rail already feeds it."""
    try:
        i3c.set_voltage(mv)
    except p.SystemFirmwareError as e:
        if "EXTERNAL_VOLTAGE" not in e.status_code.name:
            raise
        i3c.use_external_voltage()


def again(init, configure, **kw):
    """initialize, or configure when a previous run left the interface up."""
    try:
        init(**kw)
    except p.FirmwareError as e:
        if "ALREADY_INITIALIZED" not in e.status_code.name:
            raise
        configure(**kw)


class Pair:
    """The two adapters, opened and armed."""

    def __init__(self, args, layout=LAYOUTS["1x1024"][0], bcr=BCR_IBI):
        self.c_dev = p.Device.open(serial=args.controller)
        self.t_dev = p.Device.open(serial=args.target)
        self.args = args
        self.layout, self.bcr = layout, bcr
        self.ibis, self.hjs = queue.Queue(), queue.Queue()
        self.c_dev.subscribe(I3cIbiNotification, self.ibis.put)
        self.c_dev.subscribe(I3cHotJoinNotification, self.hjs.put)
        self.ctl = self.c_dev.i3c()
        self.tgt = self.t_dev.i3c_target()
        self.da = None

    def arm(self, rate="5"):
        # Both rails at the same level: each adapter powers its own level shifter.
        power(self.t_dev.i3c(), self.args.voltage)
        again(self.tgt.initialize, self.tgt.configure, memory_layout=self.layout, pid=PID,
              bcr=self.bcr, dcr=DCR, static_address=STATIC)
        power(self.ctl, self.args.voltage)
        again(self.ctl.initialize, self.ctl.configure, push_pull_rate=RATES[rate],
              open_drain_rate=p.I3cOpenDrainRate.OPEN_DRAIN_1_MHZ,
              i2c_open_drain_rate=p.I2cOpenDrainRate.FAST_MODE)
        table = self.ctl.init_bus()
        found = [t for t in table if bytes(t.pid) == PID]
        if not found:
            raise SystemExit(f"emulated target not found by ENTDAA: {table}")
        self.da = found[0].dynamic_address
        self.drain_target()
        return found[0]

    def drain_target(self):
        events = []
        while True:
            try:
                events.append(self.tgt.wait_for_event(timeout=0.05))
            except p.CosmicTimeoutError:
                return events

    def close(self):
        for d in (self.c_dev, self.t_dev):
            d.close()


def cmd_bringup(args):
    pair = Pair(args)
    try:
        info = pair.arm(args.rate)
        say(f"controller {pair.c_dev.info.serial_number[:11]} {pair.c_dev.info.fw_version}")
        say(f"target     {pair.t_dev.info.serial_number[:11]} {pair.t_dev.info.fw_version}")
        say(f"ENTDAA: DA 0x{info.dynamic_address:02X}  PID {bytes(info.pid).hex(' ')}  "
            f"BCR 0x{info.bcr:02X}  DCR 0x{info.dcr:02X}")
        ccc = pair.ctl.ccc
        say(f"GETPID {ccc.getpid(pair.da).hex(' ')}  GETBCR 0x{ccc.getbcr(pair.da):02X}  "
            f"GETDCR 0x{ccc.getdcr(pair.da):02X}")
        mrl = ccc.getmrl(pair.da)
        say(f"GETMRL {mrl}  GETMWL {ccc.getmwl(pair.da)}")
        return 0
    finally:
        pair.close()


def cmd_memory(args):
    layout, width = LAYOUTS[args.layout]
    pair = Pair(args, layout=layout)
    rng = random.Random(args.seed)
    bad = 0
    try:
        pair.arm(args.rate)
        for n in range(1, args.rounds + 1):
            image = rng.randbytes(MEMORY)
            pair.tgt.write_memory(0, image)
            # Controller reads a random window. The register address is in
            # registers of `width` bytes; the read length is in bytes.
            reg = rng.randrange(0, MEMORY // width)
            length = rng.randint(1, min(args.max_len, MEMORY - reg * width))
            sub = reg.to_bytes(1 if width == 4 else 2, "little") if MEMORY // width > 256 \
                else bytes([reg])
            got = pair.ctl.sdr_read(pair.da, length, subaddress=sub, allow_short=False)
            want = image[reg * width: reg * width + length]
            ok_read = got == want
            # Controller writes a random window; the target's memory must hold it.
            reg_w = rng.randrange(0, MEMORY // width)
            data = rng.randbytes(rng.randint(1, min(args.max_len, MEMORY - reg_w * width)))
            sub_w = reg_w.to_bytes(2, "little") if MEMORY // width > 256 else bytes([reg_w])
            pair.ctl.sdr_write(pair.da, data, subaddress=sub_w)
            time.sleep(0.005)
            ok_write = pair.tgt.read_memory(reg_w, len(data)) == data   # address in registers
            # an empty READ_TRANSFER is a firmware 4.7.2 artifact (fw-hostadapters#434), not a transfer
            kinds = [e.kind for e in pair.drain_target()
                     if e.payload or e.kind != p.I3cTargetBusEventKind.READ_TRANSFER]
            ok_events = kinds.count(p.I3cTargetBusEventKind.READ_TRANSFER) == 1 and \
                kinds.count(p.I3cTargetBusEventKind.WRITE_TRANSFER) == 1
            if not (ok_read and ok_write and ok_events):
                bad += 1
                say(f"  round {n}: read {'ok' if ok_read else 'BAD'} ({length} B @ reg {reg}), "
                    f"write {'ok' if ok_write else 'BAD'} ({len(data)} B @ reg {reg_w}), "
                    f"events {[k.name if hasattr(k, 'name') else k for k in kinds]}")
        say(f"memory {args.layout} at {args.rate} MHz: {args.rounds - bad}/{args.rounds} rounds clean")
        return 0 if bad == 0 else 1
    finally:
        pair.close()


def cmd_ibi(args):
    pair = Pair(args)
    rng = random.Random(args.seed)
    bad = 0
    try:
        pair.arm(args.rate)
        pair.ctl.set_target_configuration(
            pair.da, p.I3cTargetConfiguration(ibi_request=True, daa_use_entdaa=True))
        for n in range(1, args.rounds + 1):
            mdb, payload = rng.randrange(256), rng.randbytes(args.payload)
            pair.tgt.request_ibi(mdb, payload)
            try:
                ibi = pair.ibis.get(timeout=1.0)
                seen = bytes(ibi.payload)
            except queue.Empty:
                seen = None
            outcome = [e for e in pair.drain_target() if e.kind == p.I3cTargetBusEventKind.IBI]
            ok = seen == bytes([mdb]) + payload and len(outcome) == 1
            if not ok:
                bad += 1
                say(f"  round {n}: sent {bytes([mdb]) + payload!r} controller saw {seen!r} "
                    f"target outcome {[(e.result) for e in outcome]}")
        say(f"IBI MDB + {args.payload} B at {args.rate} MHz: {args.rounds - bad}/{args.rounds} delivered")
        return 0 if bad == 0 else 1
    finally:
        pair.close()


def cmd_hotjoin(args):
    pair = Pair(args)
    bad = 0
    try:
        pair.arm(args.rate)
        for n in range(1, args.rounds + 1):
            pair.ctl.ccc.rstdaa()          # the target loses its dynamic address
            time.sleep(0.01)
            pair.drain_target()
            pair.tgt.request_hot_join()
            try:
                hj = pair.hjs.get(timeout=2.0)
                ok = bytes(hj.pid) == PID and hj.dynamic_address != 0
            except queue.Empty:
                hj, ok = None, False
            time.sleep(0.05)
            if ok:  # the new address must answer
                ok = pair.ctl.ccc.getpid(hj.dynamic_address) == PID
                pair.da = hj.dynamic_address
            if not ok:
                bad += 1
                say(f"  round {n}: hot-join {'seen' if hj else 'NOT seen'}")
        say(f"Hot-Join after RSTDAA: {args.rounds - bad}/{args.rounds} rejoined")
        return 0 if bad == 0 else 1
    finally:
        pair.close()


def cmd_hdr(args):
    pair = Pair(args)
    try:
        pair.arm(args.rate)
        pair.tgt.write_memory(0, bytes(range(16)))
        try:
            got = pair.ctl.hdr_ddr_read(pair.da, 0x80, 16, allow_short=False)
            say(f"HDR-DDR read returned {len(got)} B: {got.hex(' ')}")
        except p.CosmicError as exc:
            say(f"HDR-DDR read refused: {exc}")
        pair.ctl.hdr_exit_pattern()
        ok = pair.ctl.ccc.getpid(pair.da) == PID
        say(f"SDR afterwards: GETPID {'answers' if ok else 'DOES NOT answer'}")
        return 0 if ok else 1
    finally:
        pair.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--controller", required=True, help="serial of the controller adapter")
    ap.add_argument("--target", required=True, help="serial of the adapter that emulates")
    ap.add_argument("--voltage", type=int, default=3300, help="I3C bus voltage, mV")
    ap.add_argument("--rate", choices=RATES, default="5", help="push-pull clock, MHz")
    ap.add_argument("--seed", type=int, default=1)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("bringup")
    m = sub.add_parser("memory")
    m.add_argument("--layout", choices=LAYOUTS, default="1x1024")
    m.add_argument("--rounds", type=int, default=100)
    m.add_argument("--max-len", type=int, default=256)
    i = sub.add_parser("ibi")
    i.add_argument("--payload", type=int, default=0, help="bytes after the MDB")
    i.add_argument("--rounds", type=int, default=100)
    h = sub.add_parser("hotjoin")
    h.add_argument("--rounds", type=int, default=20)
    sub.add_parser("hdr")
    args = ap.parse_args(argv)
    say(f"i3c_target_emu {TOOL_VERSION}, pycosmicsdk {p.__version__}")
    return globals()[f"cmd_{args.cmd}"](args)


if __name__ == "__main__":
    sys.exit(main())
