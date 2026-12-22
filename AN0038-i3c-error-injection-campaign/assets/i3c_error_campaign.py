"""i3c_error_campaign.py: run every I3C error-injection recipe of a Binho Supernova against one target.

A Binho Supernova (firmware 4.8.0 or later) is the controller. The campaign is a list of cases, one
injected frame each, grouped by family:

  te      the seven MIPI I3C SDR target errors, TE0-TE6 (one case each; AN0031-AN0037 cover them in depth)
  tbit    a register write with the T-bit of each written byte inverted, forced to 0 and forced to 1
  stall   a register write with SCL held low after each bit of each written byte
  spike   a register write with a 20 ns SCL spike after each bit of each written byte
  sdalow  GETPID with the controller driving SDA low on each bit the target sends as 1
  misc    ENTDAA stopped before the address, a Target Reset Pattern, reads ended early by the controller

For each case and round the script sends the frame, then the recovery the specification gives for
it, then a final check: GETBCR must return the BCR and GETPID the PID read at the start (a second
target on the bus cannot pass for the first). Before each injected register write it writes zeros
there, and after it reads the register back, so a target that kept a corrupted write shows the new
value; it also reads the other --restore registers, so a write redirected by a corrupted register
byte shows, and writes them back. It prints one line per case and, with --csv, writes the same
rows to a file. Each case has a kind: protocol fault, electrical fault, timing stress, transaction
boundary, recovery operation, or control (a forced T-bit equal to the correct parity).

--getstatus runs a separate experiment instead: for a few write cases, GETSTATUS right before and
twice right after the injected frame, before any other transfer, then the read-back.

    python i3c_error_campaign.py --controller SERIAL --list
    python i3c_error_campaign.py --controller SERIAL --family te tbit --rounds 20
    python i3c_error_campaign.py --controller SERIAL --rounds 5 --rate 1 12.5 --csv campaign.csv
    python i3c_error_campaign.py --controller SERIAL --getstatus --rate 1 12.5 --rounds 20

Exit status 0 when the final check passed in every round of every case.
--list prints the cases without opening a device; --self-check verifies the case list offline.
"""

import argparse
import csv
import sys
import time

GETBCR, GETPID, DISEC, DISEC_BCAST = 0x8E, 0x8D, 0x81, 0x01
RATES = ("1", "12.5")
FAMILIES = ("te", "tbit", "stall", "spike", "sdalow", "misc")


def cases(write_length, stall_us, pid=bytes(6)):
    """Every case as (family, name, recipe, recovery). recipe holds error_injection_run's arguments
    with the op as a name and the target address left out; recovery is 'none', 'hdr-exit' or 'daa'.

    The register write is [register, payload...]; write_length counts the register byte too."""
    out = []
    add = lambda fam, name, rec, recovery="none": out.append((fam, name, rec, recovery))

    # TE0-TE6, the forms the series AN0031-AN0037 uses
    add("te", "TE0 7Fh/W", dict(op="BAD_HEADER", address=0x7F, data=[0]), "hdr-exit")
    add("te", "TE0 7Eh/R", dict(op="BAD_HEADER", address=0x7E, data=[1]), "hdr-exit")
    add("te", "TE1 GETBCR CCC parity", dict(op="GETBCR", tbit_byte=0), "hdr-exit")
    add("te", "TE2 write data parity", dict(op="PRIVATE_WRITE", write=True, tbit_byte=1))
    add("te", "TE3 ENTDAA address parity", dict(op="ENTDAA_BAD_PARITY"), "daa")
    add("te", "TE4 ENTDAA 7Eh/W after Sr", dict(op="ENTDAA_BAD_HEADER", data=[0xFC]), "daa")
    add("te", "TE5 GETBCR addressed with W", dict(op="DIRECT_CCC_RNW", ccc=GETBCR, data=[0]))
    add("te", "TE5 DISEC addressed with R", dict(op="DIRECT_CCC_RNW", ccc=DISEC, data=[1]))
    ones = [(i, b) for i, v in enumerate(pid) for b in range(8) if v & (0x80 >> b)]
    if ones:
        add("te", "TE6 GETPID SDA low", dict(op="READ_SDA_LOW", ccc=GETPID, read_length=6,
                                              inject_byte=ones[0][0], inject_bit=ones[0][1]))

    # one fault per frame, at every position the firmware accepts
    for byte in range(write_length):
        for mode in ("INVERTED", "FORCE_0", "FORCE_1"):
            add("tbit", f"T-bit byte {byte} {mode.lower()}",
                dict(op="PRIVATE_WRITE", write=True, tbit_byte=byte, tbit_mode=mode))
        for bit in range(8):
            for us in stall_us:
                add("stall", f"stall {us} us byte {byte} bit {7 - bit}",
                    dict(op="WRITE_STALL", write=True, inject_byte=byte, inject_bit=bit, stall_us=us))
            add("spike", f"spike byte {byte} bit {7 - bit}",
                dict(op="WRITE_SPIKE", write=True, inject_byte=byte, inject_bit=bit))
    for byte, bit in ones:
        add("sdalow", f"GETPID byte {byte} bit {7 - bit}",
            dict(op="READ_SDA_LOW", ccc=GETPID, read_length=6, inject_byte=byte, inject_bit=bit))

    add("misc", "ENTDAA without address", dict(op="ENTDAA_NO_ASSIGN"), "daa")
    add("misc", "Target Reset Pattern", dict(op="PATTERN", data=[1]), "daa")
    add("misc", "HDR Exit Pattern", dict(op="PATTERN", data=[0]))
    add("misc", "private read ended after 1 byte", dict(op="PRIVATE_READ", read_length=1))
    add("misc", "GETPID ended after 2 bytes", dict(op="DIRECT_GET", ccc=GETPID, read_length=2))
    add("misc", "DISEC broadcast, T-bit inverted", dict(op="BROADCAST_CCC", ccc=DISEC_BCAST, data=[0], tbit_byte=0),
        "hdr-exit")
    return out


def kind_of(fam, name, note=""):
    """The kind of a case, for the report: what the frame does to the bus."""
    if note.startswith("control"):
        return "control"
    if fam in ("spike", "sdalow") or name.startswith("TE6"):
        return "electrical fault"
    if fam == "stall":
        return "timing stress"
    if "Pattern" in name:
        return "recovery operation"
    if name.startswith(("ENTDAA without", "private read ended", "GETPID ended")):
        return "transaction boundary"
    return "protocol fault"


# --getstatus: (case name, why); write cases whose read-back differs, plus a control
GETSTATUS_CASES = [
    ("T-bit byte 0 inverted", "parity error on the register byte; read-back 0000h"),
    ("T-bit byte 1 inverted", "parity error on a data byte (TE2); read-back 1100h"),
    ("T-bit byte 1 force_1", "control: forced T-bit equal to the correct parity"),
    ("spike byte 0 bit 7", "glitch on the register byte; read-back 0000h"),
    ("spike byte 1 bit 0", "glitch after bit 0 of 11h; read-back 1190h"),
    ("spike byte 2 bit 0", "glitch in the last byte; read-back 1120h"),
]


def self_check():
    """Offline: every case stays inside the limits fw 4.8.0 checks, and the counts add up."""
    pid = bytes.fromhex("0236152A0090")
    c = cases(3, (10, 100), pid)
    ones = sum(bin(v).count("1") for v in pid)
    fam = {f: sum(1 for x in c if x[0] == f) for f in FAMILIES}
    assert fam == {"te": 9, "tbit": 9, "stall": 48, "spike": 24, "sdalow": ones, "misc": 6}, fam
    for _, name, r, _ in c:
        assert 0 <= r.get("tbit_byte", 0) < 8, name
        assert 0 <= r.get("inject_byte", 0) < (r.get("read_length") or 8), name
        assert 0 <= r.get("inject_bit", 0) < 8, name
        assert r["op"] != "WRITE_STALL" or 1 <= r["stall_us"] <= 100, name
        assert r.get("read_length", 1) <= 16 and len(r.get("data", [])) <= 8, name
        assert r["op"] != "BROADCAST_CCC" or r["ccc"] in (0x00, 0x01, 0x06), name  # ENEC, DISEC, RSTDAA broadcast
    assert len(cases(8, (1,))) > len(c) - fam["sdalow"]  # longer writes add positions
    payload = bytes([0x02, 0x11, 0x22])  # the default write: three of the nine T-bit cases force the correct parity
    assert [1 ^ (bin(b).count("1") & 1) for b in payload] == [0, 1, 1]
    kinds = {}
    for f, name, _, _ in c:
        k = kind_of(f, name, "control" if name in ("T-bit byte 0 force_0", "T-bit byte 1 force_1",
                                                    "T-bit byte 2 force_1") else "")
        kinds[k] = kinds.get(k, 0) + 1
    assert kinds == {"protocol fault": 15, "control": 3, "timing stress": 48, "electrical fault": 1 + 24 + ones,
                     "transaction boundary": 3, "recovery operation": 2}, kinds
    names = {x[1] for x in c}
    assert all(n in names for n, _ in GETSTATUS_CASES)
    print(f"self-check ok: {len(c)} cases, {kinds}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--controller", help="Supernova serial number (full)")
    ap.add_argument("--family", nargs="+", choices=FAMILIES, default=list(FAMILIES))
    ap.add_argument("--rate", nargs="+", choices=RATES, default=["1"], help="SCL rate of the error frame, MHz")
    ap.add_argument("--rounds", type=int, default=5)
    ap.add_argument("--pid", help="the target's 48-bit PID in hex; default: the target at --address")
    ap.add_argument("--address", type=lambda v: int(v, 0), default=0x08,
                    help="the target's dynamic address after ENTDAA, when --pid is not given")
    ap.add_argument("--register", type=lambda v: int(v, 16), default=0x02,
                    help="first register of the injected writes, hex; default: P3T1755 TLOW")
    ap.add_argument("--write-length", type=int, default=3, choices=range(2, 9),
                    help="bytes per injected write, register byte included (2-8)")
    ap.add_argument("--restore", default="01,02,03",
                    help="registers saved before the campaign and written back after it, hex, 2 bytes each "
                         "except the first; default: P3T1755 configuration, TLOW, THIGH")
    ap.add_argument("--stall-us", type=int, nargs="+", default=[10, 100], help="SCL stall lengths, 1-100 us")
    ap.add_argument("--voltage", type=int, default=3300, help="bus voltage, mV")
    ap.add_argument("--csv", help="also write the rows to this CSV file")
    ap.add_argument("--list", action="store_true", help="print the cases and exit")
    ap.add_argument("--self-check", action="store_true", help="verify the case list offline and exit")
    ap.add_argument("--getstatus", action="store_true",
                    help="GETSTATUS before and after the frame for the write cases in GETSTATUS_CASES, instead of the campaign")
    a = ap.parse_args()
    if a.self_check:
        self_check()
        return 0
    pid = bytes.fromhex(a.pid) if a.pid else bytes.fromhex("0236152A0090")
    todo = [c for c in cases(a.write_length, a.stall_us, pid) if c[0] in a.family]
    if a.list:
        for fam, name, rec, recovery in todo:
            print(f"{fam:7} {name:36} recovery {recovery:8} {rec}")
        print(f"{len(todo)} cases x {len(a.rate)} rates x {a.rounds} rounds")
        return 0
    if not a.controller:
        ap.error("--controller is required unless --list or --self-check")
    if a.getstatus:
        todo = [c for c in cases(a.write_length, a.stall_us, pid) if c[1] in dict(GETSTATUS_CASES)]
    return run(a, todo)


def run(a, todo):
    import pycosmicsdk as p
    from i3c_target_errors import start, address_of, attempt  # AN0031, shipped beside this script

    rate_of = {"1": p.I3cErrorInjectionRate.RATE_1MHZ, "12.5": p.I3cErrorInjectionRate.RATE_12_5MHZ}
    regs = [int(r, 16) for r in a.restore.split(",")] if a.restore else []
    rows, ok_all = [], True
    t0 = time.monotonic()
    with p.Device.open(serial=a.controller) as dev:
        i3c, targets = start(dev, a.voltage)
        pid = bytes.fromhex(a.pid) if a.pid else next(
            (bytes(t.pid) for t in targets if t.dynamic_address == a.address), None)
        address = address_of(targets, pid) if pid else None
        if address is None:
            print(f"target not found; ENTDAA assigned {[(hex(t.dynamic_address), bytes(t.pid).hex()) for t in targets]}")
            return 1
        if not a.pid and not a.getstatus:  # the TE6/sdalow positions depend on the real PID
            todo = [c for c in cases(a.write_length, a.stall_us, pid) if c[0] in a.family]
        bcr = i3c.ccc.getbcr(address)
        saved = {r: i3c.sdr_read(address, 1 if i == 0 else 2, subaddress=bytes([r])) for i, r in enumerate(regs)}
        payload = bytes([a.register]) + bytes(range(0x11, 0x11 * a.write_length, 0x11))[: a.write_length - 1]
        others = {r: v for r, v in saved.items() if r != a.register}

        def final_check():  # BCR and PID: the right target answers, not just a target
            return (attempt(i3c.ccc.getbcr, address) == bcr and
                    bytes(attempt(i3c.ccc.getpid, address) or b"") == pid)

        def others_changed():  # a corrupted register byte can redirect the write; put them back
            moved = []
            for r, v in others.items():
                now = attempt(i3c.sdr_read, address, len(v), subaddress=bytes([r]))
                if now != v:
                    moved.append(f"{r:02X}h={now.hex() if isinstance(now, bytes) else now}")
                    i3c.sdr_write(address, bytes([r]) + v)
            return moved

        print(f"target {address:#04x} PID {pid.hex()} BCR {bcr:02X}h, {len(todo)} cases, rates {a.rate}, "
              f"{a.rounds} rounds" + (", GETSTATUS experiment" if a.getstatus else ""))
        try:
            if a.getstatus:
                rows = getstatus_run(a, i3c, p, todo, address, payload, rate_of, others_changed)
                return 0

            for fam, name, rec, recovery in todo:
                for rate in a.rate:
                    first = final = 0
                    held, moved = {}, {}
                    note = ""
                    if "tbit_mode" in rec:  # a forced T-bit equal to the odd parity is no error: a control
                        good = 1 ^ (bin(payload[rec["tbit_byte"]]).count("1") & 1)
                        if rec["tbit_mode"] == f"FORCE_{good}":
                            note = "control (forced T-bit = correct parity)"
                    for _ in range(a.rounds):
                        if rec.get("write"):  # a known value first, so a kept corrupted write shows on read-back
                            i3c.sdr_write(address, bytes([a.register]) + bytes(a.write_length - 1))
                        kw = {k: v for k, v in rec.items() if k not in ("op", "write", "tbit_mode")}
                        if rec.get("write"):
                            kw["data"] = payload
                        if "tbit_mode" in rec:
                            kw["tbit_mode"] = getattr(p.I3cErrorInjectionTbitMode, rec["tbit_mode"])
                        kw.setdefault("address", address)
                        i3c.error_injection_run(getattr(p.I3cErrorInjectionOp, rec["op"]),
                                                rate=rate_of[rate], **kw)
                        first += attempt(i3c.ccc.getbcr, address) == bcr
                        if recovery == "hdr-exit":
                            i3c.hdr_exit_pattern()
                        elif recovery == "daa":
                            address = address_of(i3c.init_bus(), pid) or address
                        ok = final_check()
                        final += ok
                        if ok and rec.get("write"):
                            got = attempt(i3c.sdr_read, address, a.write_length - 1, subaddress=bytes([a.register]))
                            key = got.hex() if isinstance(got, bytes) else got
                            held[key] = held.get(key, 0) + 1
                            for m in others_changed():
                                moved[m] = moved.get(m, 0) + 1
                        if not ok:
                            i3c.hdr_exit_pattern()
                            address = address_of(i3c.init_bus(), pid) or address  # put the bus back
                    ok_all &= final == a.rounds
                    rows.append(dict(family=fam, case=name, kind=kind_of(fam, name, note), rate_mhz=rate,
                                     recovery=recovery, rounds=a.rounds, first_getbcr=first, final_check=final,
                                     register_after=" ".join(f"{k}:{v}" for k, v in sorted(held.items())),
                                     other_registers_changed=" ".join(f"{k}:{v}" for k, v in sorted(moved.items())),
                                     note=note))
                    print(f"  {fam:7} {name:36} {rate:>4} MHz  first GETBCR {first:3}/{a.rounds}  "
                          f"after recovery ({recovery}) {final:3}/{a.rounds}"
                          + (f"  register holds {held}" if held else "") + (f"  other registers {moved}" if moved else "")
                          + (f"  [{note}]" if note else ""))
        finally:
            for r, v in saved.items():
                i3c.sdr_write(address, bytes([r]) + v)
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print(f"{sum(r['final_check'] == r['rounds'] for r in rows)}/{len(rows)} rows recovered every round, "
          f"{time.monotonic() - t0:.0f} s")
    return 0 if ok_all else 1


def getstatus_run(a, i3c, p, todo, address, payload, rate_of, others_changed):
    """GETSTATUS (2 bytes, Protocol Error = bit 5 of the LSB) right before the frame and twice right
    after it, before any other transfer; then the read-back. Prints one line per case and rate."""
    from i3c_target_errors import attempt
    rows = []
    hx = lambda v: v.hex() if isinstance(v, bytes) else str(v)
    for fam, name, rec, _ in todo:
        for rate in a.rate:
            seen = {}
            for _ in range(a.rounds):
                i3c.sdr_write(address, bytes([a.register]) + bytes(a.write_length - 1))
                before = i3c.ccc.getstatus(address)
                kw = {k: v for k, v in rec.items() if k not in ("op", "write", "tbit_mode")}
                kw["data"] = payload
                if "tbit_mode" in rec:
                    kw["tbit_mode"] = getattr(p.I3cErrorInjectionTbitMode, rec["tbit_mode"])
                i3c.error_injection_run(getattr(p.I3cErrorInjectionOp, rec["op"]), address=address,
                                        rate=rate_of[rate], **kw)
                after1 = attempt(i3c.ccc.getstatus, address)
                after2 = attempt(i3c.ccc.getstatus, address)
                got = attempt(i3c.sdr_read, address, a.write_length - 1, subaddress=bytes([a.register]))
                moved = others_changed()
                key = f"{hx(before)} -> {hx(after1)}, {hx(after2)}; reg {hx(got)}" + (f"; {' '.join(moved)}" if moved else "")
                seen[key] = seen.get(key, 0) + 1
            why = dict(GETSTATUS_CASES)[name]
            for key, n in sorted(seen.items()):
                print(f"  {name:24} {rate:>4} MHz  GETSTATUS {key}  {n}/{a.rounds}   ({why})")
                rows.append(dict(case=name, rate_mhz=rate, rounds=a.rounds, count=n, observed=key, why=why))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    return rows


if __name__ == "__main__":
    sys.exit(main())
