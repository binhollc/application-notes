r"""NVMe-MI 2.2 Appendix C example messages, over MCTP over SMBus on the I3C port.

NVM Express Management Interface 2.2, Appendix C (unchanged from 2.1) lists example messages
between a Management Controller (the host, 2-Wire address 20h) and a
Management Endpoint (the SSD, 3Ah). Those are 8-bit wire addresses: the 7-bit
addresses the SDK takes are 0x10 and 0x1D. The spec shows 21h inside each
packet because the source-address byte carries a 1 in bit 0 (DSP0237).

This module builds every Appendix C byte string from its fields (MCTP header,
NVMe-MI header, CRC-32C Message Integrity Check, SMBus PEC);
``tests/unit/examples/test_nvme_mi_appendix_c_example.py`` asserts each one
equals the spec byte for byte. Examples 1-9 are MCTP over SMBus; ``--i3c``
runs Examples 10-13 (ENTDAA, SETMWL/SETMRL, MCTP over I3C with IBI MDB AEh).

Roles, one Supernova each, on the same I3C-port bus:

* default: the host. Arms a raw I3C target at 0x10 (every Block Write
  arrives whole as one event), turns on SMBus writes as a target, sends the
  requests of Examples 1, 3, 5, 7, 8, 9 to 0x1D and checks each response's
  PEC, MIC and, where the spec gives every byte (2, 4, 6, 7), the bytes.
* ``--endpoint``: a stand-in SSD at 0x1D that answers each request with the
  Appendix C response, for a two-Supernova bench.
* ``--i3c``: the I3C controller. ENTDAA assigns 30h to the endpoint (Example
  10), SETMWL/SETMRL set 250 (11), then each Example 12/13 request goes out as
  a private write; the endpoint's IBI (MDB AEh) is answered with a private
  read, checked against the spec's bytes.
* ``--i3c --endpoint``: an I3C target with the spec's PID, BCR and DCR. It
  stores each response where the controller's next read starts and raises
  the IBI.

Where the Supernova target differs from an SSD in Examples 10-13:
* Example 10 prints the assigned address as 60h; with ENTDAA's odd-parity bit
  in bit 0, address 30h goes on the wire as 61h. The script reports both.
* Example 11 prints SETMRL/GETMRL with 2 length bytes; DSP0233 5.4.2 also
  requires the IBI payload size, so the script sends it as a third byte (1)
  and checks it when GETMRL returns it. A Supernova endpoint returns only the
  2 length bytes; the script prints a NOTE for that.
* The target's memory layout reads a write's first 2 bytes as a register
  address: the request's 01h 00h, so the request lands at offset 1 and the
  next read starts where it ended. The endpoint writes the response there.
* The target cannot end a read at the end of the message (T-bit), so the
  controller reads exactly the response's length rather than up to MRL.

The spec's bytes are sent as printed, including inconsistencies a real SSD
may reject: the single-packet requests of Examples 7-9 and 12-13 carry flags
8Bh (SOM without EOM); Examples 8, 9, 12, 13 set NMP 10h (NMIMT 2h, NVMe Admin) for
NVMe-MI command opcodes 05h/02h, and Example 8 requests F0h (240) bytes of
VPD while its title and response carry 232. Examples 9 and 13 send opcode
02h, which Figure 68 names Controller Health Status Poll, not Read NVMe-MI
Data Structure (00h).

Run it with, one Supernova each, on the same I3C-port bus::

    python nvme_mi_appendix_c.py --serial SSD_SIDE_SERIAL --endpoint &
    python nvme_mi_appendix_c.py --serial HOST_SERIAL

Add ``--i3c`` to both commands for Examples 10-13.
"""

import argparse
import queue
import struct
import sys
from pathlib import Path
from typing import NamedTuple

from pycosmicsdk import (
    CosmicError,
    CosmicTimeoutError,
    Device,
    DeviceNotFoundError,
    I2cOpenDrainRate,
    I3cIbiNotification,
    I3cOpenDrainRate,
    I3cPushPullRate,
    I3cTargetBusEventKind,
    I3cTargetConfiguration,
    I3cTargetInfo,
    I3cTargetMemoryLayout,
    I3cTransferFlags,
    StatusCode,
)




def i3c_set_voltage(i3c, voltage_mv: int) -> None:
    """Set the I3C port rail; run on the bus supply if another adapter already powers it."""
    try:
        i3c.set_voltage(voltage_mv=voltage_mv)
    except CosmicError as exc:
        if exc.status_code != StatusCode.FW_EXTERNAL_VOLTAGE_DETECTED:
            raise
        i3c.use_external_voltage()


def print_payload(label: str, data: bytes) -> None:
    """Print a byte string as hex."""
    print(f"{label} ({len(data)} B): {bytes(data).hex(' ')}")


def no_peer(reason) -> int:
    """Report that the other side did not answer; return exit code 1."""
    print(f"ERROR: no answer from the other Supernova ({reason})", file=sys.stderr)
    return 1


BUS_VOLTAGE_MV = 3300
SMBUS_HZ = 100_000
HOST = 0x10  # 20h on the wire
ENDPOINT = 0x1D  # 3Ah on the wire
I3C_DYNAMIC_ADDRESS = 0x30  # Examples 10-13
RESPONSE_TIMEOUT_S = 2.0
ENDPOINT_IDLE_S = 30.0

MCTP_SOM, MCTP_EOM, MCTP_TO = 0x80, 0x40, 0x08
NVME_MI_MESSAGE_TYPE = 0x84  # IC (MIC present) + MCTP message type 4h
# NMP byte: ROR (bit 7) | NMIMT (bits 6:3)
CONTROL_PRIMITIVE, MI_COMMAND, ADMIN_COMMAND, RESPONSE = 0x00, 0x08, 0x10, 0x80


def pec(data: bytes) -> int:
    """SMBus PEC: CRC-8, polynomial x^8 + x^2 + x + 1, over every byte on the wire."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crc32c(data: bytes) -> int:
    """CRC-32C (Castagnoli), the NVMe-MI Message Integrity Check algorithm."""
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x82F63B78 if crc & 1 else crc >> 1
    return crc ^ 0xFFFFFFFF


def nvme_mi_message(nmp: int, body: bytes) -> bytes:
    """MCTP message type, NMP, two reserved bytes, ``body``, then the MIC (little-endian)."""
    message = bytes([NVME_MI_MESSAGE_TYPE, nmp, 0, 0]) + body
    return message + struct.pack("<I", crc32c(message))


def mctp_flags(index: int, count: int, seq: int, tag: int, owner: bool, eom: bool = True) -> int:
    """MCTP header byte 3: SOM, EOM, packet sequence, Tag Owner, message tag."""
    return (
        (MCTP_SOM if index == 0 else 0)
        | (MCTP_EOM if eom and index == count - 1 else 0)
        | ((seq + index) & 3) << 4
        | (MCTP_TO if owner else 0)
        | (tag & 7)
    )


def smbus_packets(
    message: bytes,
    *,
    dest: int,
    src: int,
    seq: int,
    tag: int,
    owner: bool,
    mtu: int = 64,
    eom: bool = True,
) -> list[bytes]:
    """Each SMBus Block Write of one MCTP message as wire bytes, address byte first.

    MCTP endpoint IDs are 0 (Appendix C uses 2-Wire addresses only); MCTP
    header version 1. ``seq`` is the sequence number of the first packet.
    ``eom=False`` leaves EOM clear on the last packet, as Appendix C prints it
    in Examples 7-9 and 12-13.
    """
    chunks = [message[i : i + mtu] for i in range(0, len(message), mtu)]
    packets = []
    for i, chunk in enumerate(chunks):
        body = bytes([src << 1 | 1, 0x01, 0, 0, mctp_flags(i, len(chunks), seq, tag, owner, eom)])
        frame = bytes([dest << 1, 0x0F, len(body) + len(chunk)]) + body + chunk
        packets.append(frame + bytes([pec(frame)]))
    return packets


def i3c_packet(
    message: bytes, *, address: int, read: bool, seq: int, tag: int, owner: bool, eom: bool = True
) -> bytes:
    """One MCTP-over-I3C packet (DSP0233) as wire bytes: address, MCTP header, message, PEC."""
    flags = mctp_flags(0, 1, seq, tag, owner, eom)
    frame = bytes([address << 1 | read, 0x01, 0, 0, flags]) + message
    return frame + bytes([pec(frame)])


def admin_identify(ctrl_id: int, cns: int, offset: int, length: int) -> bytes:
    """NVMe Admin Identify request body: opcode, flags (DLEN+DOFST valid), CTLID, SQE Dwords."""
    dwords = [0] * 15  # Dwords 1-5, Data Offset, Data Length, Dwords 8-15
    dwords[5], dwords[6], dwords[9] = offset, length, cns
    return struct.pack("<BBH15I", 0x06, 0x03, ctrl_id, *dwords)


def mi_command(opcode: int, dword0: int = 0, dword1: int = 0) -> bytes:
    """NVMe-MI command body: opcode, 3 reserved bytes, NVMe Management Dwords 0 and 1."""
    return struct.pack("<B3xII", opcode, dword0, dword1)


SERIAL_NUMBER = b"AZ123456".ljust(20)  # Identify Controller bytes 23:04
HEALTH = bytes([0x38, 0xFF, 0x1E, 0x05, 0x01, 0x00, 0x00, 0x00])  # Example 4 status
NSHDS = bytes.fromhex("34ff250a00010000")  # Example 13's data, reused for Example 9
VPD8 = bytes.fromhex("01000000010b00f3")  # Example 12's data
VPD232 = bytes(range(232))  # stand-in content: the spec shows only "..." for Example 8


class Exchange(NamedTuple):
    """One Appendix C request and its response, both as wire packets."""

    number: int
    title: str
    request: list[bytes]
    response: list[bytes]
    response_exact: bool  # False when the spec prints "..." / "xxh" for the response body


def _req(message: bytes, seq: int, tag: int = 3, eom: bool = True) -> list[bytes]:
    """A request from the host (20h) to the endpoint (3Ah); Tag Owner set."""
    return smbus_packets(message, dest=ENDPOINT, src=HOST, seq=seq, tag=tag, owner=True, eom=eom)


def _rsp(message: bytes, seq: int, tag: int = 3) -> list[bytes]:
    """A response from the endpoint to the host, at the 250-byte unit Example 7 sets."""
    return smbus_packets(message, dest=HOST, src=ENDPOINT, seq=seq, tag=tag, owner=False, mtu=250)


def _ok(nmp: int, data: bytes = b"") -> bytes:
    """Response body: Status 00h (Success), 3 reserved bytes, then ``data``."""
    return nvme_mi_message(RESPONSE | nmp, bytes(4) + data)


SMBUS_EXCHANGES = [
    Exchange(
        1,
        "Identify Controller, serial number (2-packet request) -> Example 2",
        _req(nvme_mi_message(ADMIN_COMMAND, admin_identify(1, 1, 4, 0x14)), seq=0),
        smbus_packets(
            _ok(ADMIN_COMMAND, bytes(12) + SERIAL_NUMBER),
            dest=HOST,
            src=ENDPOINT,
            seq=0,
            tag=3,
            owner=False,
        ),
        True,
    ),
    Exchange(
        3,
        "NVM Subsystem Health Status Poll, clear CCS -> Example 4",
        _req(nvme_mi_message(MI_COMMAND, mi_command(0x01, 0, 1 << 31)), seq=2),
        _rsp(_ok(MI_COMMAND, HEALTH), seq=1),
        True,
    ),
    Exchange(
        5,
        "Replay Control Primitive, tag 45h -> Example 6 (acknowledgement, then the replay)",
        _req(nvme_mi_message(CONTROL_PRIMITIVE, bytes([0x04, 0x45, 0, 0])), seq=3, tag=4),
        # Example 6 is two Response Messages: the acknowledgement the spec prints, then
        # the Example 4 response replayed from offset 0 (described, not printed), here
        # with the next packet sequence number and the Control Primitive's MCTP tag.
        _rsp(nvme_mi_message(RESPONSE | CONTROL_PRIMITIVE, bytes([0, 0x45, 1, 0])), seq=2, tag=4)
        + _rsp(_ok(MI_COMMAND, HEALTH), seq=3, tag=4),
        True,
    ),
    Exchange(
        7,
        "Configuration Set, MCTP Transmission Unit Size 250",
        _req(nvme_mi_message(MI_COMMAND, mi_command(0x03, 0x03, 250)), seq=0, eom=False),
        _rsp(_ok(MI_COMMAND), seq=1),
        True,
    ),
    Exchange(
        8,
        "VPD Read, 232 bytes (single 250-byte response packet)",
        _req(nvme_mi_message(ADMIN_COMMAND, mi_command(0x05, 0, 0xF0)), seq=0, eom=False),
        _rsp(_ok(MI_COMMAND, VPD232), seq=1),
        False,
    ),
    Exchange(
        9,
        "Read NVMe-MI Data Structure (Basic Management-like data)",
        _req(nvme_mi_message(ADMIN_COMMAND, mi_command(0x02)), seq=0, eom=False),
        _rsp(_ok(MI_COMMAND, NSHDS), seq=1),
        False,
    ),
]

# Examples 10-13: MCTP over I3C.
I3C_PID = (0x1234 << 33 | 0x01020304).to_bytes(6, "big")  # MIPI MID 1234h, device 01020304h
I3C_BCR, I3C_DCR = 0x06, 0xCC
I3C_MWL = I3C_MRL = 250
I3C_IBI_PAYLOAD = 1  # the MCTP IBI carries only its mandatory data byte AEh
I3C_EXAMPLE_12 = (
    i3c_packet(
        nvme_mi_message(ADMIN_COMMAND, mi_command(0x05, 0, 8)),
        address=I3C_DYNAMIC_ADDRESS,
        read=False,
        seq=0,
        tag=3,
        owner=True,
        eom=False,
    ),
    i3c_packet(
        _ok(MI_COMMAND, VPD8), address=I3C_DYNAMIC_ADDRESS, read=True, seq=1, tag=3, owner=False
    ),
)
I3C_EXAMPLE_13 = (
    i3c_packet(
        nvme_mi_message(ADMIN_COMMAND, mi_command(0x02)),
        address=I3C_DYNAMIC_ADDRESS,
        read=False,
        seq=0,
        tag=3,
        owner=True,
        eom=False,
    ),
    i3c_packet(
        _ok(MI_COMMAND, NSHDS), address=I3C_DYNAMIC_ADDRESS, read=True, seq=1, tag=3, owner=False
    ),
)
I3C_MCTP_IBI_MDB = 0xAE  # IBI "61h AEh": the endpoint's address (read) + MCTP mandatory data byte
I3C_EXCHANGES = {12: I3C_EXAMPLE_12, 13: I3C_EXAMPLE_13}


def entdaa_address_byte(address: int) -> int:
    """An ENTDAA-assigned address as sent: 7 bits, then odd parity in bit 0."""
    return address << 1 | (bin(address).count("1") + 1) % 2


def check_packet(wire: bytes) -> tuple[int, bytes]:
    """Verify one SMBus packet's PEC; return (MCTP flags, payload)."""
    if len(wire) < 9 or wire[1] != 0x0F or wire[2] != len(wire) - 4:
        raise ValueError(f"not an MCTP-over-SMBus packet: {wire[:4].hex()}... ({len(wire)} bytes)")
    if pec(wire[:-1]) != wire[-1]:
        raise ValueError(f"PEC mismatch: {wire[-1]:02x}, expected {pec(wire[:-1]):02x}")
    return wire[7], wire[8:-1]


def receive_message(target, own_address: int, timeout: float) -> list[bytes]:
    """Collect Block Writes to ``own_address`` from SOM to EOM; check PEC and MIC."""
    packets: list[bytes] = []
    while True:
        event = target.wait_for_event(timeout=timeout)
        wire = bytes([own_address << 1]) + bytes(event.payload)
        flags, _ = check_packet(wire)
        if flags & MCTP_SOM:
            packets = []
        elif not packets:
            continue  # the tail of an earlier message, sent before this one's SOM
        packets.append(wire)
        if flags & MCTP_EOM:
            break
    message = b"".join(check_packet(p)[1] for p in packets)
    if crc32c(message[:-4]) != struct.unpack("<I", message[-4:])[0]:
        raise ValueError("MIC (CRC-32C) mismatch")
    return packets


def arm(dev: Device, address: int, step: int):
    """Arm a raw I3C target at ``address`` with SMBus writes on; return (i3c, target)."""
    i3c = dev.i3c()
    i3c_set_voltage(i3c, BUS_VOLTAGE_MV)
    target = dev.i3c_target()
    target.initialize(
        memory_layout=I3cTargetMemoryLayout.MEMORY_RAW_1024_BYTES,
        pid=bytes.fromhex("0F0000000002"),
        bcr=0x00,
        dcr=0x00,
        static_address=address,
        max_write_length=1024,
        max_read_length=1024,
    )
    state = target.enable_smbus_writes(SMBUS_HZ)
    print(f"[step {step}] raw target at 0x{address:02x}, SMBus writes at {state.frequency_hz} Hz")
    return i3c, target


def run_host(dev: Device) -> int:
    """Send each SMBus request and check the response."""
    print("\n--- Step 2: arm the host address ---")
    i3c, target = arm(dev, HOST, 2)
    failures = 0
    for step, ex in enumerate(SMBUS_EXCHANGES, start=3):
        print(f"\n--- Step {step}: Example {ex.number}: {ex.title} ---")
        for packet in ex.request:
            i3c.legacy_i2c_write(ENDPOINT, packet[1:])
            print_payload(f"[step {step}] sent", packet)
        try:
            got = receive_message(target, HOST, RESPONSE_TIMEOUT_S)
            while len(got) < len(ex.response):  # Example 6: a second Response Message
                got += receive_message(target, HOST, RESPONSE_TIMEOUT_S)
        except CosmicTimeoutError as exc:
            if step == 3:
                return no_peer(exc)
            print(f"[step {step}] FAIL: no response", file=sys.stderr)
            failures += 1
            continue
        for packet in got:
            print_payload(f"[step {step}] received", packet)
        expected = ex.response if ex.response_exact else [p[:16] for p in ex.response]
        actual = got if ex.response_exact else [p[:16] for p in got]
        ok = actual == expected
        failures += not ok
        what = "spec bytes" if ex.response_exact else "PEC, MIC and the 16 printed bytes"
        print(f"[step {step}] {'OK' if ok else 'MISMATCH'}: {what}")
    target.disable_smbus_writes()
    if failures:
        print(f"ERROR: {failures} of {len(SMBUS_EXCHANGES)} examples failed", file=sys.stderr)
        return 1
    return 0


def run_endpoint(dev: Device) -> int:
    """Answer each Appendix C request with its response until the bus goes quiet."""
    print("\n--- Step 2: arm the endpoint address ---")
    i3c, target = arm(dev, ENDPOINT, 2)
    # ponytail: keyed on each request's last packet, not reassembled, because
    # the spec's single-packet requests never set EOM. A real stack reassembles.
    responses = {ex.request[-1]: ex for ex in SMBUS_EXCHANGES}
    print(f"\n--- Step 3: serve requests (stops after {ENDPOINT_IDLE_S:.0f} s idle) ---")
    served = 0
    while True:
        try:
            event = target.wait_for_event(timeout=ENDPOINT_IDLE_S)
        except CosmicTimeoutError:
            break
        packet = bytes([ENDPOINT << 1]) + bytes(event.payload)
        check_packet(packet)
        ex = responses.get(packet)
        if ex is None:
            continue  # first packet of Example 1, or not an Appendix C request
        for packet in ex.response:
            i3c.legacy_i2c_write(HOST, packet[1:])
        served += 1
        print(f"[step 3] answered Example {ex.number}")
    target.disable_smbus_writes()
    print(f"[step 3] {served} requests answered")
    return 0


def run_i3c_host(dev: Device) -> int:
    """Examples 10-13 as the I3C controller; return 0 when every check passed."""
    i3c = dev.i3c()
    i3c_set_voltage(i3c, BUS_VOLTAGE_MV)
    i3c.bring_up(
        push_pull_rate=I3cPushPullRate.PUSH_PULL_5_MHZ_DC_50,
        open_drain_rate=I3cOpenDrainRate.OPEN_DRAIN_400_KHZ,
        i2c_open_drain_rate=I2cOpenDrainRate.FAST_MODE,
    )
    failures = 0

    print("\n--- Step 2: Example 10: ENTDAA ---")
    seed = I3cTargetInfo(0, I3C_DYNAMIC_ADDRESS, I3C_PID, I3C_BCR, I3C_DCR, 0, 0, 0)
    try:
        table = i3c.init_bus(targets=[seed])
    except CosmicError as exc:
        return no_peer(exc)
    found = [t for t in table if t.pid == I3C_PID]
    if not found:
        return no_peer(f"no PID {I3C_PID.hex()}")
    da = found[0].dynamic_address
    ccc = i3c.ccc
    got = ccc.getpid(da) + bytes([ccc.getbcr(da), ccc.getdcr(da), entdaa_address_byte(da)])
    spec = I3C_PID + bytes([I3C_BCR, I3C_DCR, I3C_DYNAMIC_ADDRESS << 1])
    print_payload("[step 2] spec PID BCR DCR addr", spec)
    print_payload("[step 2] bus  PID BCR DCR addr", got)
    ok = got[:8] == spec[:8] and da == I3C_DYNAMIC_ADDRESS
    failures += not ok
    print(
        f"[step 2] {'OK' if ok else 'MISMATCH'}: Example 10 (address {da:02x}h; spec prints "
        f"{spec[8]:02x}h, odd parity makes it {got[8]:02x}h)"
    )

    print("\n--- Step 3: Example 11: SETMWL / SETMRL ---")
    ccc.setmwl_direct(da, I3C_MWL)
    # DSP0233 5.4.2: SETMRL/GETMRL also carry the IBI payload size (BCR bit 2 is set).
    # Appendix C prints only the 2 length bytes; this adds the third.
    ccc.setmrl_direct(da, I3C_MRL, ibi_length=I3C_IBI_PAYLOAD)
    mwl, getmrl = ccc.getmwl(da), ccc.getmrl(da)
    ibi_size = getmrl.ibi_payload_size
    ok = (mwl, getmrl.max_read_length) == (I3C_MWL, I3C_MRL) and ibi_size in (None, I3C_IBI_PAYLOAD)
    failures += not ok
    print(
        f"[step 3] {'OK' if ok else 'MISMATCH'}: Example 11 (GETMWL {mwl}, "
        f"GETMRL {getmrl.max_read_length}, IBI payload {ibi_size})"
    )
    if ibi_size is None:
        # A Supernova endpoint answers GETMRL with the 2 length bytes only.
        print("[step 3] NOTE: GETMRL carried no IBI payload size, which DSP0233 5.4.2 requires")

    i3c.set_target_configuration(da, I3cTargetConfiguration(ibi_request=True, daa_use_entdaa=True))
    ibis: queue.Queue[I3cIbiNotification] = queue.Queue()
    with dev.subscribe(I3cIbiNotification, ibis.put):
        for step, (number, (request, response)) in enumerate(I3C_EXCHANGES.items(), start=4):
            print(f"\n--- Step {step}: Example {number}: MCTP over I3C ---")
            i3c.sdr_write(da, request[1:], flags=I3cTransferFlags.NONE)
            print_payload(f"[step {step}] sent", request)
            try:
                ibi = ibis.get(timeout=RESPONSE_TIMEOUT_S)
            except queue.Empty:
                print(f"[step {step}] FAIL: no IBI", file=sys.stderr)
                failures += 1
                continue
            mdb = ibi.payload[:1] == bytes([I3C_MCTP_IBI_MDB])
            ibi_ok = ibi.accepted and ibi.address == da and mdb
            print_payload(f"[step {step}] IBI from {ibi.address:02x}h, MDB", ibi.payload)
            # ponytail: reads the known length; an SSD ends the read (T-bit), see the docstring.
            data = i3c.sdr_read(da, len(response) - 1, flags=I3cTransferFlags.NONE)
            got = bytes([da << 1 | 1]) + data
            print_payload(f"[step {step}] received", got)
            ok = ibi_ok and got == response
            failures += not ok
            what = f"IBI {'AEh' if ibi_ok else 'wrong'}, response "
            what += "spec bytes" if got == response else "differs"
            print(f"[step {step}] {'OK' if ok else 'MISMATCH'}: Example {number} ({what})")
    if failures:
        print(f"ERROR: {failures} of 4 examples failed", file=sys.stderr)
        return 1
    return 0


def run_i3c_endpoint(dev: Device) -> int:
    """Answer Examples 12-13 as an I3C target: response into memory, then IBI MDB AEh."""
    print("\n--- Step 2: arm the I3C target ---")
    i3c_set_voltage(dev.i3c(), BUS_VOLTAGE_MV)
    target = dev.i3c_target()
    target.initialize(
        memory_layout=I3cTargetMemoryLayout.MEMORY_1_BYTE_X_1024_REGS,
        pid=I3C_PID,
        bcr=I3C_BCR,
        dcr=I3C_DCR,
        static_address=0,
    )
    responses = {req[1:]: (number, rsp) for number, (req, rsp) in I3C_EXCHANGES.items()}
    print(f"\n--- Step 3: serve requests (stops after {ENDPOINT_IDLE_S:.0f} s idle) ---")
    served = 0
    while True:
        try:
            # Short wait once both are served: just long enough to log the last IBI and read.
            event = target.wait_for_event(timeout=1.0 if served == 2 else ENDPOINT_IDLE_S)
        except CosmicTimeoutError:
            break
        if event.kind is not I3cTargetBusEventKind.WRITE_TRANSFER:
            print(f"[step 3] {getattr(event.kind, 'name', event.kind)} result={event.result!r}")
            continue
        # The layout took the request's first 2 bytes (01h 00h) as a register address, LSB first.
        request = event.memory_address.to_bytes(2, "little") + bytes(event.payload)
        if request not in responses:
            continue
        number, response = responses[request]
        target.write_memory(event.memory_address + len(event.payload), response[1:])
        target.request_ibi(I3C_MCTP_IBI_MDB)
        served += 1
        print(f"[step 3] Example {number}: response stored, IBI AEh raised")
    print(f"[step 3] {served} requests answered")
    return 0


def main() -> int:
    """Play the host (default) or the endpoint; return a process exit code."""
    args = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    args.add_argument("--serial", required=True, help="serial number of this Supernova")
    args.add_argument("--endpoint", action="store_true", help="play the SSD at 0x1D")
    args.add_argument("--i3c", action="store_true", help="Examples 10-13 over I3C instead")
    parsed = args.parse_args()
    endpoint = parsed.endpoint
    run = {
        (False, False): run_host,
        (False, True): run_endpoint,
        (True, False): run_i3c_host,
        (True, True): run_i3c_endpoint,
    }[parsed.i3c, endpoint]

    serial = parsed.serial
    try:
        print("[connect] opening device...")
        with Device.open(serial=serial) as dev:
            print("[connect] OK")
            print("\n--- Step 1: device info ---")
            print(f"[connect] {dev.info}")
            code = run(dev)
    except DeviceNotFoundError as exc:
        return no_peer(exc)
    except (CosmicError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    if code == 0:
        print("\n[done] all steps completed successfully")
    return code


if __name__ == "__main__":
    sys.exit(main())
