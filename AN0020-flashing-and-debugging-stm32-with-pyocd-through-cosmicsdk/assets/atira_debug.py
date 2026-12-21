#!/usr/bin/env python3
"""Flash and debug a target through a Binho Atira, with the debug backend of your choice.

CosmicSDK drives the Atira's debug port through a debug backend: its own engine, or a
tool you installed (pyOCD, probe-rs). The calls are the same whichever is selected;
only the configuration differs. This tool is a thin command line over those calls,
through the SDK's C interface, so each command below is a few lines to read.

    python atira_debug.py probe
    python atira_debug.py power on --mv 3300
    python atira_debug.py power status
    python atira_debug.py --backend pyocd --tool <pyocd> --target stm32h503rbtx info
    python atira_debug.py --backend pyocd --tool <pyocd> --target stm32h503rbtx \\
        flash firmware/an00NN_image_a.bin --address 0x08000000
    python atira_debug.py ... reset
    python atira_debug.py ... step 5
    python atira_debug.py ... break 0x08000098 --hits 3 --read 0x20000000
    python atira_debug.py ... read 0x20000000 4
    python atira_debug.py ... read 0x20000000 4 --running
    python atira_debug.py power off

The global options select the backend and are the same for every command:

    --backend binho|pyocd|probe-rs   who drives the debug port (default: binho)
    --tool PATH                      the tool's executable, as you installed it
    --target NAME                    the tool's name for the part
    --pack PATH                      a CMSIS pack for pyOCD to use (optional)
    --flm PATH                       binho only: the part's flash algorithm (.FLM)

The first three can be set once in the environment instead, as ATIRA_DEBUG_BACKEND,
ATIRA_DEBUG_TOOL and ATIRA_DEBUG_TARGET. This tool reads them; the SDK itself reads
no environment variable.

Each command is one debug session: attach, do the thing, let the core run, detach.
Breakpoints do not outlive a session, which is why `break` waits for its own hits.

Requires the debug probe library of CosmicSDK (libdebugprobe) built with the debug
backend calls. Point --lib at it, or set ATIRA_SDK_LIB. The `probe` and `power`
commands need only the Atira; the rest need a powered target on the debug header.
"""
import argparse
import ctypes as C
import os
import sys
import time

SUCCESS = 0x0000

# Result codes worth a name in an error message. Everything else prints in hex.
CODES = {
    0x4000: "SDK_ERROR_DISCONNECT (no probe, or the probe is not connected)",
    0x1E01: "DEBUGPROBE_DEBUG_NOT_ATTACHED",
    0x1E02: "DEBUGPROBE_DEBUG_NO_TARGET (is the target powered and wired?)",
    0x1E03: "DEBUGPROBE_DEBUG_FAULT",
    0x1E05: "DEBUGPROBE_DEBUG_TIMEOUT",
    0x1E06: "DEBUGPROBE_DEBUG_NOT_HALTED",
    0x1E07: "DEBUGPROBE_DEBUG_NO_COMPARATOR (no breakpoint resource left)",
    0x1E09: "DEBUGPROBE_DEBUG_PROBE (the probe's debug interface could not be used)",
    0x1E20: "DEBUGPROBE_BACKEND_UNSUPPORTED (this backend does not have the operation)",
    0x1E21: "DEBUGPROBE_BACKEND_NOT_FOUND (the tool's executable was not found)",
    0x1E22: "DEBUGPROBE_BACKEND_START_FAILED (the tool exited before it was ready)",
    0x1E23: "DEBUGPROBE_BACKEND_LOST (the tool went away during the session)",
    0x1E24: "DEBUGPROBE_BACKEND_REFUSED (the tool answered an error)",
    0x1D01: "DEBUGPROBE_TFLASH_NO_ALGORITHM (binho needs --flm)",
    0x1C03: "DEBUGPROBE_POWER_SUPPLY_REFUSED",
}

BACKENDS = {"binho": 0, "pyocd": 1, "openocd": 2, "probe-rs": 3}
BACKEND_NAMES = {v: k for k, v in BACKENDS.items()}
STOP_REASONS = ["running", "request", "breakpoint", "watchpoint", "step", "reset"]
RESET_DEFAULT = 0
BREAKPOINT_HARDWARE = 1
ROLE_PC, ROLE_SP = 1, 2


# ---- the SDK's C structures, as DebugProbe_API_c.h declares them ----------

class DeviceInfo(C.Structure):
    _fields_ = [("fw_major", C.c_uint8), ("fw_minor", C.c_uint8), ("fw_patch", C.c_uint8),
                ("hw_variant", C.c_uint8), ("capabilities", C.c_uint16),
                ("active_mode", C.c_uint8), ("num_uart_ports", C.c_uint8)]


class PowerReading(C.Structure):
    _fields_ = [("voltage_mV", C.c_int32), ("current_uA", C.c_int32), ("power_mW", C.c_int32)]


class TargetSupplyResult(C.Structure):
    _fields_ = [("on", C.c_bool), ("selfPowered", C.c_bool), ("alreadyOn", C.c_bool),
                ("level_mV", C.c_uint16), ("pin1_mV", C.c_uint16 * 2), ("refusal", C.c_uint8),
                ("levelRead_mV", C.c_uint16), ("levelRestored", C.c_bool)]


class DebugConfig(C.Structure):
    _fields_ = [("backend", C.c_uint8),
                ("executable", C.c_char_p), ("target", C.c_char_p), ("pack_path", C.c_char_p),
                ("config_files", C.POINTER(C.c_char_p)), ("config_file_count", C.c_size_t),
                ("extra_args", C.POINTER(C.c_char_p)), ("extra_arg_count", C.c_size_t),
                ("transport", C.c_uint8), ("clock_hz", C.c_uint32),
                ("jtag_ir_lengths", C.POINTER(C.c_uint8)), ("jtag_ir_length_count", C.c_size_t),
                ("jtag_tap_index", C.c_uint8), ("jtag_drive_trst", C.c_bool),
                ("swo_enabled", C.c_bool), ("swo_baud", C.c_uint32),
                ("swo_core_clock_hz", C.c_uint32),
                ("rtt_enabled", C.c_bool), ("rtt_control_block", C.c_uint64)]


class BackendCaps(C.Structure):
    _fields_ = [(name, C.c_bool) for name in (
        "call_function", "flm_flash", "own_flash", "flash_erase", "flash_program_only",
        "mem_while_running", "target_list", "swo", "swo_after_attach", "rtt",
        "sdk_owns_dap_interface")] + [("transports", C.c_uint8), ("reset_kinds", C.c_uint8)]


class BackendInfo(C.Structure):
    _fields_ = [("kind", C.c_uint8), ("caps", BackendCaps)]


class CoreState(C.Structure):
    _fields_ = [("attached", C.c_bool), ("halted", C.c_bool), ("pc", C.c_uint32),
                ("stop_reason", C.c_uint8)]


class TargetState(C.Structure):
    _fields_ = [("attached", C.c_bool), ("halted", C.c_bool), ("pc", C.c_uint64),
                ("stop_reason", C.c_uint8)]


class TargetInfo(C.Structure):
    _fields_ = [("architecture", C.c_char * 32), ("address_bits", C.c_uint8),
                ("big_endian", C.c_bool), ("register_count", C.c_uint16)]


class RegisterInfo(C.Structure):
    _fields_ = [("id", C.c_uint16), ("name", C.c_char * 24), ("bits", C.c_uint16),
                ("group", C.c_char * 16), ("role", C.c_uint8)]


class BreakpointEntry(C.Structure):
    _fields_ = [("id", C.c_uint32), ("addr", C.c_uint64), ("type", C.c_uint8)]


class TargetFlashInfo(C.Structure):
    _fields_ = [("deviceName", C.c_char * 128), ("flashBase", C.c_uint32),
                ("flashSize", C.c_uint32), ("pageSize", C.c_uint32),
                ("sectorCount", C.c_uint32), ("programPageTimeoutMs", C.c_uint32),
                ("eraseSectorTimeoutMs", C.c_uint32), ("erasedValue", C.c_uint8),
                ("hasEraseChip", C.c_bool), ("hasVerify", C.c_bool)]


PROGRESS = C.CFUNCTYPE(C.c_bool, C.c_uint32, C.c_uint32, C.c_void_p)


class SdkError(Exception):
    pass


def code_name(code):
    return CODES.get(code, "0x%04X" % code)


def load_library(path):
    """libdebugprobe, from --lib or ATIRA_SDK_LIB."""
    path = path or os.environ.get("ATIRA_SDK_LIB")
    if not path:
        raise SdkError("point --lib (or ATIRA_SDK_LIB) at the debug probe library: "
                       "debugprobe.dll, libdebugprobe.so or libdebugprobe.dylib")
    path = os.path.abspath(path)
    if not os.path.isfile(path):
        raise SdkError("no such library: " + path)
    if hasattr(os, "add_dll_directory"):
        # Windows looks for the library's own dependencies only where it is told to.
        os.add_dll_directory(os.path.dirname(path))
        for extra in filter(None, os.environ.get("ATIRA_SDK_DLL_DIRS", "").split(os.pathsep)):
            os.add_dll_directory(extra)
    lib = C.CDLL(path)
    h, u8, u16, u32, u64, size = (C.c_void_p, C.c_uint8, C.c_uint16, C.c_uint32, C.c_uint64,
                                  C.c_size_t)
    P = C.POINTER
    signatures = {
        "DebugProbe_Create": (h, [C.c_int]),
        "DebugProbe_Destroy": (None, [h]),
        "DebugProbe_ConnectCode": (u16, [h, C.c_char_p, C.c_char_p]),
        "DebugProbe_Disconnect": (None, [h]),
        "DebugProbe_SerialNumber": (size, [h, C.c_char_p, size]),
        "DebugProbe_GetDeviceInfo": (u16, [h, P(DeviceInfo)]),
        "DebugProbe_TargetSupplyOn": (u16, [h, u16, P(TargetSupplyResult)]),
        "DebugProbe_SetSignalVoltageEnabled": (u16, [h, C.c_bool]),
        "DebugProbe_GetSignalVoltageEnabled": (u16, [h, P(C.c_bool)]),
        "DebugProbe_GetTargetPowerEnabled": (u16, [h, P(C.c_bool)]),
        "DebugProbe_PowerGetReading": (u16, [h, P(PowerReading)]),
        "DebugProbe_SetDebugConfig": (u16, [h, P(DebugConfig)]),
        "DebugProbe_GetDebugBackendInfo": (u16, [h, P(BackendInfo)]),
        "DebugProbe_GetLastBackendError": (u16, [h, P(u8), P(u16), C.c_char_p, size, P(size)]),
        "DebugProbe_DebugAttach": (u16, [h, C.c_bool, P(CoreState)]),
        "DebugProbe_DebugDetach": (u16, [h]),
        "DebugProbe_DebugHalt": (u16, [h, P(CoreState)]),
        "DebugProbe_DebugRun": (u16, [h, P(CoreState)]),
        "DebugProbe_DebugStep": (u16, [h, P(CoreState)]),
        "DebugProbe_DebugGetTargetInfo": (u16, [h, P(TargetInfo)]),
        "DebugProbe_DebugGetRegisterInfo": (u16, [h, u16, P(RegisterInfo)]),
        "DebugProbe_DebugGetTargetState": (u16, [h, P(TargetState)]),
        "DebugProbe_DebugResetTarget": (u16, [h, u8, P(TargetState)]),
        "DebugProbe_DebugRegisterRead": (u16, [h, u16, P(u8), size, P(size)]),
        "DebugProbe_DebugMemoryRead": (u16, [h, u64, u32, P(u8), size, P(size)]),
        "DebugProbe_DebugBreakpointAdd": (u16, [h, u64, u8, P(BreakpointEntry)]),
        "DebugProbe_DebugBreakpointRemove": (u16, [h, u32]),
        "DebugProbe_TargetFlashLoadAlgorithm": (u16, [h, P(u8), size, u32, u32,
                                                      P(TargetFlashInfo)]),
        "DebugProbe_TargetFlashWrite": (u16, [h, u32, P(u8), size, C.c_bool, PROGRESS,
                                              C.c_void_p]),
    }
    for name, (restype, argtypes) in signatures.items():
        try:
            fn = getattr(lib, name)
        except AttributeError:
            raise SdkError("%s is not in %s: this library was built without the debug "
                           "backend calls" % (name, path))
        fn.restype, fn.argtypes = restype, argtypes
    return lib


class Probe:
    """One connected Atira, and the debug session on it."""

    def __init__(self, lib, serial=None):
        self.lib = lib
        self.h = lib.DebugProbe_Create(5000)
        self.registers = []
        code = lib.DebugProbe_ConnectCode(self.h, None, serial.encode() if serial else None)
        if code != SUCCESS:
            lib.DebugProbe_Destroy(self.h)
            self.h = None
            raise SdkError("cannot connect to an Atira: " + code_name(code))

    def close(self):
        if self.h:
            self.lib.DebugProbe_DebugDetach(self.h)
            self.lib.DebugProbe_Disconnect(self.h)
            self.lib.DebugProbe_Destroy(self.h)
            self.h = None

    def check(self, what, code):
        """Raise on a failure, with the backend's own words when it has any."""
        if code == SUCCESS:
            return
        kind, last, length = C.c_uint8(), C.c_uint16(), C.c_size_t()
        text = C.create_string_buffer(2048)
        self.lib.DebugProbe_GetLastBackendError(self.h, C.byref(kind), C.byref(last), text,
                                                len(text), C.byref(length))
        message = "%s failed: %s" % (what, code_name(code))
        if last.value == code and text.value:
            message += "\n  %s says: %s" % (BACKEND_NAMES.get(kind.value, "?"),
                                            text.value.decode(errors="replace").strip()
                                            .replace("\n", "\n    "))
        raise SdkError(message)

    # -- the probe itself --------------------------------------------------

    def serial(self):
        out = C.create_string_buffer(64)
        self.lib.DebugProbe_SerialNumber(self.h, out, len(out))
        return out.value.decode()

    def device_info(self):
        info = DeviceInfo()
        self.check("reading the probe's device info", self.lib.DebugProbe_GetDeviceInfo(self.h, C.byref(info)))
        return info

    # -- selecting the backend ----------------------------------------------

    def select_backend(self, args):
        """DebugProbe_SetDebugConfig: who debugs. Applied at the next attach."""
        cfg = DebugConfig()  # all zeros is the SDK's own engine over its default wire
        cfg.backend = BACKENDS[args.backend]
        cfg.executable = args.tool.encode() if args.tool else None
        cfg.target = args.target.encode() if args.target else None
        cfg.pack_path = args.pack.encode() if args.pack else None
        self.check("selecting the %s backend" % args.backend,
                   self.lib.DebugProbe_SetDebugConfig(self.h, C.byref(cfg)))

    def backend(self):
        info = BackendInfo()
        self.check("reading the backend", self.lib.DebugProbe_GetDebugBackendInfo(self.h, C.byref(info)))
        return BACKEND_NAMES.get(info.kind, "?"), info.caps

    # -- the debug session ----------------------------------------------------

    def attach(self, under_reset=False):
        state = CoreState()
        self.check("attaching", self.lib.DebugProbe_DebugAttach(self.h, under_reset, C.byref(state)))
        info = TargetInfo()
        self.check("reading the target description",
                   self.lib.DebugProbe_DebugGetTargetInfo(self.h, C.byref(info)))
        self.registers = []
        for index in range(info.register_count):
            reg = RegisterInfo()
            self.check("reading a register description",
                       self.lib.DebugProbe_DebugGetRegisterInfo(self.h, index, C.byref(reg)))
            self.registers.append((reg.id, reg.name.decode(), reg.bits, reg.role))
        return info

    def detach(self):
        self.check("detaching", self.lib.DebugProbe_DebugDetach(self.h))

    def state(self):
        st = TargetState()
        self.check("reading the state", self.lib.DebugProbe_DebugGetTargetState(self.h, C.byref(st)))
        return st

    def halt(self):
        self.check("halting", self.lib.DebugProbe_DebugHalt(self.h, C.byref(CoreState())))

    def run(self):
        self.check("resuming", self.lib.DebugProbe_DebugRun(self.h, C.byref(CoreState())))

    def step(self):
        self.check("stepping", self.lib.DebugProbe_DebugStep(self.h, C.byref(CoreState())))

    def reset(self):
        st = TargetState()
        self.check("resetting", self.lib.DebugProbe_DebugResetTarget(self.h, RESET_DEFAULT, C.byref(st)))
        return st

    def register_id(self, name=None, role=None):
        for reg_id, reg_name, _bits, reg_role in self.registers:
            if (name is not None and reg_name == name) or (role is not None and reg_role == role):
                return reg_id
        raise SdkError("the target description has no register %s" % (name or "with that role"))

    def read_register(self, name=None, role=None):
        buf, length = (C.c_uint8 * 16)(), C.c_size_t()
        self.check("reading register %s" % (name or "by role"),
                   self.lib.DebugProbe_DebugRegisterRead(self.h, self.register_id(name, role), buf,
                                                         len(buf), C.byref(length)))
        return int.from_bytes(bytes(buf[:length.value]), "little")

    def read_memory(self, addr, length):
        buf, got = (C.c_uint8 * length)(), C.c_size_t()
        self.check("reading memory at 0x%08X" % addr,
                   self.lib.DebugProbe_DebugMemoryRead(self.h, addr, length, buf, length, C.byref(got)))
        return bytes(buf[:got.value])

    def add_breakpoint(self, addr):
        entry = BreakpointEntry()
        self.check("setting a breakpoint at 0x%08X" % addr,
                   self.lib.DebugProbe_DebugBreakpointAdd(self.h, addr, BREAKPOINT_HARDWARE,
                                                          C.byref(entry)))
        return entry.id

    def remove_breakpoint(self, bp_id):
        self.check("removing the breakpoint", self.lib.DebugProbe_DebugBreakpointRemove(self.h, bp_id))

    def wait_halted(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while True:
            st = self.state()
            if st.halted:
                return st
            if time.monotonic() >= deadline:
                raise SdkError("the core did not stop within %g s" % timeout_s)
            time.sleep(0.02)

    def core_line(self, st=None):
        st = st or self.state()
        if not st.halted:
            return "running"
        return "halted  pc=0x%08X  sp=0x%08X  r0=0x%08X  (%s)" % (
            st.pc, self.read_register(role=ROLE_SP), self.read_register("r0"),
            STOP_REASONS[st.stop_reason] if st.stop_reason < len(STOP_REASONS) else "?")


# ---- commands ---------------------------------------------------------------

def cmd_probe(probe, args):
    info = probe.device_info()
    name, caps = probe.backend()
    print("Atira %s, firmware %d.%d.%d" % (probe.serial(), info.fw_major, info.fw_minor, info.fw_patch))
    print("backend: %s" % name)
    print("  flashes with its own algorithm : %s" % yes(caps.own_flash))
    print("  flashes through a .FLM         : %s" % yes(caps.flm_flash))
    print("  memory access on a running core: %s" % yes(caps.mem_while_running))
    print("  SWD / JTAG                     : %s / %s" % (yes(caps.transports & 1), yes(caps.transports & 2)))


def cmd_power(probe, args):
    lib, h = probe.lib, probe.h
    if args.action == "on":
        result = TargetSupplyResult()
        code = lib.DebugProbe_TargetSupplyOn(h, args.mv, C.byref(result))
        if code != SUCCESS:
            raise SdkError("the target supply did not come on: %s (refusal %d, pin 1 at %d/%d mV)" % (
                code_name(code), result.refusal, result.pin1_mV[0], result.pin1_mV[1]))
        if result.selfPowered:
            print("the target has its own supply: signal voltage follows it at %d mV, target power off" % result.level_mV)
        else:
            print("signal voltage and target power on at %d mV%s" % (
                result.level_mV, " (already on)" if result.alreadyOn else ""))
        time.sleep(0.5)
    elif args.action == "off":
        probe.check("switching the supply off", lib.DebugProbe_SetSignalVoltageEnabled(h, False))
        print("signal voltage and target power off")
    signal, target, reading = C.c_bool(), C.c_bool(), PowerReading()
    probe.check("reading the signal voltage", lib.DebugProbe_GetSignalVoltageEnabled(h, C.byref(signal)))
    probe.check("reading target power", lib.DebugProbe_GetTargetPowerEnabled(h, C.byref(target)))
    probe.check("reading the rail", lib.DebugProbe_PowerGetReading(h, C.byref(reading)))
    print("signal voltage %s, target power %s, rail %d mV, %.1f mA" % (
        "on" if signal.value else "off", "on" if target.value else "off",
        reading.voltage_mV, reading.current_uA / 1000.0))


def cmd_info(probe, args):
    started = time.monotonic()
    info = probe.attach()
    name, _caps = probe.backend()
    print("attached through %s in %.1f s" % (name, time.monotonic() - started))
    print("architecture %s, %d-bit addresses, %d registers" % (
        info.architecture.decode(), info.address_bits, len(probe.registers)))
    print("registers: " + " ".join(n for _i, n, _b, _r in probe.registers[:24])
          + (" ..." if len(probe.registers) > 24 else ""))
    print("core: " + probe.core_line())
    probe.detach()


def cmd_flash(probe, args):
    with open(args.file, "rb") as f:
        image = f.read()
    probe.attach()
    name, caps = probe.backend()
    if caps.flm_flash and not caps.own_flash:
        # The SDK's own engine runs the part's CMSIS flash algorithm, which the caller supplies.
        if not args.flm:
            raise SdkError("the binho backend flashes through a flash algorithm: pass --flm <the part's .FLM>")
        with open(args.flm, "rb") as f:
            flm = f.read()
        flm_buf = (C.c_uint8 * len(flm)).from_buffer_copy(flm)
        finfo = TargetFlashInfo()
        probe.check("loading the flash algorithm",
                    probe.lib.DebugProbe_TargetFlashLoadAlgorithm(probe.h, flm_buf, len(flm), args.ram_start,
                                                                 args.ram_size, C.byref(finfo)))
        print("flash algorithm: %s" % finfo.deviceName.decode())
    print("writing %d bytes at 0x%08X through %s%s" % (
        len(image), args.address, name, "" if args.no_verify else ", with verify"))
    data = (C.c_uint8 * len(image)).from_buffer_copy(image)
    started = time.monotonic()
    probe.check("flashing",
                probe.lib.DebugProbe_TargetFlashWrite(probe.h, args.address, data, len(image),
                                                      not args.no_verify, PROGRESS(0), None))
    print("done in %.1f s" % (time.monotonic() - started))
    print("core: " + probe.core_line())  # left reset and halted
    probe.run()
    probe.detach()
    print("core released: the new image is running")


def cmd_reset(probe, args):
    probe.attach()
    st = probe.reset()
    print("core: " + probe.core_line(st))  # where the reset landed, halted
    probe.run()
    probe.detach()
    print("core released")


def cmd_step(probe, args):
    probe.attach()
    probe.halt()
    print("  start  " + probe.core_line())
    for i in range(1, args.count + 1):
        probe.step()
        print("  step %d " % i + probe.core_line())
    probe.run()
    probe.detach()


def cmd_break(probe, args):
    probe.attach()
    probe.halt()
    bp = probe.add_breakpoint(args.address)
    print("breakpoint at 0x%08X" % args.address)
    for hit in range(1, args.hits + 1):
        started = time.monotonic()
        probe.run()
        st = probe.wait_halted(args.timeout)
        line = "  hit %d after %.2f s  %s" % (hit, time.monotonic() - started, probe.core_line(st))
        if args.read is not None:
            word = int.from_bytes(probe.read_memory(args.read, 4), "little")
            line += "  [0x%08X]=%d" % (args.read, word)
        print(line)
    probe.remove_breakpoint(bp)
    probe.run()
    probe.detach()


def cmd_read(probe, args):
    probe.attach()  # attach leaves a running core running
    if not args.running:
        probe.halt()
    data = probe.read_memory(args.address, args.length)
    print("core %s" % ("running" if args.running else "halted"))
    for off in range(0, len(data), 16):
        row = data[off:off + 16]
        print("0x%08X  %-47s  %s" % (args.address + off, " ".join("%02x" % b for b in row),
                                     "".join(chr(b) if 32 <= b < 127 else "." for b in row)))
    if len(data) == 4:
        print("as a 32-bit value: %d" % int.from_bytes(data, "little"))
    if not args.running:
        probe.run()
    probe.detach()


def yes(v):
    return "yes" if v else "no"


def number(text):
    return int(text, 0)


def main():
    ap = argparse.ArgumentParser(description="Flash and debug through a Binho Atira with a chosen debug backend.")
    ap.add_argument("--lib", help="the debug probe library of CosmicSDK (or set ATIRA_SDK_LIB)")
    ap.add_argument("--serial", help="the Atira's serial number, when more than one is connected")
    env = os.environ.get
    ap.add_argument("--backend", choices=["binho", "pyocd", "probe-rs"],
                    default=env("ATIRA_DEBUG_BACKEND", "binho"),
                    help="who drives the debug port (default: ATIRA_DEBUG_BACKEND, else binho, the SDK's own engine)")
    ap.add_argument("--tool", default=env("ATIRA_DEBUG_TOOL"),
                    help="the tool's executable, as you installed it (default: ATIRA_DEBUG_TOOL)")
    ap.add_argument("--target", default=env("ATIRA_DEBUG_TARGET"),
                    help="the tool's name for the part (default: ATIRA_DEBUG_TARGET)")
    ap.add_argument("--pack", help="a CMSIS pack for pyOCD to use")
    ap.add_argument("--flm", help="binho only: the part's CMSIS flash algorithm (.FLM)")
    ap.add_argument("--ram-start", type=number, default=0x20000000, help="binho only: RAM for the algorithm")
    ap.add_argument("--ram-size", type=number, default=0x8000)
    sub = ap.add_subparsers(dest="command", required=True)

    sub.add_parser("probe", help="the Atira, and what the selected backend can do").set_defaults(fn=cmd_probe)
    p = sub.add_parser("power", help="the target supply on the debug header")
    p.add_argument("action", choices=["on", "off", "status"])
    p.add_argument("--mv", type=int, default=3300, help="level in millivolts for 'on' (default 3300)")
    p.set_defaults(fn=cmd_power)
    sub.add_parser("info", help="attach and describe the target").set_defaults(fn=cmd_info)
    p = sub.add_parser("flash", help="erase, program and verify a binary image")
    p.add_argument("file")
    p.add_argument("--address", type=number, required=True)
    p.add_argument("--no-verify", action="store_true")
    p.set_defaults(fn=cmd_flash)
    sub.add_parser("reset", help="reset the target, report where it landed, let it run").set_defaults(fn=cmd_reset)
    p = sub.add_parser("step", help="halt, single-step, then let the core run")
    p.add_argument("count", type=int, nargs="?", default=1)
    p.set_defaults(fn=cmd_step)
    p = sub.add_parser("break", help="stop at an address and report each hit")
    p.add_argument("address", type=number)
    p.add_argument("--hits", type=int, default=1)
    p.add_argument("--timeout", type=float, default=5.0, help="seconds to wait for each hit")
    p.add_argument("--read", type=number, help="also read the 32-bit word at this address at each hit")
    p.set_defaults(fn=cmd_break)
    p = sub.add_parser("read", help="read target memory")
    p.add_argument("address", type=number)
    p.add_argument("length", type=number)
    p.add_argument("--running", action="store_true", help="do not halt the core for the read")
    p.set_defaults(fn=cmd_read)
    args = ap.parse_args()

    probe = None
    try:
        probe = Probe(load_library(args.lib), args.serial)
        probe.select_backend(args)
        args.fn(probe, args)
    except SdkError as err:
        print("error: %s" % err, file=sys.stderr)
        return 1
    finally:
        if probe:
            probe.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
