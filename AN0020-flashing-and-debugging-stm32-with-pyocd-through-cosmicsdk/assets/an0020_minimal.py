"""Program and inspect an STM32H503 through pyOCD with pyCosmicSDK 1.11.1."""
import sys

from pycosmicsdk import DebugProbe
from pycosmicsdk.debugprobe import (DebugBackendKind, DebugConfig,
                                    DebugRegisterRole, SignalVoltageState)

if len(sys.argv) != 3:
    print("usage: an0020_minimal.py <path to pyocd> <image.bin>", file=sys.stderr)
    sys.exit(2)
PYOCD, IMAGE = sys.argv[1], sys.argv[2]
FLASH = 0x08000000

with DebugProbe.open() as probe:
    power, debug = probe.power(), probe.debug()
    check = power.signal_voltage_check()
    self_powered = check.state != SignalVoltageState.NO_SUPPLY
    try:
        if self_powered:  # follow the target's own supply, never drive pin 1
            level = power.signal_voltage_use_external()
            print("target self-powered at", level, "mV")
        else:  # supply the target at 3.3 V
            power.set_signal_voltage_level(3300)
            power.set_signal_voltage_enabled(True)
            power.set_target_power_enabled(True)
        config = DebugConfig()
        config.backend.kind = DebugBackendKind.PYOCD
        config.backend.executable = PYOCD
        config.backend.target = "stm32h503rbtx"
        debug.set_config(config)
        caps = debug.backend_info().caps
        print("memory access on a running core:", caps.mem_while_running)
        debug.attach()
        try:
            with open(IMAGE, "rb") as f:
                probe.target_flash().write(FLASH, f.read(), verify=True)
            print("programmed and verified", IMAGE)
            state = debug.halt()
            ids = {r.role: r.id for r in debug.target_info().registers}
            sp = debug.read_register(ids[DebugRegisterRole.STACK_POINTER])
            print(f"halted: pc=0x{state.pc:08X} sp=0x{sp:08X}")
            print("vector table:", debug.read_memory(FLASH, 8).hex(" "))
            debug.run()
        finally:
            debug.detach()
    finally:
        power.set_signal_voltage_enabled(False)  # target power goes off with it
