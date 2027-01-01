# Fail the firmware build when a TMC wire entry point is linked into flash
# (.text) instead of RAM (.time_critical.* / .data). The 1 Mbit/s CAN ACK and
# the half-duplex UART cannot tolerate an XIP fetch there.
#
# Only symbols the compiler actually emits can be checked. `wait_start` and
# `sample_at` may be inlined into `read_reply`, and `wait_until_cycles16` /
# `cycles_now16` are inline header primitives: those four are checked when
# present and must never appear in a .text section. `read_reply` and `send`
# must be emitted and must be in RAM.

Import("env")

import os
import shutil
import subprocess

ELF = "$BUILD_DIR/${PROGNAME}.elf"
# The wire engine calls these through bsp::Ops function pointers, so the
# callee is what the per-bit loop actually executes; it must be in RAM too.
REQUIRED = ["tmc_wire::read_reply", "tmc_wire::send",
            "rp_wait16", "rp_drive", "rp_read", "rp_now16",
            "rp_irq_save", "rp_irq_restore",
            "rp_gpio_irq_events", "rp_gpio_irq_ack", "rp_diag_pin",
            "diag_latch::poll"]
# can2040 RX IRQ path: core0 stalls XIP fetches; the PIO RX FIFO overflows
# in ~40 us if any of these runs from flash. The gap images do not start
# CAN, so the linker may drop them. A symbol that is present must still be
# in RAM. A symbol that is absent is allowed only on those images.
CAN_REQUIRED = ["can_node::(anonymous namespace)::on_can(",
                "can_core::classify(", "can_core::owns_motion_field(",
                "can_core::motor_for_field(",
                "mc_id_valid", "mc_id_type", "mc_id_field", "mc_assign_board"]
CAN_OPTIONAL_ENVS = ("fly_micro4_gaplog", "fly_micro4_gapstep")
INLINE_OK = ["wait_start", "sample_at", "wait_until_cycles16", "cycles_now16"]


def find_objdump(env):
    cc = env.subst("$CC")
    if cc:
        cand = os.path.join(os.path.dirname(cc), "arm-none-eabi-objdump")
        if os.path.exists(cand):
            return cand
    found = shutil.which("arm-none-eabi-objdump")
    if found:
        return found
    root = os.path.expanduser("~/.platformio/packages")
    if os.path.isdir(root):
        for name in sorted(os.listdir(root)):
            if name.startswith("toolchain-rp2040"):
                cand = os.path.join(root, name, "bin", "arm-none-eabi-objdump")
                if os.path.exists(cand):
                    return cand
    return None


def sections_by_name(objdump, elf):
    out = subprocess.run([objdump, "-t", "-C", elf], check=True,
                         capture_output=True, text=True).stdout
    rows = []
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 5 and parts[2] in ("F", "O"):
            # addr flags section size name
            name = " ".join(parts[4:])
            if name.endswith("_veneer") or name.endswith("_veneer()"):
                continue  # linker long-call stub placed in flash for flash callers
            rows.append((parts[3], name))
    return rows


def check(target, source, env):
    elf = env.subst(str(target[0]))
    objdump = find_objdump(env)
    if objdump is None:
        print("BSP RAM check: arm-none-eabi-objdump not found")
        env.Exit(1)
        return
    can_optional = env["PIOENV"] in CAN_OPTIONAL_ENVS
    required = list(REQUIRED)
    required.extend(CAN_REQUIRED)
    rows = sections_by_name(objdump, elf)
    found = {name: [] for name in required + INLINE_OK}
    for section, symbol in rows:
        for name in found:
            if name in symbol:
                found[name].append(section)
    failed = False
    for name in required:
        secs = found[name]
        if not secs:
            if can_optional and name in CAN_REQUIRED:
                continue
            print("BSP RAM check: %s is missing from the ELF" % name)
            failed = True
            continue
        for sec in secs:
            if sec.startswith(".text"):
                print("BSP RAM check: %s is in %s (flash), not RAM" %
                      (name, sec))
                failed = True
    for name in INLINE_OK:
        for sec in found[name]:
            if sec.startswith(".text"):
                print("BSP RAM check: %s is in %s (flash), not RAM" %
                      (name, sec))
                failed = True
    if failed:
        env.Exit(1)
    else:
        print("BSP RAM check: wire entry points are in RAM")


env.AddPostAction(ELF, check)
