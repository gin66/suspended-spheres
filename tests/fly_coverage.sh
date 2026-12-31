#!/usr/bin/env bash
# Fly-image host coverage report. Clang source-based coverage on the policy
# translation units that this image owns. Writes build/fly_coverage.txt.
#
# It fails only when a required unit is absent from the linked profile. The
# percentages are informational: coverage does not close a gate
# (doc/host_test_coverage.md).
#
# Run from anywhere:  tests/fly_coverage.sh
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="$ROOT/build/fly-cov"
OUT_DIR="$ROOT/build"
REPORT="$OUT_DIR/fly_coverage.txt"
mkdir -p "$OUT_DIR"

CC_BIN="${CC:-clang}"
CXX_BIN="${CXX:-clang++}"
PROFDATA="${LLVM_PROFDATA:-$(xcrun --find llvm-profdata)}"
LLVMCOV="${LLVM_COV:-$(xcrun --find llvm-cov)}"

cmake -S "$ROOT/tests" -B "$BUILD" \
    -DCMAKE_BUILD_TYPE=Debug \
    -DCMAKE_C_COMPILER="$CC_BIN" \
    -DCMAKE_CXX_COMPILER="$CXX_BIN" \
    -DCMAKE_C_FLAGS="-fprofile-instr-generate -fcoverage-mapping" \
    -DCMAKE_CXX_FLAGS="-fprofile-instr-generate -fcoverage-mapping" \
    -DCMAKE_EXE_LINKER_FLAGS="-fprofile-instr-generate" >/dev/null
cmake --build "$BUILD" -j"$(sysctl -n hw.ncpu 2>/dev/null || echo 4)" >/dev/null

rm -f "$BUILD/fly.profraw"
LLVM_PROFILE_FILE="$BUILD/fly.profraw" "$BUILD/motion_core_tests" >/dev/null
"$PROFDATA" merge -sparse "$BUILD/fly.profraw" -o "$BUILD/fly.profdata"
"$LLVMCOV" report "$BUILD/motion_core_tests" \
    -instr-profile="$BUILD/fly.profdata" > "$REPORT"
"$LLVMCOV" export "$BUILD/motion_core_tests" \
    -instr-profile="$BUILD/fly.profdata" -summary-only > "$BUILD/fly_summary.json"

python3 - "$ROOT" "$BUILD/fly_summary.json" "$REPORT" <<'PY'
import json
import os
import sys

root = sys.argv[1]
summary = sys.argv[2]
report = sys.argv[3]

required = [
    # every file in doc/host_test_coverage.md
    "lib/motion_core/src/motion_core.cpp",
    "lib/homing_core/src/homing_core.cpp",
    "lib/tmc_uart_bits/src/tmc_uart_bits.cpp",
    "lib/tmc_regs/src/tmc_regs.cpp",
    "lib/fly_precaution/src/fly_precaution.cpp",
    "lib/fly_loop/src/fly_loop.cpp",
    "lib/status_led/src/status_led.cpp",
    "lib/span_measure/src/span_measure.cpp",
    "lib/sine/src/sine.cpp",
    "lib/playback/src/playback.cpp",
    "lib/fly_node/src/fly_node.cpp",
    "lib/can_core/src/can_core.cpp",
    "lib/homing_trace/src/homing_trace.cpp",
    "lib/stepper_core/src/stepper_core.cpp",
    "lib/tmc_wire/src/tmc_wire.cpp",
    "lib/homing/src/homing.cpp",
    "lib/fly_loop/src/fly_iterate.cpp",
    "lib/diag_latch/src/diag_latch.cpp",
    "lib/tmc_init/src/tmc_init.cpp",
    "lib/tmc2209/src/tmc2209.cpp",
    "lib/bench_core/src/bench_core.cpp",
    "lib/bench_core/src/bench_ops.cpp",
    "lib/show_core/src/show_hbp.cpp",
    "lib/show_core/src/show_miss.cpp",
    "lib/show_core/src/show_node.cpp",
    "tests/fly_bsp_stub.cpp",
    # no advisory list
]

with open(summary, encoding="utf-8") as fh:
    data = json.load(fh)
files = {}
for entry in data["data"][0]["files"]:
    name = entry["filename"]
    rel = os.path.relpath(name, root) if os.path.isabs(name) else name
    files[rel] = entry["summary"]

def pct(summary, key):
    return float(summary[key]["percent"])

failed = False
print("fly coverage gate (required):")
for rel in required:
    s = files.get(rel)
    if s is None:
        # Fail closed: required file missing from the profile -> non-zero
        print(f"  {rel}: MISSING from profile  MISS")
        failed = True
        continue
    lp = pct(s, "lines")
    bp = pct(s, "branches")
    print(f"  {rel}: lines {lp:.2f}%, branches {bp:.2f}%  linked")

print(f"report: {report}")
if failed:
    print("fly coverage gate: REQUIRED UNIT MISSING")
    sys.exit(1)
print("fly coverage gate: all required units linked")
PY
