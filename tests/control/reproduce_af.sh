#!/usr/bin/env bash
# Offline only. Optional socket tests use localhost and a mock OpenOCD.
set -euo pipefail
cd "$(dirname "$0")/../.."
out=${1:-build/s05-af-recheck}
mkdir -p "$out"
out=$(realpath "$out")

cmake -S tests/control -B "$out/host" -G Ninja
cmake --build "$out/host" --parallel 4
ctest --test-dir "$out/host" --output-on-failure
"$out/host/next_fixes" > "$out/fixture.csv"
python3 tests/control/replay_budget.py "$out/host/libnext_replay.so" "$out/qp-budget.csv"
python3 tests/control/af_evidence.py "$out/fixture.csv" "$out" "${S05_E04_CSV:-}"

for entry in Debug DebugOg DebugOs DebugNoRtt; do
    local_opt=-O2
    telemetry=1
    case "$entry" in
        DebugOg) local_opt=-Og ;;
        DebugOs) local_opt=-Os ;;
        DebugNoRtt) telemetry=0 ;;
    esac
    d="$out/$entry"
    cmake -S . -B "$d" -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
        -DCMAKE_BUILD_TYPE=Debug \
        -DAPP_TELEMETRY_ENABLE="$telemetry" -DCTRL_OPT="$local_opt"
    cmake --build "$d" --parallel 4
    arm-none-eabi-objcopy -O binary "$d/dog_test.elf" "$d/dog_test.bin"
    arm-none-eabi-size -A "$d/dog_test.elf" > "$d/sections.txt"
done
for suite in dwt wheel shs uart; do
    bash "tests/$suite/run.sh"
done
if test "${S05_LOOPBACK:-0}" = 1; then
    python3 tests/telemetry/test_pipeline.py
else
    python3 tests/telemetry/test_pipeline.py \
        Pipeline.test_native_wire_and_queues Pipeline.test_decoder_and_gate Pipeline.test_generation \
        Pipeline.test_linked_tasks Pipeline.test_telemetry_switch Pipeline.test_header_switch \
        Pipeline.test_generic_schema_stream Pipeline.test_watermark_wrap_and_restart Pipeline.test_fixed_v1 \
        Pipeline.test_mixed_times Pipeline.test_registry_extension Pipeline.test_archived_r06 \
        Pipeline.test_incremental Pipeline.test_compiler_overrides
fi
