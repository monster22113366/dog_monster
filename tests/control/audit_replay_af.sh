#!/usr/bin/env bash
# Re-run original dot probes without altering their defect expectations.
set -euo pipefail
cd "$(dirname "$0")/../.."
audit=$(realpath "${1:?pass the audit-input directory from the archive}")
host=$(realpath "${2:?pass the native CMake build directory}")
out=${3:-build/s05-af-dot}
mkdir -p "$out"
out=$(realpath "$out")
ctrl=USER_FILE/Componnet/control
lib=$host/control/libdog_ctrl_next.a
common=(-std=c11 -O2 -I"$ctrl" -I"$ctrl/../leg")
mkdir -p "$out/legacy-reference"
for f in vmc.c vmc.h; do
    git show "66c78ce:USER_FILE/Componnet/vmc/$f" > "$out/legacy-reference/$f"
done
cc "${common[@]}" -I"$out/legacy-reference" "$out/legacy-reference/vmc.c" "$audit/R02_R04/check_r02_r04.c" "$lib" -lm -o "$out/R02_R04"
cc "${common[@]}" -I"$ctrl/third_party/osqp" -I"$ctrl/third_party/osqp/inc/public" "$audit/R03/audit.c" "$lib" -lm -o "$out/R03"
cc "${common[@]}" "$audit/R05_R06/probe.c" "$lib" -lm -o "$out/R05_R06"
for fixture in 0 1; do
    cc "${common[@]}" -DR07_CALIBRATED_FIXTURE="$fixture" -DMWSHS_OBSERVE_IQ=1 \
       -IUSER_FILE/App -IUSER_FILE/Bsp -I"$ctrl/../sbus" -I"$ctrl/../motor_Communication_Protocol" \
       "$audit/R07/integration_mock.c" USER_FILE/App/app_legs_next.c "$ctrl/../sbus/sbus.c" \
       "$lib" -lm -o "$out/R07-$fixture"
done
ulimit -c 0
for test in R02_R04 R03 R05_R06 R07-0 R07-1; do
    if stdbuf -oL "$out/$test" > "$out/$test.log" 2>&1; then status=0; else status=$?; fi
    printf '%s %d\n' "$test" "$status"
done
