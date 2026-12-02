#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT
for mode in 0 1; do
    for telemetry in 0 1; do
        cc -std=c11 -DAPP_WHEEL_ENABLE=$mode -DAPP_TELEMETRY_ENABLE=$telemetry -Wall -Wextra -Itests/dwt -IUSER_FILE/Bsp -IUSER_FILE/App \
            -IUSER_FILE/Componnet/motor_Communication_Protocol \
            tests/dwt/test_dwt.c USER_FILE/Bsp/bsp_dwt.c USER_FILE/App/app_ctrl.c USER_FILE/App/app_scheduler.c -o "$binary"
        "$binary"
    done
done
