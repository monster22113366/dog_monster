#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cmake -S tests/control -B "$work/host" -G Ninja
cmake --build "$work/host" --target dog_ctrl_next --parallel 4
lib=USER_FILE/Componnet
cc -std=c11 -Wall -Wextra -DMWSHS_OBSERVE_IQ=1 \
    -Itests/wheel -Itests/telemetry -IUSER_FILE/Bsp -IUSER_FILE/App \
    -I"$lib"/motor_Communication_Protocol -I"$lib"/leg -I"$lib"/control -I"$lib"/sbus \
    tests/shs/zero.c USER_FILE/App/app_legs.c USER_FILE/App/app_legs_next.c USER_FILE/App/app_motorSHS.c \
    "$lib"/motor_Communication_Protocol/mw_canSHS.c "$work/host/control/libdog_ctrl_next.a" -lm -o "$work/test"
"$work/test"
