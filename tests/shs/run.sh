#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT
lib=USER_FILE/Componnet
cc -std=c11 -Wall -Wextra -Itests/wheel -Itests/telemetry -IUSER_FILE/Bsp -IUSER_FILE/App \
    -I"$lib"/motor_Communication_Protocol -I"$lib"/leg -I"$lib"/vmc -I"$lib"/pid -I"$lib"/gait \
    tests/shs/zero.c USER_FILE/App/app_legs.c USER_FILE/App/app_motorSHS.c \
    "$lib"/motor_Communication_Protocol/mw_canSHS.c "$lib"/leg/leg_kin.c "$lib"/vmc/vmc.c \
    "$lib"/pid/pid.c "$lib"/gait/gait.c -lm -o "$binary"
"$binary"
