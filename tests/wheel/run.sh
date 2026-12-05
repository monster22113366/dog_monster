#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT
for mode in 0 1; do
    for next in 0 1; do
        cc -std=c11 -DAPP_WHEEL_ENABLE=$mode -DAPP_LEGS_NEXT=$next -IUSER_FILE/Bsp -IUSER_FILE/App \
           -IUSER_FILE/Componnet/sbus -IUSER_FILE/Componnet/motor_Communication_Protocol \
           tests/wheel/rc.c USER_FILE/App/app_rc.c USER_FILE/Componnet/sbus/sbus.c -o "$binary"
        "$binary"
    done
    cc -std=c11 -DAPP_WHEEL_ENABLE=$mode -DSTM32H723xx -DUSE_HAL_DRIVER \
       -ICore/Inc -IDrivers/CMSIS/Include -IDrivers/CMSIS/Device/ST/STM32H7xx/Include \
       -IDrivers/STM32H7xx_HAL_Driver/Inc -IUSER_FILE/Bsp -IUSER_FILE/App \
       -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast \
       tests/wheel/can.c USER_FILE/Bsp/bsp_can.c -o "$binary"
    "$binary"
done
cc -std=c11 -DAPP_WHEEL_ENABLE=1 -Itests/wheel -Itests/telemetry \
   -IUSER_FILE/Bsp -IUSER_FILE/App -IUSER_FILE/Componnet/motor_Communication_Protocol \
   tests/wheel/qzb.c USER_FILE/App/app_motorQZB.c \
   USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c -o "$binary"
"$binary"
echo "PASS: QZB busy/clear/enable/kill/rearm/offline, both CAN masks, TX/RX/recovery, RC mode, zero, emergency stop and link loss"
