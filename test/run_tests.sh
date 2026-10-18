#!/usr/bin/env bash
# 本文件属于主机测试层，从仓库根目录构建并运行纯 C11 算法测试。
# 依赖 bash、gcc 和 libm；所有编译警告视为错误，不依赖 HAL。
set -eu

mkdir -p "build"
gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I "USER_FILE/Componnet/pid" \
    -I "USER_FILE/Componnet/leg" \
    -I "USER_FILE/Componnet/vmc" \
    -I "USER_FILE/Componnet/gait" \
    "test/test_components.c" \
    "USER_FILE/Componnet/pid/pid.c" \
    "USER_FILE/Componnet/leg/leg_kin.c" \
    "USER_FILE/Componnet/vmc/vmc.c" \
    "USER_FILE/Componnet/gait/gait.c" \
    -lm -o "build/test_components.exe"
./build/test_components.exe

gcc -std=c11 -Wall -Wextra -Werror -O1 -DMWSHS_BUS_NUM=2 \
    -I "test/stub" \
    -I "USER_FILE/App" \
    -I "USER_FILE/Bsp" \
    -I "USER_FILE/Componnet/motor_Communication_Protocol" \
    "test/test_app_motorSHS.c" \
    "USER_FILE/Componnet/motor_Communication_Protocol/mw_canSHS.c" \
    "USER_FILE/App/app_motorSHS.c" \
    -lm -o "build/test_app_motorSHS.exe"
./build/test_app_motorSHS.exe

# 协议组件与真实 BSP 的主机边界回归。
gcc -std=c11 -Wall -Wextra -Werror -O1 -DMWSHS_BUS_NUM=2 \
    -I "test/stub" -I "USER_FILE/Bsp" \
    -I "USER_FILE/Componnet/motor_Communication_Protocol" \
    "test/test_mw_canSHS.c" "USER_FILE/Componnet/motor_Communication_Protocol/mw_canSHS.c" \
    -o "build/test_mw_canSHS.exe"
./build/test_mw_canSHS.exe

gcc -std=c11 -Wall -Wextra -Werror -O1 -DMWSHS_BUS_NUM=2 \
    -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/App" \
    -I "USER_FILE/Componnet/motor_Communication_Protocol" \
    "test/test_bsp_can.c" "USER_FILE/Bsp/bsp_can.c" \
    "USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c" \
    "USER_FILE/Componnet/motor_Communication_Protocol/mw_canSHS.c" \
    -o "build/test_bsp_can.exe"
./build/test_bsp_can.exe

# 固定新量程的独立参考与组件测试，分别覆盖 FD 和经典 CAN 属性。
gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/Componnet/motor_Communication_Protocol" \
    "test/test_mwQZB_codec_baseline.c" "test/mwQZB_reference.c" \
    "USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c" -o "build/test_mwQZB_codec_baseline.exe"
./build/test_mwQZB_codec_baseline.exe

# 默认宏、显式 BRS、经典 CAN，以及经典 CAN 下 BRS 不得置位。
for variant in default brs classic classic_brs; do
    flags=()
    case "$variant" in
        brs) flags=(-DMWQZB_USE_BRS=1) ;;
        classic) flags=(-DMWQZB_USE_FD=0) ;;
        classic_brs) flags=(-DMWQZB_USE_FD=0 -DMWQZB_USE_BRS=1) ;;
    esac
    gcc -std=c11 -Wall -Wextra -Werror -O1 "${flags[@]}" \
        -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/Componnet/motor_Communication_Protocol" \
        "test/test_mw_canQZB.c" "test/mwQZB_reference.c" \
        "USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c" -o "build/test_mw_canQZB.exe"
    ./build/test_mw_canQZB.exe
done

gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/App" \
    -I "USER_FILE/Componnet/motor_Communication_Protocol" \
    "test/test_app_motorQZB.c" "test/mwQZB_reference.c" \
    "USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c" -lm -o "build/test_app_motorQZB.exe"
./build/test_app_motorQZB.exe

# 轮控覆盖台架宏与两种小跑策略，直接链接生产 App 与 wheel 组件。
for ignore_legs in 0 1; do
    bench_flags=(-Wpedantic)
    if [ "$ignore_legs" = 1 ]; then
        # C11 的 #warning 是扩展；仅台架变体允许预期的显式告警。
        bench_flags=(-Wno-error=cpp)
    fi
for trot_drive in 0 1; do
    gcc -std=c11 -Wall -Wextra -Werror "${bench_flags[@]}" -O1 \
        -DAPP_CHASSIS_IGNORE_LEGS="$ignore_legs" -DAPP_CHASSIS_TROT_DRIVE="$trot_drive" \
        -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/App" \
        -I "USER_FILE/Componnet/motor_Communication_Protocol" -I "USER_FILE/Componnet/wheel" \
        "test/test_app_chassis.c" "USER_FILE/App/app_chassis.c" \
        "USER_FILE/Componnet/wheel/wheel_mix.c" -lm -o "build/test_app_chassis_${trot_drive}_${ignore_legs}.exe"
    "./build/test_app_chassis_${trot_drive}_${ignore_legs}.exe"
done
done

# 默认保持 2 s、立即放开、永久保持三个 RC 变体。
for variant in default immediate forever; do
    rc_flags=()
    case "$variant" in
        immediate) rc_flags=(-DAPP_RC_LOSS_RELEASE_MS=0u) ;;
        forever) rc_flags=(-DAPP_RC_LOSS_RELEASE_MS=0xFFFFFFFFu) ;;
    esac
gcc -std=c11 -Wall -Wextra -Werror -O1 -DAPP_CHASSIS_IGNORE_LEGS=0 "${rc_flags[@]}" \
    -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/App" \
    -I "USER_FILE/Componnet/motor_Communication_Protocol" -I "USER_FILE/Componnet/sbus" \
    "test/test_app_rc.c" "USER_FILE/App/app_rc.c" "USER_FILE/Componnet/sbus/sbus.c" \
    -lm -o "build/test_app_rc_${variant}.exe"
./build/test_app_rc_${variant}.exe
done

# 腿高在生产腿任务中的接线：冻结、恢复、入口渐变和名义步态高度。
for legs_test in height lowering; do
gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -O1 \
    -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/App" \
    -I "USER_FILE/Componnet/motor_Communication_Protocol" \
    -I "USER_FILE/Componnet/pid" -I "USER_FILE/Componnet/leg" \
    -I "USER_FILE/Componnet/vmc" -I "USER_FILE/Componnet/gait" \
    "test/test_app_legs_${legs_test}.c" "USER_FILE/App/app_legs.c" \
    "USER_FILE/Componnet/pid/pid.c" "USER_FILE/Componnet/leg/leg_kin.c" \
    "USER_FILE/Componnet/vmc/vmc.c" "USER_FILE/Componnet/gait/gait.c" \
    -lm -o "build/test_app_legs_${legs_test}.exe"
"./build/test_app_legs_${legs_test}.exe"
done

# 注入能力的缺省行为与 App 双向帧转换边界。
gcc -std=c11 -Wall -Wextra -Werror -O1 -DMWSHS_BUS_NUM=2 \
    -I "test/stub" -I "USER_FILE/Bsp" -I "USER_FILE/App" \
    -I "USER_FILE/Componnet/motor_Communication_Protocol" \
    "test/test_can_ops.c" "USER_FILE/App/app_scheduler.c" \
    "USER_FILE/Componnet/motor_Communication_Protocol/mw_canSHS.c" \
    "USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c" \
    -lm -o "build/test_can_ops.exe"
./build/test_can_ops.exe
