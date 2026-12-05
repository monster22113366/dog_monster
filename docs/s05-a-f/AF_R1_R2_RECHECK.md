# S05-A-F 独立复审返修 AF-R1 与 AF-R2

基线为 `control/adaptive-qp`（`66c78ce`）加工作区中的 S05-A-F。改动前状态及四个生产文件的原副本保存在 `build/s05-af-recheck`。现有工作区修改全部保留。两项复现使用相同的 `tests/control/recheck.c`，分别在原源码副本和当前源码上构建运行。

## AF-R1 异步支撑速度

只消费当前仍满足 Load、Static、滑移一致性和反馈有效性要求的腿。每条入选腿需要两轴的新代次。对于 SHS RUN_PAIR，每轴位置和速度还需匹配代次和观测时间。保留不同控制拍到达的合格缓存，凑齐至少两条不同支撑腿后才校正速度。参与校正的代次随即标记为已消费。腿失去支撑资格时注销其当前缓存，避免恢复接触时重新使用离地反馈。

窗口由现有电机反馈时限和 IMU 时限共同约束，保持电机时限 20 ms、IMU 时限 16 ms。速度时戳表示最近校正所用位置/速度中的最早 App 观测时刻。估计传播到当前控制拍，IMU 自身仍需新鲜。App 观测时刻为缓存首次观测时刻，硬件采样时间另有来源合同。CAN 查询和安全动作保持原实现。

| 同一生产 `ctrl_step` 夹具 | 结果 |
| --- | --- |
| 修改前，每拍只有一条腿的两轴 RUN_PAIR 更新，四腿轮转 | 停止同步反馈后 18 ms，缓存最老 6 ms，Load=0xf、Height 有效，但 BODY_V 失效并进入 SENSOR/LOWER，断言失败 |
| 修改后，四条支撑腿以相同方式轮转 40 拍 | 40 拍保持 STAND，校正时戳最大年龄 4 ms。注入的同向关节速度得到终点纵向估计 −0.037574 m/s，与独立运动学预期相符 |
| 修改后，仍轮转八轴，只有对角两足支撑 40 拍 | 40 拍保持 STAND、Load=0x6，校正时戳最大年龄 8 ms |
| 修改后，停止更新，再仅更新髋轴，最后完全停止 | 重复缓存和单轴更新均未刷新校正时戳。BODY_V 到期、Height 仍有效时进入 SENSOR/LOWER，继续超龄后进入 SENSOR/PASSIVE，力矩掩码清零 |

## AF-R2 正常换相保留遥控输入

`ctrl_gait` 已批准进入 TROT 后，在四腿支撑的对角交接空档保持 TROT。条件为当前请求仍有效，四腿支撑仍获接纳。真正退出仍按原有接触交接和安全仲裁处理。NEXT 的 `app_rc` 仅在实际 STAND 且请求 STAND 时把 CH3 解释为站高。有效模式及请求均为 TROT，并且急停未生效时，CH3 才可解锁或继续输出步态指令。失联、退出、PASSIVE 和故障后按原规则重新解锁。

夹具以 100 Hz 送入打包的 SBUS 字节，使用生产 SBUS 解码和 `app_rc_tick`。宿主适配把实际 RC 输出和姿态请求按 MCU 映射送入 500 Hz 生产 `ctrl_step` 和步态状态机，返回的批准模式供下一次 RC 采样使用。时钟、关节反馈和接触力为内存夹具。

| 证据 | 修改前 | 修改后 |
| --- | --- | --- |
| 首次对角换相，拍 837 | 请求 TROT，批准 STAND | 请求及批准均为 TROT |
| 换相后 RC 采样，拍 840 | 前进、偏航清零，站高变为 0.355186 m，断言失败 | RC 前进 0.290380、偏航 −0.194015，站高 0.320045 m。核心收到非零速度和偏航 |
| 第二次换相，拍 1000 | 夹具已在首次换相失败 | 两次换相之间保持 TROT，指令与站高保持相同 |
| 人工切 STAND、失联重连、驱动故障后恢复 | — | 旧指令清零，重新进入 TROT 时需再次完成 CH3 低位解锁 |

## 改动位置

| 文件 | 位置 |
| --- | --- |
| `USER_FILE/Componnet/control/ctrl_estimate.c` | `correct_velocity`、`retire_velocity_pair`、`ctrl_estimate` |
| `USER_FILE/Componnet/control/ctrl_core.h` | 速度证据代次、时戳字段及合同 |
| `USER_FILE/Componnet/control/ctrl_gait.c` | `ctrl_gait` 的有效步态模式 |
| `USER_FILE/App/app_rc.c` | `analog_update` 的 NEXT 请求及解锁语义 |
| `tests/control/CMakeLists.txt`、`tests/control/recheck.c` | 注册两项独立宿主回归 |
| `tests/wheel/rc.c` | RC 夹具先发布合法 TROT 请求再模拟核心批准 |

## 实际命令与产物

在工程根目录运行以下命令即可复跑修复后的回归和独立 ARM 构建。

```bash
out=build/s05-af-recheck
cmake -S tests/control -B "$out/host" -G Ninja
cmake --build "$out/host" --parallel 4
ctest --test-dir "$out/host" --output-on-failure
"$out/host/next_recheck" velocity > "$out/after-velocity.log"
"$out/host/next_recheck" radio > "$out/after-radio.log"

for entry in Legacy Next; do
  cmake -S . -B "$out/$entry" -G Ninja \
    -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
    -DCMAKE_BUILD_TYPE=Debug -DAPP_LEGS_CONTROLLER="${entry^^}"
  cmake --build "$out/$entry" --parallel 4
  arm-none-eabi-objcopy -O binary "$out/$entry/dog_test.elf" "$out/$entry/dog_test.bin"
done
cmp build/s05-af/final/Legacy/dog_test.bin "$out/Legacy/dog_test.bin"
cmp build/s05-af/final/Legacy/telemetry/schema.json "$out/Legacy/telemetry/schema.json"
for suite in dwt wheel shs uart; do bash "tests/$suite/run.sh"; done
python3 tests/telemetry/test_pipeline.py
```

复跑修改前证据时，把原生产文件放入临时副本并保留同一测试源码。两个可执行命令预期因断言以 134 结束。

```bash
out=build/s05-af-recheck
shadow=$(mktemp -d /tmp/af-r1-r2-before.XXXXXX)
mkdir -p "$shadow/tests"
cp -a USER_FILE "$shadow/"
cp -a tests/control "$shadow/tests/"
cp "$out"/before-source/ctrl_* "$shadow/USER_FILE/Componnet/control/"
cp "$out/before-source/app_rc.c" "$shadow/USER_FILE/App/"
cmake -S "$shadow/tests/control" -B "$shadow/host" -G Ninja
cmake --build "$shadow/host" --parallel 4
ulimit -c 0
"$shadow/host/next_recheck" velocity
"$shadow/host/next_recheck" radio
```

前后日志为 `before-velocity.log`、`after-velocity.log`、`before-radio.log`、`after-radio.log`。宿主 7/7、遥测 17/17、DWT、Wheel、SHS、UART 回归通过。独立 ARM 构建的 ELF、MAP、裸 Flash 镜像和 schema 位于 `Legacy/` 与 `Next/`。LEGACY 的 Flash 镜像及 schema 均与上一轮已验证版本逐字节一致，SHA256 在 `legacy-identity.log`。

| Debug 构建 | Flash B | DTCMRAM B | RAM_D2 B |
| --- | ---: | ---: | ---: |
| LEGACY | 79,760 | 80,672 | 32 |
| NEXT | 125,112 | 94,320 | 32 |
| NEXT 相对上一轮 | +680 | +8 | 0 |

目标机 2 ms 时限、ISR 负载、真实 CAN 到达时序、传感器和接触表现仍待独立验收。本轮未连接调试器、未烧录、未发 CAN、未操作实机、未修改仿真工程、未提交 Git，继续保留 NEXT 实机锁，停在独立复验前。
