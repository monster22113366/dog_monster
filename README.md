1. 关键目录：USER_FILE，其它都是cubemx生成的脚手架

## 当前控制器基线

本分支只构建 QP / Swing IK 控制器；`main` 的 `66c78ce` 保留旧控制基线和其工具。旧的 Legacy / Next 构建选择已移除。若沿用旧的 `build/Debug`，首次请执行 `cmake --preset Debug -UAPP_LEGS_CONTROLLER` 清除旧缓存变量，或使用独立的新构建目录。

```sh
cmake --preset Debug
cmake --build --preset Debug
cmake -S tests/control -B build/control-host -G Ninja
cmake --build build/control-host
ctest --test-dir build/control-host --output-on-failure
```

每次采集请使用与 ELF 同次生成的 `build/Debug/telemetry/schema.json`。新版调试量在 `next_control`、`next_torque` 和 `next_drive`，不再发布旧控制器专用的增益或虚拟力占位字段。历史验收报告中的双构建命令适用于返修检查点，不适用于此基线。

本基线仅完成离线验证；实机参数锁保持，不作为实机放行或 S06-B 完成证据。

2. USER_FILE分三层：bsp,component,app。
    - bsp对接硬件
    - component纯软件算法，与硬件无关。里面包括通信协议、运动学和新版控制核心等,供app调用
    - app是应用层，大多数采用状态机。app会调用component层的算法，对接bsp的库函数
3. app层的调用层次
    - app_ctrl和app_scheduler是最上层的任务调度器，负责任务函数的调用
    - 剩余app层主要由三类:腿，底盘，其它
        - 腿：app_leg，app_motorSHS
        - 底盘：app_chassis，app_motorQZB
        - 其它：app_imu,app_rc,telemetry
4. 编译烧录
    - 前置环境：cmake，ninja，arm-none-eabi-gcc,openocd
    - 命令：见工程根目录下的cmd.txt，在终端对应目录运行即可
5. 其它
    - [app_config.h](USER_FILE/App/app_config.h) 是用户切换硬件功能及安全配置的统一入口。布尔开关均可由编译参数覆盖，取值为 0 或 1。
    - `APP_WHEEL_ENABLE=0` 默认纯四足，使用 CAN1/2。`1` 加入底盘、QZB 和 CAN3。
    - `APP_TELEMETRY_ENABLE=1` 默认启用 RTT 遥测。置 0 后仍保留控制自身的 DWT 耗时统计，已有实验仍可离线解析。
    - `APP_RC_ENABLE_DEFAULT=1` 默认使能遥控。`APP_CHASSIS_IGNORE_LEGS=0` 默认启用腿部联锁。仅轮子悬空的台架可将后者置 1。
6. 遥控器操作
    - 详见USER_FILE\App\app_rc.h,有注释
7. 调试说明
    - 要看的变量：
        - g_legs.zeroed
        - g_legs.zero_req
        - g_legs.mode
        - g_rc.enable
        - 

8. ROSys 正式通道采用 USB-SWD + RTT
    - 新版载荷按构建生成的 schema 计算，旧版实测吞吐不能直接沿用。本机 `python3 tools/telemetry/capture.py --name static_test` 自动选用台架优化版 OpenOCD。
    - 从编译、人工烧录到采集、重解析、打包及离线测试，见 [Telemetry 使用说明](tools/telemetry/README.md)。

9. UART7 独立实验已冻结
    - 默认固件跳过 UART7 初始化与服务，链接器仅为 SBUS 保留 DMA 接收缓冲。恢复独立 UART 实验使用 `cmake --preset UARTBench && cmake --build --preset UARTBench`，该配置关闭 RTT。重新生成 CubeMX 代码时检查 UART7 初始化调用仍受 `APP_UART_BENCH_ENABLE` 保护。
    - MCU 发送及 DMA 完成计数正常，TX 对 GND 平均约 2.7 V，TX 到 RXD 导通且已共地。曾单次收到 35,984 B 无有效帧头的数据。STA 以 3.3 V 接入 5 V 输入，VRef 实测约 2.8 V。供电隔离实验待做，故障原因待定。DMA 内存、负载选择、接线、接收命令和 P0–P3 验收见 [UART7 DMA 台架说明](tools/uart_bench/README.md)。
