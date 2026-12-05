# UART7 DMA 独立台架测试

本工具验证 PE8 → 串口适配器 → PC 的单向链路。固件启动后由 Main 自动生成测试流。默认固件关闭此负载。测试帧拥有独立格式，现有 ROSys RTT 数据仍由原采集工具处理。

## 构建与人工运行

在工程根目录运行。每种配置使用独立目录，实验记录应保留该目录的 ELF 和 MAP。

```bash
cmake -S . -B build/c026-p0 -G Ninja -DCMAKE_BUILD_TYPE=Debug -DAPP_TELEMETRY_ENABLE=0
cmake --build build/c026-p0
cmake -S . -B build/c026-default -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/c026-default

for rate in 60000 100000 0; do
    cmake -S . -B "build/c026-$rate" -G Ninja -DCMAKE_BUILD_TYPE=Debug \
        -DAPP_TELEMETRY_ENABLE=0 -DAPP_UART_BENCH_ENABLE=1 -DAPP_UART_BENCH_RATE="$rate"
    cmake --build "build/c026-$rate"
done
```

| 工况 | 启用项 | 观察方法 |
|---|---|---|
| P0 | 仅控制系统 | 按本次 ELF 只读观察 `g_ctrl` 的 tick、各任务耗时、最大值和超期计数 |
| P1 | 默认 RTT | 用现有 RTT 工具采集 Ctrl，活动 RTT 读者应持续接收 |
| P2 | UART 定速 | 两次分别选择 60000、100000，保存接收结果和 MCU 计数 |
| P3 | UART 饱和 | 选择 0，Main 每轮最多生成两帧，仅在有空间时提交 |

人工选择相应目录的 `dog_test.elf` 烧录。根目录现有 `openocd.cfg` 固定使用 `build/dog_test.elf`，直接运行该脚本会选中这个固定路径。将 PE8 TX 接到支持 3.3 V 电平和 2 Mbps 的 USB 串口适配器 RX，并连接共地。固件上电运行后，由 Linux PC 执行以下命令。每次新建 UTC 时间目录，保存 `raw.bin` 和 `result.json`。

```bash
python3 tools/uart_bench/receive.py --device /dev/ttyACM0 --baud 2000000 --duration 60 --output captures/uart
# P1 使用已有 RTT 工具
python3 tools/telemetry/capture.py --elf build/c026-default/dog_test.elf --name p1_rtt
```

串口为 8N1，关闭软硬件流控。程序配置串口后清空主机接收队列并开始计时。适配器内部积压、首帧之前及末帧之后的完整帧损失不可推断。超时正常停止、Ctrl+C 或设备断开时保存已读数据，结束原因见 JSON。进程退出码表明是否收到有效数据及是否有 I/O 错误，数据完整性按下述字段审核。

## 速率与控制测量

每帧固定 200 B。所有整数小端，依次为 `U7B1`、32 位序号、16 位图案长度、19 个 32 位统计字、112 B 确定性图案及 16 位 CRC-16/CCITT-FALSE。CRC 从序号覆盖至图案末尾。每个图案字节为 `(seq + (seq >> 8) + 29*i) & 255`。统计字的线序见接收器的 `METRICS`。序号仅在完整入队后递增。生成器错过时隙或队列拒绝由 MCU 计数体现。

| 字段 | 含义 |
|---|---|
| `target_Bps`、`mcu_rates.scheduled_Bps` | 编译目标和按 MCU 毫秒时基计算的到期字节速率。饱和模式目标为 0 |
| `generated_Bps`、`enqueued_Bps`、`uart_completed_Bps`（均在 `mcu_rates`） | 首末有效 MCU 快照间实际构造、完整入队、已收到 UART TC 确认的字节速率。快照先于本帧入队 |
| `pc_valid_wire_Bps` | PC 窗口内通过长度、CRC、图案检查的完整帧字节数除以单调时钟实测秒数，含协议开销 |
| `pc_valid_payload_Bps` | 同一窗口仅计图案字节 |
| `prefix_bytes`、`trailing_bytes`、`interior_*` | 头尾边界与两个有效帧之间的错帧、缺序、未成帧字节分开记录。另查重复、倒序及连续性 |
| `first_mcu`、`last_mcu`、`overrun_delta` | MCU 边界计数、控制耗时和启动以来最大值，以及可计算时的超期增量。每帧只观察一个控制快照 |
| `sampled_exec_peak_us`、`mean_service_cycles`、`service_max_cycles`（末项在 MCU 快照） | 采样观察到的控制峰值、区间内 BSP 服务每次调用的平均周期、启动以来 BSP 单次最高周期 |

定速目标含整帧开销，60,000 和 100,000 B/s 分别对应 300 和 500 帧/s。2 Mbps、8N1 的线路上限为 200,000 数据字节/s。定速模式按毫秒累计配额，一次最多补两帧，逾期或拒绝记入 `skipped_frames`。MCU 速率与 PC 速率使用各自的时钟与观测区间，窗口边界会带来整帧量化误差。字段为 32 位时按模差计算，跨重启或多次回绕的长记录须分段审阅。

`g_ctrl.exec_us` 是上一已完成拍的控制函数耗时。超期按内核周期严格超过 2 ms 累计。控制计时范围沿用现有 DWT 实现。UART 计时包围 Main 的 `bsp_uart_service()`，包含空闲调用及区间内抢占，帧构造、复制入队及区间外的 IRQ 开销另计。这些指标不能推得 CPU 总负载或 IRQ 入口抖动。DWT 失败时 MCU 报告 0 Hz 和无效耗时，PC 对缺少依据的区间指标输出 null。

## DMA 内存与故障边界

链接脚本将 `.dma_buffer` 及其子段放入 DMA1 可访问的 RAM_D2。段和经 `BSP_DMA_BUFFER(name)` 声明的对象均按 32 B 对齐，ELF 边界为 `__dma_buffer_start__` 和 `__dma_buffer_end__`（尾地址开区间）。NOLOAD 段在启动时不清零。SBUS 和 UART7 分别使能 SRAM1 时钟，SBUS 仅发布已收到的完整帧，UART7 在开启 DMA 前写好所有待发字节。当前 D-Cache 关闭；将来开启前须将该区域设为非缓存区，或重新设计按所有权分离缓存行的 clean/invalidate 操作。仅有地址对齐不足以保证一致性。

BSP 的逻辑端口 `BSP_UART_PORT7` 对应 UART7 / DMA1 Stream1。Main 独占入队和调度。环容量 4096 B，默认达到 512 B 或等待 2 ms 后启动一次连续段，环回后分两次发送。在传区段仍计入占用。ISR 发布完成或错误事件，只有 UART TC 被确认后才结算正常字节。Main 在启动和处理事件时暂时屏蔽优先级 7 及更低的 IRQ，TIM6（5）与 SBUS（6）可抢占。填充和编码不持有这把锁。GCC 链接选项 `--wrap=HAL_DMA_Start_IT` 保证在本版 HAL 已启动 stream、尚未打开 UART DMAT 的窗口关闭 HTIE，避免短段完成时写回过期的 EN 位。其他 DMA 句柄透传。升级 HAL 或更换链接工具时应复查调用顺序及最终 ELF。

发送超时为本段理论线时向上取整再加 10 ms。异步 abort 可能同步回调；Main 同时检查 abort 完成事件、stream EN、UART DMAT/TCIE 和两个 HAL READY 状态。确认安全后丢弃整个未结队列，其中可能有已部分上线的字节。超出 10 ms 仍不能证明停机时锁定缓冲区，保留 queued_bytes，直到重启。连续三次失败同样停用该 UART。超时在 Main 服务时判断。完整驱动计数可通过本次 ELF 的 `uart7_stats` 查看，`dropped_bytes` 表示废弃的待结算字节。现有厂商 DMA IRQ 在传输错误（TE）分支有有界的 EN 轮询，需在板上检查该异常路径延迟。

## 离线复查与台架验收

```bash
bash tests/uart/run.sh
python3 tests/uart/check_layout.py build/c026-default
python3 tests/uart/check_layout.py build/c026-60000 --bench
arm-none-eabi-nm -n build/c026-60000/dog_test.elf | grep -E 'dma_buffer_|uart7_stats|g_uart_bench|g_ctrl$'
```

1. 固定板上负载和输入条件，按 P0、P1、P2 两档、P3 分别运行至少 60 秒。P0/P1 可在窗口前后只读记录 `g_ctrl`。同时检查 UART5 的 SBUS 帧序号持续递增、错误计数和既有失联保护表现。
2. P2/P3 保存对应 ELF、原始接收和 JSON。核对持续时间、DWT 有效、控制 tick 前进、`overrun_delta == 0`。审核区间内 CRC、序号缺失、重复、倒序、未成帧字节，以及 UART 错误、丢弃、跳过时隙和恢复计数。检查头尾记录后再解释区间损失。
3. 以 `pc_valid_wire_Bps` 复核最低 60,000 B/s、理想 100,000 B/s；结合定速与饱和两种结果、首尾量化和两端时钟偏差解释阈值附近读数。记录实际 UART 完成速率、服务峰值和控制最大耗时。主机模拟和线路理论上限均不能代替这项实测。
