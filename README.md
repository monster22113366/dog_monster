1. 关键目录：USER_FILE，其它都是cubemx生成的脚手架
2. USER_FILE分三层：bsp,component,app。
    - bsp对接硬件
    - component纯软件算法，与硬件无关。里面包括通信协议，pid，vmc等,供app调用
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
    - [app_config.h](USER_FILE/App/app_config.h) 是用户切换硬件功能及安全配置的统一入口。四个开关均可由编译参数覆盖，取值为 0 或 1。
    - `APP_WHEEL_ENABLE=0` 默认纯四足，使用 CAN1/2。`1` 加入底盘、QZB 和 CAN3。
    - `APP_TELEMETRY_ENABLE=1` 默认启用 RTT 遥测。置 0 后固件仅保留控制自身的 DWT 耗时统计，已有实验仍可离线解析。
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

8. RTT 遥测
    - 从编译、人工烧录到采集、重解析、打包及离线测试，见 [Telemetry 使用说明](tools/telemetry/README.md)。
