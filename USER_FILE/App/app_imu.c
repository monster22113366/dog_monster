/*
 * 本文件属于 App 应用层，组合 Bsp IMU 与 att_est 组件实现机身姿态任务。
 * 依赖 bsp_imu 的硬件接口、att_est 卡尔曼、app_ctrl 控制时基及标准数学/内存函数。
 * 安装方向由 IMU_MOUNT 把芯片系换算到机体系；结果集中在 g_imu。
 */
#include "app_imu.h"
#include "bsp_imu.h"
#include "att_est.h"
#include "app_ctrl.h"
#include <math.h>
#include <string.h>

#ifndef APP_IMU_TIMEOUT_MS
/* 无新样本超过该时长判为失效，单位毫秒。 */
#define APP_IMU_TIMEOUT_MS 20u
#endif

/* IMU_MOUNT为芯片系 -> 机体系映射矩阵（行优先）。
 * USB 侧朝狗头，为+X
 * CAN1/CAN2 侧朝狗左，为+Y
 * 板子带stm32的那一面朝天空，为+Z
 此方向的芯片系即机体系；若安装改变，按此修改矩阵。 */
static const float IMU_MOUNT[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};

/* 卡尔曼参数取 SIL 验证值；顺序：q_ang, q_bias, r, acc_gate。 */
static att_cfg_t s_cfg = {1e-6f, 1e-8f, 0.03f, 0.0f};

volatile imu_debug_t g_imu;

static struct {
    att_state_t att;
    uint32_t last_sample_ms; /* 上一次交给滤波器的样本时刻，单位 ms */
} s_imu;

/* app_imu_init：复位调试状态、初始化硬件与滤波器
 * 参数：无
 * 返回：无，Bsp 返回值写入 g_imu.init_err
 * 说明：默认测量噪声 0.03；首个有效样本建立倾角和时间基准。
 */
void app_imu_init(void) {
    memset((void *)&g_imu, 0, sizeof(g_imu));
    memset(&s_imu, 0, sizeof(s_imu));
    g_imu.kf_r = 0.03f;
    s_cfg.r = g_imu.kf_r;
    g_imu.init_err = (int8_t)bsp_imu_init();
    att_init(&s_imu.att, &s_cfg);
}

/* app_imu_tick：读取最新样本并发布机身姿态
 * 参数：无
 * 返回：无
 * 说明：初始化失败只保持 ok=0；正值 kf_r 每拍同步，超时采用可回绕的毫秒差。
 */
void app_imu_tick(void) {
    if (g_imu.init_err != 0) {
        g_imu.ok = 0u;
        return;
    }
    const uint32_t now = app_ctrl_ms();
    const uint32_t elapsed_ms = now - s_imu.last_sample_ms;

    const float r = g_imu.kf_r;
    if (isfinite(r) && r > 0.0f)
        s_cfg.r = r;

    bsp_imu_sample_t raw;
    if (bsp_imu_read(&raw) != 0) {
        if (elapsed_ms > APP_IMU_TIMEOUT_MS)
            g_imu.ok = 0u;
        return;
    }
    if (!s_imu.att.first && elapsed_ms == 0u)
        return;

    /* 短缺帧保留完整的样本间隔，只校正一次。超龄后用新比力重建
     * 倾角，待下一个有效样本再发布 ok，避免跨失效区间补积分。 */
    if (!s_imu.att.first && elapsed_ms > APP_IMU_TIMEOUT_MS)
        att_init(&s_imu.att, &s_cfg);
    const uint8_t valid = !s_imu.att.first;
    /* att_update 要求正 dt，首样本只初始化，忽略这个间隔。 */
    const float dt = (valid ? elapsed_ms : APP_IMU_PERIOD_MS) * 0.001f;
    float gyro[3], acc[3];
    for (int i = 0; i < 3; i++) {
        gyro[i] = IMU_MOUNT[i][0] * raw.gyro[0] + IMU_MOUNT[i][1] * raw.gyro[1] + IMU_MOUNT[i][2] * raw.gyro[2];
        acc[i] = IMU_MOUNT[i][0] * raw.acc[0] + IMU_MOUNT[i][1] * raw.acc[1] + IMU_MOUNT[i][2] * raw.acc[2];
    }
    att_update(&s_imu.att, &s_cfg, gyro, acc, dt);
    for (int i = 0; i < 3; i++) {
        g_imu.gyro[i] = gyro[i] - s_imu.att.bias[i];
        g_imu.gyro_raw[i] = gyro[i];
        g_imu.acc[i] = acc[i];
    }
    g_imu.roll = s_imu.att.roll;
    g_imu.pitch = s_imu.att.pitch;
    s_imu.last_sample_ms = now;
    g_imu.count++;
    g_imu.ok = valid;
}
