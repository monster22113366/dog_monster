/*
 * 本文件属于主机测试层，验证 PID、腿运动学、VMC 和步态组件的公开接口。
 * 每个场景独立执行；断言累计通过/失败数，失败时打印函数、行号和表达式。
 * 依赖四个组件头文件、<math.h>、<stdio.h>、<string.h>；不依赖 HAL 或测试框架。
 * 从仓库根目录运行 bash test/run_tests.sh；main 在任一断言失败时返回非零。
 */
#include "pid.h"
#include "leg_kin.h"
#include "vmc.h"
#include "gait.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    unsigned passed;
    unsigned failed;
} test_stats_t;

#define CHECK(stats, condition) do { \
    if (condition) { \
        ++(stats)->passed; \
    } else { \
        ++(stats)->failed; \
        printf("FAIL %s:%d: %s\n", __func__, __LINE__, #condition); \
    } \
} while (0)

#define CHECK_NEAR(stats, actual, expected, tolerance) \
    CHECK(stats, fabsf((actual) - (expected)) <= (tolerance))

#define DEG_TO_RAD 0.01745329251994329577f

static const leg_geom_t geometry = {0.210f, 0.250f, 0.136f, 0.436f};
static const gait_param_t gait = {0.20f, 0.06f, 0.30f, 0.32f};

/* point_error：计算两个足端位置之间的距离
 * 参数：a、b 为 {x,z} 坐标，单位 m
 * 返回：欧氏距离，单位 m
 * 说明：用整体位置误差验证正逆解及切换连续性。
 */
static float point_error(const float a[2], const float b[2]) {
    const float dx = a[0] - b[0];
    const float dz = a[1] - b[1];
    return sqrtf(dx * dx + dz * dz);
}

/* test_pid_p_only：验证纯比例输出及初始化
 * 参数：t 为断言统计
 * 返回：无
 * 说明：积分和微分增益为零，检查正负误差。
 */
static void test_pid_p_only(test_stats_t *t) {
    pid_ctrl_t p;
    pid_init(&p, 2.0f, 0.0f, 0.0f, 3.0f, 20.0f);
    CHECK(t, p.kp == 2.0f && p.ki == 0.0f && p.kd == 0.0f);
    CHECK(t, p.i_max == 3.0f && p.out_max == 20.0f);
    CHECK(t, p.i_out == 0.0f && p.last_fb == 0.0f && p.first == 1u);
    CHECK_NEAR(t, pid_calc(&p, 4.0f, 1.0f, 0.1f), 6.0f, 1e-6f);
    CHECK_NEAR(t, pid_calc(&p, -2.0f, 1.0f, 0.1f), -6.0f, 1e-6f);
}

/* test_pid_integral：验证积分按时间累计及双向限幅
 * 参数：t 为断言统计
 * 返回：无
 * 说明：输出上限大于积分上限，避免两种限幅混淆。
 */
static void test_pid_integral(test_stats_t *t) {
    pid_ctrl_t p;
    const float expected[] = {0.4f, 0.8f, 1.0f, 1.0f};
    pid_init(&p, 0.0f, 2.0f, 0.0f, 1.0f, 10.0f);
    for (unsigned i = 0; i < sizeof(expected) / sizeof(expected[0]); ++i) {
        CHECK_NEAR(t, pid_calc(&p, 2.0f, 0.0f, 0.1f), expected[i], 1e-6f);
        CHECK_NEAR(t, p.i_out, expected[i], 1e-6f);
    }
    CHECK_NEAR(t, pid_calc(&p, -20.0f, 0.0f, 0.1f), -1.0f, 1e-6f);
    CHECK_NEAR(t, p.i_out, -1.0f, 1e-6f);
    CHECK_NEAR(t, pid_calc(&p, -20.0f, 0.0f, 0.1f), -1.0f, 1e-6f);
}

/* test_pid_output_limit：验证输出正负限幅
 * 参数：t 为断言统计
 * 返回：无
 * 说明：比例输出超过 out_max 时应精确截到边界。
 */
static void test_pid_output_limit(test_stats_t *t) {
    pid_ctrl_t p;
    pid_init(&p, 5.0f, 0.0f, 0.0f, 10.0f, 3.0f);
    CHECK(t, pid_calc(&p, 10.0f, 0.0f, 0.1f) == 3.0f);
    CHECK(t, pid_calc(&p, -10.0f, 0.0f, 0.1f) == -3.0f);
}

/* test_pid_measurement_derivative：验证首拍及测量微分
 * 参数：t 为断言统计
 * 返回：无
 * 说明：目标阶跃不产生 D 冲击；反馈变化产生 -kd*dfb/dt。
 */
static void test_pid_measurement_derivative(test_stats_t *t) {
    pid_ctrl_t p;
    pid_init(&p, 1.0f, 0.0f, 2.0f, 0.0f, 100.0f);
    CHECK_NEAR(t, pid_calc(&p, 4.0f, 3.0f, 0.1f), 1.0f, 1e-6f);
    CHECK(t, p.first == 0u && p.last_fb == 3.0f);
    CHECK_NEAR(t, pid_calc(&p, 8.0f, 3.0f, 0.1f), 5.0f, 1e-6f);
    CHECK_NEAR(t, pid_calc(&p, 8.0f, 3.5f, 0.1f), -5.5f, 1e-5f);
    CHECK_NEAR(t, pid_calc(&p, 8.0f, 3.0f, 0.2f), 10.0f, 1e-5f);
}

/* test_pid_invalid_dt：验证非正采样周期不改变状态
 * 参数：t 为断言统计
 * 返回：无
 * 说明：分别检查首拍及已有积分历史，逐字节比较状态并验证输出限幅。
 */
static void test_pid_invalid_dt(test_stats_t *t) {
    pid_ctrl_t p = {0};
    unsigned char snapshot[sizeof(p)];
    pid_init(&p, 2.0f, 1.0f, 3.0f, 4.0f, 5.0f);
    memcpy(snapshot, &p, sizeof(p));
    CHECK_NEAR(t, pid_calc(&p, 0.5f, 0.25f, 0.0f), 0.5f, 1e-6f);
    CHECK(t, memcmp(snapshot, &p, sizeof(p)) == 0);
    CHECK_NEAR(t, pid_calc(&p, 0.5f, 0.25f, -0.1f), 0.5f, 1e-6f);
    CHECK(t, memcmp(snapshot, &p, sizeof(p)) == 0);
    CHECK_NEAR(t, pid_calc(&p, 2.0f, 1.0f, 0.25f), 2.25f, 1e-6f);
    memcpy(snapshot, &p, sizeof(p));
    CHECK_NEAR(t, pid_calc(&p, 1.5f, 1.0f, 0.0f), 1.25f, 1e-6f);
    CHECK(t, memcmp(snapshot, &p, sizeof(p)) == 0);
    CHECK(t, pid_calc(&p, 4.0f, 1.0f, 0.0f) == 5.0f);
    CHECK(t, memcmp(snapshot, &p, sizeof(p)) == 0);
    CHECK(t, pid_calc(&p, -4.0f, 1.0f, -0.1f) == -5.0f);
    CHECK(t, memcmp(snapshot, &p, sizeof(p)) == 0);
}

/* test_pid_null：验证 PID 空指针安全
 * 参数：t 为断言统计
 * 返回：无
 * 说明：初始化和复位应安全返回，计算应返回零。
 */
static void test_pid_null(test_stats_t *t) {
    pid_init(NULL, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f);
    pid_reset(NULL);
    CHECK(t, pid_calc(NULL, 1.0f, 2.0f, 0.1f) == 0.0f);
    CHECK(t, pid_calc(NULL, 1.0f, 2.0f, 0.0f) == 0.0f);
}

/* test_pid_reset：验证复位清除历史但保留参数
 * 参数：t 为断言统计
 * 返回：无
 * 说明：先建立积分和反馈历史，再检查复位后首拍不产生微分。
 */
static void test_pid_reset(test_stats_t *t) {
    pid_ctrl_t p;
    pid_init(&p, 1.25f, 0.5f, 2.0f, 3.0f, 10.0f);
    (void)pid_calc(&p, 4.0f, 2.0f, 0.2f);
    CHECK(t, p.i_out != 0.0f && p.last_fb == 2.0f && p.first == 0u);
    pid_reset(&p);
    CHECK(t, p.i_out == 0.0f && p.last_fb == 0.0f && p.first == 1u);
    CHECK(t, p.kp == 1.25f && p.ki == 0.5f && p.kd == 2.0f);
    CHECK(t, p.i_max == 3.0f && p.out_max == 10.0f);
    CHECK_NEAR(t, pid_calc(&p, 8.0f, 8.0f, 0.1f), 0.0f, 1e-6f);
}

/* test_leg_fold_pose：验证折叠姿态的几何坐标
 * 参数：t 为断言统计
 * 返回：无
 * 说明：使用给定角度，足端距离参考位置须小于 5 mm。
 */
static void test_leg_fold_pose(test_stats_t *t) {
    float p[2] = {0.0f, 0.0f};
    const float expected[2] = {0.0773f, 0.1122f};
    const int result = leg_fk(&geometry, -55.44f * DEG_TO_RAD, 124.47f * DEG_TO_RAD, p);
    CHECK(t, result == 0);
    if (result == 0)
        CHECK(t, point_error(p, expected) < 0.005f);
}

/* test_leg_stand_round_trip：验证站立点的逆解正解闭环
 * 参数：t 为断言统计
 * 返回：无
 * 说明：(0,0.30) 的整体位置误差须小于 1e-5 m。
 */
static void test_leg_stand_round_trip(test_stats_t *t) {
    const float target[2] = {0.0f, 0.30f};
    float qh, qk, actual[2];
    const int ik_result = leg_ik(&geometry, target, &qh, &qk);
    CHECK(t, ik_result == 0);
    if (ik_result != 0)
        return;
    const int fk_result = leg_fk(&geometry, qh, qk, actual);
    CHECK(t, fk_result == 0);
    if (fk_result == 0)
        CHECK(t, point_error(actual, target) < 1e-5f);
}

/* test_leg_grid_round_trip：验证足端网格的逆解正解闭环
 * 参数：t 为断言统计
 * 返回：无
 * 说明：覆盖 x=[-0.15,0.15]、z=[0.15,0.42]；超出腿长上限的角点应被拒绝。
 */
static void test_leg_grid_round_trip(test_stats_t *t) {
    for (int ix = -6; ix <= 6; ++ix) {
        for (int iz = 0; iz <= 10; ++iz) {
            const float target[2] = {(float)ix * 0.025f, 0.15f + (float)iz * 0.027f};
            const float l = sqrtf(target[0] * target[0] + target[1] * target[1]);
            float qh, qk, actual[2];
            const int ik_result = leg_ik(&geometry, target, &qh, &qk);
            if (l < geometry.l_min || l > geometry.l_max) {
                CHECK(t, ik_result == -1);
                continue;
            }
            CHECK(t, ik_result == 0);
            if (ik_result != 0)
                continue;
            const int fk_result = leg_fk(&geometry, qh, qk, actual);
            CHECK(t, fk_result == 0);
            if (fk_result == 0)
                CHECK(t, point_error(actual, target) < 1e-5f);
        }
    }
}

/* test_leg_ik_rejection：验证逆解腿长限制及零长度保护
 * 参数：t 为断言统计
 * 返回：无
 * 说明：失败不得改写角度；同时确认上下界本身允许通过。
 */
static void test_leg_ik_rejection(test_stats_t *t) {
    const float invalid[][2] = {{0.0f, 0.135f}, {0.0f, 0.437f}, {0.0f, 0.0f}};
    float qh = 7.0f, qk = 8.0f;
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        CHECK(t, leg_ik(&geometry, invalid[i], &qh, &qk) == -1);
        CHECK(t, qh == 7.0f && qk == 8.0f);
    }
    const float lower[2] = {0.0f, geometry.l_min};
    const float upper[2] = {0.0f, geometry.l_max};
    CHECK(t, leg_ik(&geometry, lower, &qh, &qk) == 0);
    CHECK(t, leg_ik(&geometry, upper, &qh, &qk) == 0);
    leg_geom_t zero_l1 = geometry;
    zero_l1.l1 = 0.0f;
    CHECK(t, leg_ik(&zero_l1, lower, &qh, &qk) == -1);
}

/* test_leg_symmetry：验证前后镜像位置的角度关系
 * 参数：t 为断言统计
 * 返回：无
 * 说明：对多个点检查 IK(-x,z)=(-qk,-qh)。
 */
static void test_leg_symmetry(test_stats_t *t) {
    const float points[][2] = {{0.0f, 0.30f}, {0.05f, 0.20f}, {0.12f, 0.30f}, {0.15f, 0.39f}};
    for (unsigned i = 0; i < sizeof(points) / sizeof(points[0]); ++i) {
        const float mirrored[2] = {-points[i][0], points[i][1]};
        float qh, qk, mh, mk;
        const int r1 = leg_ik(&geometry, points[i], &qh, &qk);
        const int r2 = leg_ik(&geometry, mirrored, &mh, &mk);
        CHECK(t, r1 == 0 && r2 == 0);
        if (r1 == 0 && r2 == 0) {
            CHECK_NEAR(t, mh, -qk, 1e-6f);
            CHECK_NEAR(t, mk, -qh, 1e-6f);
        }
    }
}

/* test_leg_jacobian_difference：验证解析雅可比与中心差分一致
 * 参数：t 为断言统计
 * 返回：无
 * 说明：步长 h=1e-4 rad，逐个检查多个姿态的四个矩阵元素，误差小于 1e-3。
 */
static void test_leg_jacobian_difference(test_stats_t *t) {
    const float poses[][2] = {
        {-0.8f, 0.9f}, {-0.4f, 1.6f}, {-1.4f, 0.5f},
        {0.0f, 0.0f}, {-55.44f * DEG_TO_RAD, 124.47f * DEG_TO_RAD}, {-0.01f, 0.01f}
    };
    const float h = 1e-4f;
    for (unsigned i = 0; i < sizeof(poses) / sizeof(poses[0]); ++i) {
        float J[2][2];
        leg_jacobian(&geometry, poses[i][0], poses[i][1], J);
        for (int col = 0; col < 2; ++col) {
            float plus[2] = {poses[i][0], poses[i][1]};
            float minus[2] = {poses[i][0], poses[i][1]};
            float p_plus[2], p_minus[2];
            plus[col] += h;
            minus[col] -= h;
            const int rp = leg_fk(&geometry, plus[0], plus[1], p_plus);
            const int rm = leg_fk(&geometry, minus[0], minus[1], p_minus);
            CHECK(t, rp == 0);
            CHECK(t, rm == 0);
            if (rp != 0 || rm != 0)
                continue;
            for (int row = 0; row < 2; ++row) {
                const float difference = (p_plus[row] - p_minus[row]) / (2.0f * h);
                CHECK(t, fabsf(J[row][col] - difference) < 1e-3f);
            }
        }
    }
}

/* test_leg_fk_invalid_geometry：验证正解拒绝负根号
 * 参数：t 为断言统计
 * 返回：无
 * 说明：半张角为 pi/2，且 l2<l1；失败时位置数组保持不变。
 */
static void test_leg_fk_invalid_geometry(test_stats_t *t) {
    const leg_geom_t invalid = {0.30f, 0.10f, 0.01f, 0.40f};
    float p[2] = {7.0f, 8.0f};
    CHECK(t, leg_fk(&invalid, -90.0f * DEG_TO_RAD, 90.0f * DEG_TO_RAD, p) == -1);
    CHECK(t, p[0] == 7.0f && p[1] == 8.0f);
}

/* test_leg_null：验证运动学各入口的空指针处理
 * 参数：t 为断言统计
 * 返回：无
 * 说明：带返回值的接口报错，雅可比接口不改写有效输出。
 */
static void test_leg_null(test_stats_t *t) {
    float p[2] = {0.0f, 0.30f}, qh = 7.0f, qk = 8.0f;
    float J[2][2] = {{1.0f, 2.0f}, {3.0f, 4.0f}};
    CHECK(t, leg_fk(NULL, 0.0f, 0.0f, p) == -1);
    CHECK(t, leg_fk(&geometry, 0.0f, 0.0f, NULL) == -1);
    CHECK(t, leg_ik(NULL, p, &qh, &qk) == -1);
    CHECK(t, leg_ik(&geometry, NULL, &qh, &qk) == -1);
    CHECK(t, leg_ik(&geometry, p, NULL, &qk) == -1);
    CHECK(t, leg_ik(&geometry, p, &qh, NULL) == -1);
    CHECK(t, qh == 7.0f && qk == 8.0f);
    leg_jacobian(NULL, 0.0f, 0.0f, J);
    leg_jacobian(&geometry, 0.0f, 0.0f, NULL);
    CHECK(t, J[0][0] == 1.0f && J[0][1] == 2.0f && J[1][0] == 3.0f && J[1][1] == 4.0f);
}

/* test_leg_jacobian_singular：验证根项为零时的数值保护
 * 参数：t 为断言统计
 * 返回：无
 * 说明：等长杆在半张角 pi/2 时不可除零，输出各元素须为有限值。
 */
static void test_leg_jacobian_singular(test_stats_t *t) {
    const leg_geom_t singular = {0.20f, 0.20f, 0.0f, 0.40f};
    float J[2][2];
    leg_jacobian(&singular, -90.0f * DEG_TO_RAD, 90.0f * DEG_TO_RAD, J);
    for (int row = 0; row < 2; ++row)
        for (int col = 0; col < 2; ++col)
            CHECK(t, isfinite(J[row][col]));
}

/* test_vmc_force：验证位置、速度及前馈共同作用
 * 参数：t 为断言统计
 * 返回：无
 * 说明：两轴分别采用不同增益，预期值手工计算。
 */
static void test_vmc_force(test_stats_t *t) {
    const vmc_gain_t k = {{100.0f, 200.0f}, {3.0f, 4.0f}, {5.0f, -6.0f}, {100.0f, 100.0f}};
    const float p_ref[2] = {0.30f, 0.40f}, p[2] = {0.10f, 0.25f};
    const float v_ref[2] = {0.20f, -0.10f}, v[2] = {-0.30f, 0.40f};
    float f[2];
    vmc_force(&k, p_ref, v_ref, p, v, f);
    CHECK_NEAR(t, f[0], 26.5f, 1e-5f);
    CHECK_NEAR(t, f[1], 22.0f, 1e-5f);
}

/* test_vmc_force_limit：验证两轴双向力限幅
 * 参数：t 为断言统计
 * 返回：无
 * 说明：使用不同限幅值并交换符号，同时验证零限幅。
 */
static void test_vmc_force_limit(test_stats_t *t) {
    vmc_gain_t k = {{100.0f, 100.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}, {3.0f, 4.0f}};
    const float zero[2] = {0.0f, 0.0f};
    float target[2] = {1.0f, -1.0f}, f[2];
    vmc_force(&k, target, zero, zero, zero, f);
    CHECK(t, f[0] == 3.0f && f[1] == -4.0f);
    target[0] = -1.0f;
    target[1] = 1.0f;
    vmc_force(&k, target, zero, zero, zero, f);
    CHECK(t, f[0] == -3.0f && f[1] == 4.0f);
    k.f_max[0] = 0.0f;
    k.f_max[1] = 0.0f;
    vmc_force(&k, target, zero, zero, zero, f);
    CHECK(t, f[0] == 0.0f && f[1] == 0.0f);
}

/* test_vmc_nan：验证各类 NaN 输入只将对应轴置零
 * 参数：t 为断言统计
 * 返回：无
 * 说明：依次污染目标、反馈、增益、前馈及限幅，另一轴仍输出正常值。
 */
static void test_vmc_nan(test_stats_t *t) {
    for (int axis = 0; axis < 2; ++axis) {
        for (int field = 0; field < 8; ++field) {
            vmc_gain_t k = {{2.0f, 2.0f}, {3.0f, 3.0f}, {4.0f, 4.0f}, {10.0f, 10.0f}};
            float p_ref[2] = {1.0f, 1.0f}, v_ref[2] = {1.0f, 1.0f};
            float p[2] = {0.0f, 0.0f}, v[2] = {0.0f, 0.0f}, f[2];
            float *inputs[] = {p_ref, v_ref, p, v, k.kp, k.kd, k.ff, k.f_max};
            inputs[field][axis] = NAN;
            vmc_force(&k, p_ref, v_ref, p, v, f);
            CHECK(t, f[axis] == 0.0f);
            CHECK_NEAR(t, f[1 - axis], 9.0f, 1e-6f);
        }
    }
}

/* test_vmc_virtual_work：验证雅可比力矩与速度映射的虚功一致性
 * 参数：t 为断言统计
 * 返回：无
 * 说明：多个矩阵、力和角速度组合满足 tau.qd=f.(J*qd)，误差不超过 1e-5。
 */
static void test_vmc_virtual_work(test_stats_t *t) {
    const float matrices[][2][2] = {
        {{1.0f, 0.0f}, {0.0f, 1.0f}}, {{0.2f, -0.3f}, {0.4f, 0.1f}},
        {{-0.7f, 0.5f}, {0.2f, -0.6f}}, {{0.0f, 0.0f}, {0.0f, 0.0f}}
    };
    const float forces[][2] = {{3.0f, 5.0f}, {-7.0f, 2.0f}, {0.0f, -4.0f}};
    const float speeds[][2] = {{0.2f, -0.4f}, {-1.5f, 0.7f}, {0.0f, 2.0f}};
    for (unsigned i = 0; i < sizeof(matrices) / sizeof(matrices[0]); ++i) {
        for (unsigned j = 0; j < sizeof(forces) / sizeof(forces[0]); ++j) {
            for (unsigned k = 0; k < sizeof(speeds) / sizeof(speeds[0]); ++k) {
                float tau[2], velocity[2];
                vmc_torque(matrices[i], forces[j], tau);
                vmc_foot_vel(matrices[i], speeds[k], velocity);
                const float motor_power = tau[0] * speeds[k][0] + tau[1] * speeds[k][1];
                const float foot_power = forces[j][0] * velocity[0] + forces[j][1] * velocity[1];
                CHECK_NEAR(t, motor_power, foot_power, 1e-5f);
            }
        }
    }
}

/* test_vmc_foot_velocity：验证矩阵乘法的行列方向
 * 参数：t 为断言统计
 * 返回：无
 * 说明：选用非对称矩阵，手算速度和力矩以防转置错误被虚功测试抵消。
 */
static void test_vmc_foot_velocity(test_stats_t *t) {
    const float J[2][2] = {{1.0f, 2.0f}, {3.0f, 4.0f}};
    const float qd[2] = {0.25f, -0.5f}, f[2] = {2.0f, -1.0f};
    float v[2], tau[2];
    vmc_foot_vel(J, qd, v);
    vmc_torque(J, f, tau);
    CHECK_NEAR(t, v[0], -0.75f, 1e-6f);
    CHECK_NEAR(t, v[1], -1.25f, 1e-6f);
    CHECK_NEAR(t, tau[0], -1.0f, 1e-6f);
    CHECK_NEAR(t, tau[1], 0.0f, 1e-6f);
}

/* test_vmc_alias：验证向量输入输出共用数组
 * 参数：t 为断言统计
 * 返回：无
 * 说明：映射第二分量不得使用已被第一分量覆盖的输入。
 */
static void test_vmc_alias(test_stats_t *t) {
    const float J[2][2] = {{1.0f, 2.0f}, {3.0f, 4.0f}};
    float qd[2] = {0.25f, -0.5f}, f[2] = {2.0f, -1.0f};
    vmc_foot_vel(J, qd, qd);
    vmc_torque(J, f, f);
    CHECK_NEAR(t, qd[0], -0.75f, 1e-6f);
    CHECK_NEAR(t, qd[1], -1.25f, 1e-6f);
    CHECK_NEAR(t, f[0], -1.0f, 1e-6f);
    CHECK_NEAR(t, f[1], 0.0f, 1e-6f);
}

/* test_gait_s5_values：验证五次插值的三个基准点
 * 参数：t 为断言统计
 * 返回：无
 * 说明：端点和中点应分别为 0、1、0.5。
 */
static void test_gait_s5_values(test_stats_t *t) {
    CHECK(t, gait_s5(0.0f) == 0.0f);
    CHECK(t, gait_s5(1.0f) == 1.0f);
    CHECK(t, gait_s5(0.5f) == 0.5f);
}

/* test_gait_s5_clamp：验证五次插值的输入限幅
 * 参数：t 为断言统计
 * 返回：无
 * 说明：区间外输入应返回对应端点。
 */
static void test_gait_s5_clamp(test_stats_t *t) {
    CHECK(t, gait_s5(-0.1f) == 0.0f);
    CHECK(t, gait_s5(-10.0f) == 0.0f);
    CHECK(t, gait_s5(1.1f) == 1.0f);
    CHECK(t, gait_s5(10.0f) == 1.0f);
}

/* test_gait_s5_monotonic：验证归一化插值单调性
 * 参数：t 为断言统计
 * 返回：无
 * 说明：对 100 个递增采样点检查单调不减及输出范围。
 */
static void test_gait_s5_monotonic(test_stats_t *t) {
    float previous = gait_s5(0.0f);
    for (int i = 1; i <= 100; ++i) {
        const float current = gait_s5((float)i / 100.0f);
        CHECK(t, current >= previous);
        CHECK(t, current >= 0.0f && current <= 1.0f);
        previous = current;
    }
}

/* test_gait_phase_zero：验证周期起点
 * 参数：t 为断言统计
 * 返回：无
 * 说明：摆动起点位于后方半步长，z 为支撑高度。
 */
static void test_gait_phase_zero(test_stats_t *t) {
    float p[2];
    gait_trot_foot(&gait, 0.0f, p);
    CHECK_NEAR(t, p[0], -gait.stride / 2.0f, 1e-6f);
    CHECK(t, p[1] == gait.z0);
}

/* test_gait_phase_half：验证半周期切换点
 * 参数：t 为断言统计
 * 返回：无
 * 说明：支撑起点位于前方半步长，z 恢复到支撑高度。
 */
static void test_gait_phase_half(test_stats_t *t) {
    float p[2];
    gait_trot_foot(&gait, 0.5f, p);
    CHECK_NEAR(t, p[0], gait.stride / 2.0f, 1e-6f);
    CHECK(t, p[1] == gait.z0);
}

/* test_gait_apex：验证非对称摆动段的最高点
 * 参数：t 为断言统计
 * 返回：无
 * 说明：phase=0.5*apex 时，+z 向下约定要求 z=z0-height。
 */
static void test_gait_apex(test_stats_t *t) {
    const float apexes[] = {0.05f, 0.32f, 0.5f, 0.95f};
    for (unsigned i = 0; i < sizeof(apexes) / sizeof(apexes[0]); ++i) {
        gait_param_t g = gait;
        float p[2];
        g.apex = apexes[i];
        gait_trot_foot(&g, 0.5f * g.apex, p);
        CHECK_NEAR(t, p[1], g.z0 - g.height, 1e-6f);
    }
}

/* test_gait_stance：验证支撑段等高且匀速
 * 参数：t 为断言统计
 * 返回：无
 * 说明：多个支撑相位的 z 必须精确等于 z0，相邻等相位步长的 x 增量恒定。
 */
static void test_gait_stance(test_stats_t *t) {
    float previous_x = gait.stride / 2.0f;
    for (int i = 0; i < 10; ++i) {
        const float phase = 0.5f + (float)i * 0.05f;
        float p[2];
        gait_trot_foot(&gait, phase, p);
        CHECK(t, p[1] == gait.z0);
        CHECK_NEAR(t, p[0], gait.stride * (0.5f - (float)i * 0.1f), 1e-6f);
        if (i > 0)
            CHECK_NEAR(t, p[0] - previous_x, -gait.stride * 0.1f, 1e-6f);
        previous_x = p[0];
    }
}

/* test_gait_continuity：验证两处相位切换的位置连续性
 * 参数：t 为断言统计
 * 返回：无
 * 说明：在 0 和 0.5 两侧取 ±1e-4，相邻位置距离须小于 1e-3 m。
 */
static void test_gait_continuity(test_stats_t *t) {
    const float boundaries[] = {0.0f, 0.5f};
    const float apexes[] = {0.05f, 0.32f, 0.95f};
    for (unsigned i = 0; i < sizeof(apexes) / sizeof(apexes[0]); ++i) {
        gait_param_t g = gait;
        g.apex = apexes[i];
        for (unsigned j = 0; j < sizeof(boundaries) / sizeof(boundaries[0]); ++j) {
            float before[2], after[2];
            gait_trot_foot(&g, boundaries[j] - 1e-4f, before);
            gait_trot_foot(&g, boundaries[j] + 1e-4f, after);
            CHECK(t, point_error(before, after) < 1e-3f);
        }
    }
}

/* test_gait_wrap：验证正负相位回绕
 * 参数：t 为断言统计
 * 返回：无
 * 说明：覆盖 1.25、-0.25、多周期及整数周期边界。
 */
static void test_gait_wrap(test_stats_t *t) {
    const float phases[][2] = {
        {1.25f, 0.25f}, {-0.25f, 0.75f}, {3.25f, 0.25f},
        {-4.75f, 0.25f}, {1.0f, 0.0f}, {-1.0f, 0.0f}
    };
    for (unsigned i = 0; i < sizeof(phases) / sizeof(phases[0]); ++i) {
        float actual[2], expected[2];
        gait_trot_foot(&gait, phases[i][0], actual);
        gait_trot_foot(&gait, phases[i][1], expected);
        CHECK(t, actual[0] == expected[0]);
        CHECK(t, actual[1] == expected[1]);
    }
}

/* test_gait_zero_stride：验证零步长始终保持 x=0
 * 参数：t 为断言统计
 * 返回：无
 * 说明：覆盖负相位、完整摆动与支撑及周期回绕。
 */
static void test_gait_zero_stride(test_stats_t *t) {
    gait_param_t g = gait;
    g.stride = 0.0f;
    for (int i = -20; i <= 40; ++i) {
        float p[2];
        gait_trot_foot(&g, (float)i / 20.0f, p);
        CHECK(t, p[0] == 0.0f);
    }
}

/* test_gait_apex_clamp：验证 apex 超界时采用最近边界
 * 参数：t 为断言统计
 * 返回：无
 * 说明：极端比例与 0.05/0.95 的轨迹应相同，防止端点插值除零。
 */
static void test_gait_apex_clamp(test_stats_t *t) {
    const float apexes[][2] = {{-1.0f, 0.05f}, {0.0f, 0.05f}, {1.0f, 0.95f}, {2.0f, 0.95f}};
    const float phases[] = {0.0f, 0.01f, 0.025f, 0.20f, 0.40f, 0.475f, 0.50f};
    for (unsigned i = 0; i < sizeof(apexes) / sizeof(apexes[0]); ++i) {
        gait_param_t raw = gait, clamped = gait;
        raw.apex = apexes[i][0];
        clamped.apex = apexes[i][1];
        for (unsigned j = 0; j < sizeof(phases) / sizeof(phases[0]); ++j) {
            float actual[2], expected[2];
            gait_trot_foot(&raw, phases[j], actual);
            gait_trot_foot(&clamped, phases[j], expected);
            CHECK(t, actual[0] == expected[0]);
            CHECK(t, actual[1] == expected[1]);
        }
    }
}

/* 站高纯函数：限幅、限速、到点无过冲以及无效输入。 */
static void test_gait_slew(test_stats_t *t) {
    float cur = 0.28f;
    for (unsigned i = 0; i < 1200; ++i) {
        float next = gait_slew(cur, 0.38f, 0.0001f, 0.20f, 0.38f);
        CHECK(t, next >= cur && next <= 0.38f && next - cur <= 0.000101f);
        cur = next;
    }
    CHECK(t, cur == 0.38f);
    CHECK(t, gait_slew(cur, -1.0f, 1.0f, 0.20f, 0.38f) == 0.20f);
    CHECK(t, gait_slew(0.28f, 1.0f, 1.0f, 0.20f, 0.38f) == 0.38f);
    CHECK(t, gait_slew(cur, NAN, 0.01f, 0.20f, 0.38f) == cur);
    CHECK(t, gait_slew(cur, INFINITY, 0.01f, 0.20f, 0.38f) == cur);
    CHECK(t, gait_slew(cur, 0.2f, 0.0f, 0.20f, 0.38f) == cur);
    CHECK(t, gait_slew(cur, 0.2f, -0.01f, 0.20f, 0.38f) == cur);
    CHECK(t, gait_slew(cur, 0.2f, NAN, 0.20f, 0.38f) == cur);
    CHECK(t, fabsf(gait_slew(0.28f, 0.279f, 0.01f, 0.20f, 0.38f) - 0.279f) < 1e-7f);
    CHECK(t, fabsf(gait_slew(cur, -1.0f, 0.01f, 0.20f, 0.38f) - (cur-0.01f)) < 1e-7f);
}

/* main：执行全部独立测试场景并汇总结果
 * 参数：无
 * 返回：全部通过时为 0，否则为 1
 * 说明：统计对象由主函数持有，单个断言失败不阻止其余场景执行。
 */
int main(void) {
    test_stats_t stats = {0u, 0u};
    void (*const tests[])(test_stats_t *) = {
        test_pid_p_only, test_pid_integral, test_pid_output_limit,
        test_pid_measurement_derivative, test_pid_invalid_dt, test_pid_null, test_pid_reset,
        test_leg_fold_pose, test_leg_stand_round_trip, test_leg_grid_round_trip,
        test_leg_ik_rejection, test_leg_symmetry, test_leg_jacobian_difference,
        test_leg_fk_invalid_geometry, test_leg_null, test_leg_jacobian_singular,
        test_vmc_force, test_vmc_force_limit, test_vmc_nan, test_vmc_virtual_work,
        test_vmc_foot_velocity, test_vmc_alias,
        test_gait_slew, test_gait_s5_values, test_gait_s5_clamp, test_gait_s5_monotonic,
        test_gait_phase_zero, test_gait_phase_half, test_gait_apex, test_gait_stance,
        test_gait_continuity, test_gait_wrap, test_gait_zero_stride, test_gait_apex_clamp
    };
    const unsigned count = (unsigned)(sizeof(tests) / sizeof(tests[0]));
    for (unsigned i = 0; i < count; ++i)
        tests[i](&stats);
    printf("Scenarios: %u; PASS: %u; FAIL: %u\n", count, stats.passed, stats.failed);
    return stats.failed == 0u ? 0 : 1;
}
