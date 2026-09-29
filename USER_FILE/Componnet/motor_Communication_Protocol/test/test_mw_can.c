#include <stdio.h>
#include "mw_can.h"
#include "MWMotor.h"

typedef struct { uint8_t bus, len, data[8]; uint16_t id; unsigned count; } frame_t;
static frame_t actual, reference;
static MW_MOTOR_DATA sdk[MW_BUS_NUM][MAX_MOTOR_NUM_PER_BUS];
static mw_motor_t snapshot[MW_BUS_NUM][MW_NODE_NUM];
static unsigned passed, failed;

static void check(int ok, const char *name)
{
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    if (ok) ++passed; else ++failed;
}
#define CHECK(x) check((x), #x)
static void capture(uint8_t bus, uint16_t id, const uint8_t data[8])
{
    actual.bus = bus; actual.id = id; actual.len = 8;
    memcpy(actual.data, data, 8); ++actual.count;
}
static void capture_sdk(uint8_t bus, uint8_t id, uint8_t *data, uint8_t len)
{
    reference.bus = bus; reference.id = id; reference.len = len;
    memcpy(reference.data, data, 8); ++reference.count;
}
static int frames_equal(uint8_t bus, uint8_t node, uint8_t cmd)
{
    return actual.count == 1 && reference.count == 1 && actual.bus == bus &&
        reference.bus == bus && actual.id == ((uint16_t)node << 5 | cmd) &&
        actual.id == reference.id && reference.len == 8 &&
        memcmp(actual.data, reference.data, 8) == 0;
}
#define COMPARE(cmd, ours, theirs) do { \
    actual.count = reference.count = 0; ours; (void)(theirs); \
    check(frames_equal(b, n, cmd), #ours " == " #theirs); \
} while (0)

static void setup(void)
{
    uint8_t b, n;
    mw_init(capture);
    for (b = 0; b < MW_BUS_NUM; ++b) {
        for (n = 0; n < MAX_MOTOR_NUM_PER_BUS; ++n) {
            MW_MOTOR_ACCESS_INFO info = {b, n, &sdk[b][n], capture_sdk, NULL};
            CHECK(MWRegisterMotor(info) == MW_ERROR_SUCCESS);
        }
    }
}

static void test_send(void)
{
    uint8_t n;
    for (n = 1; n <= 4; ++n) {
        uint8_t b = (uint8_t)((n - 1) % MW_BUS_NUM);
        float x = (n & 1) ? (float)n * 1.25f : -(float)n * 2.5f;
        COMPARE(MW_CMD_ESTOP, mw_estop(b,n), MWEstop(b,n));
        COMPARE(MW_CMD_STATE, mw_set_state(b,n,MW_STATE_CLOSED_LOOP), MWSetAxisState(b,n,MW_AXIS_STATE_CLOSED_LOOP_CONTROL));
        COMPARE(MW_CMD_MODE, mw_set_mode(b,n,MW_CTRL_POS,MW_INPUT_TRAP), MWSetControllerMode(b,n,MW_POSITION_CONTROL,MW_TRAPEZOIDAL_CURVE_INPUT));
        COMPARE(MW_CMD_LIMITS, mw_set_limits(b,n,x,25), MWSetLimits(b,n,x,25));
        COMPARE(MW_CMD_POS, mw_pos(b,n,x,-1234,2345), MWPosControl(b,n,x,-1234,2345));
        COMPARE(MW_CMD_VEL, mw_vel(b,n,x,-0.5f), MWVelControl(b,n,x,-0.5f));
        COMPARE(MW_CMD_TORQUE, mw_torque(b,n,x), MWTorqueControl(b,n,x));
        COMPARE(MW_CMD_TRAJ_VEL, mw_set_traj_vel(b,n,x), MWSetTrajVelLimit(b,n,x));
        COMPARE(MW_CMD_TRAJ_ACCEL, mw_set_traj_accel(b,n,x,7), MWSetTrajAccelLimits(b,n,x,7));
        COMPARE(MW_CMD_TRAJ_INERTIA, mw_set_traj_inertia(b,n,x), MWSetTrajInertia(b,n,x));
        COMPARE(MW_CMD_POS_GAIN, mw_set_pos_gain(b,n,x), MWSetPosGain(b,n,x));
        COMPARE(MW_CMD_VEL_GAIN, mw_set_vel_gain(b,n,x,0.125f), MWSetVelGain(b,n,x,0.125f));
        COMPARE(MW_CMD_CLEAR_ERRORS, mw_clear_errors(b,n), MWClearErrors(b,n));
        COMPARE(MW_CMD_REBOOT, mw_reboot(b,n), MWReboot(b,n));
        COMPARE(MW_CMD_SAVE, mw_save_config(b,n), MWSaveConfigeration(b,n));
        COMPARE(MW_CMD_ERROR, mw_request(b,n,MW_CMD_ERROR), MWGetMotorError(b,n,MW_MOTOR_ERROR));
        COMPARE(MW_CMD_ENCODER, mw_request(b,n,MW_CMD_ENCODER), MWGetEncoderEstimates(b,n));
        COMPARE(MW_CMD_COUNT, mw_request(b,n,MW_CMD_COUNT), MWGetEncoderCount(b,n));
        COMPARE(MW_CMD_IQ, mw_request(b,n,MW_CMD_IQ), MWGetIq(b,n));
        COMPARE(MW_CMD_BUS, mw_request(b,n,MW_CMD_BUS), MWGetBusVoltageCurrent(b,n));
        COMPARE(MW_CMD_TORQUES, mw_request(b,n,MW_CMD_TORQUES), MWGetTorques(b,n));
        COMPARE(MW_CMD_POWERS, mw_request(b,n,MW_CMD_POWERS), MWGetPowers(b,n));
    }
}

static int same_state(const mw_motor_t *m, const MW_MOTOR_DATA *s)
{
    return m->axis_error == s->heartBeat.ErrorStatus.axisError &&
        m->state == s->heartBeat.currentState && m->life == s->heartBeat.life &&
        m->motor_err == s->heartBeat.ErrorStatus.motorErrorFlag &&
        m->encoder_err == s->heartBeat.ErrorStatus.encoderErrorFlag &&
        m->controller_err == s->heartBeat.ErrorStatus.controllerErrorFlag &&
        m->system_err == s->heartBeat.ErrorStatus.ErrorFlag &&
        m->traj_done == s->heartBeat.trajectoryDoneFlag && m->error == s->error &&
        m->pos == s->encoderEstimates.encoderPosEstimate &&
        m->vel == s->encoderEstimates.encoderVelEstimate &&
        m->shadow_count == s->encoderCount.shadowCount && m->count_in_cpr == s->encoderCount.countInCPR &&
        m->iq_set == s->iq.iqSetpoint && m->iq_meas == s->iq.iqMeasured &&
        m->bus_v == s->busVoltCurrent.busVoltage && m->bus_i == s->busVoltCurrent.busCurrent &&
        m->torque_set == s->torques.torqueSetpoint && m->torque == s->torques.torque &&
        m->elec_power == s->powers.electricalPower && m->mech_power == s->powers.mechanicalPower;
}
static void feed(uint8_t b, uint8_t n, uint8_t cmd, uint8_t *data)
{
    uint16_t id = (uint16_t)((uint16_t)n << 5 | cmd);
    uint32_t count = mw_get(b,n)->rx_count;
    mw_recv(b,id,data,8);
    MWReceiver(b,id,data);
    CHECK(mw_get(b,n)->rx_count == count + 1);
    check(same_state(mw_get(b,n), &sdk[b][n]), "RX: all fields equal SDK; other fields unchanged");
}
static void test_recv(void)
{
    const uint8_t commands[] = {MW_CMD_ENCODER,MW_CMD_IQ,MW_CMD_BUS,MW_CMD_TORQUES,MW_CMD_POWERS};
    uint8_t storage[9] = {0}, *data = storage + 1; /* 故意使用非对齐地址。 */
    uint8_t n;
    unsigned i;
    for (n = 1; n <= 4; ++n) {
        uint8_t b = (uint8_t)((n - 1) % MW_BUS_NUM);
        int32_t counts[2] = {-123456789, 12345};
        float values[2] = {-3.25f * n, 10.5f * n};
        uint32_t error = UINT32_C(0x89abcdef);
        memcpy(data,&error,4); data[4] = 8; data[6] = 0xa5; data[7] = 201;
        for (i = 0; i < 256; ++i) {
            data[5] = (uint8_t)i;
            feed(b,n,MW_CMD_HEARTBEAT,data);
        }
        feed(b,n,MW_CMD_ERROR,data);
        memcpy(data,counts,8); feed(b,n,MW_CMD_COUNT,data);
        memcpy(data,values,8);
        for (i = 0; i < sizeof(commands); ++i) feed(b,n,commands[i],data);

    }
}

static void save_snapshot(void)
{
    unsigned b, n;
    for (b = 0; b < MW_BUS_NUM; ++b)
        for (n = 0; n < MW_NODE_NUM; ++n)
            memcpy(&snapshot[b][n],mw_get((uint8_t)b,(uint8_t)n),sizeof(mw_motor_t));
}
static int table_unchanged(void)
{
    unsigned b, n;
    for (b = 0; b < MW_BUS_NUM; ++b)
        for (n = 0; n < MW_NODE_NUM; ++n)
            if (memcmp(&snapshot[b][n],mw_get((uint8_t)b,(uint8_t)n),sizeof(mw_motor_t))) return 0;
    return 1;
}
/* 未支持的命令必须保持整个状态表及接收计数不变。 */
static void test_ignored_command(void)
{
    uint8_t data[8] = {99,0x91,0x23,0x45,0x67,0x89,0xab,0xcd};
    uint32_t count = mw_get(0,1)->rx_count;
    save_snapshot();
    mw_recv(0,(uint16_t)(1 << 5 | 0x08),data,8);
    CHECK(table_unchanged());
    CHECK(mw_get(0,1)->rx_count == count);
}
static void test_bounds(void)
{
    uint8_t data[10] = {1,2,3,4,5,6,7,8,9,10}, zeros[8] = {0};
    unsigned i;
    save_snapshot();
    actual.count = 0;
    mw_send(MW_BUS_NUM,0,MW_CMD_ESTOP,data,8);
    mw_send(0,MW_NODE_NUM,MW_CMD_ESTOP,data,8);
    mw_send(255,255,MW_CMD_ESTOP,data,8);
    mw_send(0,0,32,data,8);
    CHECK(actual.count == 0);
    CHECK(mw_get(MW_BUS_NUM,0) == NULL && mw_get(0,MW_NODE_NUM) == NULL);
    CHECK(mw_get(255,255) == NULL);
    mw_recv(MW_BUS_NUM,MW_CMD_ERROR,data,8);
    mw_recv(0,(uint16_t)(MW_NODE_NUM << 5 | MW_CMD_ERROR),data,8);
    mw_recv(0,0x2023,data,8); /* 防止先缩窄 node 导致高位 ID 混入。 */
    mw_recv(0,0xffff,data,8);
    CHECK(table_unchanged());
    for (i = 0; i <= 255; ++i) {
        if (i == 8) continue;
        mw_recv(0,MW_CMD_ERROR,data,(uint8_t)i);
    }
    CHECK(table_unchanged());
    mw_recv(0,MW_CMD_ERROR,NULL,8);
    CHECK(table_unchanged());
    for (i = 0; i < 32; ++i) {
        if (i==1 || i==3 || i==9 || i==10 || i==20 || i==23 || i==28 || i==29) continue;
        mw_recv(0,(uint16_t)i,data,8);
    }
    CHECK(table_unchanged());
    mw_send(0,0,MW_CMD_ERROR,NULL,255);
    CHECK(actual.count == 1 && memcmp(actual.data,zeros,8) == 0);
    mw_send(0,0,MW_CMD_POS,data,255);
    CHECK(actual.count == 2 && memcmp(actual.data,data,8) == 0);
    for (i = 0; i <= 8; ++i) {
        mw_send(0,0,MW_CMD_POS,data,(uint8_t)i);
        CHECK(memcmp(actual.data,data,i) == 0 && memcmp(actual.data+i,zeros,8-i) == 0);
    }
    CHECK(table_unchanged());
}
static void test_ids_reset(void)
{
    unsigned b, n;
    mw_motor_t zero;
    uint8_t data[8] = {0x78,0x56,0x34,0x12,0,0,0,0};
    memset(&zero,0,sizeof(zero));
    for (n = 8; n < MW_NODE_NUM; ++n) {
        actual.count = 0;
        mw_torque(0,(uint8_t)n,1.5f);
        CHECK(actual.count == 1 && actual.id == (n << 5 | MW_CMD_TORQUE));
    }
    for (b = 0; b < MW_BUS_NUM; ++b) {
        for (n = 0; n < MW_NODE_NUM; ++n) {
            uint32_t count = mw_get((uint8_t)b,(uint8_t)n)->rx_count;
            mw_recv((uint8_t)b,(uint16_t)(n << 5 | MW_CMD_ERROR),data,8);
            CHECK(mw_get((uint8_t)b,(uint8_t)n)->error == UINT32_C(0x12345678));
            CHECK(mw_get((uint8_t)b,(uint8_t)n)->rx_count == count + 1);
        }
    }
    mw_init(NULL);
    for (b = 0; b < MW_BUS_NUM; ++b)
        for (n = 0; n < MW_NODE_NUM; ++n)
            CHECK(memcmp(mw_get((uint8_t)b,(uint8_t)n),&zero,sizeof(zero)) == 0);
    actual.count = 0; mw_estop(0,0);
    CHECK(actual.count == 0);
    mw_init(capture); mw_estop(0,0);
    CHECK(actual.count == 1);
}
int main(void)
{
    mw_send(0,0,MW_CMD_ESTOP,NULL,8);
    check(actual.count == 0, "send before init");
    setup(); test_send(); test_recv(); test_ignored_command(); test_bounds(); test_ids_reset();
    printf("SUMMARY: %u PASS, %u FAIL\n", passed, failed);
    return failed ? 1 : 0;
}
