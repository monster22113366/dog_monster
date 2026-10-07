/* 真实组件 + BSP 替身；golden 字节和独立参考共同验证协议。 */
#include "mw_canQZB.h"

#include "mwQZB_reference.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
static unsigned passed, failed;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)
uint32_t test_primask, test_critical_entries;
static uint32_t now;
static int send_result = 1;
static mwQZB_frame_t tx;
static uint8_t tx_bus;
static void (*callbacks[MWQZB_BUS_NUM])(uint8_t, const mwQZB_frame_t *);
uint32_t test_millis(void) { return now; }
int test_send(uint8_t bus, const mwQZB_frame_t *f)
{ tx_bus = bus; tx = *f; return send_result; }
static uint32_t test_lock(void) { uint32_t key = test_primask; test_primask = 1; ++test_critical_entries; return key; }
static void test_unlock(uint32_t key) { if (!key) test_primask = 0; }
static void init_bus(uint8_t bus) {
    const mwQZB_ops_t ops = {test_send, test_millis, test_lock, test_unlock};
    mwQZB_init(&ops);
    mwQZB_bus_register(bus);
    callbacks[bus] = mwQZB_recv;
}

static void mit_vectors(void)
{
    uint8_t d[8], expected[8];
    const uint8_t zero[] = {0x7F,0xFF,0x7F,0xF0,0,0,7,0xFF};
    mwQZB_pack_mit(d, 0, 0, 0, 0, 0);
    CHECK(memcmp(d, zero, 8) == 0);
    mwQZB_pack_mit(d, 99, 99, 500, 5, -18);
    const uint8_t high[] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xF0,0};
    CHECK(memcmp(d, high, 8) == 0);
    mwQZB_pack_mit(d, -99, -99, -1, -1, -99);
    const uint8_t low[8] = {0};
    CHECK(memcmp(d, low, 8) == 0);
    mwQZB_pack_mit(d, 12.5f, 65, 999, 99, 99);
    for (unsigned j = 0; j < 8; ++j) CHECK(d[j] == 0xFF);
    mwQZB_pack_mit(d, 3.25f, -12, 123, 1.2f, -2.7f);
    reference_mit(expected, 3.25f, -12, 123, 1.2f, -2.7f);
    CHECK(memcmp(d, expected, 8) == 0);
}
static void velocity_vectors(void)
{
    uint8_t d[8], expected[8];
    const uint8_t zero[] = {0x7F,0xFF,0,0,0,0,0,0xAC};
    mwQZB_pack_vel(d, 0, 0, 0, 0);
    CHECK(memcmp(d, zero, 8) == 0);
    const uint8_t high[] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xF0,0xAC};
    mwQZB_pack_vel(d, 65, 500, 5, 0.05f);
    CHECK(memcmp(d, high, 8) == 0);
    mwQZB_pack_vel(d, 100, 1000, 50, 1);
    CHECK(memcmp(d, high, 8) == 0);
    const uint8_t low[] = {0,0,0,0,0,0,0,0xAC};
    mwQZB_pack_vel(d, -100, -1, -1, -1);
    CHECK(memcmp(d, low, 8) == 0);
    mwQZB_pack_vel(d, -12, 123, 1.2f, 0.017f);
    reference_vel(expected, -12, 123, 1.2f, 0.017f);
    CHECK(memcmp(d, expected, 8) == 0 && d[7] == 0xAC);
}
static void send_vectors(void)
{
    uint8_t d[8];
    for (unsigned cmd = 0xFA; cmd <= 0xFE; ++cmd) {
        mwQZB_pack_state(d, (mwQZB_state_cmd_t)cmd);
        for (unsigned j = 0; j < 7; ++j) CHECK(d[j] == 0xFF);
        CHECK(d[7] == cmd);
        CHECK(mwQZB_send(2, MWQZB_STATE_ID_BASE, 4, d) == 1);
        CHECK(tx.id == 0x104 && tx_bus == 2 && tx.len == 8 && !tx.extended);
        CHECK(tx.fd == MWQZB_USE_FD && memcmp(tx.data, d, 8) == 0);
#if MWQZB_USE_FD && MWQZB_USE_BRS
        CHECK(tx.brs == 1);
#else
        CHECK(tx.brs == 0);
#endif
    }
    mwQZB_pack_param(d, 11, 2);
    const uint8_t param[] = {0x67,0x0B,2,0,0,0,0x15,0x76};
    CHECK(memcmp(d, param, 8) == 0);
    CHECK(mwQZB_send(2, MWQZB_PARAM_ID_BASE, 1, d) == 1 && tx.id == 0x601);
    for (send_result = -1; send_result <= 1; ++send_result)
        CHECK(mwQZB_send(2, MWQZB_CONTROL_ID_BASE, 8, d) == send_result && tx.id == 0x208);
}
static void feedback_decode(void)
{
    mwQZB_frame_t f = {.id=1, .len=8, .data={0x12,0x34,0x56,0x78,0x9A,100,0x21,0x03}};
    mwQZB_feedback_t fb;
    now = 17; callbacks[2](2, &f);
    CHECK(mwQZB_get_feedback(2, 1, &fb));
    CHECK(fabsf(fb.pos - (0x1234 / 65535.0f * 25 - 12.5f)) < 1e-5f);
    CHECK(fabsf(fb.vel - (0x567 / 4095.0f * 130 - 65)) < 1e-5f);
    CHECK(fabsf(fb.torque - (0x89A / 4095.0f * 36 - 18)) < 1e-5f);
    CHECK(fb.temperature == 60 && fb.status == 0x2103 && fb.error == 0x2102 && fb.enabled);
    CHECK(fb.count == 1 && fb.time == 17);
    memset(f.data, 0xFF, 8); now = 23; mwQZB_recv(2, &f);
    mwQZB_get_feedback(2, 1, &fb);
    CHECK(fb.pos == 12.5f && fb.vel == 65 && fb.torque == 18 && fb.temperature == 215);
    CHECK(fb.error == MWQZB_FAULT_MASK && fb.count == 2 && fb.time == 23);
    memset(f.data, 0, 8); now = 29; mwQZB_recv(2, &f);
    mwQZB_get_feedback(2, 1, &fb);
    CHECK(fb.pos == -12.5f && fb.vel == -65 && fb.torque == -18 && fb.temperature == -40);
    CHECK(!fb.enabled && !fb.error && fb.count == 3 && fb.time == 29);
    f.data[7] = 0x21; mwQZB_recv(2, &f); mwQZB_get_feedback(2, 1, &fb);
    CHECK(fb.enabled && fb.error == 0 && fb.status == 0x21);
}
static void receive_filter_and_param(void)
{
    mwQZB_feedback_t fb;
    mwQZB_param_t p;
    mwQZB_frame_t f = {.id=1, .len=8};
    init_bus(2);
    CHECK(callbacks[2] == mwQZB_recv && callbacks[0] == NULL);
    mwQZB_recv(0, &f); mwQZB_recv(3, &f); mwQZB_recv(2, NULL);
    const unsigned bad_ids[] = {0,9,77,0x101,0x201,0x609,0x10001};
    for (unsigned j = 0; j < sizeof(bad_ids)/sizeof(bad_ids[0]); ++j) {
        f.id = bad_ids[j]; mwQZB_recv(2, &f);
    }
    f.id = 1; f.len = 7; mwQZB_recv(2, &f);
    f.len = 9; mwQZB_recv(2, &f);
    f.len = 8; f.extended = 1; mwQZB_recv(2, &f);
    CHECK(mwQZB_get_feedback(2, 1, &fb) && fb.count == 0);
    CHECK(!mwQZB_get_feedback(0, 1, &fb) && !mwQZB_get_feedback(3, 1, &fb));
    CHECK(!mwQZB_get_feedback(2, 0, &fb) && !mwQZB_get_feedback(2, 9, &fb) && !mwQZB_get_feedback(2, 1, NULL));
    f.extended = 0; f.id = 8; mwQZB_recv(2, &f);
    CHECK(mwQZB_get_feedback(2, 8, &fb) && fb.count == 1);
    f.id = 0x601;
    const uint8_t reply[] = {1,11,0x78,0x56,0x34,0x12,0,0xFF};
    memcpy(f.data, reply, 8); mwQZB_recv(2, &f);
    CHECK(mwQZB_get_param(2, 1, &p) && p.index == 11 && p.raw == 0x12345678 && p.count == 1);
    f.data[0] = 2; mwQZB_recv(2, &f);
    f.data[0] = 1; f.data[6] = 1; mwQZB_recv(2, &f);
    f.data[6] = 0; f.data[7] = 0; mwQZB_recv(2, &f);
    CHECK(mwQZB_get_param(2, 1, &p) && p.count == 1);
    f.data[7] = 0xFF; f.data[1] = 12; mwQZB_recv(2, &f);
    CHECK(mwQZB_get_param(2, 1, &p) && p.index == 12 && p.count == 2);
    CHECK(mwQZB_get_feedback(2, 1, &fb) && fb.count == 0);
    CHECK(!mwQZB_get_param(2, 9, &p) && !mwQZB_get_param(2, 1, NULL));
    test_primask = 1; unsigned before = test_critical_entries;
    CHECK(mwQZB_get_feedback(2, 8, &fb) && mwQZB_get_param(2, 1, &p));
    CHECK(test_primask == 1 && test_critical_entries == before + 2);
    test_primask = 0;
    mwQZB_get_feedback(2, 8, &fb); CHECK(test_primask == 0);
}
int main(void)
{
    init_bus(2);
    mit_vectors(); velocity_vectors(); send_vectors(); feedback_decode(); receive_filter_and_param();
    printf("Motorevo component (FD=%d, BRS=%d): PASS %u; FAIL %u\n", MWQZB_USE_FD, MWQZB_USE_BRS, passed, failed);
    return failed != 0;
}
