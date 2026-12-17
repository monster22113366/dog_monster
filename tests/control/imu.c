/* Link the production IMU App and filter. Only the control clock and SPI
 * boundary are fixtures; the expected roll uses physical sample times. */
#include "app_imu.h"
#include "att_est.h"
#include "bsp_imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t clock_ms;
static int init_result, read_result;
static unsigned reads;
static bsp_imu_sample_t sample;

uint32_t app_ctrl_ms(void) { return clock_ms; }
int bsp_imu_init(void) { return init_result; }
int bsp_imu_read(bsp_imu_sample_t *out) {
    ++reads;
    if (read_result == 0)
        *out = sample;
    return read_result;
}

static void set_sample(float rate, float tilt, int gravity) {
    sample = (bsp_imu_sample_t){{rate, 0, 0}, {0, 0, 0}};
    if (gravity) {
        sample.acc[1] = 9.80665f * sinf(tilt);
        sample.acc[2] = 9.80665f * cosf(tilt);
    }
}

static void assert_near(float actual, float expected) {
    assert(isfinite(actual) && fabsf(actual - expected) < 1e-6f);
}

static void held_since(imu_debug_t previous) {
    assert(g_imu.count == previous.count);
    assert(g_imu.roll == previous.roll && g_imu.pitch == previous.pitch);
    for (unsigned i = 0; i < 3; ++i) {
        assert(g_imu.gyro[i] == previous.gyro[i] && g_imu.gyro_raw[i] == previous.gyro_raw[i]);
        assert(g_imu.acc[i] == previous.acc[i]);
    }
}

/* Apply one measurement at each listed time. The separate filter reference
 * is driven once, directly, so a stale gravity injection would also fail the
 * nonzero-innovation case at the next fresh read. */
static void schedule(const char *name, uint32_t origin, const unsigned *gaps, unsigned n,
                     int gravity, int innovation) {
    const att_cfg_t cfg = {1e-6f, 1e-8f, .03f, 0};
    att_state_t reference;
    att_init(&reference, &cfg);
    uint32_t elapsed = 0;
    clock_ms = origin;
    app_imu_init();
    read_result = 0;
    set_sample(1, 0, gravity);
    app_imu_tick();
    att_update(&reference, &cfg, sample.gyro, sample.acc, .002f);
    assert(g_imu.count == 1 && !g_imu.ok && g_imu.roll == 0);

    for (unsigned i = 0; i < n; ++i) {
        const unsigned gap = gaps[i];
        for (unsigned missing = 2; missing < gap; missing += 2) {
            clock_ms = origin + elapsed + missing;
            read_result = -2;
            const imu_debug_t previous = g_imu;
            app_imu_tick();
            held_since(previous);
            assert(g_imu.ok == (i != 0));
        }
        elapsed += gap;
        clock_ms = origin + elapsed;
        read_result = 0;
        const float physical_roll = elapsed * .001f;
        set_sample(1, physical_roll + (innovation && elapsed >= 30 ? .07f : 0), gravity);
        app_imu_tick();
        att_update(&reference, &cfg, sample.gyro, sample.acc, gap * .001f);
        assert(g_imu.ok && g_imu.count == i + 2);
        assert_near(g_imu.roll, reference.roll);
        assert_near(g_imu.gyro[0], 1.0f-reference.bias[0]);
        if (!innovation)
            assert_near(g_imu.roll, physical_roll);
    }
    if (innovation)
        assert(fabsf(g_imu.roll-elapsed*.001f) > .01f);
    printf("%s elapsed_ms=%u last_tick_ms=%u samples=%u valid=%u roll=%.9f reference=%.9f\n",
           name, (unsigned)elapsed, (unsigned)clock_ms, (unsigned)g_imu.count,
           (unsigned)g_imu.ok, (double)g_imu.roll, (double)reference.roll);
}

static void dropout(void) {
    const uint32_t start = UINT32_MAX - 11u;
    clock_ms = start;
    const unsigned before_init = reads;
    init_result = -2;
    app_imu_init();
    app_imu_tick();
    assert(g_imu.init_err == -2 && !g_imu.ok && !g_imu.count && reads == before_init);
    init_result = 0;
    app_imu_init();

    read_result = -3;
    app_imu_tick();
    assert(!g_imu.ok && !g_imu.count);
    clock_ms = start + 4;
    read_result = 0;
    set_sample(1, .25f, 1);
    app_imu_tick();
    assert(g_imu.count == 1 && !g_imu.ok);
    assert_near(g_imu.roll, .25f);

    const imu_debug_t first = g_imu;
    set_sample(19, -.8f, 1);
    app_imu_tick(); /* Successful transaction at the already consumed timestamp. */
    held_since(first);
    assert(!g_imu.ok);
    clock_ms = start + 8;
    set_sample(1, 0, 0);
    app_imu_tick();
    assert(g_imu.count == 2 && g_imu.ok);
    assert_near(g_imu.roll, .254f);

    const imu_debug_t last = g_imu;
    read_result = -2;
    clock_ms = start + 28; /* Last sample age exactly 20 ms, across wrap. */
    app_imu_tick();
    held_since(last);
    assert(g_imu.ok);
    printf("timeout edge age_ms=20 now_ms=%u count=%u ok=%u\n",
           (unsigned)clock_ms,(unsigned)g_imu.count,(unsigned)g_imu.ok);
    clock_ms = start + 30;
    app_imu_tick();
    held_since(last);
    assert(!g_imu.ok);
    printf("timeout exceeded age_ms=22 now_ms=%u count=%u ok=%u\n",
           (unsigned)clock_ms,(unsigned)g_imu.count,(unsigned)g_imu.ok);
    clock_ms = start + 108;
    read_result = 0;
    set_sample(1, -.20f, 1);
    app_imu_tick();
    assert(g_imu.count == 3 && !g_imu.ok);
    assert_near(g_imu.roll, -.20f);
    printf("reseed age_ms=100 now_ms=%u count=%u ok=%u roll=%.9f\n",
           (unsigned)clock_ms,(unsigned)g_imu.count,(unsigned)g_imu.ok,(double)g_imu.roll);
    clock_ms = start + 112;
    set_sample(1, 0, 0);
    app_imu_tick();
    assert(g_imu.count == 4 && g_imu.ok);
    assert_near(g_imu.roll, -.196f);
    printf("recovered elapsed_ms=4 now_ms=%u count=%u ok=%u roll=%.9f\n",
           (unsigned)clock_ms,(unsigned)g_imu.count,(unsigned)g_imu.ok,(double)g_imu.roll);

    /* No intervening failure callback to clear ok. Age is checked even on a
     * successful read, and the first new pose must not bridge the outage. */
    clock_ms = start + 212;
    set_sample(4, .35f, 1);
    app_imu_tick();
    assert(g_imu.count == 5 && !g_imu.ok);
    assert_near(g_imu.roll, .35f);
    puts("PASS: valid startup, duplicate timestamp, wrap, stale boundary, recovery with and without failed callbacks");
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    unsigned gaps[50];
    for (unsigned period = 2; period <= 6; period += 2) {
        const unsigned n = period == 6 ? 17 : 100 / period;
        for (unsigned i = 0; i < n; ++i)
            gaps[i] = period;
        char name[40];
        snprintf(name, sizeof(name), "period_%u_ms_gyro", period);
        schedule(name, 0, gaps, n, 0, 0);
        snprintf(name, sizeof(name), "period_%u_ms_gravity", period);
        schedule(name, 0, gaps, n, 1, 0);
    }
    const unsigned irregular[] = {2, 6, 4, 8, 10, 2, 8, 4, 6, 4, 10, 6, 4, 8, 8};
    const unsigned n = sizeof(irregular)/sizeof(irregular[0]);
    schedule("irregular_wrapped_gyro", UINT32_MAX-5u, irregular, n, 0, 0);
    schedule("irregular_gravity_innovation", 500, irregular, n, 1, 1);
    dropout();
}
