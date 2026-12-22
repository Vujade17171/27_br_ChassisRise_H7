/* Host build (do not compile chassis_rise.c a second time):
 * gcc -O2 -std=c99 -Iser/algo -Iser/dev -Ibsp -Icommon/inc tests/lift_tracking_test.c
 *     ser/algo/lift_profile.c ser/algo/pid.c ser/dev/M3508_motor.c
 *     ser/dev/M2006_motor.c ser/dev/can_router.c -lm -o lift_tracking_test
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "chassis_rise.c"   /* Read the private speed references without a firmware test API. */

volatile float g_chassis_dt_s = 0.001f;
static const int direction[4] = {-1, 1, -1, 1};

/* Exercise the real planner, cascaded PID and C620 packing without any hardware. */
static uint8_t tx_locked;
uint8_t BSP_CAN_IsTxLocked(bsp_can_bus_t bus) { assert(bus == BSP_CAN_BUS_1); return tx_locked; }
int32_t BSP_CAN_RecoverIfBusOff(bsp_can_bus_t bus) { (void)bus; return SER_OK; }
void BSP_CAN_UpdateDiagnostics(bsp_can_bus_t bus) { (void)bus; }
int32_t BSP_CAN_Init(bsp_can_bus_t bus) { (void)bus; return SER_OK; }
uint32_t BSP_CAN_GetRxFrameCount(bsp_can_bus_t bus) { (void)bus; return 0; }
int32_t BSP_CAN_RegisterRx(bsp_can_bus_t bus, BSP_CAN_RxHandler handler)
{
    (void)bus; (void)handler;
    return SER_OK;
}
int32_t BSP_CAN_SendStd(bsp_can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t n)
{
    assert(!tx_locked && bus == BSP_CAN_BUS_1 && id == 0x200 && data && n == 8);
    return SER_OK;
}
void VESC_Motor_Struct_Init(VESC_Motor *m, bsp_can_bus_t bus, uint16_t id)
{
    m->Basic_Parameters.bus = bus;
    m->Basic_Parameters.ID = id;
}
int32_t VESC_Motor_RxDispatch(VESC_Motor *m, uint8_t count, uint32_t id, const uint8_t *data, uint8_t n)
{
    (void)m; (void)count; (void)id; (void)data; (void)n;
    return SER_OK;
}
int32_t VOFA_Print_Csv(const float *values, uint8_t n)
{
    assert(n == 17 && values[8] == -values[9] && values[10] == -values[11]);
    if (g_lift_sync.active) { assert(values[8] == values[10]); }
    return SER_OK;
}

/* At a zero setpoint, inject the same signed speed error on all four axes. */
static void speed_error(int rpm, int ticks)
{
    for (int j = 0; j < 4; ++j) {
        chassis_motor[j].RxData.Speed_Rpm = (int16_t)(-direction[j] * rpm);
    }
    for (int i = 0; i < ticks; ++i) { chassis_pid(); }
}

static void speed_current_limits(int sign)
{
    chassis_rise_init();
    speed_error(sign * 4000, 100);  /* P alone saturates the output. */
    for (int j = 0; j < 4; ++j) {
        assert(chassis_motor[j].Target_Current == direction[j] * sign * 10000);
        assert(chassis_in_pid[j].err_sum == 0);
    }
    speed_error(sign * 2000, 100);  /* Only the remaining current may be integrated. */
    for (int j = 0; j < 4; ++j) {
        const pid_type *pi = &chassis_in_pid[j];
        assert(chassis_motor[j].Target_Current == direction[j] * sign * 10000);
        assert(fabsf(pi->Ki * pi->err_sum) == 10000 - pi->Kp * 2000);
    }
    speed_error(sign * 100, 500);
    speed_error(0, 1);  /* With zero P, current is exactly the stored I term. */
    for (int j = 0; j < 4; ++j) {
        assert(chassis_motor[j].Target_Current == direction[j] * sign * 6000);
    }
    speed_error(-sign * 100, 1);
    for (int j = 0; j < 4; ++j) {
        const pid_type *pi = &chassis_in_pid[j];
        assert(fabsf(pi->Ki * pi->err_sum - direction[j] * sign * (6000 - 100 * pi->Ki)) < 0.001f);
    }
    /* The guide M2006 still has its original raw error sum limit. */
    for (int i = 0; i < 20; ++i) { PID_realize(&guide_in_pid[0], -sign * 1000.0f); }
    assert(guide_in_pid[0].err_sum == sign * 10000);
    assert(PID_realize(&guide_in_pid[0], 0.0f) == sign * 1000);
}

/* Feedforward uses the same output budget as P and I, including on reversed motors. */
static void gravity_current_limits(int sign)
{
    pid_type pi;
    const float ff = sign * 4000.0f;
    PID_init(&pi, 3.0f, 0.2f, 0.0f);
    pi.target_val = sign * 1500.0f;
    for (int i = 0; i < 200; ++i) {
        PI_realize_limited_ff(&pi, 0, 6000, ff);
    }
    assert(pi.pidoutput == sign * 10000 && pi.Ki * pi.err_sum == sign * 1500);
    pi.target_val = -sign * 100.0f;
    assert(PI_realize_limited_ff(&pi, 0, 6000, ff) == sign * 5180);
    for (int i = 0; i < 500; ++i) {
        PI_realize_limited_ff(&pi, 0, 6000, ff);
    }
    assert(pi.Ki * pi.err_sum == -sign * 6000);
    pi.target_val = -sign * 5000.0f;
    assert(PI_realize_limited_ff(&pi, 0, 6000, ff) == -sign * 10000);
}

static void gravity_compensation(void)
{
    const int support[] = {-4700, 3100, -5200, 3100};
    chassis_rise_init();
    chassis_down_all();
    LiftProfile_Step(&g_lift_profile, lift_request_mm, 1.0f, LIFT_MAX_ACCEL_MM_S2);
    for (int j = 0; j < 4; ++j) {
        M3508_RxData *rx = &chassis_motor[j].RxData;
        rx->Total_Rotor_Angle_Deg = direction[j] * LIFT_DOWN_MM * ROTOR_DEG_PER_MM;
        rx->Current_mA = support[j];
        chassis_in_pid[j].err_sum = support[j] / chassis_in_pid[j].Ki;
    }
    chassis_pid();
    /* One feedback frame repeated by the control task cannot teach a bias. */
    for (int j = 0; j < 4; ++j) { chassis_motor[j].RxData.RxCount++; }
    for (unsigned t = 0; t < LIFT_GRAVITY_SAMPLES; ++t) { chassis_pid(); }
    for (int j = 0; j < 4; ++j) {
        assert(g_lift_gravity[j].current_mA == 0 && g_lift_gravity[j].samples == 0);
    }
    for (unsigned t = 0; t < LIFT_GRAVITY_SAMPLES; ++t) {
        for (int j = 0; j < 4; ++j) {
            chassis_motor[j].RxData.Current_mA = support[j] + (t % 2 ? 40 : -40);
            chassis_motor[j].RxData.RxCount++;
        }
        chassis_pid();
        for (int j = 0; j < 4; ++j) {
            assert(abs(chassis_motor[j].Target_Current - support[j]) <= 1);
            if (t + 1 < LIFT_GRAVITY_SAMPLES) { assert(g_lift_gravity[j].current_mA == 0); }
        }
    }
    for (int j = 0; j < 4; ++j) {
        assert(fabsf(g_lift_gravity[j].current_mA - support[j]) <= 1);
        assert(fabsf(chassis_in_pid[j].Ki * chassis_in_pid[j].err_sum) < 1);
    }
    /* A changed load on one leg must not alter the other three estimates.
     * An implausible feedback current on another leg must not be learned. */
    chassis_in_pid[0].err_sum = 500.0f / chassis_in_pid[0].Ki;
    chassis_motor[0].RxData.Current_mA = support[0] + 500;
    chassis_motor[1].RxData.Current_mA = support[1] + 1500;
    chassis_motor[2].RxData.Current_mA = support[2];
    chassis_motor[3].RxData.Current_mA = support[3];
    for (unsigned t = 0; t <= LIFT_GRAVITY_SAMPLES; ++t) {
        for (int j = 0; j < 4; ++j) { chassis_motor[j].RxData.RxCount++; }
        chassis_pid();
        assert(abs(chassis_motor[0].Target_Current - (support[0] + 500)) <= 1);
    }
    assert(g_lift_gravity[0].current_mA == support[0] + 500);
    assert(g_lift_gravity[1].current_mA == support[1]);
    chassis_up_all();
    for (int t = 0; t < 600; ++t) {
        if (t == 260) { chassis_down_all(); }
        for (int j = 0; j < 4; ++j) {
            chassis_motor[j].RxData.RxCount++;
            chassis_motor[j].RxData.Current_mA = chassis_motor[j].Target_Current;
        }
        chassis_pid();
        for (int j = 0; j < 4; ++j) {
            assert(g_lift_gravity[j].samples == 0);
            float expected = support[j] + (j == 0 ? 500 : 0);
            assert(fabsf(g_lift_gravity[j].current_mA - expected) <= 1);
            assert(abs(chassis_motor[j].Target_Current) <= 10000);
        }
    }
    tx_locked = 1;
    chassis_pid();
    for (int j = 0; j < 4; ++j) { assert(chassis_motor[j].Target_Current == 0); }
    tx_locked = 0;
    chassis_rise_init();
    chassis_pid();
    for (int j = 0; j < 4; ++j) {
        assert(g_lift_gravity[j].current_mA == 0 && chassis_motor[j].Target_Current == 0);
    }
}

static void down_hold(void)
{
    const float load_mA[4] = {4700, 3100, 5200, 3100};
    chassis_rise_init();
    chassis_up_all();
    LiftProfile_Step(&g_lift_profile, lift_request_mm, 1.0f, LIFT_UP_ACCEL_MM_S2);
    chassis_down_all();
    LiftProfile_Step(&g_lift_profile, lift_request_mm, 1.0f, LIFT_MAX_ACCEL_MM_S2);
    assert(g_lift_profile.position_mm[0] == LIFT_DOWN_MM && g_lift_profile.speed_mm_s == 0);
    for (int j = 0; j < 4; ++j) {
        chassis_in_pid[j].err_sum = direction[j] * load_mA[j] / chassis_in_pid[j].Ki;
    }
    /* Small persistent offsets on both sides must not wind up the support current. */
    for (int i = 0; i < 1000; ++i) {
        for (int j = 0; j < 4; ++j) {
            float offset = (i < 500 ? 0.04f : -0.04f);
            chassis_motor[j].RxData.Total_Rotor_Angle_Deg = direction[j] * (LIFT_DOWN_MM + offset) * ROTOR_DEG_PER_MM;
        }
        chassis_pid();
        for (int j = 0; j < 4; ++j) {
            assert(chassis_in_pid[j].target_val == 0);
            assert(fabsf(direction[j] * chassis_motor[j].Target_Current - load_mA[j]) <= 1);
        }
    }
    /* Actual motion still gets damping. A larger displacement gets a signed correction. */
    speed_error(-30, 1);
    for (int j = 0; j < 4; ++j) {
        assert(direction[j] * chassis_motor[j].Target_Current < load_mA[j]);
        chassis_motor[j].RxData.Speed_Rpm = 0;
    }
    for (int side = -1; side <= 1; side += 2) {
        for (int j = 0; j < 4; ++j) {
            chassis_motor[j].RxData.Total_Rotor_Angle_Deg = direction[j] * (LIFT_DOWN_MM + side * 0.25f) * ROTOR_DEG_PER_MM;
        }
        chassis_pid();
        chassis_pid();
        for (int j = 0; j < 4; ++j) {
            float cmd = direction[j] * chassis_in_pid[j].target_val / RPM_PER_MM_S;
            assert(fabsf(cmd + side * 3.6f) < 0.001f);
        }
    }
}

static void start_at(float height)
{
    chassis_rise_init();
    if (height == LIFT_UP_MM) { chassis_up_all(); } else { chassis_down_all(); }
    LiftProfile_Step(&g_lift_profile, lift_request_mm, 1.0f, LIFT_MAX_ACCEL_MM_S2);
    for (int j = 0; j < 4; ++j) {
        chassis_motor[j].RxData.Total_Rotor_Angle_Deg = direction[j] * height * ROTOR_DEG_PER_MM;
        chassis_motor[j].RxData.RxCount++;
    }
}

static void sync_response(int travel, float spread, float scale)
{
    float start = travel > 0 ? LIFT_DOWN_MM : LIFT_UP_MM;
    start_at(start);
    /* Leg 1 trails leg 2. Legs 3 and 4 sit at the group mean. */
    for (int j = 0; j < 4; ++j) {
        float progress = j == 0 ? 0 : j == 1 ? spread : 0.5f * spread;
        chassis_motor[j].RxData.Total_Rotor_Angle_Deg =
            direction[j] * (start + travel * progress) * ROTOR_DEG_PER_MM;
    }
    if (travel > 0) { chassis_up_all(); } else { chassis_down_all(); }
    chassis_pid();
    assert(g_lift_sync.active && g_lift_sync.feedback_ok);
    assert(fabsf(g_lift_sync.spread_mm - spread) < 0.001f);
    assert(fabsf(g_lift_sync.scale - scale) < 0.001f);
    assert(fabs(g_lift_profile.elapsed_s - scale * g_chassis_dt_s) < 1e-7);
    for (int j = 0; j < 4; ++j) {
        float motor_sign = travel * direction[j];
        float result = motor_sign * sync_lift_rpm(j, motor_sign * 200 * RPM_PER_MM_S) / RPM_PER_MM_S;
        if (j == 0) { assert(result > 200); }
        if (j == 1) { assert(result < 200); }
        if (j >= 2) { assert(fabsf(result - 200) < 0.001f); }
    }
}

static void sync_modes(void)
{
    for (int travel = -1; travel <= 1; travel += 2) {
        sync_response(travel, 2, 1);
        sync_response(travel, 5, 0.75f);
        sync_response(travel, 8, 0.5f);
        for (int j = 0; j < 4; ++j) {
            chassis_motor[j].RxData.Total_Rotor_Angle_Deg =
                direction[j] * (travel > 0 ? 14.0f : 306.0f) * ROTOR_DEG_PER_MM;
            chassis_motor[j].RxData.RxCount++;
        }
        chassis_pid();
        assert(fabsf(g_lift_sync.scale - (travel > 0 ? 0.505f : 0.502f)) < 1e-5f);
        sync_response(travel, 20, 0.5f);
    }
    for (int tick = 0; tick < 6; ++tick) {
        for (int j = 1; j < 4; ++j) { chassis_motor[j].RxData.RxCount++; }
        chassis_pid();
    }
    assert(!g_lift_sync.active && !g_lift_sync.feedback_ok);
    assert(g_lift_up.feedback_loss_ms > 0);
    for (int j = 0; j < 4; ++j) { assert(g_lift_sync.correction_mm_s[j] == 0); }
    chassis_motor[0].RxData.RxCount++;
    chassis_pid();
    assert(g_lift_sync.active);
    chassis_down_all();
    chassis_pid();
    assert(g_lift_profile.braking && !g_lift_sync.active);
    assert(!g_lift_up.active && g_lift_profile.accel_limit_mm_s2 == LIFT_UP_ACCEL_MM_S2);

    start_at(10);
    chassis_up_1_2();
    for (int t = 0; t < 560; ++t) {
        for (int j = 0; j < 4; ++j) { chassis_motor[j].RxData.RxCount++; }
        chassis_pid();
        assert(!g_lift_sync.active && g_lift_sync.scale == 1);
        assert(g_lift_profile.accel_limit_mm_s2 == LIFT_MAX_ACCEL_MM_S2 && !g_lift_up.active);
        if (t == 548) { assert(g_lift_profile.position_mm[0] < 310); }
        assert(g_lift_profile.position_mm[1] == 10);
    }
    assert(g_lift_profile.position_mm[0] == 310);
    chassis_up_all(); /* Only 3/4 have any distance left. */
    chassis_pid();
    assert(!g_lift_sync.active && g_lift_profile.position_mm[0] == 310);
    start_at(310);
    chassis_reset_all();
    chassis_pid();
    assert(!g_lift_sync.active && g_lift_sync.scale == 1);
}

static void arrival_timing(void)
{
    start_at(10);
    chassis_up_all();
    for (int t = 1; t <= 532; ++t) {
        /* Last leg stays outside the window until tick 500. A long task gap
         * at tick 511 must not qualify as 20 ms of stable feedback. */
        g_chassis_dt_s = t == 511 ? 0.030f : 0.001f;
        for (int j = 0; j < 4; ++j) {
            float h = (float)g_lift_profile.position_mm[0];
            if (j == 3 && t < 500 && h > 308.5f) { h = 308.5f; }
            chassis_motor[j].RxData.Total_Rotor_Angle_Deg = direction[j] * h * ROTOR_DEG_PER_MM;
            chassis_motor[j].RxData.RxCount++;
        }
        chassis_pid();
        if (t < 531) { assert(g_lift_up.arrival_ms == 0.0f); }
    }
    assert(g_lift_up.profile_ms == 500 && g_lift_up.arrival_ms == 540);
    assert(!g_lift_up.active);
    chassis_down_all();
    chassis_pid();
    assert(g_lift_up.arrival_ms == 540);
}

/* Simulate a speed-limited follower with a first-order response. Load is
 * represented by the speed cap only; this is not a model of the motor torque. */
static void lift(const double cap[4], double response_ms, int travel)
{
    float start = travel > 0 ? LIFT_DOWN_MM : LIFT_UP_MM;
    float goal = travel > 0 ? LIFT_UP_MM : LIFT_DOWN_MM;
    double x[4], v[4] = {0}, previous[4] = {0}, peak = 0;
    int balanced = cap[0] == cap[1];
    int nominal_ms = travel > 0 ? 500 : 550;
    float accel = travel > 0 ? LIFT_UP_ACCEL_MM_S2 : LIFT_MAX_ACCEL_MM_S2;
    int last_outside = 0;
    start_at(start);
    for (int j = 0; j < 4; ++j) { x[j] = start; }

    for (int ms = 1; ms <= 1300; ++ms) {
        for (int j = 0; j < 4; ++j) {
            M3508_RxData *rx = &chassis_motor[j].RxData;
            rx->Total_Rotor_Angle_Deg = (float)(direction[j] * x[j] * ROTOR_DEG_PER_MM);
            rx->Speed_Rpm = (int16_t)(direction[j] * v[j] * RPM_PER_MM_S);
            rx->RxCount++;
        }
        if (travel > 0) { chassis_up_all(); } else { chassis_down_all(); }
        chassis_pid();
        assert(g_lift_profile.position_mm[0] == g_lift_profile.position_mm[1]);
        assert(g_lift_sync.scale >= 0.5f && g_lift_sync.scale <= 1.0f);
        peak = fmax(peak, g_lift_sync.spread_mm);
        assert(g_lift_profile.accel_limit_mm_s2 == accel);
        if (ms < nominal_ms) { assert(g_lift_profile.position_mm[0] != goal); }
        if (ms == nominal_ms) { assert((g_lift_profile.position_mm[0] == goal) == balanced); }
        for (int j = 0; j < 4; ++j) {
            double cmd = direction[j] * chassis_in_pid[j].target_val / RPM_PER_MM_S;
            assert(fabs(cmd) <= LIFT_MAX_SPEED_MM_S + 0.001);
            assert(fabs(cmd - previous[j]) <= accel * 0.001 + 0.001);
            assert(abs(chassis_motor[j].Target_Current) <= 10000);
            if (fabs(x[j] - goal) > 1) { last_outside = ms; }
            /* A lagging leg must not stop and restart when the profile finishes. */
            if ((x[j] - start) * travel > 140 && (goal - x[j]) * travel > 25) {
                assert(travel * cmd > 100 && travel * v[j] > 100);
            }
            if (balanced && ms == nominal_ms - 1 && cap[j] == 500) { assert(cmd >= 500 && v[j] > 490); }
            if (balanced && ms == nominal_ms - 1 && cap[j] == 1000) { assert(fabs(cmd) < 50); }
            previous[j] = cmd;
            double next = v[j] + (travel * fmin(travel * cmd, cap[j]) - v[j]) / response_ms;
            x[j] += (v[j] + next) * 0.0005;
            v[j] = next;
            assert((x[j] - goal) * travel < 1.0);
        }
    }
    assert(peak < 11 && g_lift_profile.phase == 7 && !g_lift_sync.active);
    for (int j = 0; j < 4; ++j) { assert(fabs(x[j] - goal) < 0.1); }
    if (travel > 0) {
        assert(!g_lift_up.active && g_lift_up.feedback_loss_ms == 0);
        assert(g_lift_up.arrival_ms == last_outside + 1);
        assert(g_lift_up.elapsed_ms >= g_lift_up.arrival_ms + 20);
        assert(fabs(g_lift_up.peak_spread_mm - peak) < 0.01);
        assert(g_lift_up.peak_speed_mm_s[0] > 0.98 * cap[0]);
        if (balanced) {
            assert(g_lift_up.profile_ms == 500 && g_lift_up.min_scale == 1);
            if (cap[0] == 1000) { assert(g_lift_up.arrival_ms <= 500); }
            else { assert(g_lift_up.near_limit_ms[0] > 0 && g_lift_up.arrival_ms > 600); }
        } else {
            assert(g_lift_up.profile_ms > 500 && g_lift_up.min_scale < 1);
            if (cap[0] == 950) { assert(g_lift_up.arrival_ms < 550); }
        }
    }
}

int main(void)
{
    speed_current_limits(1);
    speed_current_limits(-1);
    gravity_current_limits(1);
    gravity_current_limits(-1);
    gravity_compensation();
    puts("PASS: gravity estimation, signs, bumpless transfer, stale feedback, reversal, TX lock and restart");
    puts("PASS: M3508 +/-6 A integral, +/-10 A output, anti-windup, reversal and unchanged M2006");
    down_hold();
    puts("PASS: lower hold, retained support current, velocity damping and bidirectional correction");
    sync_modes();
    arrival_timing();
    lift((double[]){950, 1000, 1000, 1000}, 10, 1);
    lift((double[]){500, 500, 500, 500}, 10, 1);
    for (int travel = -1; travel <= 1; travel += 2) {
        lift((double[]){1000, 1000, 1000, 1000}, 10, travel);
        lift((double[]){500, 1000, 650, 800}, 10, travel);
        lift((double[]){500, 1000, 650, 800}, 30, travel);
    }
    puts("PASS: four-leg sync, both directions, slowdown, split groups, stale feedback and command limits");
    return 0;
}
