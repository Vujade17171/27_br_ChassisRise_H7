/* Host: gcc -std=c99 -Iser/algo tests/lift_profile_test.c ser/algo/lift_profile.c -lm */
#include "lift_profile.h"
#include "chassis_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static double velocity(const LiftProfile *p, unsigned i)
{
    return p->direction[i] * p->speed_mm_s;
}

static double acceleration(const LiftProfile *p, unsigned i)
{
    return p->direction[i] * p->accel_mm_s2;
}

static void step(LiftProfile *p, float first, float second, float dt)
{
    const float request[2] = {first, second};
    const LiftProfile before = *p;
    const float requested = first == LIFT_UP_MM && second == LIFT_UP_MM ?
                            LIFT_UP_ACCEL_MM_S2 : LIFT_MAX_ACCEL_MM_S2;
    LiftProfile_Step(p, request, dt, requested);
    /* A single tick can include the end of braking and the next acceleration ramp. */
    const double limit = fmax(before.accel_limit_mm_s2, p->accel_limit_mm_s2);
    const double jerk_limit = limit * 1000.0 / LIFT_ACCEL_RAMP_MS;
    if (p->braking) { assert(p->accel_limit_mm_s2 == before.accel_limit_mm_s2); }
    else { assert(p->accel_limit_mm_s2 == requested); }
    for (unsigned i = 0; i < 2; ++i) {
        double v0 = velocity(&before, i);
        double v1 = velocity(p, i);
        double a0 = acceleration(&before, i);
        double a1 = acceleration(p, i);
        double ds = p->position_mm[i] - before.position_mm[i];
        assert(fabs(a1) <= p->accel_limit_mm_s2 + 1e-7);
        assert(fabs(a1 - a0) <= jerk_limit * dt + 1e-7);
        assert(fabs(v1 - v0 - a0 * dt) <= 0.5 * jerk_limit * dt * dt + 1e-8);
        assert(fabs(v1) <= LIFT_MAX_SPEED_MM_S + 1e-8);
        assert(fabs(v1 - v0) <= limit * dt + 1e-8);
        assert(fabs(ds - v0 * dt) <= 0.5 * limit * dt * dt + 1e-8);
        assert(p->position_mm[i] >= -1e-8 && p->position_mm[i] <= LIFT_UP_MM + 1e-8);
    }
}

static void full_stroke(void)
{
    LiftProfile p = {0};
    /* Expected speed and acceleration at each 50 ms boundary. */
    const double speed[] = {0, 1000./6, 500, 5000./6, 1000, 1000, 1000, 5000./6, 500, 1000./6, 0};
    const double a = 1000.0 / 0.150;
    const double accel[] = {0, a, a, a, 0, 0, 0, -a, -a, -a, 0};
    for (int i = 0; i < 200; ++i) { step(&p, 10, 10, 0.001f); }
    assert(p.position_mm[0] == 10 && p.speed_mm_s == 0);
    assert(p.peak_mm_s < LIFT_MAX_SPEED_MM_S);
    for (int i = 1; i <= 500; ++i) {
        step(&p, 310, 310, 0.001f);
        assert(p.position_mm[0] == p.position_mm[1]);
        assert(velocity(&p, 0) == velocity(&p, 1));
        assert(fabs(p.duration_s - 0.50) < 1e-7);
        if (i % 50 == 0) {
            assert(fabs(velocity(&p, 0) - speed[i / 50]) < 0.001);
            assert(fabs(acceleration(&p, 0) - accel[i / 50]) < 0.005);
        }
        if (i == 250) { assert(fabs(p.position_mm[0] - 160.0) < 0.0001); }
        if (i < 500) { assert(p.position_mm[0] < 310); }
    }
    assert(p.position_mm[0] == 310 && p.speed_mm_s == 0 && p.accel_mm_s2 == 0);
    for (int i = 1; i <= 550; ++i) {
        step(&p, 10, 10, 0.001f);
        assert(fabs(p.duration_s - 0.55) < 1e-7);
        if (i == 275) { assert(fabs(p.position_mm[0] - 160.0) < 0.0001); }
        if (i < 550) { assert(p.position_mm[0] > 10); }
    }
    assert(p.position_mm[0] == 10 && p.position_mm[1] == 10 && p.speed_mm_s == 0);
}

static void split_and_reverse(void)
{
    LiftProfile p = {0};
    for (int i = 0; i < 560; ++i) {
        step(&p, 310, 0, 0.001f);
        assert(p.position_mm[1] == 0);
    }
    assert(p.position_mm[0] == 310);
    /* Two different distances must finish together. */
    for (int i = 0; i < 250; ++i) {
        step(&p, 30, 30, 0.001f);
        assert(fabs((310 - p.position_mm[0]) / 280 - p.position_mm[1] / 30) < 1e-9);
    }
    step(&p, 310, 310, 0.001f);
    assert(p.braking && velocity(&p, 0) < 0);
    step(&p, 30, 30, 0.001f);
    assert(p.braking);
    for (int i = 0; i < 900; ++i) { step(&p, 30, 30, 0.001f); }
    assert(p.position_mm[0] == 30 && p.position_mm[1] == 30 && p.speed_mm_s == 0);
}

/* Change direction at every possible tick, including both ends of each ramp. */
static void reverse_each_tick(void)
{
    LiftProfile up = {0};
    for (int i = 0; i < 200; ++i) { step(&up, 10, 10, 0.001f); }
    for (int i = 0; i < 550; ++i) {
        step(&up, 310, 310, 0.001f);
        LiftProfile back = up;
        for (int k = 0; k < 820; ++k) {
            step(&back, 10, 10, 0.001f);
            assert(back.position_mm[0] == back.position_mm[1]);
        }
        assert(back.position_mm[0] == 10 && back.speed_mm_s == 0 && back.accel_mm_s2 == 0);
    }
}

static void jitter_and_retarget(void)
{
    LiftProfile p = {0};
    const float dt[] = {0.00037f, 0.0011f, 0.00243f, 0.00061f, 0.001f};
    for (int i = 0; i < 100000; ++i) {
        float goal = ((i / 217) % 2) ? 310 : 10;
        step(&p, goal, goal, dt[i % 5]);
        assert(p.position_mm[0] == p.position_mm[1]);
    }
    for (int i = 0; i < 900; ++i) { step(&p, 310, 310, dt[i % 5]); }
    assert(p.position_mm[0] == 310 && p.speed_mm_s == 0);
}

int main(void)
{
    full_stroke();
    split_and_reverse();
    reverse_each_tick();
    jitter_and_retarget();
    puts("PASS: S-curve, full/short strokes, reversals, split groups, jitter, speed, acceleration and jerk");
    return 0;
}
