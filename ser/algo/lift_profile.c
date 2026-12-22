#include "lift_profile.h"
#include "chassis_config.h"
#include <math.h>

/* 七段依次为加速度上升、恒加速、加速度回零、匀速、减速度上升、恒减速、减速度回零。 */
static const int8_t jerk_sign[7] = {1, 0, -1, 0, -1, 0, 1};
#define RAMP_S ((double)LIFT_ACCEL_RAMP_MS / 1000.0)

static void plan_from_rest(LiftProfile *p, const float request_mm[2], float accel_limit_mm_s2)
{
    const double a = accel_limit_mm_s2;
    const double r = RAMP_S;
    double length = 0.0;
    double peak, flat, cruise;

    p->accel_limit_mm_s2 = accel_limit_mm_s2;
    for (unsigned i = 0; i < 2; ++i) {
        p->goal_mm[i] = request_mm[i];
        p->direction[i] = p->goal_mm[i] - p->position_mm[i];
        if (fabs(p->direction[i]) > length) { length = fabs(p->direction[i]); }
    }
    p->braking = 0u;
    p->elapsed_s = 0.0;
    if (length < 1e-9) {
        p->position_mm[0] = p->goal_mm[0];
        p->position_mm[1] = p->goal_mm[1];
        p->direction[0] = p->direction[1] = 0.0;
        p->duration_s = p->peak_mm_s = p->jerk_mm_s3 = 0.0;
        p->phase = 7u;
        return;
    }

    /* 两组按最长行程共用同一时钟。无匀速段时 length = peak * (peak/a + r)。
     * 很短的行程保留过渡时间，去掉恒加速段并降低峰值加速度。 */
    p->direction[0] /= length;
    p->direction[1] /= length;
    if (length <= 2.0 * a * r * r) {
        peak = length / (2.0 * r);
    } else {
        peak = 2.0 * length / (sqrt(r * r + 4.0 * length / a) + r);
    }
    if (peak > LIFT_MAX_SPEED_MM_S) { peak = LIFT_MAX_SPEED_MM_S; }
    flat = (peak > a * r) ? peak / a - r : 0.0;
    cruise = length / peak - (flat + 2.0 * r);
    if (cruise < 0.0) { cruise = 0.0; }

    p->phase = 0u;
    p->peak_mm_s = peak;
    p->jerk_mm_s3 = peak / ((flat + r) * r);
    p->phase_left_s[0] = p->phase_left_s[2] = r;
    p->phase_left_s[1] = p->phase_left_s[5] = flat;
    p->phase_left_s[3] = cruise;
    p->phase_left_s[4] = p->phase_left_s[6] = r;
    p->duration_s = 4.0 * r + 2.0 * flat + cruise;
}

/* 换向时从当前速度和加速度接入后三段。按速度曲线的面积求制动峰值，
 * 末端速度和加速度同时为零，刹车期间只保留最新请求。 */
static void plan_stop(LiftProfile *p)
{
    const double j = p->accel_limit_mm_s2 / RAMP_S;
    const double a = p->accel_mm_s2;
    const double v = p->speed_mm_s;
    double peak_decel = sqrt(j * v + 0.5 * a * a);
    double flat = 0.0;

    if (peak_decel > p->accel_limit_mm_s2) {
        peak_decel = p->accel_limit_mm_s2;
        flat = (v + (0.5 * a * a - peak_decel * peak_decel) / j) / peak_decel;
    }
    p->braking = 1u;
    p->phase = 4u;
    p->jerk_mm_s3 = j;
    p->peak_mm_s = v + (a > 0.0 ? 0.5 * a * a / j : 0.0);
    p->phase_left_s[4] = (a + peak_decel > 0.0) ? (a + peak_decel) / j : 0.0;
    p->phase_left_s[5] = (flat > 0.0) ? flat : 0.0;
    p->phase_left_s[6] = peak_decel / j;
    p->elapsed_s = 0.0;
    p->duration_s = p->phase_left_s[4] + p->phase_left_s[5] + p->phase_left_s[6];
}

static void advance(LiftProfile *p, double t)
{
    /* 恒定加加速度段的解析积分。两组共用同一个 ds，不累积四路时钟误差。 */
    double j = jerk_sign[p->phase] * p->jerk_mm_s3;
    double ds = t * (p->speed_mm_s + t * (0.5 * p->accel_mm_s2 + j * t / 6.0));
    p->position_mm[0] += p->direction[0] * ds;
    p->position_mm[1] += p->direction[1] * ds;
    p->speed_mm_s += t * (p->accel_mm_s2 + 0.5 * j * t);
    if (p->speed_mm_s < 0.0) { p->speed_mm_s = 0.0; }
    p->accel_mm_s2 += j * t;
    p->elapsed_s += t;
}

void LiftProfile_Step(LiftProfile *p, const float request_mm[2], float dt_s, float accel_limit_mm_s2)
{
    double dt = dt_s;
    if (!(dt > 0.0) || !(accel_limit_mm_s2 > 0.0f) ||
        !(LIFT_MAX_SPEED_MM_S > 0.0f) || !(RAMP_S > 0.0)) { return; }

    if (!p->braking && (request_mm[0] != p->goal_mm[0] || request_mm[1] != p->goal_mm[1])) {
        if (p->speed_mm_s > 0.0 || p->accel_mm_s2 != 0.0) {
            plan_stop(p);
        } else {
            plan_from_rest(p, request_mm, accel_limit_mm_s2);
        }
    }

    /* 跨段时只用掉当前段的剩余时间，剩余 dt 继续推进。最多一次刹车和一次新行程。 */
    while (dt > 0.0 && p->phase < 7u) {
        double *left = &p->phase_left_s[p->phase];
        double t = (dt < *left) ? dt : *left;
        advance(p, t);
        dt -= t;
        *left -= t;
        if (*left > 0.0) { return; }
        if (++p->phase == 7u) {
            p->speed_mm_s = p->accel_mm_s2 = 0.0;
            p->elapsed_s = p->duration_s;
            if (p->braking) {
                plan_from_rest(p, request_mm, accel_limit_mm_s2);
            } else {
                p->position_mm[0] = p->goal_mm[0];
                p->position_mm[1] = p->goal_mm[1];
            }
        }
    }
}
