#ifndef LIFT_PROFILE_H
#define LIFT_PROFILE_H

#include <stdint.h>

/* 一条标量轨迹驱动两对电机。两组按各自行程比例使用同一进度。
 * 下标 0 对应 1/2 号，1 对应 3/4 号，向上为正。零初始化即静止在原点。 */
typedef struct {
    double position_mm[2];
    double direction[2];   /* 含方向的行程比例，范围 [-1, 1] */
    double speed_mm_s;     /* 非负，各组有符号速度 = speed_mm_s * direction[i] */
    double accel_mm_s2;    /* 沿当前路径的加速度，减速时为负 */
    double goal_mm[2];
    double peak_mm_s;
    double elapsed_s;
    double duration_s;
    double jerk_mm_s3;     /* S 曲线加加速度的幅值 */
    double phase_left_s[7];
    float accel_limit_mm_s2; /* 本段启动时锁定，换向制动完成后才切换 */
    uint8_t phase;         /* 0~6 运动分段，7 为到位 */
    uint8_t braking;
} LiftProfile;

/* 每个控制周期只调用一次。重复给相同目标不会重置计时。 */
void LiftProfile_Step(LiftProfile *p, const float request_mm[2], float dt_s, float accel_limit_mm_s2);

#endif
