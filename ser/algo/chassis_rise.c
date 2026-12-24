#include "chassis_rise.h"
#include "can_router.h"
#include "chassis_config.h"
#include "lift_profile.h"
#include "pid.h"
#include "vofaprint.h"
#include <math.h>

#define APP_VESC_NUM          4u        //VESC电机数量

/* 位置环使用转子角度，速度环使用转子 rpm（1 rpm = 6 °/s）。 */
#define ROTOR_DEG_PER_MM  (360.0f * M3508_GEAR_RATIO / (PI * LIFT_GEAR_DIAMETER_MM))  /* 升降每移动 1 mm 对应的转子角度（°） */
#define RPM_PER_MM_S      (ROTOR_DEG_PER_MM / 6.0f)  /* 升降速度每增加 1 mm/s 对应的转子转速增量（rpm） */
#define LIFT_MAX_DT_S     0.005f     /* 单次轨迹更新的时间上限（s），避免任务阻塞后一次补走过长行程 */

M3508_Motor chassis_motor[APP_M3508_NUM]={0};
VESC_Motor vesc_motor[APP_VESC_NUM]={0};
M2006_Motor guide_motor[1]={0};
static int32_t can1_motor_status = SER_ERR_STATE;
extern volatile float g_chassis_dt_s;   /* 周期，单位 秒   */

static pid_type chassis_out_pid[APP_M3508_NUM]={0};
static pid_type chassis_in_pid[APP_M3508_NUM]={0};

static pid_type guide_out_pid[1]={0};
static pid_type guide_in_pid[1]={0};

/* Watch 展开 g_lift_profile 可查看公共速度、两组位置和轨迹时长。 */
LiftProfile g_lift_profile;
static float lift_request_mm[2];
static const float lift_sign[APP_M3508_NUM] = {-1.0f, 1.0f, -1.0f, 1.0f};
static uint8_t lift_sync_requested;
static enum { LIFT_MANUAL, LIFT_STEP, LIFT_STEP_TRAIL, LIFT_EXTEND, LIFT_LOWER } lift_mode;

/* 每周期先读取四路反馈。同步、位置环和重力估算共用同一批数据。 */
typedef struct {
    uint32_t rx;
    float gap_s;
    float angle_deg;
    float rpm;
    float current_mA;
    uint8_t fresh;
} LiftFeedback;
static LiftFeedback lift_feedback[APP_M3508_NUM];

/* Watch: 高度和修正量均以向上为正。scale 是实际使用的轨迹时间倍率。 */
typedef struct {
    float height_mm[APP_M3508_NUM];
    float correction_mm_s[APP_M3508_NUM];
    float mean_mm;
    float mean_speed_mm_s;
    float spread_mm;
    float peak_spread_mm;
    float target_scale;
    float scale;
    uint8_t feedback_ok;
    uint8_t active;
} LiftSync;
static LiftSync g_lift_sync;

/* Watch 保留最近一次四腿上升的数据。使用实测周期，不随公共轨迹倍率缩放。 */
typedef struct {
    float elapsed_ms;
    float profile_ms;
    float arrival_ms;
    float min_scale;
    float peak_spread_mm;
    float feedback_loss_ms;
    float peak_speed_mm_s[APP_M3508_NUM];
    float near_limit_ms[APP_M3508_NUM]; /* 电流指令绝对值 >= 9.9 A */
    float in_band_since_ms;
    uint8_t active;
} LiftUpTiming;
static volatile LiftUpTiming g_lift_up;

/* Watch: current_mA 为带电机方向的前馈，正向承重时 1/3 号为负。 */
typedef struct {
    float current_mA;
    float sum_mA;
    uint32_t samples;
} LiftGravity;
static LiftGravity g_lift_gravity[APP_M3508_NUM];

/* CAN1 共用接收回调，升降和导向分别占用 0x200 和 0x1FF。 */
static int32_t init_can1_motors(void)
{
    int32_t ret;

    for (uint8_t i = 0u; i < APP_M3508_NUM; i++) {
        ret = M3508_Motor_Struct_Init(&chassis_motor[i], BSP_CAN_BUS_1, (uint8_t)(i + 1u));
        if (ret != SER_OK) { return ret; }
    }
    ret = M2006_Motor_Struct_Init(&guide_motor[0], BSP_CAN_BUS_1, 5u);
    if (ret != SER_OK) { return ret; }

    ret = M3508_CAN_Router_Init(BSP_CAN_BUS_1);
    if (ret != SER_OK) { return ret; }
    ret = M2006_CAN_Router_Init(BSP_CAN_BUS_1);
    if (ret != SER_OK) { return ret; }
    ret = CAN_Router_M3508(chassis_motor, APP_M3508_NUM);
    if (ret != SER_OK) { return ret; }
    ret = CAN_Router_M2006(guide_motor, 1u);
    if (ret != SER_OK) { return ret; }

    /* BSP_CAN_Init 会立即开启 FIFO0 中断，必须先让两组路由都能接收反馈。 */
    return BSP_CAN_Init(BSP_CAN_BUS_1);
}

void chassis_rise_init(void){
    can1_motor_status = init_can1_motors();

    VESC_Motor_Struct_Init(&vesc_motor[0], BSP_CAN_BUS_2, 91);   //右上
	VESC_Motor_Struct_Init(&vesc_motor[1], BSP_CAN_BUS_2, 121);  //左上
    VESC_Motor_Struct_Init(&vesc_motor[2], BSP_CAN_BUS_2, 80);  //左下
    VESC_Motor_Struct_Init(&vesc_motor[3], BSP_CAN_BUS_2, 103);   //右下	


    PID_init(&chassis_out_pid[0], 10.55f,0.0f, 0.0f);   /* 1 号升降电机位置环，依次为 Kp、Ki、Kd */
    PID_init(&chassis_in_pid[0], 3.3f, 0.20f, 0.0f);    /* 1 号升降电机速度环，依次为 Kp、Ki、Kd */

    PID_init(&chassis_out_pid[1], 10.55f,0.0f, 0.0f);   /* 2 号升降电机位置环，依次为 Kp、Ki、Kd */
    PID_init(&chassis_in_pid[1], 3.3f, 0.20f, 0.0f);    /* 2 号升降电机速度环，依次为 Kp、Ki、Kd */

    PID_init(&chassis_out_pid[2], 10.55f,0.0f, 0.0f);   /* 3 号升降电机位置环，依次为 Kp、Ki、Kd */
    PID_init(&chassis_in_pid[2], 3.3f, 0.20f, 0.0f);    /* 3 号升降电机速度环，依次为 Kp、Ki、Kd */

    PID_init(&chassis_out_pid[3], 10.55f,0.0f, 0.0f);   /* 4 号升降电机位置环，依次为 Kp、Ki、Kd */
    PID_init(&chassis_in_pid[3], 4.0f, 0.30f, 0.0f);    /* 4 号升降电机速度环，依次为 Kp、Ki、Kd */
//----------------------------------------------------------
    PID_init(&guide_out_pid[0], 10.0f,0.0f, 0.0f);      /* 导向电机位置环，依次为 Kp、Ki、Kd */
    PID_init(&guide_in_pid[0], 4.0f, 0.1f, 0.0f);       /* 导向电机速度环，依次为 Kp、Ki、Kd */

    /* 首帧编码器为零点，目标从静止起步。 */
    LiftProfile initial = {0};
    LiftSync sync = {0};
    LiftUpTiming timing = {0};
    initial.accel_limit_mm_s2 = LIFT_MAX_ACCEL_MM_S2;
    g_lift_up = timing;
    sync.scale = sync.target_scale = 1.0f;
    g_lift_sync = sync;
    lift_sync_requested = 0u;
    lift_mode = LIFT_MANUAL;
    g_lift_profile = initial;
    lift_request_mm[0] = lift_request_mm[1] = 0.0f;
    for (uint8_t i = 0; i < APP_M3508_NUM; ++i) {
        LiftGravity empty = {0};
        LiftFeedback feedback = {0};
        g_lift_gravity[i] = empty;
        lift_feedback[i] = feedback;
    }

    VESC_CAN_Router_Init(BSP_CAN_BUS_2);
    CAN_Router_VESC(vesc_motor, APP_VESC_NUM);
    BSP_CAN_Init(BSP_CAN_BUS_2);
}

/* 指令只更新终点。即使遥控每毫秒重复发送，轨迹也只在 chassis_pid 中推进一次。 */
static void request_all(float mm, uint8_t sync)
{
    lift_mode = LIFT_MANUAL;
    lift_sync_requested = sync;
    lift_request_mm[0] = lift_request_mm[1] = mm;
}

static void request_pair(LiftPair pair, float mm)
{
    lift_mode = LIFT_MANUAL;
    lift_sync_requested = 0u;
    lift_request_mm[pair] = mm;
}

void chassis_up_all(void)    { request_all(LIFT_UP_MM, 1u); }
void chassis_down_all(void)  { request_all(LIFT_DOWN_MM, 1u); }
void chassis_reset_all(void) { request_all(LIFT_RESET_MM, 0u); }
void chassis_up_1_2(void)    { request_pair(LIFT_PAIR_12, LIFT_UP_MM); }
void chassis_up_3_4(void)    { request_pair(LIFT_PAIR_34, LIFT_UP_MM); }
void chassis_down_1_2(void)  { request_pair(LIFT_PAIR_12, LIFT_DOWN_MM); }
void chassis_down_3_4(void)  { request_pair(LIFT_PAIR_34, LIFT_DOWN_MM); }

void chassis_step_raise(void)
{
    request_all(STEP_LIFT_UP_MM, 1u);
    lift_mode = LIFT_STEP;
}

void chassis_step_retract(LiftPair pair, uint8_t trailing)
{
    request_pair(pair, STEP_LIFT_DOWN_MM);
    lift_mode = trailing ? LIFT_STEP_TRAIL : LIFT_STEP;
}

void chassis_step_extend(LiftPair pair)
{
    request_pair(pair, STEP_LIFT_UP_MM);
    lift_mode = LIFT_EXTEND;
}

void chassis_step_lower(void)
{
    request_all(STEP_LIFT_DOWN_MM, 1u);
    lift_mode = LIFT_LOWER;
}

static float limit_abs(float value, float limit)
{
    if (value > limit) { return limit; }
    if (value < -limit) { return -limit; }
    return value;
}

static void read_lift_feedback(float dt_s)
{
    LiftSync *s = &g_lift_sync;
    float low = 0.0f, high = 0.0f;
    s->mean_mm = 0.0f;
    s->mean_speed_mm_s = 0.0f;
    s->feedback_ok = 1u;
    for (uint8_t i = 0; i < APP_M3508_NUM; ++i) {
        const volatile M3508_RxData *rx = &chassis_motor[i].RxData;
        LiftFeedback *f = &lift_feedback[i];
        uint32_t count;
        float height;
        /* 中断在写完一帧后递增 RxCount，跨帧时重读本路。 */
        do {
            count = rx->RxCount;
            f->angle_deg = rx->Total_Rotor_Angle_Deg;
            f->rpm = (float)rx->Speed_Rpm;
            f->current_mA = (float)rx->Current_mA;
        } while (count != rx->RxCount);
        f->fresh = count != f->rx;
        f->rx = count;
        f->gap_s = f->fresh ? 0.0f : f->gap_s + dt_s;
        if (count == 0u || f->gap_s >= LIFT_SYNC_RX_TIMEOUT_S) { s->feedback_ok = 0u; }
        height = lift_sign[i] * f->angle_deg / ROTOR_DEG_PER_MM;
        s->height_mm[i] = height;
        s->correction_mm_s[i] = 0.0f;
        s->mean_mm += height;
        s->mean_speed_mm_s += lift_sign[i] * f->rpm / RPM_PER_MM_S;
        if (i == 0u || height < low) { low = height; }
        if (i == 0u || height > high) { high = height; }
    }
    s->mean_mm /= APP_M3508_NUM;
    s->mean_speed_mm_s /= APP_M3508_NUM;
    s->spread_mm = high - low;
}

static void step_lift_profile(float dt_s)
{
    LiftSync *s = &g_lift_sync;
    LiftProfile *p = &g_lift_profile;
    uint8_t retarget = p->goal_mm[0] != lift_request_mm[0] || p->goal_mm[1] != lift_request_mm[1];
    uint8_t stopping = p->braking || (retarget && p->speed_mm_s > 0.0);
    float upper = lift_mode == LIFT_MANUAL ? LIFT_UP_MM : STEP_LIFT_UP_MM;
    uint8_t up_all = lift_sync_requested && lift_request_mm[0] == upper &&
                     p->position_mm[0] == p->position_mm[1];
    float next_accel = up_all ? LIFT_UP_ACCEL_MM_S2 : LIFT_MAX_ACCEL_MM_S2;
    if (lift_mode == LIFT_STEP_TRAIL && next_accel > STEP_TRAIL_ACCEL_MM_S2) {
        next_accel = STEP_TRAIL_ACCEL_MM_S2;
    } else if (lift_mode == LIFT_EXTEND && next_accel > DOWN_EXTEND_ACCEL_MM_S2) {
        next_accel = DOWN_EXTEND_ACCEL_MM_S2;
    } else if (lift_mode == LIFT_LOWER && next_accel > DOWN_LOWER_ACCEL_MM_S2) {
        next_accel = DOWN_LOWER_ACCEL_MM_S2;
    }
    /* 分组后两对起点可能不同，不能强行拉到同一高度。换向制动保留原时间倍率。 */
    uint8_t together = lift_sync_requested && !stopping &&
                       p->position_mm[0] == p->position_mm[1] &&
                       p->position_mm[0] != lift_request_mm[0];
    if (retarget && !p->braking) { s->peak_spread_mm = 0.0f; }
    if (together && s->feedback_ok && s->spread_mm > s->peak_spread_mm) {
        s->peak_spread_mm = s->spread_mm;
    }
    s->target_scale = 1.0f;
    if (stopping) {
        s->target_scale = s->scale;
    } else if (together) {
        if (!s->feedback_ok || s->spread_mm >= LIFT_SYNC_HALF_MM) {
            s->target_scale = 0.5f;
        } else if (s->spread_mm > LIFT_SYNC_SLOW_MM) {
            s->target_scale -= 0.5f * (s->spread_mm - LIFT_SYNC_SLOW_MM) /
                                      (LIFT_SYNC_HALF_MM - LIFT_SYNC_SLOW_MM);
        }
    }
    if (p->speed_mm_s == 0.0) {
        s->scale = s->target_scale;
    } else {
        /* 实际速度为 v*s，加速度为 a*s² + v*ds/dt。倍率变化只使用剩余加速度。 */
        uint8_t slower = s->target_scale < s->scale;
        float recover = up_all ? LIFT_SYNC_UP_RECOVER_RATE : LIFT_SYNC_RECOVER_RATE;
        float rate = slower ? LIFT_SYNC_SLOW_RATE : recover;
        float a = (float)p->accel_mm_s2 * s->scale * s->scale;
        float budget = p->accel_limit_mm_s2 + (slower ? a : -a);
        if (rate * p->speed_mm_s > budget) { rate = budget / (float)p->speed_mm_s; }
        if (rate > 0.0f) { s->scale += limit_abs(s->target_scale - s->scale, rate * dt_s); }
    }
    LiftProfile_Step(p, lift_request_mm, dt_s * s->scale, next_accel);
    s->active = together && s->feedback_ok && !p->braking && p->speed_mm_s > 0.0;
    if (!up_all || p->braking) {
        g_lift_up.active = 0u;
    } else if ((retarget || stopping) && p->phase != 7u && p->direction[0] > 0.0) {
        LiftUpTiming start = {0};
        start.active = 1u;
        start.min_scale = 1.0f;
        g_lift_up = start;
    }
}

/* 四腿都进入目标 ±1 mm 并连续保持 20 ms，记录首次进入这个窗口的时间。
 * 纯观测，既不控制动作结束，也不占用原有的 VOFA 通道。 */
static void measure_lift_up(float dt_s)
{
    volatile LiftUpTiming *t = &g_lift_up;
    const LiftSync *s = &g_lift_sync;
    float ms = dt_s * 1000.0f;
    uint8_t in_band = s->feedback_ok;
    if (!t->active || !(ms > 0.0f)) { return; }
    t->elapsed_ms += ms;
    /* 控制任务漏拍时，不能将未观测的间隔当作已连续到位。 */
    if (dt_s > LIFT_SYNC_RX_TIMEOUT_S) { t->in_band_since_ms = 0.0f; }
    if (g_lift_profile.phase == 7u && t->profile_ms == 0.0f) { t->profile_ms = t->elapsed_ms; }
    if (s->scale < t->min_scale) { t->min_scale = s->scale; }
    if (!s->feedback_ok) { t->feedback_loss_ms += ms; }
    else if (s->spread_mm > t->peak_spread_mm) { t->peak_spread_mm = s->spread_mm; }
    for (uint8_t i = 0u; i < APP_M3508_NUM; ++i) {
        float speed = lift_sign[i] * lift_feedback[i].rpm / RPM_PER_MM_S;
        if (lift_feedback[i].fresh && speed > t->peak_speed_mm_s[i]) { t->peak_speed_mm_s[i] = speed; }
        if (fabsf((float)chassis_motor[i].Target_Current) >= 9900.0f) { t->near_limit_ms[i] += ms; }
        if (fabsf(s->height_mm[i] - lift_request_mm[i / 2u]) > 1.0f) { in_band = 0u; }
    }
    if (!in_band) { t->in_band_since_ms = 0.0f; }
    else if (t->in_band_since_ms == 0.0f) { t->in_band_since_ms = t->elapsed_ms; }
    else if (t->profile_ms > 0.0f && t->elapsed_ms - t->in_band_since_ms >= 20.0f) {
        t->arrival_ms = t->in_band_since_ms;
        t->active = 0u;
    }
}

/* 沿本次行程计算增减速，再映射到电机方向。同步不反向驱动，也不越过制动限速。 */
static float sync_lift_rpm(uint8_t idx, float rpm)
{
    LiftSync *s = &g_lift_sync;
    float dir = (float)g_lift_profile.direction[0];
    float forward = dir * lift_sign[idx] * rpm / RPM_PER_MM_S;
    float error = dir * (s->mean_mm - s->height_mm[idx]);
    float v = dir * lift_sign[idx] * lift_feedback[idx].rpm / RPM_PER_MM_S;
    float remaining = dir * (lift_request_mm[0] - s->height_mm[idx]);
    float accel = g_lift_profile.accel_limit_mm_s2;
    float delta;
    if (forward <= 0.0f) { return rpm; }
    error -= limit_abs(error, LIFT_SYNC_BAND_MM);
    delta = limit_abs(error * LIFT_SYNC_KP + (dir * s->mean_speed_mm_s - v) * LIFT_SYNC_KV,
                      LIFT_SYNC_MAX_MM_S);
    if (delta > 0.0f) {
        float bound = remaining > 0.0f ? sqrtf(accel * remaining) : 0.0f;
        if (bound > LIFT_MAX_SPEED_MM_S) { bound = LIFT_MAX_SPEED_MM_S; }
        if (bound <= forward) { delta = 0.0f; }
        else if (delta > bound - forward) { delta = bound - forward; }
    } else if (delta < -forward) {
        delta = -forward;
    }
    s->correction_mm_s[idx] = dir * delta;
    rpm += lift_sign[idx] * s->correction_mm_s[idx] * RPM_PER_MM_S;
    /* 发生过减速的行程，即使已重新调平，也要为追赶时积累的速度留出制动距离。 */
    if (s->peak_spread_mm > LIFT_SYNC_SLOW_MM) {
        float reserve_s = LIFT_SYNC_BRAKE_S;
        /* 上升中仅略超降速阈值时，按本次最大落差渐增制动预留。 */
        if (dir > 0.0f && s->peak_spread_mm < LIFT_UP_BRAKE_FULL_MM) {
            float ratio = (s->peak_spread_mm - LIFT_SYNC_SLOW_MM) /
                          (LIFT_UP_BRAKE_FULL_MM - LIFT_SYNC_SLOW_MM);
            reserve_s = LIFT_UP_BRAKE_MIN_S + ratio * (LIFT_SYNC_BRAKE_S - LIFT_UP_BRAKE_MIN_S);
        }
        if (v > 0.0f) { remaining -= v * reserve_s; }
        if (remaining <= 0.0f) { return 0.0f; }
        rpm = limit_abs(rpm, sqrtf(2.0f * accel * remaining) * RPM_PER_MM_S);
    }
    return rpm;
}

/* 静止时将维持负载所需的平均电流从积分转移到前馈。
 * 运动和换向期间固定前馈，始终沿抬升方向，避免把加速和制动电流当成重力。 */
static void update_lift_gravity(uint8_t idx)
{
    LiftGravity *g = &g_lift_gravity[idx];
    const M3508_Motor *motor = &chassis_motor[idx];
    pid_type *speed = &chassis_in_pid[idx];
    const LiftFeedback *f = &lift_feedback[idx];
    float measured = f->current_mA;
    float sign = lift_sign[idx];
    if (g_lift_profile.phase != 7u || lift_request_mm[idx / 2u] == 0.0f ||
        fabsf(chassis_out_pid[idx].err) > LIFT_GRAVITY_STILL_MM * ROTOR_DEG_PER_MM ||
        fabsf(f->rpm) > LIFT_GRAVITY_STILL_RPM ||
        fabsf(speed->target_val) > LIFT_GRAVITY_STILL_RPM ||
        fabsf(measured - motor->Target_Current) > 500.0f ||
        f->gap_s > 0.020f || !(speed->Ki > 0.0f)) {
        g->samples = 0u;
        g->sum_mA = 0.0f;
        return;
    }
    if (!f->fresh) { return; }
    g->sum_mA += sign * measured;
    if (++g->samples >= LIFT_GRAVITY_SAMPLES) {
        float support = g->sum_mA / (float)g->samples;
        float integral = speed->Ki * speed->err_sum;
        float residual;
        if (support < 0.0f) { support = 0.0f; }
        if (support > LIFT_GRAVITY_MAX_MA) { support = LIFT_GRAVITY_MAX_MA; }
        /* 前馈增量与积分改变量相抵，不在已有承重电流上重复叠加。 */
        residual = integral + g->current_mA - sign * support;
        if (fabsf(residual) <= LIFT_SPEED_I_LIMIT_MA) {
            speed->err_sum = residual / speed->Ki;
            g->current_mA = sign * support;
        }
        g->samples = 0u;
        g->sum_mA = 0.0f;
    }
}

static void M3508_angle_set(uint8_t idx, float dt_s)
{
    M3508_Motor *motor = &chassis_motor[idx];
    pid_type *position = &chassis_out_pid[idx];
    pid_type *speed = &chassis_in_pid[idx];
    uint8_t pair = idx / 2u;
    float sign = lift_sign[idx];
    float feedforward = sign * (float)(g_lift_profile.direction[pair] * g_lift_profile.speed_mm_s)
                      * g_lift_sync.scale * RPM_PER_MM_S;
    float actual_rpm = lift_feedback[idx].rpm;
    float rpm, current_mA;
    float rpm_limit = fabsf(feedforward);
    uint8_t catching_up, catching_down;

    /* 先算各腿位置闭环，限速后叠加同步修正，最后统一限制加速度。 */
    position->target_val = sign * (float)g_lift_profile.position_mm[pair] * ROTOR_DEG_PER_MM;
    rpm = feedforward + PID_realize(position, lift_feedback[idx].angle_deg);

    /* 落后的腿提前沿用到位段的误差限速，避免前馈归零后再起步。
     * 同步下降时也平滑接入下位保持，换向制动或超前时不追赶。 */
    catching_up = !g_lift_profile.braking && g_lift_profile.direction[pair] > 0.0 &&
                  sign * position->err > 0.0f;
    catching_down = g_lift_sync.active && g_lift_sync.peak_spread_mm > LIFT_SYNC_SLOW_MM &&
                    g_lift_profile.direction[pair] < 0.0 && sign * position->err < 0.0f;
    if (feedforward == 0.0f || catching_up || catching_down) {
        float error_mm = fabsf(position->err) / ROTOR_DEG_PER_MM;
        float stop_rpm;
        /* 轨迹结束时位置精确落在目标值。按组判断，另一组运动时仍可保持下位。 */
        float lower = lift_mode == LIFT_MANUAL ? LIFT_DOWN_MM : STEP_LIFT_DOWN_MM;
        uint8_t down_hold = feedforward == 0.0f && g_lift_profile.position_mm[pair] == lower;
        /* 先扣除按实测上升速度走半个过渡段的距离，静止时保留全部纠偏量。 */
        if (!down_hold && catching_up && sign * actual_rpm > 0.0f) {
            float reserve_mm = sign * actual_rpm / RPM_PER_MM_S * (0.0005f * LIFT_ACCEL_RAMP_MS);
            error_mm = (error_mm > reserve_mm) ? error_mm - reserve_mm : 0.0f;
        }
        /* v² = 2ad，纠偏按最大加速度的一半预留制动距离。 */
        stop_rpm = sqrtf(g_lift_profile.accel_limit_mm_s2 * error_mm) * RPM_PER_MM_S;
        if (down_hold || catching_down) {
            /* 容差内目标速度为零，容差外从零连续增加。保留速度反馈和承重积分。 */
            float excess_mm = error_mm - LIFT_DOWN_HOLD_BAND_MM;
            float hold_rpm = (excess_mm > 0.0f) ? excess_mm * LIFT_DOWN_HOLD_RATE_PER_S * RPM_PER_MM_S : 0.0f;
            if (hold_rpm < stop_rpm) { stop_rpm = hold_rpm; }
        }
        if (stop_rpm > rpm_limit) { rpm_limit = stop_rpm; }
    }
    if (rpm_limit > LIFT_MAX_SPEED_MM_S * RPM_PER_MM_S) {
        rpm_limit = LIFT_MAX_SPEED_MM_S * RPM_PER_MM_S;
    }
    rpm = limit_abs(rpm, rpm_limit);
    if (g_lift_sync.active) { rpm = sync_lift_rpm(idx, rpm); }
    speed->target_val += limit_abs(rpm - speed->target_val,
                                   g_lift_profile.accel_limit_mm_s2 * RPM_PER_MM_S * dt_s);

    /* 重力前馈、比例和积分共用 ±10 A 总限幅，积分单独限 ±6 A。 */
    update_lift_gravity(idx);
    current_mA = PI_realize_limited_ff(speed, actual_rpm, LIFT_SPEED_I_LIMIT_MA,
                                      g_lift_gravity[idx].current_mA);
    M3508_Motor_SetCurrent(motor, (int32_t)current_mA);
}

void chassis_pid(void){
    static uint8_t diag_div = 0u;
    uint8_t tx_locked;
    const float measured_dt_s = g_chassis_dt_s;
    float dt_s = measured_dt_s;
    float values[17]={0};
    /* 仅为 CAN1 启动 Bus-Off 恢复，故障后本次上电不再发送电流帧。 */
    if (diag_div == 0u) {
        if (can1_motor_status == SER_OK) {
            (void)BSP_CAN_RecoverIfBusOff(BSP_CAN_BUS_1);
        }
        BSP_CAN_UpdateDiagnostics(BSP_CAN_BUS_1);
        BSP_CAN_UpdateDiagnostics(BSP_CAN_BUS_2);
    }
    if (++diag_div >= 100u) { diag_div = 0u; }
    if (can1_motor_status != SER_OK) { return; }
    tx_locked = BSP_CAN_IsTxLocked(BSP_CAN_BUS_1);
    values[16] = dt_s;
    if (!(dt_s > 0.0f)) { dt_s = 0.0f; }
    if (dt_s > LIFT_MAX_DT_S) { dt_s = LIFT_MAX_DT_S; }
    read_lift_feedback(dt_s);
    if (!tx_locked) { step_lift_profile(dt_s); }
    else { g_lift_sync.active = 0u; g_lift_up.active = 0u; }
    for (uint8_t i = 0u; i < APP_M3508_NUM; i++) {
        if (tx_locked) {
            M3508_Motor_Stop(&chassis_motor[i]);  /* 只清本地指令，保留反馈和 VOFA */
        } else {
            M3508_angle_set(i, dt_s);
        }
        values[i] = lift_feedback[i].current_mA / 1000.0f;
        values[i+4] = chassis_motor[i].Target_Current / 1000.0f;  /* 速度环电流指令 */
        values[i+8] = chassis_out_pid[i].target_val / M3508_GEAR_RATIO;
        values[i+12] = lift_feedback[i].angle_deg / M3508_GEAR_RATIO;
    }
    measure_lift_up(measured_dt_s);
    VOFA_Print_Csv(values, 17);
    if (!tx_locked) { (void)M3508_Motor_SendCurrents(chassis_motor, APP_M3508_NUM); }
}

static void guide_angle_set(float target_angle){
    guide_out_pid[0].target_val = target_angle * M2006_GEAR_RATIO;
}

/* 中止时冻结当前轨迹位置，不继续收腿，也不主动撤回支撑中的导向架。 */
void chassis_step_hold(void)
{
    LiftProfile hold = {0};
    hold.phase = 7u;
    hold.accel_limit_mm_s2 = LIFT_MAX_ACCEL_MM_S2;
    for (unsigned i = 0; i < 2; ++i) {
        lift_request_mm[i] = (float)g_lift_profile.position_mm[i];
        hold.position_mm[i] = hold.goal_mm[i] = lift_request_mm[i];
    }
    g_lift_profile = hold;
    lift_sync_requested = 0u;
    lift_mode = LIFT_STEP;
    float angle = guide_motor[0].RxData.Total_Output_Angle_Deg;
    if (guide_motor[0].RxData.RxCount && isfinite(angle)) {
        float hold_limit = (GUIDE_LIMIT_MM - GUIDE_HOLD_MARGIN_MM) * 360.0f / (PI * GEAR_D);
        guide_angle_set(limit_abs(angle, hold_limit));
    }
}

void guide_forward(){
    guide_angle_set(GUIDE_FORWARD_ANGLE);
}

void guide_backward(){
    guide_angle_set(GUIDE_BACKWARD_ANGLE);
}

void guide_reset(){
    guide_angle_set(0.0f);
}

void guide_step_down(int sign)
{
    guide_angle_set(-sign * DOWN_GUIDE_MM / (PI * GEAR_D) * 360.0f);
}

void guide_forwar_down(void){
    guide_step_down(1);
}

void guide_pid(void){
    if (can1_motor_status != SER_OK) { return; }
    if (BSP_CAN_IsTxLocked(BSP_CAN_BUS_1)) {
        M2006_Motor_Stop(&guide_motor[0]);
        return;
    }
    guide_in_pid[0].target_val = PID_realize(&guide_out_pid[0], guide_motor[0].RxData.Total_Rotor_Angle_Deg);
    guide_in_pid[0].pidoutput = PID_realize(&guide_in_pid[0], (float)guide_motor[0].RxData.Speed_Rpm);

    int32_t target = (int32_t)guide_in_pid[0].pidoutput;
    M2006_Motor_SetCurrent(&guide_motor[0], target);

    /* 导向电机是 ID 5，属于 0x1FF 那一帧（ID 5~8）；
     * 底盘 1~4 走的是 0x200，所以这里必须单独发一次，否则它的电流永远出不去 */
    (void)M2006_Motor_SendCurrents(guide_motor, 1u);
}
