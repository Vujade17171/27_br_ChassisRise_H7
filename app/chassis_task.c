#include "chassis_task.h"
#include "main.h"
#include "osal_time.h"
#include "osal_task.h"
#include "chassis_rise.h"
#include "chassis_alg.h"
#include "chassis_config.h"
#include "remote.h"
#include "light_signal.h"
#include <math.h>

#define CHASSIS_TASK_PERIOD_MS 1u  /* 底盘任务控制周期（ms） */

typedef enum {
    CHASSIS_TASK_IDLE = 0, CHASSIS_TASK_FWD_UP = 1, CHASSIS_TASK_FWD_DOWN = 2,
    CHASSIS_TASK_BWD_UP = 3, CHASSIS_TASK_BWD_DOWN = 4, CHASSIS_TASK_CANCEL = 5
} chassis_task_state_t;

typedef enum {
    STEP_IDLE, STEP_LIFT, STEP_APPROACH, STEP_LEAD, STEP_SHIFT,
    STEP_TRAIL, STEP_CROSS, STEP_STOP, STEP_ABORT,
    DOWN_PREPARE, DOWN_APPROACH, DOWN_EDGE, DOWN_LEAD, DOWN_TRAVERSE,
    DOWN_SHIFT, DOWN_EXIT, DOWN_TRAIL, DOWN_CLEAR, DOWN_BRAKE, DOWN_LOWER
} StepPhase;

typedef struct {
    int sign;
    LiftPair lead, trail;
    uint8_t first, shift, second, finish;
} StepRoute;

/* 车头为 3/4 号，车尾为 1/2 号。各光电均为消抖后的低电平有效。 */
static const StepRoute forward = { 1, LIFT_PAIR_34, LIFT_PAIR_12,
    LIGHT_SIGNAL_CH1, LIGHT_SIGNAL_CH2, LIGHT_SIGNAL_CH3, LIGHT_SIGNAL_CH4 };
static const StepRoute backward = { -1, LIFT_PAIR_12, LIFT_PAIR_34,
    LIGHT_SIGNAL_CH4, LIGHT_SIGNAL_CH3, LIGHT_SIGNAL_CH2, LIGHT_SIGNAL_CH1 };

static volatile chassis_task_state_t chassis_step_state = CHASSIS_TASK_IDLE;
static volatile bool start_allowed;
static bool rc_step_armed;    /* 空闲且就绪时已经看到左 2、右 1 */
static bool rc_step_running;  /* 当前任务由拨挡触发，切回左 1 时交还手动控制 */
static StepPhase phase;
static uint32_t phase_start;
static bool optics_initialized;
ChassisVelocity chassis_velocity;
RemoteControlData_t rc;
volatile float g_chassis_dt_s;

/* 只传递请求。控制状态、轨迹和电机指令均由 1 ms 底盘任务维护。 */
static bool start_step(chassis_task_state_t direction)
{
    const bool down = direction == CHASSIS_TASK_FWD_DOWN || direction == CHASSIS_TASK_BWD_DOWN;
    if (!(GEAR_D > 0 && LIFT_GEAR_DIAMETER_MM > 0 && GUIDE_HOLD_MARGIN_MM > 0 &&
          GUIDE_LIMIT_MM > GUIDE_HOLD_MARGIN_MM && STEP_LIFT_UP_MM > STEP_LIFT_DOWN_MM)) {
        return false;
    }
    if (down) {
        if (!(DOWN_GUIDE_TOL_MM > 0 && DOWN_GUIDE_MM > DOWN_GUIDE_TOL_MM && DOWN_GUIDE_MM < GUIDE_LIMIT_MM &&
              DOWN_LIFT_TOL_MM > 0 && STEP_LIFT_UP_MM - STEP_LIFT_DOWN_MM > 2 * DOWN_LIFT_TOL_MM &&
              DOWN_EDGE_M_S > 0 && DOWN_APPROACH_M_S > 0 && DOWN_CLEAR_M_S > 0 &&
              DOWN_EXTEND_ACCEL_MM_S2 > 0 && DOWN_LOWER_ACCEL_MM_S2 > 0 &&
              DOWN_CLEAR_MS > 0 && DOWN_CLEAR_MS < STEP_PHASE_TIMEOUT_MS &&
              DOWN_BRAKE_MS < STEP_PHASE_TIMEOUT_MS)) { return false; }
    } else if (!(GUIDE_DISTANCE_MM < GUIDE_LIMIT_MM && GUIDE_BACKWARD_ANGLE > GUIDE_GATE_DEG)) {
        return false;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool accepted = start_allowed && chassis_step_state == CHASSIS_TASK_IDLE;
    if (accepted) {
        start_allowed = false;
        chassis_step_state = direction;
    }
    __set_PRIMASK(mask);
    return accepted;
}

bool Chassis_StartForwardUp(void)  { return start_step(CHASSIS_TASK_FWD_UP); }
bool Chassis_StartBackwardUp(void) { return start_step(CHASSIS_TASK_BWD_UP); }

bool Chassis_StartForwardDown(void)  { return start_step(CHASSIS_TASK_FWD_DOWN); }
bool Chassis_StartBackwardDown(void) { return start_step(CHASSIS_TASK_BWD_DOWN); }

void Chassis_CancelUp(void) { Chassis_CancelStep(); }

void Chassis_CancelStep(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (chassis_step_state != CHASSIS_TASK_IDLE) {
        chassis_step_state = CHASSIS_TASK_CANCEL;
    }
    __set_PRIMASK(mask);
}

/* 只认同一段有效自动模式内的 1→2。切挡、失联或任务忙时不缓存启动请求。 */
static void step_remote_control(bool ready)
{
    if (chassis_step_state != CHASSIS_TASK_IDLE) {
        rc_step_armed = false;
        if (rc_step_running && ready && rc.left_gear == 1u) {
            Chassis_CancelStep();
        }
        return;
    }

    const bool enabled = ready && rc.left_gear == 2u;
    const bool trigger = enabled && rc_step_armed && rc.right_gear == 2u;
    rc_step_armed = enabled && rc.right_gear == 1u;
    if (trigger) {
        rc_step_running = start_step((chassis_task_state_t)STEP_RC_ACTION);
    }
}

#if STEP_DEBUG_ENABLE
/* Keil Watch 只写 debug_step_cmd。应答与动作结果分开，忙时拒绝新指令不覆盖原动作结果。 */
typedef enum {
    STEP_ACK_NONE = 0, STEP_ACK_ACCEPTED = 1, STEP_ACK_BUSY = 2,
    STEP_ACK_NOT_READY = 3, STEP_ACK_INVALID = 4, STEP_ACK_NO_TASK = 5
} StepDebugAck;

typedef enum {
    STEP_RESULT_NONE = 0, STEP_RESULT_RUNNING = 1, STEP_RESULT_DONE = 2,
    STEP_RESULT_CANCELLED = 3, STEP_RESULT_ABORTED = 4
} StepDebugResult;

volatile uint8_t debug_step_cmd = 0u;      /* 0 无操作，1 正向上，2 正向下，3 反向上，4 反向下，5 取消 */
volatile uint8_t debug_step_last_cmd;      /* 最近一次已读取的非零指令 */
volatile StepDebugAck debug_step_ack;       /* 最近一次指令是否受理 */
volatile StepDebugResult debug_step_result; /* 当前或最近一次台阶任务的结果，回到空闲后保留 */

static void step_debug_control(bool ready)
{
    const uint8_t cmd = debug_step_cmd;
    if (cmd == 0u) { return; }
    rc_step_armed = false;  /* 同一拍收到 Watch 指令时，不再触发拨挡动作。 */
    debug_step_cmd = 0u;  /* 只消费一次。忙、未就绪或无效的请求都不排队。 */
    debug_step_last_cmd = cmd;

    if (cmd == CHASSIS_TASK_CANCEL) {
        if (chassis_step_state == CHASSIS_TASK_IDLE) {
            debug_step_ack = STEP_ACK_NO_TASK;
        } else {
            Chassis_CancelStep();
            debug_step_ack = STEP_ACK_ACCEPTED;
        }
        return;
    }
    if (cmd > CHASSIS_TASK_BWD_DOWN) {
        debug_step_ack = STEP_ACK_INVALID;
        return;
    }
    if (chassis_step_state != CHASSIS_TASK_IDLE) {
        debug_step_ack = STEP_ACK_BUSY;
        return;
    }
    if (!ready) {
        debug_step_ack = STEP_ACK_NOT_READY;
        return;
    }

    bool accepted;
    switch (cmd) {
    case CHASSIS_TASK_FWD_UP:   accepted = Chassis_StartForwardUp();    break;
    case CHASSIS_TASK_FWD_DOWN: accepted = Chassis_StartForwardDown();  break;
    case CHASSIS_TASK_BWD_UP:   accepted = Chassis_StartBackwardUp();   break;
    case CHASSIS_TASK_BWD_DOWN: accepted = Chassis_StartBackwardDown(); break;
    default: debug_step_ack = STEP_ACK_INVALID; return;
    }
    debug_step_ack = accepted ? STEP_ACK_ACCEPTED : STEP_ACK_NOT_READY;
}
#endif

/* 每个电机独立计时。不能用一台电机的更新替另一台续期。 */
static bool feedback_ok(uint32_t now)
{
    static uint32_t count[APP_M3508_NUM + 1u], last[APP_M3508_NUM + 1u];
    bool valid = true;
    for (unsigned i = 0; i <= APP_M3508_NUM; ++i) {
        uint32_t rx = i < APP_M3508_NUM ? chassis_motor[i].RxData.RxCount
                                        : guide_motor[0].RxData.RxCount;
        if (rx != count[i]) {
            count[i] = rx;
            last[i] = now;
        }
        if (!rx || now - last[i] >= STEP_FEEDBACK_MS) { valid = false; }
    }
    return valid;
}

static bool pair_ready(LiftPair pair)
{
    const float threshold = STEP_READY_MM * 360.0f / (PI * LIFT_GEAR_DIAMETER_MM);
    const unsigned i = 2u * (unsigned)pair;
    return fabsf(chassis_motor[i].RxData.Total_Output_Angle_Deg) < threshold &&
           fabsf(chassis_motor[i + 1u].RxData.Total_Output_Angle_Deg) < threshold;
}

static void enter_phase(StepPhase next, uint32_t now)
{
    phase = next;
    phase_start = now;
}

static void abort_step(void)
{
    chassis_velocity = (ChassisVelocity){0};
    chassis_step_hold();
    phase = STEP_ABORT;
    chassis_step_state = CHASSIS_TASK_IDLE;
}

/* 一拍只推进一个阶段。先导组照常收腿，后随组慢收、低速，双腿到位再过沿。
 * 光电只负责推进下一阶段，抖动或暂时离开台沿不会退回上一阶段。 */
static void step_up(const StepRoute *route, uint32_t now)
{
    const int sign = route->sign;
    const float angle = guide_motor[0].RxData.Total_Output_Angle_Deg;
    float speed = 0.0f;
    if (phase == STEP_IDLE) {
        chassis_step_raise();
        enter_phase(STEP_LIFT, now);
    }

    switch (phase) {
    case STEP_LIFT:
        if (chassis_motor[0].RxData.Total_Output_Angle_Deg < -STEP_LIFT_READY_DEG) {
            /* 升起后先确认四路已离开下层，避免把常低故障误判为已上台。 */
            if (Light_Signal_GetAll() != 0x0fu) { break; }
            if (sign > 0) { guide_forward(); } else { guide_backward(); }
            enter_phase(STEP_APPROACH, now);
            speed = STEP_APPROACH_M_S;
        }
        break;
    case STEP_APPROACH:
        speed = STEP_APPROACH_M_S;
        if (!Light_Signal_Get(route->first) && -sign * angle > GUIDE_GATE_DEG) {
            chassis_step_retract(route->lead, 0u);
            enter_phase(STEP_LEAD, now);
            speed = STEP_LEAD_M_S;
        }
        break;
    case STEP_LEAD:
        speed = STEP_LEAD_M_S;
        if (!Light_Signal_Get(route->shift)) {
            if (sign > 0) { guide_backward(); } else { guide_forward(); }
            enter_phase(STEP_SHIFT, now);
            speed = STEP_APPROACH_M_S;
        }
        break;
    case STEP_SHIFT:
        speed = STEP_APPROACH_M_S;
        if (!Light_Signal_Get(route->second)) {
            if (!(sign * angle > GUIDE_GATE_DEG) || !pair_ready(route->lead)) {
                speed = 0.0f;
                break;
            }
            chassis_step_retract(route->trail, 1u);
            enter_phase(STEP_TRAIL, now);
            speed = STEP_CRAWL_M_S;
        }
        break;
    case STEP_TRAIL:
        speed = STEP_CRAWL_M_S;
        if (pair_ready(route->trail)) {
            enter_phase(STEP_CROSS, now);
            speed = STEP_CROSS_M_S;
        }
        break;
    case STEP_CROSS:
        if (!Light_Signal_Get(route->finish)) {
            guide_reset();
            enter_phase(STEP_STOP, now);
        } else {
            speed = STEP_CROSS_M_S;
        }
        break;
    case STEP_STOP:
        chassis_step_state = CHASSIS_TASK_IDLE;
        phase = STEP_IDLE;
        break;
    default:
        abort_step();
        return;
    }
    chassis_velocity = (ChassisVelocity){sign * speed, 0.0f, 0.0f};
}

/* 1、3 号伸长时输出轴为负。用两腿的有符号位移分别判定到位。 */
static bool pair_at(LiftPair pair, float target)
{
    const unsigned i = 2u * (unsigned)pair;
    const float mm_per_deg = PI * LIFT_GEAR_DIAMETER_MM / 360.0f;
    return fabsf(-chassis_motor[i].RxData.Total_Output_Angle_Deg * mm_per_deg - target) <= DOWN_LIFT_TOL_MM &&
           fabsf( chassis_motor[i+1].RxData.Total_Output_Angle_Deg * mm_per_deg - target) <= DOWN_LIFT_TOL_MM;
}

static bool all_at(float target)
{
    return pair_at(LIFT_PAIR_12, target) && pair_at(LIFT_PAIR_34, target);
}

/* 下台时光电从近到远依次变高。先导轮和后随轮越沿后分别停车伸腿。
 * 编码器只确认行程，不能判断是否承重。最后一段越沿距离按速度和时间估算。 */
static void step_down(const StepRoute *route, uint32_t now)
{
    const int sign = route->sign;
    const float guide_mm = -sign * guide_motor[0].RxData.Total_Output_Angle_Deg * (PI * GEAR_D) / 360.0f;
    const uint8_t lights = Light_Signal_GetAll();
    const uint8_t first = 1u << route->first;
    const uint8_t half = first | (1u << route->shift);
    const uint8_t third = half | (1u << route->second);
    const uint8_t all = third | (1u << route->finish);
    float speed = 0.0f;

    switch (phase) {
    case STEP_IDLE:
        /* 由操作者确认从上层起步，四束光均须检测到近处平面。 */
        if (lights != 0u) { abort_step(); return; }
        chassis_step_lower();
        guide_step_down(sign);
        enter_phase(DOWN_PREPARE, now);
        break;
    case DOWN_PREPARE:
        if (lights != 0u) { abort_step(); return; }
        if (all_at(STEP_LIFT_DOWN_MM) && fabsf(guide_mm - DOWN_GUIDE_MM) <= DOWN_GUIDE_TOL_MM) {
            enter_phase(DOWN_APPROACH, now);
        }
        break;
    case DOWN_APPROACH:
        if (lights == 0u) { speed = DOWN_APPROACH_M_S; }
        else if (lights == first) { enter_phase(DOWN_EDGE, now); speed = DOWN_EDGE_M_S; }
        else { abort_step(); return; }
        break;
    case DOWN_EDGE:
        if (lights == first) { speed = DOWN_EDGE_M_S; }
        else if (lights == half) {
            chassis_step_extend(route->lead);
            enter_phase(DOWN_LEAD, now);
        } else { abort_step(); return; }
        break;
    case DOWN_LEAD:
        if ((lights == half || lights == first) && pair_at(route->lead, STEP_LIFT_UP_MM)) {
            enter_phase(DOWN_TRAVERSE, now);
        }
        break;
    case DOWN_TRAVERSE:
        /* 先导腿着地使车身回正，第二束光可能短暂扫回上层。 */
        if (lights == half || lights == first) { speed = DOWN_EDGE_M_S; }
        else if (lights == third) {
            guide_step_down(-sign);
            enter_phase(DOWN_SHIFT, now);
        } else { abort_step(); return; }
        break;
    case DOWN_SHIFT:
        if (lights == third && fabsf(guide_mm + DOWN_GUIDE_MM) <= DOWN_GUIDE_TOL_MM &&
            pair_at(route->lead, STEP_LIFT_UP_MM)) {
            enter_phase(DOWN_EXIT, now);
        }
        break;
    case DOWN_EXIT:
        if (lights == third) { speed = DOWN_EDGE_M_S; }
        else if (lights == all) {
            chassis_step_extend(route->trail);
            enter_phase(DOWN_TRAIL, now);
        } else { abort_step(); return; }
        break;
    case DOWN_TRAIL:
        if (lights == all && all_at(STEP_LIFT_UP_MM)) {
            guide_reset();
            enter_phase(DOWN_CLEAR, now);
        }
        break;
    case DOWN_CLEAR:
        if (lights != all) { abort_step(); return; }
        if (now - phase_start < DOWN_CLEAR_MS) { speed = DOWN_CLEAR_M_S; }
        else { enter_phase(DOWN_BRAKE, now); }
        break;
    case DOWN_BRAKE:
        if (lights == all && now - phase_start >= DOWN_BRAKE_MS &&
            fabsf(guide_mm) <= DOWN_GUIDE_TOL_MM && all_at(STEP_LIFT_UP_MM)) {
            chassis_step_lower();
            enter_phase(DOWN_LOWER, now);
        }
        break;
    case DOWN_LOWER:
        if (lights == 0u && all_at(STEP_LIFT_DOWN_MM)) { enter_phase(STEP_STOP, now); }
        break;
    case STEP_STOP:
        chassis_step_state = CHASSIS_TASK_IDLE;
        phase = STEP_IDLE;
        break;
    default:
        abort_step();
        return;
    }
    chassis_velocity = (ChassisVelocity){sign * speed, 0.0f, 0.0f};
}

static void control_tick(uint32_t now)
{
    bool powered = RemoteControl_IsOnline(REMOTE_CONTROL_TIMEOUT_MS) &&
                   RemoteControl_GetSnapshot(&rc) && rc.power_on;
    bool ready = feedback_ok(now) && powered && optics_initialized;
    Light_Signal_Update();
#if STEP_DEBUG_ENABLE
    step_debug_control(ready);
#endif
    step_remote_control(ready);
    chassis_task_state_t state = chassis_step_state;
    if (state != CHASSIS_TASK_IDLE) {
        const float stroke = fabsf(guide_motor[0].RxData.Total_Output_Angle_Deg) * (PI * GEAR_D) / 360.0f;
        if (!ready || !(stroke < GUIDE_LIMIT_MM) ||
            (phase != STEP_IDLE && now - phase_start >= STEP_PHASE_TIMEOUT_MS)) {
            abort_step();
        } else {
            switch (state) {
            case CHASSIS_TASK_FWD_UP:   step_up(&forward, now);    break;
            case CHASSIS_TASK_FWD_DOWN: step_down(&forward, now);  break;
            case CHASSIS_TASK_BWD_UP:   step_up(&backward, now);   break;
            case CHASSIS_TASK_BWD_DOWN: step_down(&backward, now); break;
            default: abort_step(); break;  /* 取消或无效请求 */
            }
        }
        if (chassis_step_state == CHASSIS_TASK_IDLE) { rc_step_running = false; }
#if STEP_DEBUG_ENABLE
        /* STEP_ABORT 和 STEP_STOP 只短暂出现，保留结果供 Watch 慢速刷新时查看。 */
        if (phase == STEP_ABORT) {
            debug_step_result = state == CHASSIS_TASK_CANCEL ? STEP_RESULT_CANCELLED : STEP_RESULT_ABORTED;
        } else {
            debug_step_result = phase == STEP_IDLE ? STEP_RESULT_DONE : STEP_RESULT_RUNNING;
        }
#endif
    } else {
        phase = STEP_IDLE;
        chassis_velocity = (ChassisVelocity){0};
        if (powered && rc.left_gear == 1u) {
            chassis_velocity.x = (float)rc.left_y / 100.0f * 2.0f;
            chassis_velocity.y = (float)-rc.left_x / 100.0f * 2.0f;
            chassis_velocity.yaw = (float)-rc.right_x / 100.0f * 3.14f;
            if (rc.right_gear == 1u) { chassis_down_all(); }
            else if (rc.right_gear == 2u) { chassis_up_all(); }
        }
        start_allowed = ready;
    }
    chassis_speedsend(chassis_velocity);
    guide_pid();
    chassis_pid();
}

void chassis_task(void *argument)
{
    (void)argument;
    uint32_t period_tick = 0u, dt_last_cnt = 0u;
    chassis_rise_init();
    optics_initialized = Light_Signal_Init() == SER_OK;
    (void)RemoteControl_Init();
    (void)OSAL_Time_Init((uint32_t)(SystemCoreClock / 1000000u));
    OSAL_Time_ResetDt(&dt_last_cnt);
    for (;;) {
        g_chassis_dt_s = OSAL_Time_Dt(&dt_last_cnt);
        uint32_t now = OSAL_Time_GetTick();
        control_tick(now);
        if (OSAL_Time_GetTick() - period_tick > 2u * CHASSIS_TASK_PERIOD_MS) {
            period_tick = 0u;
        }
        (void)OSAL_Task_DelayUntil(&period_tick, CHASSIS_TASK_PERIOD_MS);
    }
}
