#include "chassis_rise.h"
#include "can_router.h"
#include "pid.h"
#include "vofaprint.h"

#define APP_VESC_NUM          4u        //VESC电机数量

#define GEAR_D 52.0f



#define RISE_ANGLE1  (310.0f / (3.141592f * GEAR_D) * 360.0f)
#define RISE_ANGLE2  (310.0f / (3.141592f * GEAR_D) * 360.0f)
#define RISE_ANGLE3  (310.0f / (3.141592f * GEAR_D) * 360.0f)
#define RISE_ANGLE4  (310.0f / (3.141592f * GEAR_D) * 360.0f)

#define DOWN_ANGLE1  (10.0f / (3.141592f * GEAR_D) * 360.0f)
#define DOWN_ANGLE2  (10.0f / (3.141592f * GEAR_D) * 360.0f)
#define DOWN_ANGLE3  (10.0f / (3.141592f * GEAR_D) * 360.0f)
#define DOWN_ANGLE4  (10.0f / (3.141592f * GEAR_D) * 360.0f)

//测试

//#define RISE_ANGLE1  20.0f
//#define RISE_ANGLE2  20.0f
//#define RISE_ANGLE3  20.0f
//#define RISE_ANGLE4  20.0f

//#define DOWN_ANGLE1  0.0f
//#define DOWN_ANGLE2  0.0f
//#define DOWN_ANGLE3  0.0f
//#define DOWN_ANGLE4  0.0f

#define RESET_ANGLE  (30.0f / (3.141592f * GEAR_D) * 360.0f)

#define GUIDE_FORWARD_ANGLE -75.0f / (3.141592f * GEAR_D) * 360.0f
#define GUIDE_BACKWARD_ANGLE 75.0f / (3.141592f * GEAR_D) * 360.0f

#define GUIDE_FORWARD_DOWN_ANGLE -50.0f / (3.141592f * GEAR_D) * 360.0f
#define GUIDE_BACKWARD_DOWN_ANGLE 50.0f / (3.141592f * GEAR_D) * 360.0f

/* 电流指令变化率限制：每周期（1 ms）最多变化多少 mA，上升 / 下降分开给。
 *   上升 500 mA/ms ：0 → 7 A 约 14 ms，起动力矩是斜着加上去的，不顿；
 *   下降 1500 mA/ms：7 A → 0 约 4.7 ms，松手 / 换向时电流退得快，安全优先。
 * 调参：想更"软"就调小，想更"跟手"就调大；
 *       把 CURRENT_SLEW_DOWN_MA 设成很大的值（如 100000）等于不限制下降。 */
#define CURRENT_SLEW_UP_MA     2000
#define CURRENT_SLEW_DOWN_MA   1500

/* 310 mm 升降行程按 1 ms 控制周期分段，步长单位为 M3508 转子角度。
 * 四路共用同一步长，按安装方向对 1、4 号取反。 */
#define POS_SLEW_FULL_STROKE_MS   500.0f
#define POS_SLEW_STEP_DEG         (RISE_ANGLE1 * M3508_GEAR_RATIO / POS_SLEW_FULL_STROKE_MS)

M3508_Motor chassis_motor[APP_M3508_NUM]={0};
VESC_Motor vesc_motor[APP_VESC_NUM]={0};
M2006_Motor guide_motor[1]={0};
static int32_t can1_motor_status = SER_ERR_STATE;
extern volatile float g_chassis_dt_s;   /* 周期，单位 秒   */

static pid_type chassis_out_pid[APP_M3508_NUM]={0};
static pid_type chassis_in_pid[APP_M3508_NUM]={0};

static pid_type guide_out_pid[1]={0};
static pid_type guide_in_pid[1]={0};

/* 上一拍真正下发的电流指令（mA），变化率限制的基准 */
static int32_t chassis_current_cmd[APP_M3508_NUM]={0};

/* 目标角度：req = 上层请求的最终目标，cmd = 本拍实际下发的目标（分段逼近 req） */
static float chassis_target_req[APP_M3508_NUM]={0};
static float chassis_target_cmd[APP_M3508_NUM]={0};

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


    PID_init(&chassis_out_pid[0], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[0], 3.0f, 0.20f, 0.0f);

    PID_init(&chassis_out_pid[1], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[1], 3.0f, 0.20f, 0.0f);

    PID_init(&chassis_out_pid[2], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[2], 3.0f, 0.20f, 0.0f);

	PID_init(&chassis_out_pid[3], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[3], 4.0f, 0.30f, 0.0f);
//----------------------------------------------------------
    PID_init(&guide_out_pid[0], 10.0f,0.0f, 0.0f);
    PID_init(&guide_in_pid[0], 4.0f, 0.1f, 0.0f);

    /* 上电 / 重新初始化：电流与目标基准清零，从当前位置平滑起步 */
    for (uint8_t i = 0u; i < (uint8_t)APP_M3508_NUM; i++)
    {
        chassis_current_cmd[i] = 0;
        chassis_target_req[i]  = 0.0f;
        chassis_target_cmd[i]  = 0.0f;
    }

    VESC_CAN_Router_Init(BSP_CAN_BUS_2);
    CAN_Router_VESC(vesc_motor, APP_VESC_NUM);
    BSP_CAN_Init(BSP_CAN_BUS_2);
}

/* 机械行程先换算为输出轴角度，位置环使用转子角度。 */
static void set_angle(uint8_t idx, float output_angle_deg){
    if (idx >= (uint8_t)APP_M3508_NUM) { return; }
    chassis_target_req[idx] = output_angle_deg * M3508_GEAR_RATIO;
}

static void up_one(){
   set_angle(0u, -RISE_ANGLE1);
}

static void up_two(){
   set_angle(1u, RISE_ANGLE2);
}

static void up_three(){
   set_angle(2u, -RISE_ANGLE3);
}

static void up_four(){
   set_angle(3u, RISE_ANGLE4);
}

static void down_one(){
   set_angle(0u, -DOWN_ANGLE1);
}

static void down_two(){
   set_angle(1u, DOWN_ANGLE2);
}

static void down_three(){
   set_angle(2u, -DOWN_ANGLE3);
}

static void down_four(){
   set_angle(3u, DOWN_ANGLE4);
}

static void reset_one(){
   set_angle(0u, -RESET_ANGLE);
}

static void reset_two(){
   set_angle(1u, RESET_ANGLE);
}

static void reset_three(){
   set_angle(2u, -RESET_ANGLE);
}

static void reset_four(){
   set_angle(3u, RESET_ANGLE);
}

static void M3508_angle_set(uint8_t idx, M3508_Motor *motor, pid_type *out_pid, pid_type *in_pid)
{
    int32_t target;
    int32_t cmd;
    float   req;
    float   now;

    if ((motor == 0) || (out_pid == 0) || (in_pid == 0) || (idx >= APP_M3508_NUM)) { return; }

    /* 目标分段逼近：本拍目标最多朝 req 走 POS_SLEW_STEP_DEG，
     * 四路用同一个步长 => 目标绝对值一直相等，四条腿同步升降。 */
    now = chassis_target_cmd[idx];
    req = chassis_target_req[idx];

    if (req > (now + POS_SLEW_STEP_DEG))
    {
        now += POS_SLEW_STEP_DEG;
    }
    else if (req < (now - POS_SLEW_STEP_DEG))
    {
        now -= POS_SLEW_STEP_DEG;
    }
    else
    {
        now = req;                      /* 一步之内：直接到位 */
    }

    chassis_target_cmd[idx] = now;
    out_pid->target_val     = now;

    /* 外环：转子角度 -> 速度指令；内环：转子转速 -> 电流指令 */
    in_pid->target_val = PID_realize(out_pid, motor->RxData.Total_Rotor_Angle_Deg);
    in_pid->pidoutput = PID_realize(in_pid, (float)motor->RxData.Speed_Rpm);

    target = (int32_t)in_pid->pidoutput;

    /* 变化率限制：上升最多 +CURRENT_SLEW_UP_MA，下降最多 -CURRENT_SLEW_DOWN_MA */
    cmd = chassis_current_cmd[idx];

    if (target > cmd)
    {
        /* 要往上：离得远就迈一步，一步之内直接到位（避免永远差一点） */
        cmd = ((target - cmd) > (int32_t)CURRENT_SLEW_UP_MA)
              ? (cmd + (int32_t)CURRENT_SLEW_UP_MA)
              : target;
    }
    else if (target < cmd)
    {
        /* 要往下：步长单独给，通常比上升大，退电流更快更安全 */
        cmd = ((cmd - target) > (int32_t)CURRENT_SLEW_DOWN_MA)
              ? (cmd - (int32_t)CURRENT_SLEW_DOWN_MA)
              : target;
    }
    else
    {
        cmd = target;                   /* 目标没变 */
    }

    chassis_current_cmd[idx] = cmd;
    M3508_Motor_SetCurrent(motor, cmd);
}

void chassis_up_all(){
    up_one();
    up_two();
    up_three();
    up_four();

}

void chassis_up_1_2(){
    up_two();
    up_one();
}

void chassis_up_3_4(){      
    up_three();
    up_four();
}


void chassis_down_all(){
    down_one();
    down_two();
    down_three();
    down_four();
}

void chassis_down_1_2(){
    down_two();
    down_one();
}

void chassis_down_3_4(){      
    down_three();
    down_four();
}

void chassis_reset_all(){
    reset_one();
    reset_two();
    reset_three();
    reset_four();
}



void chassis_pid(void){
    static uint8_t diag_div = 0u;
    uint8_t tx_locked;
    float values[17]={0};                                   /* 16 路电机 + 1 路 dt */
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
    for (uint8_t i = 0u; i < APP_M3508_NUM; i++) {
        if (tx_locked) {
            M3508_Motor_Stop(&chassis_motor[i]);  /* 只清本地指令，保留反馈和 VOFA */
        } else {
            M3508_angle_set(i, &chassis_motor[i], &chassis_out_pid[i], &chassis_in_pid[i]);
        }
        values[i] = chassis_motor[i].RxData.Output_Current_A;
        values[i+4] = chassis_motor[i].Target_Current / 1000.0f;  /* 限斜率后的电流指令 */
        values[i+8] = chassis_out_pid[i].target_val / M3508_GEAR_RATIO;
        values[i+12] = chassis_motor[i].RxData.Total_Output_Angle_Deg;
    }
    values[16] = g_chassis_dt_s;
    VOFA_Print_Csv(values, 17);
    if (!tx_locked) { (void)M3508_Motor_SendCurrents(chassis_motor, APP_M3508_NUM); }
}

static void guide_angle_set(float target_angle){
    guide_out_pid[0].target_val = target_angle * M2006_GEAR_RATIO;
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

void guide_forwar_down(){
    guide_angle_set(GUIDE_FORWARD_DOWN_ANGLE);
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
