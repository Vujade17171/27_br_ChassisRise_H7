/*****************************************************************************
 * M3508_motor.c —— RoboMaster M3508 P19 + C620 电调协议实现（ser/dev）
 * 下行统一走 BSP_CAN_SendStd，上行由 can_router 传入标准帧。
 *****************************************************************************/
#include "M3508_motor.h"

static int16_t clamp_current_mA(int32_t current_mA)
{
    if (current_mA > M3508_CURRENT_MAX) { return M3508_CURRENT_MAX; }
    if (current_mA < M3508_CURRENT_MIN) { return M3508_CURRENT_MIN; }
    return (int16_t)current_mA;
}

/* mA 与 C620 原始值双向换算，正负电流都四舍五入到最近的整数。 */
static int32_t scale_current(int32_t value, int32_t from_max, int32_t to_max)
{
    int32_t half = from_max / 2;

    return (value * to_max + ((value < 0) ? -half : half)) / from_max;
}

static uint16_t get_u16_be(const uint8_t *src)
{
    return (uint16_t)(((uint16_t)src[0] << 8) | src[1]);
}

/* ---------------- 初始化 / 控制入口 ---------------- */
int32_t M3508_Motor_Struct_Init(M3508_Motor *motor, bsp_can_bus_t bus, uint8_t id)
{
    M3508_RxData zero = {0};

    if ((motor == 0) || (bus >= BSP_CAN_BUS_NUM) ||
        (id < M3508_MOTOR_ID_MIN) || (id > M3508_MOTOR_ID_MAX)) {
        return SER_ERR_PARAM;
    }

    motor->Basic_Parameters.bus = bus;
    motor->Basic_Parameters.ID  = id;
    motor->RxData = zero;
    motor->Target_Current = 0;
    motor->Last_Angle_Raw = 0xFFFFu;
    motor->Total_Rotor_Counts = 0;
    motor->SetCurrent = M3508_Motor_SetCurrent;
    motor->Stop       = M3508_Motor_Stop;
    return SER_OK;
}

void M3508_Motor_SetCurrent(M3508_Motor *motor, int32_t current_mA)
{
    if (motor == 0) { return; }
    motor->Target_Current = clamp_current_mA(current_mA);
}

void M3508_Motor_Stop(M3508_Motor *motor)
{
    M3508_Motor_SetCurrent(motor, 0);
}

/* ---------------- 下行：按总线和 ID 组打包 ---------------- */
int32_t M3508_Motor_SendCurrents(M3508_Motor *motors, uint8_t count)
{
    uint8_t frames[BSP_CAN_BUS_NUM][2][8] = {0};
    uint8_t used[BSP_CAN_BUS_NUM] = {0};
    bsp_can_bus_t bus;
    uint8_t i;
    int32_t ret = SER_OK;

    if ((motors == 0) || (count == 0u) || (count > M3508_MOTOR_ID_MAX)) {
        return SER_ERR_PARAM;
    }

    /* 全部校验并组帧后才开始发送，同一总线的同一 ID 只能出现一次。 */
    for (i = 0u; i < count; i++) {
        uint8_t id = motors[i].Basic_Parameters.ID;
        uint8_t index;
        uint8_t *dst;
        uint16_t raw;

        bus = motors[i].Basic_Parameters.bus;
        if ((bus >= BSP_CAN_BUS_NUM) ||
            (id < M3508_MOTOR_ID_MIN) || (id > M3508_MOTOR_ID_MAX)) {
            return SER_ERR_PARAM;
        }
        index = (uint8_t)(id - 1u);
        if ((used[bus] & (1u << index)) != 0u) { return SER_ERR_PARAM; }
        used[bus] |= (uint8_t)(1u << index);

        dst = &frames[bus][index / 4u][(index % 4u) * 2u];
        raw = (uint16_t)scale_current(clamp_current_mA(motors[i].Target_Current),
                                      M3508_CURRENT_MAX, M3508_CURRENT_RAW_MAX);
        dst[0] = (uint8_t)(raw >> 8);
        dst[1] = (uint8_t)raw;
    }

    for (bus = 0u; bus < BSP_CAN_BUS_NUM; bus++) {
        if ((used[bus] & 0x0Fu) != 0u) {
            int32_t r = BSP_CAN_SendStd(bus, M3508_CTRL_ID_1_4, frames[bus][0], 8u);
            if ((r != SER_OK) && (ret == SER_OK)) { ret = r; }
        }
        if ((used[bus] & 0xF0u) != 0u) {
            int32_t r = BSP_CAN_SendStd(bus, M3508_CTRL_ID_5_8, frames[bus][1], 8u);
            if ((r != SER_OK) && (ret == SER_OK)) { ret = r; }
        }
    }
    return ret;
}

/* ---------------- 上行：解析 C620 标准反馈帧 ---------------- */
int32_t M3508_Motor_OnCanRx(M3508_Motor *motor, uint32_t std_id,
                            const uint8_t *data, uint8_t len)
{
    M3508_RxData *rx;
    uint16_t angle;
    int32_t delta;

    if ((motor == 0) || (data == 0) || (len != 8u)) { return SER_ERR_PARAM; }
    if ((std_id < M3508_FB_ID_BASE + M3508_MOTOR_ID_MIN) ||
        (std_id > M3508_FB_ID_BASE + M3508_MOTOR_ID_MAX) ||
        (std_id != M3508_FB_ID_BASE + motor->Basic_Parameters.ID)) {
        return SER_ERR_NOENT;
    }

    angle = get_u16_be(data);
    if (angle > M3508_ANGLE_MAX) { return SER_ERR_PARAM; }

    rx = &motor->RxData;
    rx->Angle_Raw = angle;
    rx->Speed_Rpm = (int16_t)get_u16_be(data + 2);
    rx->Current_Raw = (int16_t)get_u16_be(data + 4);
    rx->Temperature_C = data[6];
    rx->Angle_Deg = (float)angle * (360.0f / M3508_ANGLE_RES);
    rx->Output_Speed_Rpm = (float)rx->Speed_Rpm / M3508_GEAR_RATIO;

    /* 保留反馈原始值，按与控制指令相同的量程折算。 */
    rx->Current_mA = scale_current(rx->Current_Raw, M3508_CURRENT_RAW_MAX, M3508_CURRENT_MAX);
    rx->Output_Current_A = (float)rx->Current_Raw *
                           (M3508_CURRENT_MAX / (1000.0f * M3508_CURRENT_RAW_MAX));

    /* 首帧作为相对零点。相邻反馈之间转子位移须小于半圈。 */
    if (motor->Last_Angle_Raw <= M3508_ANGLE_MAX) {
        delta = (int32_t)angle - motor->Last_Angle_Raw;
        if (delta > M3508_ANGLE_RES / 2) {
            delta -= M3508_ANGLE_RES;
        } else if (delta < -M3508_ANGLE_RES / 2) {
            delta += M3508_ANGLE_RES;
        }
        motor->Total_Rotor_Counts += delta;
    }
    motor->Last_Angle_Raw = angle;
    rx->Total_Rotor_Angle_Deg = (float)motor->Total_Rotor_Counts * (360.0f / M3508_ANGLE_RES);
    rx->Total_Output_Angle_Deg = rx->Total_Rotor_Angle_Deg / M3508_GEAR_RATIO;
    rx->RxCount++;
    return SER_OK;
}

int32_t M3508_Motor_RxDispatch(M3508_Motor *motors, uint8_t count,
                               uint32_t std_id, const uint8_t *data, uint8_t len)
{
    uint8_t i;

    if ((motors == 0) || (count == 0u) || (count > M3508_MOTOR_ID_MAX) ||
        (data == 0) || (len != 8u)) {
        return SER_ERR_PARAM;
    }
    for (i = 0u; i < count; i++) {
        if (std_id == M3508_FB_ID_BASE + motors[i].Basic_Parameters.ID) {
            return M3508_Motor_OnCanRx(&motors[i], std_id, data, len);
        }
    }
    return SER_ERR_NOENT;
}
