/*****************************************************************************
 * M3508_motor.h —— RoboMaster M3508 P19 电机 + C620 电调驱动（ser/dev）
 *
 * 与 M2006 一样，上层用 mA 设置目标电流，每个控制周期末统一发送。
 * 本模块只依赖 bsp_can 和 common，反馈由 can_router 按总线分发。
 *
 * C620 标准数据帧，DLC = 8，多字节字段高字节在前。
 *   控制：0x200 控制 ID 1~4，0x1FF 控制 ID 5~8，每路占两个字节。
 *         ±20000 mA 对应协议值 ±16384，不能直接把 mA 写进报文。
 *   反馈：0x200 + ID，依次为转子角度、转速、转矩电流、温度和保留字节。
 *****************************************************************************/
#ifndef __M3508_MOTOR_H
#define __M3508_MOTOR_H

#include <stdint.h>
#include "return_typedef.h"
#include "bsp_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- C620 协议常量 ---------------- */
#define M3508_MOTOR_ID_MIN      1u
#define M3508_MOTOR_ID_MAX      8u
#define M3508_CTRL_ID_1_4       0x200u
#define M3508_CTRL_ID_5_8       0x1FFu
#define M3508_FB_ID_BASE        0x200u

#define M3508_CURRENT_MAX       20000   /* mA */
#define M3508_CURRENT_MIN       (-M3508_CURRENT_MAX)
#define M3508_CURRENT_RAW_MAX   16384   /* C620 指令满量程 */
#define M3508_ANGLE_RES         8192    /* 每转计数 */
#define M3508_ANGLE_MAX         (M3508_ANGLE_RES - 1)
#define M3508_GEAR_RATIO        (3591.0f / 187.0f)  /* M3508 P19 */

/* ---------------- 反馈数据（由中断回调写入） ---------------- */
typedef struct
{
    uint16_t Angle_Raw;              /* 转子单圈角度，0~8191 */
    int16_t  Speed_Rpm;              /* 转子转速，rpm */
    int16_t  Current_Raw;            /* 转矩电流原始值 */
    uint8_t  Temperature_C;          /* 电机温度，℃ */
    int32_t  Current_mA;             /* 按指令量程折算的转矩电流，mA */

    float    Angle_Deg;              /* 转子单圈角度，° */
    float    Output_Speed_Rpm;       /* 减速后输出轴转速，rpm */
    float    Output_Current_A;       /* 转矩电流，A */
    float    Total_Rotor_Angle_Deg;  /* 相对首帧的转子累计角度，° */
    float    Total_Output_Angle_Deg; /* 相对首帧的输出轴累计角度，° */
    uint32_t RxCount;
} M3508_RxData;

typedef struct
{
    bsp_can_bus_t bus;
    uint8_t       ID;                /* 电调 ID，1~8 */
} M3508_Basic_Parameters;

typedef struct M3508_Motor
{
    M3508_RxData           RxData;
    M3508_Basic_Parameters Basic_Parameters;
    int16_t Target_Current;          /* 限幅后的目标电流，mA */

    void (*SetCurrent)(struct M3508_Motor *motor, int32_t current_mA);
    void (*Stop)(struct M3508_Motor *motor);

    uint16_t Last_Angle_Raw;         /* 0xFFFF 表示尚未收到反馈 */
    int64_t  Total_Rotor_Counts;     /* 整数累计，避免长时间运行时浮点累加误差 */
} M3508_Motor;

/* 绑定总线、ID 和控制入口，清空目标和反馈。 */
int32_t M3508_Motor_Struct_Init(M3508_Motor *motor, bsp_can_bus_t bus, uint8_t id);

/* 只更新目标值，不发 CAN。Stop 将目标设为 0，下一次统一发送时生效。 */
void M3508_Motor_SetCurrent(M3508_Motor *motor, int32_t current_mA);
void M3508_Motor_Stop(M3508_Motor *motor);

/* 按总线和控制帧分组，组内未列出的 ID 填 0，未涉及的组不发送。
 * 同一总线同一控制帧的所有电机必须一起发送，不能与 M2006 分开发同一帧。
 * 发送前检查所有参数和重复 ID，发送中出错返回首个错误码。 */
int32_t M3508_Motor_SendCurrents(M3508_Motor *motors, uint8_t count);

/* 同一总线的句柄数组按 ID 分发；单电机解析入口也可独立使用。 */
int32_t M3508_Motor_RxDispatch(M3508_Motor *motors, uint8_t count,
                               uint32_t std_id, const uint8_t *data, uint8_t len);
int32_t M3508_Motor_OnCanRx(M3508_Motor *motor, uint32_t std_id,
                            const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* __M3508_MOTOR_H */
