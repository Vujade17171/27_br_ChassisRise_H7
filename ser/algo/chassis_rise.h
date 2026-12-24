#ifndef __chassis_RISE_H
#define __chassis_RISE_H

#include <stdint.h>
#include "M2006_motor.h"
#include "M3508_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* CAN1 上的升降与导向电机，任务层通过同一份声明读取反馈。 */
#define APP_M3508_NUM  4u
extern M3508_Motor chassis_motor[APP_M3508_NUM];  /* ID 1~4 */
extern M2006_Motor guide_motor[1];                /* ID 5 */

void chassis_rise_init(void);

void chassis_up_all(void);
void chassis_up_1_2(void);
void chassis_up_3_4(void);

void chassis_down_all(void);
void chassis_down_1_2(void);
void chassis_down_3_4(void);

void chassis_reset_all(void);
void chassis_pid(void);

/* 自动上下台阶专用。上台分组收腿，下台分组伸腿后同步收回。 */
typedef enum { LIFT_PAIR_12 = 0, LIFT_PAIR_34 = 1 } LiftPair;
void chassis_step_raise(void);
void chassis_step_retract(LiftPair pair, uint8_t trailing);
void chassis_step_extend(LiftPair pair);
void chassis_step_lower(void);
void guide_step_down(int sign);
void chassis_step_hold(void);

void guide_forward(void);
void guide_backward(void);
void guide_reset(void);
void guide_forwar_down(void);
void guide_pid(void);

#ifdef __cplusplus
}
#endif

#endif /* __chassis_RISE_H */
