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

void guide_forward(void);
void guide_backward(void);
void guide_reset(void);
void guide_forwar_down(void);
void guide_pid(void);

#ifdef __cplusplus
}
#endif

#endif /* __chassis_RISE_H */
