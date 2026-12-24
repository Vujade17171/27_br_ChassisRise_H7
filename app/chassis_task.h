#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void chassis_task(void *argument);

/* 单次请求，true 表示已受理。遥控在线且上电、反馈有效、空闲时方可启动。
 * 左挡 2 下右挡 1→2 也可请求 STEP_RC_ACTION。取消由底盘任务执行，不在调用处发送 CAN。 */
bool Chassis_StartForwardUp(void);
bool Chassis_StartBackwardUp(void);
bool Chassis_StartForwardDown(void);
bool Chassis_StartBackwardDown(void);
void Chassis_CancelStep(void);
void Chassis_CancelUp(void);

#ifdef __cplusplus
}
#endif
#endif /* __CHASSIS_TASK_H */
