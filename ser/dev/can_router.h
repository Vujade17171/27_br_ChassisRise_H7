/*****************************************************************************
 * can_router.h —— CAN 帧路由（ser/dev）
 *
 * 分层位置：ser/dev —— 把 bsp 的中断上行"翻译"成具体设备的分发。
 *   允许依赖：bsp（注册接收者）、ser/dev 的各驱动、common
 *   禁止依赖：任何 app 全局变量
 *
 * 每条总线共用一个 BSP 接收回调，标准帧交给 M2006 / M3508，扩展帧交给 VESC。
 * 先初始化句柄和路由并绑定，再调用 BSP_CAN_Init 开启接收，避免漏掉首帧。
 * 同一总线的 1~4、5~8 两组控制帧各自只能由一种电机驱动发送。
 *****************************************************************************/
#ifndef __CAN_ROUTER_H
#define __CAN_ROUTER_H

#include <stdint.h>
#include "bsp_can.h"
#include "M2006_motor.h"
#include "M3508_motor.h"
#include "vesc_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* M2006 / M3508 各自的 Init 只重置本总线绑定，Clear 清空本型号所有总线绑定。
 * 每个型号每条总线最多绑定 4 段。参数非法返回 SER_ERR_PARAM，段数超限返回
 * SER_ERR_LIMIT，重复 ID 或与另一型号共用控制帧返回 SER_ERR_STATE。
 * 上层应检查绑定结果，绑定失败时不要发送该组电流。 */
int32_t M2006_CAN_Router_Init(bsp_can_bus_t bus);
int32_t CAN_Router_M2006(M2006_Motor *motors, uint8_t count);
void CAN_Router_M2006_Clear(void);

int32_t M3508_CAN_Router_Init(bsp_can_bus_t bus);
int32_t CAN_Router_M3508(M3508_Motor *motors, uint8_t count);
void CAN_Router_M3508_Clear(void);

int32_t VESC_CAN_Router_Init(bsp_can_bus_t bus);
int32_t CAN_Router_VESC(VESC_Motor *motors, uint8_t count);

/* BSP 接收帧总数，包含未匹配到电机的帧。 */
uint32_t CAN_Router_GetFrameCount(bsp_can_bus_t bus);

void M2006_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                              const uint8_t *data, uint8_t len);
void M3508_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                              const uint8_t *data, uint8_t len);
void VESC_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                             const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_ROUTER_H */
