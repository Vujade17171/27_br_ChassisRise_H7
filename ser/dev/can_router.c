/*****************************************************************************
 * can_router.c —— CAN 帧路由实现
 *
 * BSP 每条总线只有一个接收回调。路由器按总线保存上层传入的句柄数组，
 * 再按帧类型和电调 ID 分发，不引用 app 全局变量。
 *****************************************************************************/
#include "can_router.h"

#define MOTOR_ROUTER_MAX_SEG  4u

typedef struct
{
    M2006_Motor *motors;
    uint8_t      count;
} m2006_router_seg_t;

typedef struct
{
    M3508_Motor *motors;
    uint8_t      count;
} m3508_router_seg_t;

typedef struct
{
    m2006_router_seg_t m2006[MOTOR_ROUTER_MAX_SEG];
    m3508_router_seg_t m3508[MOTOR_ROUTER_MAX_SEG];
    uint8_t m2006_num;
    uint8_t m3508_num;
    uint8_t m2006_ids;   /* bit0~7 对应电调 ID 1~8 */
    uint8_t m3508_ids;

    VESC_Motor *vesc;
    uint8_t     vesc_num;
} can_route_t;

static can_route_t s_route[BSP_CAN_BUS_NUM];

/* Keil Watch：g_motor_rx_frames[0][0..7] 对应 CAN1 的 0x201~0x208。
 * 在路由匹配、DLC 和角度校验之前计数，可与各电机 RxCount 对照。 */
volatile uint32_t g_motor_rx_frames[BSP_CAN_BUS_NUM][8];

static void on_frame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                     const uint8_t *data, uint8_t len)
{
    if (bus >= BSP_CAN_BUS_NUM) { return; }
    if (id_type == BSP_CAN_ID_EXT) {
        VESC_CAN_Router_OnFrame(bus, id, id_type, data, len);
    } else if ((id_type == BSP_CAN_ID_STD) && (id >= 0x201u) && (id <= 0x208u)) {
        /* C610 / C620 的反馈 ID 相同，仅交给本总线绑定了该 ID 的驱动。 */
        uint8_t index = (uint8_t)(id - 0x201u);
        uint8_t bit = (uint8_t)(1u << index);
        g_motor_rx_frames[bus][index]++;
        if ((s_route[bus].m2006_ids & bit) != 0u) {
            M2006_CAN_Router_OnFrame(bus, id, id_type, data, len);
        } else if ((s_route[bus].m3508_ids & bit) != 0u) {
            M3508_CAN_Router_OnFrame(bus, id, id_type, data, len);
        }
    }
}

/* C610 / C620 共用控制帧。两种驱动分开发同一组会把对方的电流清零。
 * 先在局部掩码上检查整段，失败时保留原绑定。 */
static int32_t add_motor_id(uint8_t id, uint8_t *ids, uint8_t other_ids)
{
    uint8_t bit;
    uint8_t group;

    if ((id < 1u) || (id > 8u)) { return SER_ERR_PARAM; }
    bit = (uint8_t)(1u << (id - 1u));
    group = (id <= 4u) ? 0x0Fu : 0xF0u;
    if (((*ids & bit) != 0u) || ((other_ids & group) != 0u)) {
        return SER_ERR_STATE;
    }
    *ids |= bit;
    return SER_OK;
}

uint32_t CAN_Router_GetFrameCount(bsp_can_bus_t bus)
{
    return BSP_CAN_GetRxFrameCount(bus);
}

/* ---------------- M2006 / C610 ---------------- */
int32_t M2006_CAN_Router_Init(bsp_can_bus_t bus)
{
    if (bus >= BSP_CAN_BUS_NUM) { return SER_ERR_PARAM; }
    s_route[bus].m2006_num = 0u;
    s_route[bus].m2006_ids = 0u;
    return BSP_CAN_RegisterRx(bus, on_frame);
}

int32_t CAN_Router_M2006(M2006_Motor *motors, uint8_t count)
{
    bsp_can_bus_t bus;
    can_route_t *route;
    uint8_t ids;
    uint8_t i;

    if ((motors == 0) || (count == 0u) || (count > M2006_MOTOR_ID_MAX)) {
        return SER_ERR_PARAM;
    }
    bus = motors[0].Basic_Parameters.bus;
    if (bus >= BSP_CAN_BUS_NUM) { return SER_ERR_PARAM; }
    route = &s_route[bus];
    if (route->m2006_num >= MOTOR_ROUTER_MAX_SEG) { return SER_ERR_LIMIT; }

    ids = route->m2006_ids;
    for (i = 0u; i < count; i++) {
        int32_t ret;
        if (motors[i].Basic_Parameters.bus != bus) { return SER_ERR_PARAM; }
        ret = add_motor_id(motors[i].Basic_Parameters.ID, &ids, route->m3508_ids);
        if (ret != SER_OK) { return ret; }
    }

    route->m2006[route->m2006_num].motors = motors;
    route->m2006[route->m2006_num].count  = count;
    route->m2006_ids = ids;
    route->m2006_num++;
    return SER_OK;
}

void CAN_Router_M2006_Clear(void)
{
    bsp_can_bus_t bus;
    for (bus = 0u; bus < BSP_CAN_BUS_NUM; bus++) {
        s_route[bus].m2006_num = 0u;
        s_route[bus].m2006_ids = 0u;
    }
}

void M2006_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                              const uint8_t *data, uint8_t len)
{
    uint8_t i;
    if ((bus >= BSP_CAN_BUS_NUM) || (id_type != BSP_CAN_ID_STD) ||
        (data == 0) || (len != 8u)) {
        return;
    }
    for (i = 0u; i < s_route[bus].m2006_num; i++) {
        const m2006_router_seg_t *seg = &s_route[bus].m2006[i];
        if (M2006_Motor_RxDispatch(seg->motors, seg->count, id, data, len) == SER_OK) {
            return;
        }
    }
}

/* ---------------- M3508 / C620 ---------------- */
int32_t M3508_CAN_Router_Init(bsp_can_bus_t bus)
{
    if (bus >= BSP_CAN_BUS_NUM) { return SER_ERR_PARAM; }
    s_route[bus].m3508_num = 0u;
    s_route[bus].m3508_ids = 0u;
    return BSP_CAN_RegisterRx(bus, on_frame);
}

int32_t CAN_Router_M3508(M3508_Motor *motors, uint8_t count)
{
    bsp_can_bus_t bus;
    can_route_t *route;
    uint8_t ids;
    uint8_t i;

    if ((motors == 0) || (count == 0u) || (count > M3508_MOTOR_ID_MAX)) {
        return SER_ERR_PARAM;
    }
    bus = motors[0].Basic_Parameters.bus;
    if (bus >= BSP_CAN_BUS_NUM) { return SER_ERR_PARAM; }
    route = &s_route[bus];
    if (route->m3508_num >= MOTOR_ROUTER_MAX_SEG) { return SER_ERR_LIMIT; }

    ids = route->m3508_ids;
    for (i = 0u; i < count; i++) {
        int32_t ret;
        if (motors[i].Basic_Parameters.bus != bus) { return SER_ERR_PARAM; }
        ret = add_motor_id(motors[i].Basic_Parameters.ID, &ids, route->m2006_ids);
        if (ret != SER_OK) { return ret; }
    }

    route->m3508[route->m3508_num].motors = motors;
    route->m3508[route->m3508_num].count  = count;
    route->m3508_ids = ids;
    route->m3508_num++;
    return SER_OK;
}

void CAN_Router_M3508_Clear(void)
{
    bsp_can_bus_t bus;
    for (bus = 0u; bus < BSP_CAN_BUS_NUM; bus++) {
        s_route[bus].m3508_num = 0u;
        s_route[bus].m3508_ids = 0u;
    }
}

void M3508_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                              const uint8_t *data, uint8_t len)
{
    uint8_t i;
    if ((bus >= BSP_CAN_BUS_NUM) || (id_type != BSP_CAN_ID_STD) ||
        (data == 0) || (len != 8u)) {
        return;
    }
    for (i = 0u; i < s_route[bus].m3508_num; i++) {
        const m3508_router_seg_t *seg = &s_route[bus].m3508[i];
        if (M3508_Motor_RxDispatch(seg->motors, seg->count, id, data, len) == SER_OK) {
            return;
        }
    }
}

/* ---------------- VESC ---------------- */
int32_t VESC_CAN_Router_Init(bsp_can_bus_t bus)
{
    return BSP_CAN_RegisterRx(bus, on_frame);
}

int32_t CAN_Router_VESC(VESC_Motor *motors, uint8_t count)
{
    bsp_can_bus_t bus;
    uint8_t i;

    if ((motors == 0) || (count == 0u)) { return SER_ERR_PARAM; }
    bus = motors[0].Basic_Parameters.bus;
    if (bus >= BSP_CAN_BUS_NUM) { return SER_ERR_PARAM; }
    for (i = 1u; i < count; i++) {
        if (motors[i].Basic_Parameters.bus != bus) { return SER_ERR_PARAM; }
    }
    s_route[bus].vesc = motors;
    s_route[bus].vesc_num = count;
    return SER_OK;
}

void VESC_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                             const uint8_t *data, uint8_t len)
{
    if ((bus >= BSP_CAN_BUS_NUM) || (id_type != BSP_CAN_ID_EXT) ||
        (data == 0) || (len != 8u)) {
        return;
    }
    if (s_route[bus].vesc != 0) {
        (void)VESC_Motor_RxDispatch(s_route[bus].vesc, s_route[bus].vesc_num, id, data, len);
    }
}
