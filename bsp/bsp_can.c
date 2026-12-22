/*****************************************************************************
 * bsp_can.c —— FDCAN 板级驱动实现（过滤器 / 收发原语 / 上行注册分发）
 *
 * 与 CubeMX 的分工：
 *   Core/Src/fdcan.c 负责 MX_FDCAN1_Init()（时钟 / GPIO / 位时序）；
 *   本文件负责过滤器、启动、接收中断与收发原语。
 *****************************************************************************/
#include "bsp_can.h"

#include "fdcan.h"   /* hfdcan1、FDCAN_* HAL 定义 */
#include <stddef.h>

/* 总线编号 -> HAL 句柄（HAL 类型只在本文件内出现） */
static FDCAN_HandleTypeDef *const g_bus[BSP_CAN_BUS_NUM] = { &hfdcan1, &hfdcan2 };

/* 上行接收者（由中断读取） */
static volatile BSP_CAN_RxHandler g_rx_handler[BSP_CAN_BUS_NUM];

/* 故障锁独立于诊断快照。重新初始化外设或电机都不能解除。 */
static volatile uint8_t g_tx_locked[BSP_CAN_BUS_NUM];

/* 统计与调试观测 */
static volatile uint32_t g_rx_frames[BSP_CAN_BUS_NUM];
static volatile uint32_t g_last_id[BSP_CAN_BUS_NUM];
static volatile uint8_t  g_last_data[BSP_CAN_BUS_NUM][8];

/* Keil Watch：下标 0 对应 CAN1。中断记录故障现场，任务低频刷新当前状态。 */
typedef struct {
    uint32_t samples;
    uint32_t rx_callbacks;
    uint32_t rx_frames;
    uint32_t last_id;
    uint32_t fifo_pending;
    uint32_t fifo_lost;      /* 丢帧事件数，不代表丢失的帧数 */
    uint32_t read_errors;
    uint32_t hal_error;
    uint32_t fault_psr;      /* 首次 Bus-Off 时的寄存器，恢复后保留 */
    uint32_t fault_ecr;
    uint32_t recovery_requests;
    uint32_t recovery_errors;
    uint8_t  fault_lec;      /* 警告、被动或 Bus-Off 时捕获到的最近有效错误码 */
    uint8_t  tx_locked;
    uint8_t  in_init;
    uint8_t  rx_irq_enabled; /* 外设的 FIFO0 新消息使能和对应中断线使能 */
    uint8_t  bus_off;
    uint8_t  lec;            /* 本次采样的协议错误码，3 = ACK 错误，7 = 无变化 */
    uint8_t  tec;
    uint8_t  rec;
} bsp_can_diag_t;

/* 保留全局调试符号，停在其他源文件时也能直接展开 g_can_diag[0]。 */
volatile bsp_can_diag_t g_can_diag[BSP_CAN_BUS_NUM];

static int32_t bus_ok(bsp_can_bus_t bus)
{
    return (bus < (bsp_can_bus_t)BSP_CAN_BUS_NUM) ? SER_OK : SER_ERR_PARAM;
}

/* ---------------------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------------------- */
int32_t BSP_CAN_Init(bsp_can_bus_t bus)
{
    FDCAN_FilterTypeDef f = {0};
    FDCAN_HandleTypeDef *h;
    uint32_t notifications = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    h = g_bus[bus];

    /* 标准帧全收，具体 ID 由上层路由匹配 */
    f.IdType       = FDCAN_STANDARD_ID;
    f.FilterIndex  = 0u;
    f.FilterType   = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1    = 0x00000000u;   /* 掩码为 0 时不影响匹配结果 */
    f.FilterID2    = 0x00000000u;   /* 掩码全 0：全部接收 */
    if (HAL_FDCAN_ConfigFilter(h, &f) != HAL_OK) { return SER_ERR_BUS; }

    /* 扩展帧全收（需 ExtFiltersNbr >= 1） */
    f.IdType       = FDCAN_EXTENDED_ID;
    f.FilterIndex  = 0u;
    if (HAL_FDCAN_ConfigFilter(h, &f) != HAL_OK) { return SER_ERR_BUS; }

    /* 拒绝未匹配的帧和远程帧。 */
    if (HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        return SER_ERR_BUS;
    }

    if (bus == BSP_CAN_BUS_1) {
        notifications |= FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_BUS_OFF;
    }
    if (HAL_FDCAN_Start(h) != HAL_OK) { return SER_ERR_BUS; }
    if (HAL_FDCAN_ActivateNotification(h, notifications, 0u) != HAL_OK) { return SER_ERR_BUS; }
    return SER_OK;
}

/* ---------------------------------------------------------------------------
 * 上行：注册 / 注销
 * ------------------------------------------------------------------------- */
int32_t BSP_CAN_RegisterRx(bsp_can_bus_t bus, BSP_CAN_RxHandler handler)
{
    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    if (handler == 0) { return SER_ERR_PARAM; }
    g_rx_handler[bus] = handler;
    return SER_OK;
}

int32_t BSP_CAN_UnregisterRx(bsp_can_bus_t bus)
{
    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    g_rx_handler[bus] = 0;
    return SER_OK;
}

/* ---------------------------------------------------------------------------
 * 下行：发送
 * ------------------------------------------------------------------------- */
static int32_t can_send(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                        const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef tx = {0};
    FDCAN_HandleTypeDef *h;
    uint8_t buf[8];
    uint8_t i;
    uint8_t is_ext;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    if ((data == 0) || (len > 8u)) { return SER_ERR_PARAM; }
    if (BSP_CAN_IsTxLocked(bus)) { return SER_ERR_BUS; }

    h      = g_bus[bus];
    is_ext = (id_type == (uint32_t)BSP_CAN_ID_EXT) ? 1u : 0u;

    for (i = 0u; i < 8u; i++) { buf[i] = (i < len) ? data[i] : 0u; }

    tx.Identifier          = is_ext ? (id & 0x1FFFFFFFu) : (id & 0x7FFu);
    tx.IdType              = is_ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = (uint32_t)len;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;   /* 经典 CAN，非 FD */

    if (HAL_FDCAN_AddMessageToTxFifoQ(h, &tx, buf) != HAL_OK) { return SER_ERR_BUS; }
    return SER_OK;
}

int32_t vesc_can_send(bsp_can_bus_t bus, uint32_t id, 
                        const uint8_t *data, uint8_t len){

    FDCAN_HandleTypeDef *h;
    FDCAN_TxHeaderTypeDef tx_header = {0};
    if (BSP_CAN_IsTxLocked(bus)) { return SER_ERR_BUS; }
    // 注意：FDCAN 的发送确认通常不需要单独的 box 变量，或者需要 FDCAN_TxEventFifoTypeDef
    h = g_bus[bus];
    // VESC 使用扩展帧
    tx_header.Identifier = id;
    tx_header.IdType = FDCAN_EXTENDED_ID; // 对应原来的 CAN_ID_EXT
    tx_header.TxFrameType = FDCAN_DATA_FRAME; // 对应原来的 CAN_RTR_DATA
    tx_header.DataLength = (uint8_t)len; // 对应原来的 DLC = 8
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;   // 经典 CAN 模式
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;
    if (HAL_FDCAN_AddMessageToTxFifoQ(h, &tx_header, data) != HAL_OK) { return SER_ERR_BUS; }
    return SER_OK;
}


int32_t BSP_CAN_SendStd(bsp_can_bus_t bus, uint32_t std_id,
                        const uint8_t *data, uint8_t len)
{
    return can_send(bus, std_id, (uint32_t)BSP_CAN_ID_STD, data, len);
}

int32_t BSP_CAN_SendExt(bsp_can_bus_t bus, uint32_t ext_id,
                        const uint8_t *data, uint8_t len)
{
    return can_send(bus, ext_id, (uint32_t)BSP_CAN_ID_EXT, data, len);
}

/* ---------------------------------------------------------------------------
 * 统计 / 观测
 * ------------------------------------------------------------------------- */
uint32_t BSP_CAN_GetRxFrameCount(bsp_can_bus_t bus)
{
    if (bus_ok(bus) != SER_OK) { return 0u; }
    return g_rx_frames[bus];
}

void BSP_CAN_UpdateDiagnostics(bsp_can_bus_t bus)
{
    FDCAN_HandleTypeDef *h;
    uint32_t psr, ecr, line;

    if (bus_ok(bus) != SER_OK) { return; }
    h = g_bus[bus];
    if (h->Instance == NULL) { return; }

    /* 读取 PSR 后 LEC 变为 7，读取 ECR 后 CEL 清零，每次只读一次。 */
    psr = h->Instance->PSR;
    ecr = h->Instance->ECR;
    line = ((h->Instance->ILS & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0u)
         ? FDCAN_INTERRUPT_LINE1 : FDCAN_INTERRUPT_LINE0;
    g_can_diag[bus].in_init = (h->Instance->CCCR & FDCAN_CCCR_INIT) != 0u;
    g_can_diag[bus].rx_irq_enabled = ((h->Instance->IE & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0u)
                                  && ((h->Instance->ILE & line) != 0u);
    g_can_diag[bus].bus_off = (psr & FDCAN_PSR_BO) != 0u;
    g_can_diag[bus].tx_locked = g_tx_locked[bus];
    g_can_diag[bus].lec = (uint8_t)(psr & FDCAN_PSR_LEC);
    g_can_diag[bus].tec = (uint8_t)(ecr & FDCAN_ECR_TEC);
    g_can_diag[bus].rec = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
    g_can_diag[bus].hal_error = h->ErrorCode;
    g_can_diag[bus].fifo_pending = HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0);
    g_can_diag[bus].rx_frames = g_rx_frames[bus];
    g_can_diag[bus].last_id = g_last_id[bus];
    g_can_diag[bus].samples++;
}

void BSP_CAN_GetLastRx(bsp_can_bus_t bus, uint32_t *id, uint8_t *data8)
{
    uint8_t i;

    if (bus_ok(bus) != SER_OK) { return; }
    if (id != 0) { *id = g_last_id[bus]; }
    if (data8 != 0) {
        for (i = 0u; i < 8u; i++) { data8[i] = g_last_data[bus][i]; }
    }
}

/* ---------------------------------------------------------------------------
 * Bus-Off：中断锁存故障，任务中恢复接收。CAN2 保持原有策略。
 * ------------------------------------------------------------------------- */
uint8_t BSP_CAN_IsBusOff(bsp_can_bus_t bus)
{
    if (bus_ok(bus) != SER_OK) { return 0u; }
    return ((g_bus[bus]->Instance->PSR & FDCAN_PSR_BO) != 0u) ? 1u : 0u;
}

static void record_fault(bsp_can_bus_t bus, uint32_t psr, uint32_t ecr)
{
    uint32_t lec = psr & FDCAN_PSR_LEC;
    if (g_tx_locked[bus]) { return; }
    if ((lec != FDCAN_PROTOCOL_ERROR_NONE) && (lec != FDCAN_PROTOCOL_ERROR_NO_CHANGE)) {
        g_can_diag[bus].fault_lec = (uint8_t)lec;
    }
    if ((psr & FDCAN_PSR_BO) != 0u) {
        g_tx_locked[bus] = 1u;
        g_can_diag[bus].fault_psr = psr;
        g_can_diag[bus].fault_ecr = ecr;
    }
}

uint8_t BSP_CAN_IsTxLocked(bsp_can_bus_t bus)
{
    FDCAN_HandleTypeDef *h;
    if (bus_ok(bus) != SER_OK) { return 1u; }
    h = g_bus[bus];
    /* 导向 PID 可能先于周期检查执行。中断尚未处理时也要拦住第一帧。
     * 正常通信期间不读 PSR，避免清掉中断需要保存的 LEC。 */
    if ((bus == BSP_CAN_BUS_1) && !g_tx_locked[bus] && (h->Instance != NULL) &&
        ((h->Instance->CCCR & FDCAN_CCCR_INIT) != 0u)) {
        record_fault(bus, h->Instance->PSR, h->Instance->ECR);
    }
    return g_tx_locked[bus];
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((hfdcan != g_bus[BSP_CAN_BUS_1]) ||
        ((ErrorStatusITs & (FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_BUS_OFF)) == 0u)) {
        return;
    }
    record_fault(BSP_CAN_BUS_1, hfdcan->Instance->PSR, hfdcan->Instance->ECR);
}

int32_t BSP_CAN_RecoverIfBusOff(bsp_can_bus_t bus)
{
    FDCAN_HandleTypeDef *h;
    uint32_t psr;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    h = g_bus[bus];
    if (h->Instance == NULL) { return SER_ERR_STATE; }
    /* INIT 已清但 BO 仍为 1 时，硬件正在等待总线空闲，不打断恢复。 */
    if ((h->Instance->CCCR & FDCAN_CCCR_INIT) == 0u) { return SER_OK; }
    psr = h->Instance->PSR;
    if ((psr & FDCAN_PSR_BO) == 0u) { return SER_OK; }
    record_fault(bus, psr, h->Instance->ECR);  /* 状态中断遗漏时仍要先锁发送 */

    /* 本工程的 HAL_Stop 置 CCE，复位 TXBRP 和 FIFO 状态。
     * 确认没有待发请求后才能清 INIT，防止旧电流帧在重新入网后发出。 */
    if ((HAL_FDCAN_Stop(h) != HAL_OK) || (h->Instance->TXBRP != 0u) ||
        (HAL_FDCAN_Start(h) != HAL_OK)) {
        g_can_diag[bus].recovery_errors++;
        return SER_ERR_BUS;
    }
    g_can_diag[bus].recovery_requests++;
    return SER_OK;
}

/* ---------------------------------------------------------------------------
 * HAL 接收回调（中断上下文）：取帧 -> 统计 -> 交给已注册的接收者
 * 保持轻量：只做取帧与分发，不打印、不延时、不调用 OS API。
 * ------------------------------------------------------------------------- */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx = {0};
    BSP_CAN_RxHandler handler;
    /* HAL 在返回 DLC 前按 DLC 表复制数据，预留其最大拷贝长度。 */
    uint8_t data[64];
    uint32_t pending;
    uint32_t id_type;
    uint8_t len;
    uint8_t i;
    uint8_t bus;

    if ((RxFifo0ITs & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)) == 0u) {
        return;
    }

    /* 反查总线编号：bsp 内部事务，不暴露给上层 */
    for (bus = 0u; bus < (uint8_t)BSP_CAN_BUS_NUM; bus++) {
        if (g_bus[bus] == hfdcan) { break; }
    }
    if (bus >= (uint8_t)BSP_CAN_BUS_NUM) { return; }

    g_can_diag[bus].rx_callbacks++;
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0u) {
        g_can_diag[bus].fifo_lost++;
    }

    /* RF0N 是标志位，多帧可以共用一次中断。只处理入口时已排队的帧，
     * 避免总线持续繁忙时一直停留在 ISR。新到的帧会再次置位 RF0N。 */
    pending = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
    while (pending != 0u) {
        pending--;
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            g_can_diag[bus].read_errors++;
            break;
        }
        if ((rx.RxFrameType != FDCAN_DATA_FRAME) || (rx.DataLength > FDCAN_DLC_BYTES_8)) {
            continue;
        }
        len = (uint8_t)rx.DataLength;
        g_rx_frames[bus]++;
        g_last_id[bus] = rx.Identifier;
        for (i = 0u; i < 8u; i++) {
            g_last_data[bus][i] = (i < len) ? data[i] : 0u;
        }

        handler = g_rx_handler[bus];
        if (handler != 0) {
            id_type = (rx.IdType == FDCAN_EXTENDED_ID) ? BSP_CAN_ID_EXT : BSP_CAN_ID_STD;
            handler(bus, rx.Identifier, id_type, data, len);
        }
    }
}

