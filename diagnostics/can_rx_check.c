/* Standalone Keil target. Replaces the chassis task, never linked into the vehicle.
 * The only test transmission is in internal loopback with MON and LBCK verified.
 * On the wires both ports use restricted operation (ACK, no data frames).
 * Watch can_check. Masks use bit 0 for 0x201, ... bit 7 for 0x208. */
#include "bsp_can.h"
#include "fdcan.h"
#include "cmsis_os2.h"
#include <string.h>

typedef struct {
    uint32_t error_step;
    uint32_t loop_ok;
    uint32_t loop_fifo;
    uint32_t windows;
    uint32_t pd0_edges;
    uint32_t pd0_level;
    uint32_t pb12_edges;
    uint32_t pb12_level;
    uint32_t rx60;
    uint32_t rx80;
    uint32_t rx_can2;
    uint32_t ids60;
    uint32_t ids80;
    uint32_t ids_can2;
    uint32_t last_id1;
    uint32_t last_id2;
    uint32_t last_lec60;
    uint32_t last_lec80;
    uint32_t fifo_peak;
    uint32_t motor_rx[8];
} can_rx_check_t;

volatile can_rx_check_t can_check;
static volatile uint32_t sample_point;  /* 0 during self-test */
static const uint8_t pattern[8] = {0x55, 0xAA, 1, 2, 3, 4, 5, 6};

static void observe(bsp_can_bus_t bus, uint32_t id, uint32_t type,
                    const uint8_t *data, uint8_t len)
{
    uint32_t mask = 0u;
    if (type == BSP_CAN_ID_STD && len == 8u && id >= 0x201u && id <= 0x208u) {
        mask = 1u << (id - 0x201u);
    }
    if (bus == BSP_CAN_BUS_2) {
        can_check.rx_can2++;
        can_check.ids_can2 |= mask;
        can_check.last_id2 = id;
    } else if (sample_point == 0u) {
        if (type == BSP_CAN_ID_STD && id == 0x5A5u && len == sizeof(pattern) &&
            memcmp(data, pattern, sizeof(pattern)) == 0) {
            can_check.loop_ok = 1u;
        }
    } else {
        can_check.last_id1 = id;
        if (mask != 0u) { can_check.motor_rx[id - 0x201u]++; }
        if (sample_point == 60u) {
            can_check.rx60++;
            can_check.ids60 |= mask;
        } else {
            can_check.rx80++;
            can_check.ids80 |= mask;
        }
    }
}

static int start_port(FDCAN_HandleTypeDef *h, bsp_can_bus_t bus, uint32_t mode)
{
    h->Init.Mode = mode;
    if (HAL_FDCAN_Init(h) != HAL_OK) { return 0; }
    if (BSP_CAN_RegisterRx(bus, observe) != SER_OK || BSP_CAN_Init(bus) != SER_OK) {
        return 0;
    }
    if (mode == FDCAN_MODE_INTERNAL_LOOPBACK) {
        uint32_t test_bits = FDCAN_CCCR_MON | FDCAN_CCCR_TEST;
        return (h->Instance->CCCR & test_bits) == test_bits &&
               (h->Instance->TEST & FDCAN_TEST_LBCK) != 0u;
    }
    return (h->Instance->CCCR & (FDCAN_CCCR_ASM | FDCAN_CCCR_MON | FDCAN_CCCR_TEST))
           == FDCAN_CCCR_ASM;
}

static int stop_can1(void)
{
    if (HAL_FDCAN_DeactivateNotification(&hfdcan1, hfdcan1.Instance->IE) != HAL_OK ||
        HAL_FDCAN_Stop(&hfdcan1) != HAL_OK || hfdcan1.Instance->TXBRP != 0u) {
        return 0;
    }
    return 1;
}

/* Sample input levels without changing GPIO mode or masking interrupts.
 * These are observed transitions, not a measurement of the bit rate. */
static void observe_pins(void)
{
    uint32_t a = GPIOD->IDR & GPIO_PIN_0;
    uint32_t b = GPIOB->IDR & GPIO_PIN_12;
    uint32_t i;
    for (i = 0; i < 2048u; i++) {
        uint32_t next_a = GPIOD->IDR & GPIO_PIN_0;
        uint32_t next_b = GPIOB->IDR & GPIO_PIN_12;
        if (a != next_a) { can_check.pd0_edges++; }
        if (b != next_b) { can_check.pb12_edges++; }
        a = next_a;
        b = next_b;
    }
    can_check.pd0_level = a != 0u;
    can_check.pb12_level = b != 0u;
}

static uint32_t run_check(void)
{
    uint32_t i;
    if (!start_port(&hfdcan1, BSP_CAN_BUS_1, FDCAN_MODE_INTERNAL_LOOPBACK)) { return 1u; }
    if (BSP_CAN_SendStd(BSP_CAN_BUS_1, 0x5A5u, pattern, sizeof(pattern)) != SER_OK) { return 2u; }
    osDelay(30u);
    can_check.loop_fifo = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0);
    if (!stop_can1()) { return 3u; }
    if (!start_port(&hfdcan2, BSP_CAN_BUS_2, FDCAN_MODE_RESTRICTED_OPERATION)) { return 4u; }

    for (;;) {
        /* Both timings use 25 kernel clocks per bit (1 Mbit/s at 25 MHz).
         * Alternate equal windows to allow for late ESC power-up. */
        sample_point = (can_check.windows & 1u) ? 80u : 60u;
        hfdcan1.Init.NominalPrescaler = sample_point == 60u ? 5u : 1u;
        hfdcan1.Init.NominalTimeSeg1 = sample_point == 60u ? 2u : 19u;
        hfdcan1.Init.NominalTimeSeg2 = sample_point == 60u ? 2u : 5u;
        hfdcan1.Init.NominalSyncJumpWidth = sample_point == 60u ? 1u : 5u;
        if (!start_port(&hfdcan1, BSP_CAN_BUS_1, FDCAN_MODE_RESTRICTED_OPERATION)) { return 5u; }
        for (i = 0; i < 100u; i++) {
            uint32_t pending, lec;
            observe_pins();
            osDelay(10u);
            pending = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0);
            if (pending > can_check.fifo_peak) { can_check.fifo_peak = pending; }
            lec = hfdcan1.Instance->PSR & FDCAN_PSR_LEC;
            if (lec != FDCAN_PROTOCOL_ERROR_NONE && lec != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
                if (sample_point == 60u) { can_check.last_lec60 = lec; }
                else { can_check.last_lec80 = lec; }
            }
        }
        if (!stop_can1()) { return 6u; }
        can_check.windows++;
    }
}

void chassis_task(void *argument)
{
    (void)argument;
    can_check.error_step = run_check();
    for (;;) { osDelay(1000u); }
}
