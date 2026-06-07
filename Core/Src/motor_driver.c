#include "motor_driver.h"
#include "usart.h"
#include "vofa.h"
#include <string.h>

// uart communication
#define UART_TIMEOUT_MS            5
#define RS485_TURNAROUND_DELAY_MS  1

// modbus function codes
#define FUNC_READ_HOLD             0x03
#define FUNC_WRITE_MULTI           0x10

// modbus read/write timeouts
#define MODBUS_READ_TIMEOUT_MS     5
#define MODBUS_WRITE_TIMEOUT_MS    10

// modbus register addresses
#define REG_MODE_EN         0x00
#define REG_SPD_TQ_AXIS2    0x01
#define REG_SPD_TQ_AXIS1    0x02
#define REG_ACC_AXIS2       0x03
#define REG_ACC_AXIS1       0x04
#define REG_KP_AXIS2        0x05
#define REG_KP_AXIS1        0x06
#define REG_KI_AXIS2        0x07
#define REG_KI_AXIS1        0x08
#define REG_COUNT_CTRL      9

// axis mode configuration bit masks
#define AXIS2_MODE_SPEED    (1<<6)
#define AXIS2_ENABLE        (1<<0)
#define AXIS1_MODE_SPEED    (1<<6)
#define AXIS1_ENABLE        (1<<0)

// driver default parameters
#define DRIVER_DEFAULT_KP              1000
#define DRIVER_DEFAULT_KI              2000
#define DRIVER_DEFAULT_ACC             100

// retry configuration
#define DRIVER_RETRY_MAX               3
#define DRIVER_ENABLE_RETRY_DELAY_MS   3
#define DRIVER_SPEED_RETRY_DELAY_MS    2

extern UART_HandleTypeDef huart1;

volatile uint32_t motor_rx_ok_cnt;
volatile uint32_t motor_rx_timeout_cnt;
volatile uint32_t motor_rx_crc_err_cnt;

static volatile uint8_t  modbus_rx_buf[256];
static volatile uint16_t modbus_rx_idx;
static volatile uint8_t  modbus_rx_byte;
static volatile uint8_t  modbus_rx_done;
static volatile uint8_t  modbus_rx_armed;

static volatile uint8_t  modbus_tx_done;   /* set by HAL_UART_TxCpltCallback */

static uint16_t modbus_crc16(uint8_t *buf, uint16_t len);
static void     modbus_uart_flush_rx(void);
static uint8_t  modbus_send_frame(uint8_t *frame, uint16_t len);
static uint8_t  modbus_receive_response(uint8_t *resp, uint16_t *resp_len, uint16_t timeout_ms);
static uint8_t  modbus_read_registers(uint8_t addr, uint16_t start_reg, uint16_t reg_count, uint16_t *dest);
static uint8_t  modbus_write_multiple_registers(uint8_t addr, uint16_t start_reg, uint16_t reg_count, uint16_t *data);

/* init uart1 interrupt-based reception for modbus communication */
void motor_init(void)
{
    modbus_rx_armed = 1;
    __disable_irq();
    modbus_rx_idx = 0;
    modbus_rx_done = 0;
    __enable_irq();
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&modbus_rx_byte, 1);
}

/* hal uart rx complete callback — assembles modbus frame byte by byte */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        vofa_rx_isr();
        return;
    }

    if (huart->Instance != USART1)
        return;

    if (!modbus_rx_armed)
    {
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&modbus_rx_byte, 1);
        return;
    }

    modbus_rx_buf[modbus_rx_idx++] = modbus_rx_byte;

    if (modbus_rx_idx >= 4)
    {
        uint16_t expected_len = 0;
        if (modbus_rx_buf[1] == FUNC_READ_HOLD)
            expected_len = (uint16_t)modbus_rx_buf[2] + 5;
        else if (modbus_rx_buf[1] == FUNC_WRITE_MULTI)
            expected_len = 8;
        else if ((modbus_rx_buf[1] & 0x80) != 0)
            expected_len = 5;

        if (expected_len > 0 && modbus_rx_idx >= expected_len)
        {
            modbus_rx_done = 1;
        }
    }

    HAL_UART_Receive_IT(&huart1, (uint8_t *)&modbus_rx_byte, 1);
}

/* hal uart tx complete callback — sets modbus_tx_done flag */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        modbus_tx_done = 1;
    }
}

/* compute modbus crc16 */
static uint16_t modbus_crc16(uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)buf[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

/* flush uart1 rx fifo by reading sr and dr */
static void modbus_uart_flush_rx(void)
{
    volatile uint32_t tmp;
    tmp = huart1.Instance->SR;
    tmp = huart1.Instance->DR;
    (void)tmp;
}

/* send modbus frame via uart1 dma, including crc16 append */
static uint8_t modbus_send_frame(uint8_t *frame, uint16_t len)
{
    uint16_t crc = modbus_crc16(frame, len);
    frame[len++] = (uint8_t)(crc & 0xFF);
    frame[len++] = (uint8_t)(crc >> 8);

    modbus_rx_armed = 0;
    modbus_uart_flush_rx();
    modbus_rx_idx = 0;
    modbus_rx_done = 0;

    modbus_tx_done = 0;
    if (HAL_UART_Transmit_DMA(&huart1, frame, len) != HAL_OK)
    {
        modbus_rx_armed = 1;
        return 0;
    }

    /* wait for DMA transfer + UART TC (last byte shifted out) */
    {
        uint32_t start = HAL_GetTick();
        while (!modbus_tx_done && (HAL_GetTick() - start < UART_TIMEOUT_MS)) { }
        if (!modbus_tx_done)
        {
            HAL_UART_AbortTransmit(&huart1);
            modbus_rx_armed = 1;
            return 0;
        }
    }

    /* RS485 bus turnaround: allow transceiver to switch TX→RX */
    HAL_Delay(RS485_TURNAROUND_DELAY_MS);

    modbus_uart_flush_rx();
    __disable_irq();
    modbus_rx_idx = 0;
    modbus_rx_done = 0;
    modbus_rx_armed = 1;
    __enable_irq();

    return 1;
}

/* wait for modbus response with crc validation */
static uint8_t modbus_receive_response(uint8_t *resp, uint16_t *resp_len, uint16_t timeout_ms)
{
    uint32_t start_tick = HAL_GetTick();


	while ((HAL_GetTick() - start_tick) < timeout_ms)
    {
        if (modbus_rx_done)
        {
            uint16_t expected_len = 0;
            if (modbus_rx_buf[1] == FUNC_READ_HOLD)
                expected_len = (uint16_t)modbus_rx_buf[2] + 5;
            else if (modbus_rx_buf[1] == FUNC_WRITE_MULTI)
                expected_len = 8;
            else if ((modbus_rx_buf[1] & 0x80) != 0)
                expected_len = 5;

            if (expected_len > 0 && modbus_rx_idx >= expected_len)
            {
                uint16_t len = expected_len;
                uint16_t crc_calc = modbus_crc16((uint8_t *)modbus_rx_buf, len - 2);
                uint16_t crc_recv = ((uint16_t)modbus_rx_buf[len - 1] << 8)
                                  | (uint16_t)modbus_rx_buf[len - 2];

                if (crc_calc == crc_recv)
                {
                    motor_rx_ok_cnt++;
                    memcpy(resp, (void *)modbus_rx_buf, len);
                    *resp_len = len;
                    __disable_irq();
                    modbus_rx_done = 0;
                    modbus_rx_idx = 0;
                    __enable_irq();
                    return 1;
                }
                motor_rx_crc_err_cnt++;
                modbus_rx_done = 0;
                return 0;
            }
        }
    }

    modbus_rx_done = 0;
    motor_rx_timeout_cnt++;
    return 0;
}

/* read holding registers via modbus function 0x03 */
static uint8_t modbus_read_registers(uint8_t addr, uint16_t start_reg, uint16_t reg_count, uint16_t *dest)
{
    uint8_t tx_frame[8];
    tx_frame[0] = addr;
    tx_frame[1] = FUNC_READ_HOLD;
    tx_frame[2] = (uint8_t)(start_reg >> 8);
    tx_frame[3] = (uint8_t)start_reg;
    tx_frame[4] = (uint8_t)(reg_count >> 8);
    tx_frame[5] = (uint8_t)reg_count;

    if (!modbus_send_frame(tx_frame, 6))
        return 0;

    uint8_t rx_frame[256];
    uint16_t rx_len;
    if (!modbus_receive_response(rx_frame, &rx_len, MODBUS_READ_TIMEOUT_MS))
        return 0;

    if (rx_frame[1] == (FUNC_READ_HOLD | 0x80))
        return 0;

    uint8_t byte_count = rx_frame[2];
    if (byte_count != reg_count * 2)
        return 0;

    for (uint16_t i = 0; i < reg_count; i++)
        dest[i] = ((uint16_t)rx_frame[3 + 2 * i] << 8) | rx_frame[4 + 2 * i];
    return 1;
}

/* write multiple registers via modbus function 0x10 */
static uint8_t modbus_write_multiple_registers(uint8_t addr, uint16_t start_reg, uint16_t reg_count, uint16_t *data)
{
    uint16_t byte_count = reg_count * 2;
    uint16_t frame_len = 9 + byte_count;
    uint8_t tx_frame[256];

    tx_frame[0] = addr;
    tx_frame[1] = FUNC_WRITE_MULTI;
    tx_frame[2] = (uint8_t)(start_reg >> 8);
    tx_frame[3] = (uint8_t)start_reg;
    tx_frame[4] = (uint8_t)(reg_count >> 8);
    tx_frame[5] = (uint8_t)reg_count;
    tx_frame[6] = byte_count;

    for (uint16_t i = 0; i < reg_count; i++)
    {
        tx_frame[7 + 2 * i] = (uint8_t)(data[i] >> 8);
        tx_frame[8 + 2 * i] = (uint8_t)data[i];
    }

    if (!modbus_send_frame(tx_frame, frame_len - 2))
        return 0;

    uint8_t rx_frame[32];
    uint16_t rx_len;
    if (!modbus_receive_response(rx_frame, &rx_len, MODBUS_WRITE_TIMEOUT_MS))
        return 0;

    if (rx_frame[1] == (FUNC_WRITE_MULTI | 0x80))
        return 0;

    if (rx_frame[0] == addr && rx_frame[1] == FUNC_WRITE_MULTI &&
        rx_frame[2] == tx_frame[2] && rx_frame[3] == tx_frame[3] &&
        rx_frame[4] == tx_frame[4] && rx_frame[5] == tx_frame[5])
        return 1;

    return 0;
}

/* read driver fault code via modbus register 0x0000 */
uint8_t motor_get_fault_code(uint8_t addr, uint16_t *fault_code)
{
    return modbus_read_registers(addr, 0x0000, 1, fault_code);
}

/*
 * Configure full speed-mode parameters (9 registers) via modbus write.
 * Registers: mode_enable, speed2, speed1, acc2, acc1, kp2, kp1, ki2, ki1
 */
uint8_t motor_speed_mode_set(uint8_t addr,
                             int16_t speed1, int16_t speed2,
                             uint16_t acc1, uint16_t acc2,
                             uint8_t enable1, uint8_t enable2)
{
    uint16_t regs[REG_COUNT_CTRL];
    uint8_t high_byte = AXIS2_MODE_SPEED | (enable2 ? AXIS2_ENABLE : 0);
    uint8_t low_byte  = AXIS1_MODE_SPEED | (enable1 ? AXIS1_ENABLE : 0);
    regs[0] = (high_byte << 8) | low_byte;
    regs[1] = speed2;
    regs[2] = speed1;
    regs[3] = acc2;
    regs[4] = acc1;
    regs[5] = DRIVER_DEFAULT_KP;
    regs[6] = DRIVER_DEFAULT_KP;
    regs[7] = DRIVER_DEFAULT_KI;
    regs[8] = DRIVER_DEFAULT_KI;

    return modbus_write_multiple_registers(addr, REG_MODE_EN, REG_COUNT_CTRL, regs);
}

/* set axis1 speed only (legacy, main.c uses motor_set_speed_both) */
void motor_set_speed1(uint8_t addr, int16_t rpm)
{
    static uint16_t last_speed2 = 0;
    static uint16_t last_acc = DRIVER_DEFAULT_ACC;
    static uint8_t enabled = 0;

    if (!enabled) {
        motor_speed_mode_set(addr, 0, 0, DRIVER_DEFAULT_ACC, DRIVER_DEFAULT_ACC, 1, 1);
        enabled = 1;
        last_speed2 = 0;
    }

    uint16_t regs[REG_COUNT_CTRL];
    regs[0] = 0x4141;
    regs[1] = last_speed2;
    regs[2] = rpm;
    regs[3] = last_acc;
    regs[4] = last_acc;
    regs[5] = DRIVER_DEFAULT_KP;
    regs[6] = DRIVER_DEFAULT_KP;
    regs[7] = DRIVER_DEFAULT_KI;
    regs[8] = DRIVER_DEFAULT_KI;

    modbus_write_multiple_registers(addr, REG_MODE_EN, REG_COUNT_CTRL, regs);
}

/* set axis2 speed only (legacy, main.c uses motor_set_speed_both) */
void motor_set_speed2(uint8_t addr, int16_t rpm)
{
    static uint16_t last_speed1 = 0;
    static uint16_t last_acc = DRIVER_DEFAULT_ACC;
    static uint8_t enabled = 0;

    if (!enabled) {
        motor_speed_mode_set(addr, 0, 0, DRIVER_DEFAULT_ACC, DRIVER_DEFAULT_ACC, 1, 1);
        enabled = 1;
        last_speed1 = 0;
    }

    uint16_t regs[REG_COUNT_CTRL];
    regs[0] = 0x4141;
    regs[1] = rpm;
    regs[2] = last_speed1;
    regs[3] = last_acc;
    regs[4] = last_acc;
    regs[5] = DRIVER_DEFAULT_KP;
    regs[6] = DRIVER_DEFAULT_KP;
    regs[7] = DRIVER_DEFAULT_KI;
    regs[8] = DRIVER_DEFAULT_KI;

    modbus_write_multiple_registers(addr, REG_MODE_EN, REG_COUNT_CTRL, regs);
}

/*
 * Set both axis speeds with automatic first-time enable + retry mechanism.
 * On first call per driver: writes speed mode config (up to 3 retries, 10ms apart).
 * Each speed write: up to 3 retries, 5ms apart.
 * This retry logic is a verified fix for rs485 transient failures — do not remove.
 */
void motor_set_speed_both(uint8_t addr, int16_t speed1, int16_t speed2)
{
    static uint8_t enabled_r = 0;
    static uint8_t enabled_l = 0;
    static uint16_t last_acc = DRIVER_DEFAULT_ACC;

    if (addr == DRIVER_ADDR_LEFT) {
        if (!enabled_l) {
            /* retry enable up to DRIVER_RETRY_MAX times */
            for (int retry = 0; retry < DRIVER_RETRY_MAX; retry++) {
                if (motor_speed_mode_set(addr, 0, 0, DRIVER_DEFAULT_ACC, DRIVER_DEFAULT_ACC, 1, 1)) {
                    enabled_l = 1;
                    break;
                }
                HAL_Delay(DRIVER_ENABLE_RETRY_DELAY_MS);
            }
        }
    } else {
        if (!enabled_r) {
            for (int retry = 0; retry < DRIVER_RETRY_MAX; retry++) {
                if (motor_speed_mode_set(addr, 0, 0, DRIVER_DEFAULT_ACC, DRIVER_DEFAULT_ACC, 1, 1)) {
                    enabled_r = 1;
                    break;
                }
                HAL_Delay(DRIVER_ENABLE_RETRY_DELAY_MS);
            }
        }
    }

    uint16_t regs[REG_COUNT_CTRL];
    regs[0] = 0x4141;
    regs[1] = speed2;
    regs[2] = speed1;
    regs[3] = last_acc;
    regs[4] = last_acc;
    regs[5] = DRIVER_DEFAULT_KP;
    regs[6] = DRIVER_DEFAULT_KP;
    regs[7] = DRIVER_DEFAULT_KI;
    regs[8] = DRIVER_DEFAULT_KI;

    /* retry speed write up to DRIVER_RETRY_MAX times */
    for (int retry = 0; retry < DRIVER_RETRY_MAX; retry++) {
        if (modbus_write_multiple_registers(addr, REG_MODE_EN, REG_COUNT_CTRL, regs))
            break;
        HAL_Delay(DRIVER_SPEED_RETRY_DELAY_MS);
    }
}

/*
 * Read current motor speed (rpm) from both axes via modbus register 0x0005.
 * Note: reg layout is [speed2, speed1]; this function swaps to [speed1, speed2].
 */
uint8_t motor_read_speed(uint8_t addr, int16_t *speed1, int16_t *speed2)
{
    uint16_t regs[2];
    if (!modbus_read_registers(addr, 0x0005, 2, regs))
        return 0;
    *speed2 = (int16_t)regs[0];
    *speed1 = (int16_t)regs[1];
    return 1;
}
