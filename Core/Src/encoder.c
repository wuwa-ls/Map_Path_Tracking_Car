#include "encoder.h"
#include "usart.h"
#include <string.h>

// modbus communication parameters
#define DRIVER_ADDR         0x01
#define UART_TIMEOUT_MS     100
#define ENCODER_RX_TIMEOUT_MS 500
#define ENCODER_BUS_DELAY_US 3000

#define FUNC_READ_HOLD      0x03

// modbus register addresses
#define REG_SPEED_AXIS2     0x0005
#define REG_SPEED_AXIS1     0x0006

extern UART_HandleTypeDef huart1;
//extern UART_HandleTypeDef huart2;

/* compute modbus crc16 for encoder */
static uint16_t encoder_crc16(uint8_t *buf, uint16_t len)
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

/* busy-wait microsecond delay using nop loops */
static void encoder_busy_delay(uint32_t us)
{
    uint32_t count = us * (SystemCoreClock / 1000000) / 4;
    while (count--) { __NOP(); }
}

/* send modbus frame with crc16 via blocking uart */
static uint8_t encoder_send_frame(UART_HandleTypeDef *huart, uint8_t *frame, uint16_t len)
{
    uint16_t crc = encoder_crc16(frame, len);
    frame[len++] = (uint8_t)(crc & 0xFF);
    frame[len++] = (uint8_t)(crc >> 8);

    HAL_StatusTypeDef ret = HAL_UART_Transmit(huart, frame, len, UART_TIMEOUT_MS);
    encoder_busy_delay(ENCODER_BUS_DELAY_US);
    return (ret == HAL_OK) ? 1 : 0;
}

/* wait for modbus response with crc validation (blocking) */
static uint8_t encoder_receive_response(UART_HandleTypeDef *huart, uint8_t *resp, uint16_t *resp_len, uint16_t timeout_ms)
{
    uint8_t buf[256];
    uint16_t recv_len = 0;
    uint32_t start_tick = HAL_GetTick();

    while ((HAL_GetTick() - start_tick) < timeout_ms)
    {
        uint8_t byte;
        if (HAL_UART_Receive(huart, &byte, 1, 20) == HAL_OK)
        {
            buf[recv_len++] = byte;
            start_tick = HAL_GetTick();

            if (recv_len >= 4)
            {
                uint16_t expected_len = 0;
                if (buf[1] == FUNC_READ_HOLD)
                {
                    if (recv_len >= (buf[2] + 5))
                        expected_len = buf[2] + 5;
                }
                else if ((buf[1] & 0x80) != 0)
                {
                    if (recv_len >= 5)
                        expected_len = 5;
                }

                if (expected_len > 0 && recv_len >= expected_len)
                {
                    uint16_t crc_calc = encoder_crc16(buf, expected_len - 2);
                    uint16_t crc_recv = (buf[expected_len - 1] << 8) | buf[expected_len - 2];
                    if (crc_calc == crc_recv)
                    {
                        memcpy(resp, buf, expected_len);
                        *resp_len = expected_len;
                        return 1;
                    }
                    else
                        return 0;
                }
            }
        }
    }
    return 0;
}

/* read modbus holding registers via function 0x03 (blocking) */
static uint8_t encoder_read_registers(UART_HandleTypeDef *huart, uint8_t addr, uint16_t start_reg, uint16_t reg_count, uint16_t *dest)
{
    uint8_t tx_frame[8];
    tx_frame[0] = addr;
    tx_frame[1] = FUNC_READ_HOLD;
    tx_frame[2] = (uint8_t)(start_reg >> 8);
    tx_frame[3] = (uint8_t)start_reg;
    tx_frame[4] = (uint8_t)(reg_count >> 8);
    tx_frame[5] = (uint8_t)reg_count;

    if (!encoder_send_frame(huart, tx_frame, 6))
        return 0;

    uint8_t rx_frame[256];
    uint16_t rx_len;
    if (!encoder_receive_response(huart, rx_frame, &rx_len, ENCODER_RX_TIMEOUT_MS))
        return 0;

    if (rx_frame[1] == (FUNC_READ_HOLD | 0x80))
        return 0;

    uint8_t byte_count = rx_frame[2];
    if (byte_count != reg_count * 2)
        return 0;

    for (uint16_t i = 0; i < reg_count; i++)
        dest[i] = (rx_frame[3 + 2 * i] << 8) | rx_frame[4 + 2 * i];
    return 1;
}

/* poll wheel speed from right encoder via modbus */
uint8_t encoder_read_right(int16_t *speed1, int16_t *speed2)
{
    uint16_t regs[2];
    if (!encoder_read_registers(&huart1, DRIVER_ADDR, REG_SPEED_AXIS2, 2, regs))
        return 0;
    *speed2 = (int16_t)regs[0];
    *speed1 = (int16_t)regs[1];
    return 1;
}

//uint8_t encoder_read_left(int16_t *speed1, int16_t *speed2)
//{
//    uint16_t regs[2];
//    if (!encoder_read_registers(&huart2, DRIVER_ADDR, REG_SPEED_AXIS2, 2, regs))
//        return 0;
//    *speed2 = (int16_t)regs[0];
//    *speed1 = (int16_t)regs[1];
//    return 1;
//}
