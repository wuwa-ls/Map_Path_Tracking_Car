/* JY91 gyroscope removed from hardware — whole file disabled for potential future use */
#if 0

#include "jy91.h"
#include "usart.h"
#include <string.h>

#define JY91_DMA_BUF_SIZE   128

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;

static uint8_t  jy91_dma_buf[JY91_DMA_BUF_SIZE];
jy91_t  *g_jy91;

/*
 * Initialize jy91 sensor: enable uart2 idle interrupt + start dma reception.
 */
void jy91_init(jy91_t *jy91)
{
    g_jy91 = jy91;
    memset(jy91_dma_buf, 0, sizeof(jy91_dma_buf));

    /* enable UART IDLE line detection interrupt */
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);

    /* start DMA reception (normal mode) */
    HAL_UART_Receive_DMA(&huart2, jy91_dma_buf, JY91_DMA_BUF_SIZE);
}

/*
 * Called from USART2_IRQHandler ISR.
 * Reads DMA counter, parses frame, updates angles, restarts DMA — all inline.
 */
void jy91_idle_callback(void)
{
    uint16_t len = JY91_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);

    if (len < JY91_FRAME_MIN_LEN) {
        /* not enough data, restart DMA */
        __HAL_UART_CLEAR_IDLEFLAG(&huart2);
        HAL_UART_AbortReceive(&huart2);
        HAL_UART_Receive_DMA(&huart2, jy91_dma_buf, JY91_DMA_BUF_SIZE);
        __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
        return;
    }

    /*
     * JY91 protocol frame (0x53 = angle):
     *   Byte 0: 0x55
     *   Byte 1: 0x53 (angle type)
     *   Byte 2-3: Roll  (int16, L-H)   → /32768*180
     *   Byte 4-5: Pitch (int16, L-H)   → /32768*180
     *   Byte 6-7: Yaw   (int16, L-H)   → /32768*180
     *   Byte 8-9: Temperature
     *   Byte 10:  Checksum (sum of bytes 0..9, low byte)
     */

    for (uint16_t i = 0; i + JY91_FRAME_MIN_LEN <= len; i++)
    {
        if (jy91_dma_buf[i] != JY91_FRAME_HEADER) continue;
        if (jy91_dma_buf[i + 1] != JY91_FRAME_TYPE_ANGLE) continue;

        /* verify checksum */
        uint8_t sum = 0;
        for (uint8_t j = 0; j < JY91_CHECKSUM_LEN; j++)
            sum += jy91_dma_buf[i + j];
        if (sum != jy91_dma_buf[i + JY91_FRAME_MIN_LEN - 1])
        {
            g_jy91->err_cnt++;
            continue;
        }

        int16_t roll  = (int16_t)(((uint16_t)jy91_dma_buf[i + 3] << 8) | jy91_dma_buf[i + 2]);
        int16_t pitch = (int16_t)(((uint16_t)jy91_dma_buf[i + 5] << 8) | jy91_dma_buf[i + 4]);
        int16_t yaw   = (int16_t)(((uint16_t)jy91_dma_buf[i + 7] << 8) | jy91_dma_buf[i + 6]);

        g_jy91->roll  = (float)roll  / JY91_RAW_SCALE * JY91_ANGLE_RANGE;
        g_jy91->pitch = (float)pitch / JY91_RAW_SCALE * JY91_ANGLE_RANGE;
        g_jy91->yaw   = (float)yaw   / JY91_RAW_SCALE * JY91_ANGLE_RANGE;

        /* relative angle: zero at first valid reading */
        if (!g_jy91->initialized)
        {
            g_jy91->yaw_offset  = g_jy91->yaw;
            g_jy91->initialized = 1;
        }

        g_jy91->rel_yaw = g_jy91->yaw - g_jy91->yaw_offset;
        /* wrap to ±180 */
        if      (g_jy91->rel_yaw >  JY91_ANGLE_RANGE)      g_jy91->rel_yaw -= JY91_WRAP_RANGE;
        else if (g_jy91->rel_yaw < JY91_WRAP_BOUNDARY_NEG) g_jy91->rel_yaw += JY91_WRAP_RANGE;

        g_jy91->valid_cnt++;
        break;  /* use first valid angle packet in this batch */
    }

    /* restart DMA for next batch */
    HAL_UART_AbortReceive(&huart2);
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    HAL_UART_Receive_DMA(&huart2, jy91_dma_buf, JY91_DMA_BUF_SIZE);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
}

#endif /* 0 — JY91 disabled */
