#include "vofa.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>

#define VOFA_RX_BUF_SIZE 200

static volatile uint8_t  vofa_rx_byte;
static volatile uint8_t  vofa_rx_buf[VOFA_RX_BUF_SIZE];
static volatile uint16_t vofa_rx_idx;
static volatile uint8_t  vofa_cmd_ready;

static vofa_t *vofa_ctx;

void vofa_init(vofa_t *vofa, pid_controller_t **pid_list, uint8_t pid_count, float *target_rpm)
{
    vofa_ctx = vofa;
    vofa_ctx->target_rpm = target_rpm;
    vofa_ctx->pid_count = pid_count;
    for (uint8_t i = 0; i < pid_count && i < 4; i++) {
        vofa_ctx->pid_list[i] = pid_list[i];
    }
    vofa_rx_idx = 0;
    vofa_cmd_ready = 0;
    memset((void *)vofa_rx_buf, 0, sizeof(vofa_rx_buf));
    HAL_UART_Receive_IT(&huart3, (uint8_t *)&vofa_rx_byte, 1);
}

void vofa_rx_isr(void)
{
    vofa_rx_buf[vofa_rx_idx] = vofa_rx_byte;
    vofa_rx_idx++;

    if (vofa_rx_byte == '!')
    {
        vofa_cmd_ready = 1;
    }
    else if (vofa_rx_idx >= sizeof(vofa_rx_buf))
    {
        vofa_rx_idx = 0;
    }

    HAL_UART_Receive_IT(&huart3, (uint8_t *)&vofa_rx_byte, 1);
}

static float vofa_get_data(void)
{
    char temp_buf[20];
    uint8_t data_start = 0;
    uint8_t data_end = 0;

    memset(temp_buf, 0, sizeof(temp_buf));

    for (uint8_t i = 0; i < vofa_rx_idx; i++)
    {
        if (vofa_rx_buf[i] == '=')
        {
            data_start = i + 1;
        }
        else if (vofa_rx_buf[i] == '!')
        {
            data_end = i;
            break;
        }
    }

    if (data_start < data_end)
    {
        uint8_t len = data_end - data_start;
        if (len < sizeof(temp_buf))
        {
            strncpy(temp_buf, (char *)&vofa_rx_buf[data_start], len);
            temp_buf[len] = '\0';
            return (float)atof(temp_buf);
        }
    }

    return 0.0f;
}

static void vofa_pid_adjust(void)
{
    float data_get = vofa_get_data();

    if (vofa_rx_buf[0] == 'P' && vofa_rx_buf[1] == '2')
    {
        vofa_ctx->pid_list[0]->kp = data_get;
        vofa_ctx->pid_list[1]->kp = data_get;
        vofa_ctx->pid_list[2]->kp = data_get;
        vofa_ctx->pid_list[3]->kp = data_get;
    }
    else if (vofa_rx_buf[0] == 'I' && vofa_rx_buf[1] == '2')
    {
        vofa_ctx->pid_list[0]->ki = data_get;
        vofa_ctx->pid_list[1]->ki = data_get;
        vofa_ctx->pid_list[2]->ki = data_get;
        vofa_ctx->pid_list[3]->ki = data_get;
    }
    else if (vofa_rx_buf[0] == 'D' && vofa_rx_buf[1] == '2')
    {
        vofa_ctx->pid_list[0]->kd = data_get;
        vofa_ctx->pid_list[1]->kd = data_get;
        vofa_ctx->pid_list[2]->kd = data_get;
        vofa_ctx->pid_list[3]->kd = data_get;
    }
    else if (vofa_rx_buf[0] == 'S' && vofa_rx_buf[1] == '2')
    {
        *vofa_ctx->target_rpm = data_get;
        pid_reset(vofa_ctx->pid_list[0]);
        pid_reset(vofa_ctx->pid_list[1]);
        pid_reset(vofa_ctx->pid_list[2]);
        pid_reset(vofa_ctx->pid_list[3]);
    }
}

void vofa_poll(vofa_t *vofa)
{
    (void)vofa;

    if (!vofa_cmd_ready)
        return;

    vofa_cmd_ready = 0;

    vofa_pid_adjust();

    memset((void *)vofa_rx_buf, 0, sizeof(vofa_rx_buf));
    vofa_rx_idx = 0;
}

void vofa_printf(const char *format, ...)
{
    char buf[128];
    va_list arg;
    va_start(arg, format);
    int len = vsnprintf(buf, sizeof(buf), format, arg);
    va_end(arg);
    if (len > 0 && len < (int)sizeof(buf))
    {
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)len, 50);
    }
}
