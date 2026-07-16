#include "vofa.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>

#define VOFA_RX_BUF_SIZE 200

/* —— ISR-accessible buffer, written by USART3_IRQHandler —— */
volatile uint8_t  vofa_rx_buf[VOFA_RX_BUF_SIZE];
volatile uint16_t vofa_rx_idx;
volatile uint8_t  vofa_cmd_ready;

static volatile uint8_t  vofa_speed_cmd_ready;
static volatile float    vofa_vx;
static volatile float    vofa_vy;
static volatile float    vofa_wz;

static vofa_t *vofa_ctx;

void vofa_init(vofa_t *vofa, pid_controller_t **pid_list, uint8_t pid_count,
               float *target_rpm_l, float *target_rpm_r, float *kin_kv, float *kin_kw)
{
    vofa_ctx = vofa;
    vofa_ctx->target_rpm_l  = target_rpm_l;
    vofa_ctx->target_rpm_r  = target_rpm_r;
    vofa_ctx->kin_kv        = kin_kv;
    vofa_ctx->kin_kw        = kin_kw;
    vofa_ctx->pid_count = pid_count;
    for (uint8_t i = 0; i < pid_count && i < 4; i++) {
        vofa_ctx->pid_list[i] = pid_list[i];
    }
    vofa_rx_idx = 0;
    vofa_cmd_ready = 0;
    vofa_speed_cmd_ready = 0;
    memset((void *)vofa_rx_buf, 0, sizeof(vofa_rx_buf));

    /* CRITICAL: HAL_UART_Init only sets TE|RE — must enable RXNE interrupt manually */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
}

/* keep for backward compat — no longer used */
void vofa_idle_callback(void) { (void)0; }
void vofa_rx_isr(void) { (void)0; }

/* -------- rxne ISR —— called from USART3_IRQHandler on every received byte -------- */

void vofa_rxne_isr(void)
{
    /* Read DR directly — each byte triggers this ISR, so DR always has valid data.
     * IMPORTANT: Do NOT check RXNE flag here — it's already consumed by the IRQ entry.
     * Reading DR clears the RXNE flag for the next byte. */
    uint8_t byte = (uint8_t)(huart3.Instance->DR & 0xFF);

    /* skip junk characters */
    if (byte == '\r' || byte == '\n') return;

    vofa_rx_buf[vofa_rx_idx] = byte;
    vofa_rx_idx++;
    if (vofa_rx_idx >= sizeof(vofa_rx_buf)) vofa_rx_idx = 0;

    if (byte == '!') vofa_cmd_ready = 1;
}

/* -------- parsing -------- */

static float vofa_get_data(void)
{
    char temp_buf[20];
    uint8_t data_start = 0;
    uint8_t data_end = 0;

    memset(temp_buf, 0, sizeof(temp_buf));

    for (uint8_t i = 0; i < vofa_rx_idx; i++) {
        if (vofa_rx_buf[i] == '=') {
            data_start = i + 1;
        } else if (vofa_rx_buf[i] == '!') {
            data_end = i;
            break;
        }
    }

    if (data_start < data_end) {
        uint8_t len = data_end - data_start;
        if (len < sizeof(temp_buf)) {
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

    /* === Vofa PID online tuning (P2/I2/D2/S2) — disabled for speed-command-only mode === */
    /*
    if (vofa_rx_buf[0] == 'P' && vofa_rx_buf[1] == '2')
    {
        ...
    }
    else */ if (vofa_rx_buf[0] == 'K' && vofa_rx_buf[1] == '2')
    {
        *vofa_ctx->kin_kv = data_get;
    }
    else if (vofa_rx_buf[0] == 'L' && vofa_rx_buf[1] == '2')
    {
        *vofa_ctx->kin_kw = data_get;
    }
    else if (vofa_rx_buf[0] == 'X' && vofa_rx_buf[1] == '=')
    {
        vofa_vx = data_get;
        vofa_speed_cmd_ready = 1;
    }
    else if (vofa_rx_buf[0] == 'Y' && vofa_rx_buf[1] == '=')
    {
        vofa_vy = data_get;
        vofa_speed_cmd_ready = 1;
    }
    else if (vofa_rx_buf[0] == 'Z' && vofa_rx_buf[1] == '=')
    {
        vofa_wz = data_get;
        vofa_speed_cmd_ready = 1;
    }
}

void vofa_poll(vofa_t *vofa)
{
    (void)vofa;

    /* bytes are received by USART3 ISR directly into vofa_rx_buf */

    while (vofa_cmd_ready)
    {
        vofa_cmd_ready = 0;

        /* find the extent of the FIRST complete command (up to first '!') */
        uint16_t cmd_end = 0;
        for (uint16_t i = 0; i < vofa_rx_idx; i++) {
            if (vofa_rx_buf[i] == '!') {
                cmd_end = i + 1;
                break;
            }
        }
        if (cmd_end == 0) break;

        vofa_pid_adjust();

        /* shift remaining bytes to front */
        if (cmd_end < vofa_rx_idx) {
            uint16_t remaining = vofa_rx_idx - cmd_end;
            memmove((void *)vofa_rx_buf, (void *)&vofa_rx_buf[cmd_end], remaining);
            vofa_rx_idx = remaining;

            for (uint16_t i = 0; i < vofa_rx_idx; i++) {
                if (vofa_rx_buf[i] == '!') {
                    vofa_cmd_ready = 1;
                    break;
                }
            }
        } else {
            memset((void *)vofa_rx_buf, 0, sizeof(vofa_rx_buf));
            vofa_rx_idx = 0;
        }
    }
}

/*
 * Warning: vofa_printf uses HAL_UART_Transmit (blocking TX).
 * On UART3 this may clear RXNE flags. TIM1 now reports vofa_rx_idx
 * instead of vofa_rx_event_cnt so we can tell if bytes arrived.
 */
void vofa_printf(const char *format, ...)
{
    char buf[128];
    va_list arg;
    va_start(arg, format);
    int len = vsnprintf(buf, sizeof(buf), format, arg);
    va_end(arg);
    if (len > 0 && len < (int)sizeof(buf)) {
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)len, 50);
    }
}

uint8_t vofa_has_speed_cmd(void)
{
    return vofa_speed_cmd_ready;
}

void vofa_get_speed_cmd(float *vx, float *vy, float *wz)
{
    *vx = vofa_vx;
    *vy = vofa_vy;
    *wz = vofa_wz;
}

void vofa_clear_speed_cmd(void)
{
    vofa_speed_cmd_ready = 0;
}
