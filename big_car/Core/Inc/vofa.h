#ifndef VOFA_H
#define VOFA_H

#include <stdint.h>
#include "pid.h"

typedef struct {
    pid_controller_t *pid_list[4];
    uint8_t pid_count;
    float *target_rpm_l;
    float *target_rpm_r;
    float *kin_kv;
    float *kin_kw;
} vofa_t;

void vofa_init(vofa_t *vofa, pid_controller_t **pid_list, uint8_t pid_count,
               float *target_rpm_l, float *target_rpm_r, float *kin_kv, float *kin_kw);
void vofa_poll(vofa_t *vofa);
void vofa_printf(const char *format, ...);
void vofa_rx_isr(void);
void vofa_idle_callback(void);
void vofa_rxne_isr(void);

extern volatile uint16_t vofa_rx_idx;
extern volatile uint8_t  vofa_rx_buf[200];
extern volatile uint8_t  vofa_cmd_ready;

uint8_t vofa_has_speed_cmd(void);
void    vofa_get_speed_cmd(float *vx, float *vy, float *wz);
void    vofa_clear_speed_cmd(void);

#endif
