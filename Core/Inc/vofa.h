#ifndef VOFA_H
#define VOFA_H

#include <stdint.h>
#include "pid.h"

typedef struct {
    pid_controller_t *pid_list[4];
    uint8_t pid_count;
    float *target_rpm;
} vofa_t;

void vofa_init(vofa_t *vofa, pid_controller_t **pid_list, uint8_t pid_count, float *target_rpm);
void vofa_poll(vofa_t *vofa);
void vofa_printf(const char *format, ...);
void vofa_rx_isr(void);

#endif
