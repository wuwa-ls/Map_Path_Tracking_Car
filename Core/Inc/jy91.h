#ifndef __JY91_H__
#define __JY91_H__

/* JY91 gyroscope removed from hardware — code commented out for potential future use */
#if 0
#include "main.h"

/* JY91 sensor protocol constants */
#define JY91_FRAME_HEADER       0x55
#define JY91_FRAME_TYPE_ANGLE   0x53
#define JY91_FRAME_MIN_LEN      11
#define JY91_CHECKSUM_LEN       10
#define JY91_RAW_SCALE          32768.0f
#define JY91_ANGLE_RANGE        180.0f
#define JY91_WRAP_RANGE         360.0f
#define JY91_WRAP_BOUNDARY_NEG  (-180.0f)

typedef struct {
    float roll;           /* degrees  (-180 ~ +180) */
    float pitch;          /* degrees  (-180 ~ +180) */
    float yaw;            /* degrees  (-180 ~ +180, 0 at power-up) */
    float rel_yaw;        /* relative yaw, zeroed at first valid reading */
    float yaw_offset;     /* yaw snapshot at init */
    uint8_t initialized;  /* 1 after first valid packet */
    uint16_t valid_cnt;   /* count of valid angle packets received */
    uint16_t err_cnt;     /* count of checksum failures */
} jy91_t;

extern void jy91_init(jy91_t *jy91);
extern void jy91_idle_callback(void);  /* called from USART2 ISR, does all parsing */
#endif /* 0 — JY91 disabled */

#endif /* __JY91_H__ */
