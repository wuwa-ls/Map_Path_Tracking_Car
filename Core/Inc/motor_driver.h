#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdint.h>

#define DRIVER_ADDR_RIGHT  0x01
#define DRIVER_ADDR_LEFT   0x02

extern void motor_init(void);

extern uint8_t motor_get_fault_code(uint8_t addr, uint16_t *fault_code);

extern uint8_t motor_reset_fault(uint8_t addr);

extern uint8_t motor_read_mode(uint8_t addr, uint16_t *mode_reg);

extern uint8_t motor_speed_mode_set(uint8_t addr,
                                    int16_t speed1, int16_t speed2,
                                    uint16_t acc1, uint16_t acc2,
                                    uint8_t enable1, uint8_t enable2);

extern void motor_set_speed1(uint8_t addr, int16_t rpm);

extern void motor_set_speed2(uint8_t addr, int16_t rpm);

extern uint8_t motor_set_speed_both(uint8_t addr, int16_t speed1, int16_t speed2);

extern uint8_t motor_read_speed(uint8_t addr, int16_t *speed1, int16_t *speed2);

extern volatile uint32_t motor_rx_ok_cnt;
extern volatile uint32_t motor_rx_timeout_cnt;
extern volatile uint32_t motor_rx_crc_err_cnt;

#endif
