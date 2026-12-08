// pulley/motor.h
/*
 * motor.h - TB6612FNG driver (Hardware PWM0 on BCM 12 + libgpiod v1 GPIO)
 *
 * Wiring (BCM numbering):
 *   PWMA (/PWMB) -> BCM 12 (Pin 32, Hardware PWM0 via dtoverlay=pwm,pin=12,func=4)
 *   AIN1 (/BIN1) -> BCM 6  (Pin 31)
 *   AIN2 (/BIN2) -> BCM 5  (Pin 29)
 *   STBY         -> BCM 13 (Pin 33)
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>

typedef enum {
    MOTOR_DIR_COAST = 0,
    MOTOR_DIR_FWD   = 1,
    MOTOR_DIR_REV   = 2
} motor_dir_t;

typedef struct motor motor_t;

int  motor_open(motor_t **m_out);
void motor_close(motor_t *m);
int  motor_set_dir(motor_t *m, motor_dir_t dir);
int  motor_set_duty(motor_t *m, double duty);      /* 0.0 to 1.0 */
int  motor_standby(motor_t *m, bool in_standby);   /* true = STBY LOW (off) */

#endif /* MOTOR_H */
