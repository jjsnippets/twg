#ifndef DEMO_SERVO_H
#define DEMO_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define DEMO_SERVO_MIN_DEG      (-15)
#define DEMO_SERVO_MAX_DEG      (15)
#define DEMO_SERVO_CENTER_US    1520.0
#define DEMO_SERVO_US_PER_DEG   10.0

typedef enum {
    DEMO_SERVO_CMD_NONE = 0,
    DEMO_SERVO_CMD_DEC = 1,
    DEMO_SERVO_CMD_INC = 2,
    DEMO_SERVO_CMD_RESET = 3,
    DEMO_SERVO_CMD_TOGGLE_DEMO = 4
} DemoServoCmd;

typedef struct {
    char base[128];
    char period_path[160];
    char duty_path[160];
    char enable_path[160];
    double center_us;
    double us_per_deg;
    int angle_deg;
    bool demo_mode;
    double demo_phase;
    uint64_t demo_t0_ns;
    uint64_t demo_last_ns;
    uint64_t next_step_ns;
    bool opened;
} DemoServo;

bool demo_servo_open(DemoServo *servo, int chip, int channel,
                     double center_us, double us_per_deg);
void demo_servo_apply(DemoServo *servo, DemoServoCmd cmd, uint64_t now_ns);
void demo_servo_service(DemoServo *servo, uint64_t now_ns);
void demo_servo_close(DemoServo *servo);

#endif /* DEMO_SERVO_H */
