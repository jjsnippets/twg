#define _POSIX_C_SOURCE 200809L

#include "demo_servo.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define PWM_PERIOD_NS   20000000L
#define DEMO_STEP_NS    UINT64_C(20000000)   /* 50 Hz update */
#define DEMO_PERIOD_SLOW_SEC 3.5             /* slowest sweep period */
#define DEMO_PERIOD_FAST_SEC 1.5             /* fastest sweep period */
#define DEMO_RAMP_SEC        20.0            /* seconds from slow to fast (and back) */
#define DEMO_TWO_PI     6.28318530717958647692

static bool write_text(const char *path, const char *value)
{
    int fd = open(path, O_WRONLY);
    if (fd < 0) {
        return false;
    }

    size_t len = strlen(value);
    ssize_t written = write(fd, value, len);
    int saved = errno;
    close(fd);
    errno = saved;

    return written == (ssize_t)len;
}

static bool write_long(const char *path, long value)
{
    char buf[32];
    int n = snprintf(buf, sizeof(buf), "%ld", value);
    if (n <= 0 || (size_t)n >= sizeof(buf)) {
        errno = EINVAL;
        return false;
    }
    return write_text(path, buf);
}

static void sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

static void write_angle_deg(DemoServo *servo, double angle_deg)
{
    if (angle_deg < DEMO_SERVO_MIN_DEG) {
        angle_deg = DEMO_SERVO_MIN_DEG;
    } else if (angle_deg > DEMO_SERVO_MAX_DEG) {
        angle_deg = DEMO_SERVO_MAX_DEG;
    }

    servo->angle_deg = (int)lround(angle_deg);

    if (!servo->opened) {
        return;
    }

    double pulse_us = servo->center_us + angle_deg * servo->us_per_deg;
    long duty_ns = lround(pulse_us * 1000.0);

    if (duty_ns < 500000L) {
        duty_ns = 500000L;
    } else if (duty_ns > 2500000L) {
        duty_ns = 2500000L;
    }

    (void)write_long(servo->duty_path, duty_ns);
}

bool demo_servo_open(DemoServo *servo, int chip, int channel,
                     double center_us, double us_per_deg)
{
    char export_path[128];

    if (servo == NULL) {
        return false;
    }

    memset(servo, 0, sizeof(*servo));
    servo->center_us = center_us;
    servo->us_per_deg = us_per_deg;

    snprintf(export_path, sizeof(export_path),
             "/sys/class/pwm/pwmchip%d/export", chip);
    snprintf(servo->base, sizeof(servo->base),
             "/sys/class/pwm/pwmchip%d/pwm%d", chip, channel);
    snprintf(servo->period_path, sizeof(servo->period_path),
             "%s/period", servo->base);
    snprintf(servo->duty_path, sizeof(servo->duty_path),
             "%s/duty_cycle", servo->base);
    snprintf(servo->enable_path, sizeof(servo->enable_path),
             "%s/enable", servo->base);

    if (access(servo->base, F_OK) != 0) {
        if (!write_long(export_path, channel) && errno != EBUSY) {
            return false;
        }
        sleep_ms(100);
    }

    (void)write_long(servo->enable_path, 0);

    if (!write_long(servo->period_path, PWM_PERIOD_NS)) {
        return false;
    }

    long neutral_ns = lround(servo->center_us * 1000.0);
    if (!write_long(servo->duty_path, neutral_ns)) {
        return false;
    }

    if (!write_long(servo->enable_path, 1)) {
        return false;
    }

    servo->opened = true;
    write_angle_deg(servo, 0.0);
    return true;
}

void demo_servo_apply(DemoServo *servo, DemoServoCmd cmd, uint64_t now_ns)
{
    if (servo == NULL || cmd == DEMO_SERVO_CMD_NONE) {
        return;
    }

    switch (cmd) {
    case DEMO_SERVO_CMD_DEC:
        servo->demo_mode = false;
        write_angle_deg(servo, (double)(servo->angle_deg - 1));
        break;

    case DEMO_SERVO_CMD_INC:
        servo->demo_mode = false;
        write_angle_deg(servo, (double)(servo->angle_deg + 1));
        break;

    case DEMO_SERVO_CMD_RESET:
        servo->demo_mode = false;
        write_angle_deg(servo, 0.0);
        break;

    case DEMO_SERVO_CMD_TOGGLE_DEMO:
        servo->demo_mode = !servo->demo_mode;
        if (servo->demo_mode) {
            double ratio = (double)servo->angle_deg / (double)DEMO_SERVO_MAX_DEG;
            if (ratio < -1.0) ratio = -1.0;
            if (ratio > 1.0) ratio = 1.0;
            servo->demo_phase = asin(ratio);
            servo->demo_t0_ns = now_ns;
            servo->demo_last_ns = now_ns;
        }
        servo->next_step_ns = now_ns + DEMO_STEP_NS;
        break;

    default:
        break;
    }
}

void demo_servo_service(DemoServo *servo, uint64_t now_ns)
{
    if (servo == NULL || !servo->demo_mode || now_ns < servo->next_step_ns) {
        return;
    }

    double dt = (double)(now_ns - servo->demo_last_ns) * 1e-9;
    double elapsed_sec = (double)(now_ns - servo->demo_t0_ns) * 1e-9;
    double cycle_pos = fmod(elapsed_sec, 2.0 * DEMO_RAMP_SEC);
    double u = (cycle_pos <= DEMO_RAMP_SEC)
                   ? (cycle_pos / DEMO_RAMP_SEC)
                   : (2.0 - cycle_pos / DEMO_RAMP_SEC);
    double period = DEMO_PERIOD_SLOW_SEC +
                    u * (DEMO_PERIOD_FAST_SEC - DEMO_PERIOD_SLOW_SEC);

    servo->demo_phase = fmod(servo->demo_phase + (DEMO_TWO_PI * dt / period),
                             DEMO_TWO_PI);
    servo->demo_last_ns = now_ns;

    double angle = (double)DEMO_SERVO_MAX_DEG * sin(servo->demo_phase);

    write_angle_deg(servo, angle);
    servo->next_step_ns = now_ns + DEMO_STEP_NS;
}

void demo_servo_close(DemoServo *servo)
{
    if (servo == NULL || !servo->opened) {
        return;
    }

    servo->demo_mode = false;
    write_angle_deg(servo, 0.0);
    sleep_ms(200);
    (void)write_long(servo->enable_path, 0);
    servo->opened = false;
}
