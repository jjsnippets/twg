// pulley/motor.c
/*
 * motor.c - TB6612FNG driver implementation
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <gpiod.h>

#include "motor.h"

#define MOTOR_GPIOCHIP      "gpiochip0"
#define MOTOR_LINE_AIN1     6       /* BCM 6,  Pin 31 */
#define MOTOR_LINE_AIN2     5       /* BCM 5,  Pin 29 */
#define MOTOR_LINE_STBY     13      /* BCM 13, Pin 33 */

#define PWM_EXPORT_PATH     "/sys/class/pwm/pwmchip0/export"
#define PWM_PERIOD_PATH     "/sys/class/pwm/pwmchip0/pwm0/period"
#define PWM_DUTY_PATH       "/sys/class/pwm/pwmchip0/pwm0/duty_cycle"
#define PWM_ENABLE_PATH     "/sys/class/pwm/pwmchip0/pwm0/enable"

/* 20 kHz PWM (50,000 ns period): silent and well under TB6612FNG 100 kHz max */
#define PWM_PERIOD_NS       50000L

struct motor {
    struct gpiod_chip *chip;
    struct gpiod_line *ain1;
    struct gpiod_line *ain2;
    struct gpiod_line *stby;
    int                duty_fd;
    bool               pwm_ready;
};

static int write_sysfs(const char *path, const char *val)
{
    int fd = open(path, O_WRONLY);
    if (fd < 0)
        return -1;

    ssize_t len = (ssize_t)strlen(val);
    ssize_t n   = write(fd, val, (size_t)len);
    int saved   = errno;
    close(fd);

    if (n != len) {
        errno = saved ? saved : EIO;
        return -1;
    }
    return 0;
}

static int export_pwm0(void)
{
    if (access(PWM_PERIOD_PATH, F_OK) != 0) {
        if (write_sysfs(PWM_EXPORT_PATH, "0") < 0 && errno != EBUSY)
            return -1;
    }

    /* Wait up to 300 ms for udev to apply permissions on pwm0/ */
    for (int i = 0; i < 30; i++) {
        if (access(PWM_DUTY_PATH, W_OK) == 0 &&
            access(PWM_PERIOD_PATH, W_OK) == 0 &&
            access(PWM_ENABLE_PATH, W_OK) == 0)
            return 0;
        struct timespec ts = { .tv_sec = 0, .tv_nsec = 10000000L };
        nanosleep(&ts, NULL);
    }
    errno = EACCES;
    return -1;
}

int motor_open(motor_t **m_out)
{
    struct motor *m;
    char buf[32];

    *m_out = NULL;

    m = calloc(1, sizeof(*m));
    if (!m) {
        errno = ENOMEM;
        return -1;
    }
    m->duty_fd = -1;

    if (export_pwm0() < 0)
        goto fail;

    /* Disable before configuring period to avoid EINVAL if old duty > period */
    (void)write_sysfs(PWM_ENABLE_PATH, "0");
    (void)write_sysfs(PWM_DUTY_PATH, "0");

    snprintf(buf, sizeof(buf), "%ld", PWM_PERIOD_NS);
    if (write_sysfs(PWM_PERIOD_PATH, buf) < 0)
        goto fail;
    if (write_sysfs(PWM_DUTY_PATH, "0") < 0)
        goto fail;
    if (write_sysfs(PWM_ENABLE_PATH, "1") < 0)
        goto fail;

    m->duty_fd = open(PWM_DUTY_PATH, O_WRONLY);
    if (m->duty_fd < 0)
        goto fail;
    m->pwm_ready = true;

    m->chip = gpiod_chip_open_by_name(MOTOR_GPIOCHIP);
    if (!m->chip)
        goto fail;

    m->ain1 = gpiod_chip_get_line(m->chip, MOTOR_LINE_AIN1);
    m->ain2 = gpiod_chip_get_line(m->chip, MOTOR_LINE_AIN2);
    m->stby = gpiod_chip_get_line(m->chip, MOTOR_LINE_STBY);
    if (!m->ain1 || !m->ain2 || !m->stby)
        goto fail;

    /* Start safely in standby (STBY=0) and coast (AIN1=0, AIN2=0) */
    if (gpiod_line_request_output(m->ain1, "pulley_motor", 0) < 0)
        goto fail;
    if (gpiod_line_request_output(m->ain2, "pulley_motor", 0) < 0)
        goto fail;
    if (gpiod_line_request_output(m->stby, "pulley_motor", 0) < 0)
        goto fail;

    *m_out = m;
    return 0;

fail:
    {
        int saved = errno;
        motor_close(m);
        errno = saved ? saved : EIO;
    }
    return -1;
}

int motor_set_dir(motor_t *m, motor_dir_t dir)
{
    int v1 = 0, v2 = 0;

    if (dir == MOTOR_DIR_FWD) {
        v1 = 1;
        v2 = 0;
    } else if (dir == MOTOR_DIR_REV) {
        v1 = 0;
        v2 = 1;
    }

    if (gpiod_line_set_value(m->ain1, v1) < 0)
        return -1;
    if (gpiod_line_set_value(m->ain2, v2) < 0)
        return -1;
    return 0;
}

int motor_set_duty(motor_t *m, double duty)
{
    char buf[32];
    long duty_ns;

    if (duty < 0.0)
        duty = 0.0;
    if (duty > 1.0)
        duty = 1.0;

    duty_ns = (long)(duty * (double)PWM_PERIOD_NS + 0.5);
    int len = snprintf(buf, sizeof(buf), "%ld", duty_ns);

    if (pwrite(m->duty_fd, buf, (size_t)len, 0) != len)
        return -1;
    return 0;
}

int motor_standby(motor_t *m, bool in_standby)
{
    return gpiod_line_set_value(m->stby, in_standby ? 0 : 1);
}

void motor_close(motor_t *m)
{
    if (!m)
        return;

    if (m->pwm_ready) {
        (void)motor_set_duty(m, 0.0);
        (void)write_sysfs(PWM_ENABLE_PATH, "0");
    }
    if (m->duty_fd >= 0)
        close(m->duty_fd);

    if (m->stby) {
        (void)gpiod_line_set_value(m->stby, 0);
        gpiod_line_release(m->stby);
    }
    if (m->ain1) {
        (void)gpiod_line_set_value(m->ain1, 0);
        gpiod_line_release(m->ain1);
    }
    if (m->ain2) {
        (void)gpiod_line_set_value(m->ain2, 0);
        gpiod_line_release(m->ain2);
    }
    if (m->chip)
        gpiod_chip_close(m->chip);

    free(m);
}
