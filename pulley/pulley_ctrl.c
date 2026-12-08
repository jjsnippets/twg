// pulley/pulley_ctrl.c
/*
 * pulley_ctrl.c - Interactive PI speed controller for the pulley motor
 *
 * Controls (single keypress, no Enter required):
 *   ,  decrease target speed by 0.05 m/s
 *   .  increase target speed by 0.05 m/s (up to 3.00 m/s)
 *   s  stop motor (PWM=0, STBY=LOW)
 *   p  resume motor (gentle ramp back to target)
 *   r  reverse direction (gentle ramp through zero)
 *   q  quit cleanly
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "amt102.h"
#include "motor.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* --- Mechanical constants (update once capstan is finalized) --- */
#define CAPSTAN_EFF_DIAMETER_M  0.060   /* placeholder: 60 mm pitch diameter */
#define GEAR_RATIO              1.0     /* motor_rpm / capstan_rpm */

/* --- Speed and ramp limits --- */
#define SPEED_STEP_MPS          0.05
#define SPEED_MAX_MPS           3.00
#define RAMP_RATE_MPS_S         0.50    /* gentle accel/decel for TB6612FNG */

/* --- Control loop timing --- */
#define CTRL_DT_MS              20      /* 50 Hz PI loop */
#define PRINT_EVERY_TICKS       5       /* 10 Hz terminal refresh */
#define REV_ZERO_RPM_THRESH     15.0    /* wait until below this RPM to flip */
#define REV_DWELL_TICKS         8       /* ~160 ms dwell at zero before flip */

/* --- Initial conservative PI gains (in duty per RPM) --- */
#define PI_KP                   0.0005
#define PI_KI                   0.0002

typedef enum {
    STATE_RUN = 0,
    STATE_STOP,
    STATE_REVERSING
} ctrl_state_t;

static volatile sig_atomic_t g_quit = 0;
static struct termios g_orig_term;
static bool g_term_raw = false;

static void handle_signal(int sig)
{
    (void)sig;
    g_quit = 1;
}

static void term_restore(void)
{
    if (g_term_raw) {
        tcsetattr(STDIN_FILENO, TCSANOW, &g_orig_term);
        g_term_raw = false;
    }
}

static int term_set_raw(void)
{
    struct termios raw;

    if (tcgetattr(STDIN_FILENO, &g_orig_term) < 0)
        return -1;
    raw = g_orig_term;
    raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
    raw.c_cc[VMIN]  = 0;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) < 0)
        return -1;
    g_term_raw = true;
    return 0;
}

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static double mps_to_rpm(double mps)
{
    double circ = M_PI * CAPSTAN_EFF_DIAMETER_M;
    return (mps / circ) * 60.0 * GEAR_RATIO;
}

static double rpm_to_mps(double rpm)
{
    double circ = M_PI * CAPSTAN_EFF_DIAMETER_M;
    return (rpm / (60.0 * GEAR_RATIO)) * circ;
}

static const char *state_label(ctrl_state_t st, motor_dir_t dir)
{
    if (st == STATE_STOP)
        return "STOP";
    if (st == STATE_REVERSING)
        return "REVERSING";
    return (dir == MOTOR_DIR_REV) ? "RUN REV" : "RUN FWD";
}

int main(void)
{
    amt102_t *enc = NULL;
    motor_t  *mot = NULL;
    amt102_state_t st;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    if (amt102_open(&enc) < 0) {
        fprintf(stderr, "amt102_open failed: %s\n", strerror(errno));
        return 1;
    }
    if (motor_open(&mot) < 0) {
        fprintf(stderr, "motor_open failed: %s\n", strerror(errno));
        amt102_close(enc);
        return 1;
    }
    if (term_set_raw() < 0) {
        fprintf(stderr, "term_set_raw failed: %s\n", strerror(errno));
        motor_close(mot);
        amt102_close(enc);
        return 1;
    }

    printf("Pulley Motor Controller (starts at 0 RPM)\n");
    printf("Controls: [,] -0.05 m/s | [.] +0.05 m/s | [s] stop | [p] resume | [r] reverse | [q] quit\n\n");
    printf("[Targ] 0.00 m/s |    0 RPM | PWM :   0.0%% | RUN FWD\n");
    printf("[Meas] 0.00 m/s |    0 RPM | Inv : 0\n");
    fflush(stdout);

    ctrl_state_t state   = STATE_RUN;
    motor_dir_t  dir     = MOTOR_DIR_FWD;
    double target_mps    = 0.0;
    double ramp_mps      = 0.0;
    double integral      = 0.0;
    double duty          = 0.0;
    int    rev_dwell     = 0;
    int    tick          = 0;

    motor_set_dir(mot, dir);
    motor_standby(mot, true);

    amt102_get_state(enc, &st);
    int64_t  prev_count  = st.count;
    uint64_t prev_ns     = now_ns();

    while (!g_quit) {
        /* 1. Poll encoder for one control interval */
        if (amt102_poll(enc, CTRL_DT_MS) < 0 && errno != EINTR)
            break;

        /* 2. Read any pending keypresses */
        char ch;
        while (read(STDIN_FILENO, &ch, 1) == 1) {
            if (ch == ',') {
                target_mps -= SPEED_STEP_MPS;
                if (target_mps < 0.0)
                    target_mps = 0.0;
            } else if (ch == '.') {
                target_mps += SPEED_STEP_MPS;
                if (target_mps > SPEED_MAX_MPS)
                    target_mps = SPEED_MAX_MPS;
            } else if (ch == 's' || ch == 'S') {
                state    = STATE_STOP;
                ramp_mps = 0.0;
                integral = 0.0;
                duty     = 0.0;
                motor_set_duty(mot, 0.0);
                motor_standby(mot, true);
            } else if (ch == 'p' || ch == 'P') {
                if (state == STATE_STOP) {
                    state    = STATE_RUN;
                    ramp_mps = 0.0;
                    integral = 0.0;
                    motor_set_dir(mot, dir);
                }
            } else if (ch == 'r' || ch == 'R') {
                if (state == STATE_STOP || (ramp_mps <= 0.0 && duty <= 0.0)) {
                    dir = (dir == MOTOR_DIR_FWD) ? MOTOR_DIR_REV : MOTOR_DIR_FWD;
                    motor_set_dir(mot, dir);
                } else if (state == STATE_RUN) {
                    state     = STATE_REVERSING;
                    rev_dwell = 0;
                }
            } else if (ch == 'q' || ch == 'Q') {
                g_quit = 1;
            }
        }

        /* 3. Compute elapsed time and measured speed */
        uint64_t t_ns = now_ns();
        double dt_s = (double)(t_ns - prev_ns) * 1e-9;
        if (dt_s < 0.005)
            continue;
        prev_ns = t_ns;

        amt102_get_state(enc, &st);
        int64_t dc = st.count - prev_count;
        prev_count = st.count;

        double meas_rpm = ((double)dc / (double)AMT102_COUNTS_PER_REV) * (60.0 / dt_s);
        double meas_mps = rpm_to_mps(meas_rpm);

        /* 4. State machine and PI update */
        double max_step = RAMP_RATE_MPS_S * dt_s;

        if (state == STATE_STOP) {
            duty = 0.0;
            motor_set_duty(mot, 0.0);
            motor_standby(mot, true);
        } else if (state == STATE_REVERSING) {
            ramp_mps -= max_step;
            if (ramp_mps <= 0.0) {
                ramp_mps = 0.0;
                integral = 0.0;
                duty     = 0.0;
                motor_set_duty(mot, 0.0);

                if (fabs(meas_rpm) < REV_ZERO_RPM_THRESH) {
                    rev_dwell++;
                    if (rev_dwell >= REV_DWELL_TICKS) {
                        dir = (dir == MOTOR_DIR_FWD) ? MOTOR_DIR_REV : MOTOR_DIR_FWD;
                        motor_set_dir(mot, dir);
                        state = STATE_RUN;
                    }
                } else {
                    rev_dwell = 0;
                }
            } else {
                double ramp_rpm = mps_to_rpm(ramp_mps);
                double err      = ramp_rpm - fabs(meas_rpm);
                integral       += err * dt_s;
                double out      = PI_KP * err + PI_KI * integral;
                if (out < 0.0) {
                    out = 0.0;
                    if (err < 0.0) integral -= err * dt_s;
                } else if (out > 1.0) {
                    out = 1.0;
                    if (err > 0.0) integral -= err * dt_s;
                }
                duty = out;
                motor_standby(mot, false);
                motor_set_duty(mot, duty);
            }
        } else { /* STATE_RUN */
            if (ramp_mps < target_mps) {
                ramp_mps += max_step;
                if (ramp_mps > target_mps)
                    ramp_mps = target_mps;
            } else if (ramp_mps > target_mps) {
                ramp_mps -= max_step;
                if (ramp_mps < target_mps)
                    ramp_mps = target_mps;
            }

            if (target_mps <= 0.0 && ramp_mps <= 0.0) {
                integral = 0.0;
                duty     = 0.0;
                motor_set_duty(mot, 0.0);
                motor_standby(mot, true);
            } else {
                double ramp_rpm = mps_to_rpm(ramp_mps);
                double err      = ramp_rpm - fabs(meas_rpm);
                integral       += err * dt_s;
                double out      = PI_KP * err + PI_KI * integral;
                if (out < 0.0) {
                    out = 0.0;
                    if (err < 0.0) integral -= err * dt_s;
                } else if (out > 1.0) {
                    out = 1.0;
                    if (err > 0.0) integral -= err * dt_s;
                }
                duty = out;
                motor_standby(mot, false);
                motor_set_duty(mot, duty);
            }
        }

        /* 5. Redraw 2-line status at ~10 Hz */
        tick++;
        if (tick >= PRINT_EVERY_TICKS) {
            tick = 0;
            double targ_rpm = mps_to_rpm(target_mps);
            printf("\033[2A");
            printf("\r\033[K[Targ] %.2f m/s | %4.0f RPM | PWM : %5.1f%% | %s\n",
                   target_mps, targ_rpm, duty * 100.0, state_label(state, dir));
            printf("\r\033[K[Meas] %.2f m/s | %4.0f RPM | Inv : %llu | A:%llu B:%llu\n",
                   fabs(meas_mps), fabs(meas_rpm),
                   (unsigned long long)st.invalid,
                   (unsigned long long)st.a_edges,
                   (unsigned long long)st.b_edges);
            fflush(stdout);
        }
    }

    motor_close(mot);
    amt102_close(enc);
    term_restore();
    printf("\nStopped cleanly.\n");
    return 0;
}
