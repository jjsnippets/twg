#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define PWM_PERIOD_NS      20000000L   /* 50 Hz (20 ms) */
#define DEFAULT_CENTER_US  1520.0      /* Futaba neutral */
#define DEFAULT_US_PER_DEG 10.0        /* Safe starting scale; calibrate on bench */
#define MIN_ANGLE_DEG      (-15)
#define MAX_ANGLE_DEG      (15)
#define DEMO_STEP_MS       80          /* 1 deg every 80 ms (~2.4 s full sweep) */

static volatile sig_atomic_t g_stop = 0;
static struct termios g_orig_termios;
static bool g_termios_saved = false;

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static void restore_terminal(void)
{
    if (g_termios_saved) {
        tcsetattr(STDIN_FILENO, TCSANOW, &g_orig_termios);
        g_termios_saved = false;
    }
}

static bool set_raw_terminal(void)
{
    struct termios raw;

    if (tcgetattr(STDIN_FILENO, &g_orig_termios) != 0) {
        return false;
    }

    g_termios_saved = true;
    raw = g_orig_termios;
    raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;

    return tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
}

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

typedef struct {
    char base[128];
    char period_path[160];
    char duty_path[160];
    char enable_path[160];
    double center_us;
    double us_per_deg;
    bool exported;
} ServoPwm;

static bool pwm_init(ServoPwm *pwm, int chip, int channel,
                     double center_us, double us_per_deg)
{
    char export_path[128];

    memset(pwm, 0, sizeof(*pwm));
    pwm->center_us = center_us;
    pwm->us_per_deg = us_per_deg;

    snprintf(export_path, sizeof(export_path),
             "/sys/class/pwm/pwmchip%d/export", chip);
    snprintf(pwm->base, sizeof(pwm->base),
             "/sys/class/pwm/pwmchip%d/pwm%d", chip, channel);
    snprintf(pwm->period_path, sizeof(pwm->period_path),
             "%s/period", pwm->base);
    snprintf(pwm->duty_path, sizeof(pwm->duty_path),
             "%s/duty_cycle", pwm->base);
    snprintf(pwm->enable_path, sizeof(pwm->enable_path),
             "%s/enable", pwm->base);

    if (access(pwm->base, F_OK) != 0) {
        if (!write_long(export_path, channel) && errno != EBUSY) {
            perror("pwm export");
            return false;
        }
        pwm->exported = true;
        sleep_ms(100);
    }

    (void)write_long(pwm->enable_path, 0);

    if (!write_long(pwm->period_path, PWM_PERIOD_NS)) {
        perror("pwm period");
        return false;
    }

    long neutral_ns = lround(pwm->center_us * 1000.0);
    if (!write_long(pwm->duty_path, neutral_ns)) {
        perror("pwm duty_cycle");
        return false;
    }

    if (!write_long(pwm->enable_path, 1)) {
        perror("pwm enable");
        return false;
    }

    return true;
}

static long pwm_set_angle(const ServoPwm *pwm, int angle_deg)
{
    if (angle_deg < MIN_ANGLE_DEG) {
        angle_deg = MIN_ANGLE_DEG;
    } else if (angle_deg > MAX_ANGLE_DEG) {
        angle_deg = MAX_ANGLE_DEG;
    }

    double pulse_us = pwm->center_us + (double)angle_deg * pwm->us_per_deg;
    long duty_ns = lround(pulse_us * 1000.0);

    if (duty_ns < 500000L) {
        duty_ns = 500000L;
    } else if (duty_ns > 2500000L) {
        duty_ns = 2500000L;
    }

    if (!write_long(pwm->duty_path, duty_ns)) {
        perror("pwm duty_cycle");
    }

    return duty_ns / 1000L;
}

static void pwm_close(const ServoPwm *pwm)
{
    (void)pwm_set_angle(pwm, 0);
    sleep_ms(200);
    (void)write_long(pwm->enable_path, 0);
}

static void print_status(int angle_deg, long pulse_us, bool demo_mode)
{
    printf("\rAngle: %+3d deg  |  Pulse: %4ld us  |  Mode: %-6s",
           angle_deg, pulse_us, demo_mode ? "DEMO" : "MANUAL");
    fflush(stdout);
}

int main(int argc, char **argv)
{
    int chip = 0;
    int channel = 0;
    double center_us = DEFAULT_CENTER_US;
    double us_per_deg = DEFAULT_US_PER_DEG;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--chip") == 0 && i + 1 < argc) {
            chip = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--center") == 0 && i + 1 < argc) {
            center_us = atof(argv[++i]);
        } else if (strcmp(argv[i], "--us-per-deg") == 0 && i + 1 < argc) {
            us_per_deg = atof(argv[++i]);
        } else {
            fprintf(stderr,
                    "Usage: %s [--chip 0] [--center 1520] [--us-per-deg 10]\n",
                    argv[0]);
            return EXIT_FAILURE;
        }
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    ServoPwm pwm;
    if (!pwm_init(&pwm, chip, channel, center_us, us_per_deg)) {
        fprintf(stderr,
                "Failed to initialize /sys/class/pwm/pwmchip%d/pwm%d.\n"
                "Check dtoverlay=pwm,pin=12,func=4 in config.txt and run with sudo.\n",
                chip, channel);
        return EXIT_FAILURE;
    }

    if (!set_raw_terminal()) {
        perror("termios");
        pwm_close(&pwm);
        return EXIT_FAILURE;
    }

    int angle = 0;
    int demo_dir = 1;
    bool demo_mode = false;
    long pulse_us = pwm_set_angle(&pwm, angle);

    printf("Futaba RS304MD PWM test (GPIO 12 / Pin 32, clamped to [%d, %+d] deg)\n",
           MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    printf("Keys: ',' = -1 deg | '.' = +1 deg | 'r' = reset 0 | 'd' = demo sweep | 'x' = quit\n");
    print_status(angle, pulse_us, demo_mode);

    while (!g_stop) {
        struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };
        int rc = poll(&pfd, 1, demo_mode ? DEMO_STEP_MS : 100);

        if (rc < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }

        if (rc > 0 && (pfd.revents & POLLIN)) {
            char ch;
            if (read(STDIN_FILENO, &ch, 1) == 1) {
                if (ch == 'x' || ch == 'X') {
                    break;
                } else if (ch == ',') {
                    demo_mode = false;
                    if (angle > MIN_ANGLE_DEG) {
                        angle -= 1;
                    }
                    pulse_us = pwm_set_angle(&pwm, angle);
                    print_status(angle, pulse_us, demo_mode);
                } else if (ch == '.') {
                    demo_mode = false;
                    if (angle < MAX_ANGLE_DEG) {
                        angle += 1;
                    }
                    pulse_us = pwm_set_angle(&pwm, angle);
                    print_status(angle, pulse_us, demo_mode);
                } else if (ch == 'r' || ch == 'R') {
                    demo_mode = false;
                    angle = 0;
                    pulse_us = pwm_set_angle(&pwm, angle);
                    print_status(angle, pulse_us, demo_mode);
                } else if (ch == 'd' || ch == 'D') {
                    demo_mode = !demo_mode;
                    print_status(angle, pulse_us, demo_mode);
                }
            }
        } else if (demo_mode) {
            angle += demo_dir;
            if (angle >= MAX_ANGLE_DEG) {
                angle = MAX_ANGLE_DEG;
                demo_dir = -1;
            } else if (angle <= MIN_ANGLE_DEG) {
                angle = MIN_ANGLE_DEG;
                demo_dir = 1;
            }
            pulse_us = pwm_set_angle(&pwm, angle);
            print_status(angle, pulse_us, demo_mode);
        }
    }

    printf("\nReturning to 0 deg and disabling PWM...\n");
    restore_terminal();
    pwm_close(&pwm);
    return EXIT_SUCCESS;
}
