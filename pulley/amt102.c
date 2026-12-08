// pulley/amt102.c
/*
 * amt102.c - AMT102-V incremental encoder reader (libgpiod v1.6+, A/B only)
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <gpiod.h>

#include "amt102.h"
#include "quad_decode.h"

#define AMT102_GPIOCHIP  "gpiochip0"
#define AMT102_LINE_A    16     /* BCM 16, header pin 36 */
#define AMT102_LINE_B    20     /* BCM 20, header pin 38 */

#define AMT102_MAX_BATCH 64
#define AMT102_EV_MAX    256

struct amt102 {
    struct gpiod_chip *chip;
    struct gpiod_line *la, *lb;
    int                fd_a, fd_b;
    quad_decoder_t     dec;
    int                last_a, last_b;
    bool               bias_fallback;
    uint64_t           a_edges, b_edges;
    uint64_t           last_event_ts_ns;
};

struct amt_event {
    uint64_t ts_ns;
    int      line;              /* 0 = A, 1 = B */
    int      rising;
};

static uint64_t ts_to_ns(const struct timespec *ts)
{
    return (uint64_t)ts->tv_sec * 1000000000ull + (uint64_t)ts->tv_nsec;
}

static int ev_cmp(const void *pa, const void *pb)
{
    const struct amt_event *a = pa;
    const struct amt_event *b = pb;

    if (a->ts_ns != b->ts_ns)
        return (a->ts_ns < b->ts_ns) ? -1 : 1;
    return a->line - b->line;
}

static int request_line(struct gpiod_line *line, bool bias_disable)
{
    struct gpiod_line_request_config cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.consumer     = "amt102";
    cfg.request_type = GPIOD_LINE_REQUEST_EVENT_BOTH_EDGES;
    if (bias_disable)
        cfg.flags = GPIOD_LINE_REQUEST_FLAG_BIAS_DISABLE;

    return gpiod_line_request(line, &cfg, 0);
}

static void process_event(struct amt102 *e, const struct amt_event *ev)
{
    e->last_event_ts_ns = ev->ts_ns;

    if (ev->line == 0) {
        e->a_edges++;
        e->last_a = ev->rising ? 1 : 0;
    } else {
        e->b_edges++;
        e->last_b = ev->rising ? 1 : 0;
    }

    if (e->last_a >= 0 && e->last_b >= 0)
        quad_decode_step(&e->dec, e->last_a, e->last_b);
}

static int drain_line(struct amt102 *e, int line_idx,
                      struct amt_event *ev, int *nev)
{
    struct gpiod_line_event glev[AMT102_MAX_BATCH];
    struct gpiod_line *line = (line_idx == 0) ? e->la : e->lb;
    int fd = (line_idx == 0) ? e->fd_a : e->fd_b;

    for (;;) {
        struct pollfd pfd;
        int n, i;

        if (*nev >= AMT102_EV_MAX)
            break;

        pfd.fd      = fd;
        pfd.events  = POLLIN;
        pfd.revents = 0;
        if (poll(&pfd, 1, 0) <= 0)
            break;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
            return -1;

        n = gpiod_line_event_read_multiple(line, glev, AMT102_MAX_BATCH);
        if (n < 0)
            return (errno == EAGAIN) ? 0 : -1;
        if (n == 0)
            break;

        for (i = 0; i < n; i++) {
            if (*nev >= AMT102_EV_MAX)
                break;
            ev[*nev].ts_ns  = ts_to_ns(&glev[i].ts);
            ev[*nev].line   = line_idx;
            ev[*nev].rising =
                (glev[i].event_type == GPIOD_LINE_EVENT_RISING_EDGE);
            (*nev)++;
        }
    }
    return 0;
}

static int poll_once(struct amt102 *e, int timeout_ms, int *total)
{
    struct pollfd pfd[2];
    struct amt_event ev[AMT102_EV_MAX];
    int nev = 0;
    int rc, i, line;

    pfd[0].fd      = e->fd_a;
    pfd[1].fd      = e->fd_b;
    pfd[0].events  = POLLIN;
    pfd[1].events  = POLLIN;

    rc = poll(pfd, 2, timeout_ms);
    if (rc < 0)
        return (errno == EINTR) ? 0 : -1;
    if (rc == 0)
        return 0;

    for (i = 0; i < 2; i++)
        if (pfd[i].revents & (POLLERR | POLLHUP | POLLNVAL))
            return -1;

    for (line = 0; line < 2; line++) {
        if (pfd[line].revents & POLLIN) {
            if (drain_line(e, line, ev, &nev) < 0)
                return -1;
        }
    }

    if (nev == 0)
        return 0;

    qsort(ev, (size_t)nev, sizeof(ev[0]), ev_cmp);
    for (i = 0; i < nev; i++)
        process_event(e, &ev[i]);

    *total += nev;
    return 1;
}

int amt102_poll(amt102_t *e, int timeout_ms)
{
    int total = 0;

    for (;;) {
        int rc = poll_once(e, total ? 0 : timeout_ms, &total);
        if (rc < 0)
            return -1;
        if (rc == 0)
            break;
    }
    return total;
}

int amt102_open(amt102_t **enc_out)
{
    struct amt102 *e;
    int rc;

    *enc_out = NULL;

    e = calloc(1, sizeof(*e));
    if (!e) {
        errno = ENOMEM;
        return -1;
    }
    e->last_a = -1;
    e->last_b = -1;
    quad_decode_init(&e->dec);

    e->chip = gpiod_chip_open_by_name(AMT102_GPIOCHIP);
    if (!e->chip)
        goto fail;

    e->la = gpiod_chip_get_line(e->chip, AMT102_LINE_A);
    e->lb = gpiod_chip_get_line(e->chip, AMT102_LINE_B);
    if (!e->la || !e->lb)
        goto fail;

    if (gpiod_line_is_used(e->la) || gpiod_line_is_used(e->lb)) {
        errno = EBUSY;
        goto fail;
    }

    rc = request_line(e->la, true);
    if (rc < 0) {
        e->bias_fallback = true;
        rc = request_line(e->la, false);
        if (rc < 0)
            goto fail;
    }
    rc = request_line(e->lb, !e->bias_fallback);
    if (rc < 0)
        goto fail;

    e->fd_a = gpiod_line_event_get_fd(e->la);
    e->fd_b = gpiod_line_event_get_fd(e->lb);
    if (e->fd_a < 0 || e->fd_b < 0)
        goto fail;

    *enc_out = e;
    return 0;

fail:
    {
        int saved = errno;
        amt102_close(e);
        errno = saved ? saved : EIO;
    }
    return -1;
}

void amt102_close(struct amt102 *e)
{
    if (!e)
        return;
    if (e->la)
        gpiod_line_release(e->la);
    if (e->lb)
        gpiod_line_release(e->lb);
    if (e->chip)
        gpiod_chip_close(e->chip);
    free(e);
}

void amt102_get_state(const amt102_t *e, amt102_state_t *out)
{
    out->count            = e->dec.count;
    out->a_edges          = e->a_edges;
    out->b_edges          = e->b_edges;
    out->invalid          = e->dec.invalid;
    out->synced           = (e->last_a >= 0 && e->last_b >= 0);
    out->bias_fallback    = e->bias_fallback;
    out->last_event_ts_ns = e->last_event_ts_ns;
}
