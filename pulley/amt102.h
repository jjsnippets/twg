// pulley/amt102.h
/*
 * amt102.h - AMT102-V incremental encoder reader for pulley controller
 *            (libgpiod v1.6+ event API, A/B channels only)
 *
 * Wiring (BCM numbering):
 *   encoder A -> 1k / level-shifter -> BCM 17 (header pin 11)
 *   encoder B -> 1k / level-shifter -> BCM 27 (header pin 13)
 *   encoder 5V -> Pi 5V rail, encoder G -> Pi GND (common ground)
 *
 * Resolution: AMT102 DIP preset 2048 PPR -> 8192 x4 counts per rev.
 */

#ifndef AMT102_H
#define AMT102_H

#include <stdbool.h>
#include <stdint.h>

/* 2048 PPR x 4 edges per cycle (update if DIP switches are changed) */
#define AMT102_COUNTS_PER_REV 8192

typedef struct amt102 amt102_t;

typedef struct {
    int64_t  count;             /* net x4 counts since open */
    uint64_t a_edges;           /* both-edge events seen on A */
    uint64_t b_edges;           /* both-edge events seen on B */
    uint64_t invalid;           /* illegal quadrature transitions */
    bool     synced;            /* both line levels known */
    bool     bias_fallback;     /* kernel rejected bias-disable flag */
    uint64_t last_event_ts_ns;  /* kernel timestamp of newest event */
} amt102_state_t;

int  amt102_open(amt102_t **enc);
void amt102_close(amt102_t *enc);
int  amt102_poll(amt102_t *enc, int timeout_ms);
void amt102_get_state(const amt102_t *enc, amt102_state_t *out);

#endif /* AMT102_H */
