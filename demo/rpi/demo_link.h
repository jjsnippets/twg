#ifndef DEMO_LINK_H
#define DEMO_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include <pthread.h>

#include "demo_imu.h"
#include "demo_servo.h"

#define DEMO_DEFAULT_PORT 8765u
#define DEMO_SERVO_QUEUE_CAP 8u

typedef struct {
    pthread_t thread;
    pthread_mutex_t mutex;

    DemoImuSnapshot latest;
    int servo_angle;
    bool servo_demo;
    uint64_t session_id;

    uint32_t pending_tare;
    DemoServoCmd servo_queue[DEMO_SERVO_QUEUE_CAP];
    unsigned servo_head;
    unsigned servo_tail;
    int listener;

    bool running;
    bool exit_requested;
    bool tare_pending;
    bool started;
} DemoLink;

bool demo_link_start(DemoLink *link, uint16_t port,
                     const DemoImuSnapshot *initial);

void demo_link_publish(DemoLink *link, const DemoImuSnapshot *snapshot,
                       int servo_angle, bool servo_demo);
bool demo_link_take_tare(DemoLink *link, uint32_t *request_id);
bool demo_link_take_servo(DemoLink *link, DemoServoCmd *cmd);
bool demo_link_exit_requested(DemoLink *link);

/* Call after sensor/servo cleanup; the worker then attempts to send BYE. */
void demo_link_stop(DemoLink *link);

#endif /* DEMO_LINK_H */