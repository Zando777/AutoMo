// SPDX-License-Identifier: GPL-3.0-only
// AutoMo USART2 profile for hoverboard-robotics 24955d6. No HAL dependencies.
#ifndef AUTOMO_H
#define AUTOMO_H
#include <stdint.h>
#include <string.h>

enum { AM_TIMEOUT_MS = 120, AM_INHIBIT = 0x8000, AM_MOTOR_ERROR = 0x4000 };

typedef struct {
    int16_t steer, speed;
    uint32_t last;
    uint8_t neutral;
} AmInput;

typedef struct {
    uint8_t buf[8], used;
    uint32_t last_byte;
} AmStream;

static inline uint16_t am_word(const uint8_t *p) {
    return p[0] | ((uint16_t)p[1] << 8);
}

static inline int am_ready(const volatile AmInput *in, uint32_t now) {
    return in->neutral == 3 && now - in->last < AM_TIMEOUT_MS;
}

// One writer (USART2 idle interrupt). Main takes an IRQ-masked snapshot.
// Never combine a partial frame with the tail of a command from a later cycle.
static inline void am_rx(AmStream *s, volatile AmInput *in, uint8_t byte, uint32_t now) {
    if (now - s->last_byte >= 10) s->used = 0;
    s->last_byte = now;
    s->buf[s->used++] = byte;
    if (s->used < 8) return;
    const uint16_t mark = am_word(s->buf), steer = am_word(s->buf+2);
    const uint16_t speed = am_word(s->buf+4), check = am_word(s->buf+6);
    if (mark != 0xabcd || (mark ^ steer ^ speed ^ check)) {
        memmove(s->buf, s->buf+1, 7);
        s->used = 7;
        return;
    }
    s->used = 0;
    if ((int16_t)steer < -40 || (int16_t)steer > 40 ||
        (int16_t)speed < -25 || (int16_t)speed > 25) {
        in->neutral = 0;
        return;
    }
    if (now - in->last >= AM_TIMEOUT_MS) in->neutral = 0;
    if (in->neutral < 3) {
        if (speed || steer) { in->neutral = 0; return; }
        // Three distinct neutral cycles, even with coalesced DMA data.
        if (in->neutral && now - in->last < 10) return;
        ++in->neutral;
    }
    in->last = now;
    in->steer = (int16_t)steer;
    in->speed = (int16_t)speed;
}

// The old >50 threshold was unreachable with our ±45 wheel command cap.
// An idle stream of neutral frames must still allow the board to shut down.
static inline int am_idle_expired(uint32_t *last_drive, uint32_t now, uint32_t timeout,
                                  uint8_t enabled, int16_t left, int16_t right) {
    if (enabled && (left || right)) *last_drive = now;
    return now - *last_drive >= timeout;
}

// Per-wheel command shaping in milli-units. Limit changes with elapsed time,
// round both signs symmetrically, and clear all stored demand on neutral.
typedef struct { int32_t left, right; uint32_t last; } AmRamp;
static inline int16_t am_step(int32_t *value, int32_t target, int32_t step) {
    int32_t diff = target - *value;
    *value += diff > step ? step : (diff < -step ? -step : diff);
    return (int16_t)((*value + (*value >= 0 ? 500 : -500)) / 1000);
}
static inline void am_mix(AmRamp *r, int16_t steer, int16_t speed, uint32_t now,
                          int16_t *left, int16_t *right) {
    uint32_t dt = now - r->last;
    r->last = now;
    // Enforce the wire limits again before applying the wheel targets.
    if ((!steer && !speed) || dt >= AM_TIMEOUT_MS || steer < -40 || steer > 40 ||
        speed < -25 || speed > 25) {
        r->left = r->right = *left = *right = 0;
        return;
    }
    if (dt > 10) dt = 10;
    const int32_t step = 80 * (int32_t)dt;
    *left  = am_step(&r->left,  1000 * speed + 500 * steer, step);
    *right = am_step(&r->right, 1000 * speed - 500 * steer, step);
}
#endif
