/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* "Hey Muse" acknowledgement variants, outside quiet hours only.
 * One wake in four gets the fast ack snap; the other three get the
 * slower curious tilt. Both go up and to Stack-Chan's left. The choice
 * is made once, when the wake arms, from one random draw: a uniform
 * 32-bit draw modulo 4 is exactly 25/75, and tests can pin the draw. */
typedef enum {
    SC_WAKE_ACK = 0,      /* fast snap, bright blue pulse */
    SC_WAKE_CURIOUS = 1,  /* slower smooth tilt, peaceful blue wave */
} sc_wake_variant_t;

static inline sc_wake_variant_t sc_wake_variant_choose(uint32_t draw)
{
    return (draw & 3u) == 0 ? SC_WAKE_ACK : SC_WAKE_CURIOUS;
}

/* Servo raw-step offsets from centre (0.3125 degrees a step).
 * Ack keeps its long-standing pose, about yaw -18 / pitch +8.
 * Curious is the servo-skill pose, yaw -25 / pitch +10. */
#define SC_WAKE_ACK_YAW_STEPS      (-58)
#define SC_WAKE_ACK_PITCH_STEPS    26
#define SC_WAKE_CURIOUS_YAW_STEPS  (-80)
#define SC_WAKE_CURIOUS_PITCH_STEPS 32

/* Curious eases in over this long; ack is sent at once. */
#define SC_WAKE_CURIOUS_MS 700

/* Smoothstep progress 0..1 for curious, from elapsed milliseconds. */
static inline float sc_wake_curious_ease(int64_t elapsed_ms)
{
    if (elapsed_ms <= 0) {
        return 0.0f;
    }
    if (elapsed_ms >= SC_WAKE_CURIOUS_MS) {
        return 1.0f;
    }
    float x = (float)elapsed_ms / (float)SC_WAKE_CURIOUS_MS;
    return x * x * (3.0f - 2.0f * x);
}

static inline int sc_wake_lerp(int from, int to, float ease)
{
    float v = (float)from + ((float)to - (float)from) * ease;
    return (int)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

/* LED colours. Ack: bright blue pulse, green kept low so it reads blue
 * not cyan. Curious: peaceful blue wave, gentler and dimmer. Pulse and
 * wave are 0..1 phases computed by the board from its clock. */
static inline void sc_wake_ack_rgb(float pulse, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (pulse < 0.0f) pulse = 0.0f;
    if (pulse > 1.0f) pulse = 1.0f;
    *r = 0;
    *g = (uint8_t)(20.0f + 60.0f * pulse);    /* 20..80 */
    *b = (uint8_t)(140.0f + 115.0f * pulse);  /* 140..255, bright */
}

static inline void sc_wake_curious_rgb(float wave, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (wave < 0.0f) wave = 0.0f;
    if (wave > 1.0f) wave = 1.0f;
    *r = 0;
    *g = (uint8_t)(15.0f + 35.0f * wave);   /* 15..50 */
    *b = (uint8_t)(60.0f + 70.0f * wave);   /* 60..130, peaceful */
}
