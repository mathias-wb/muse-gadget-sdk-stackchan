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

/* "Hey Muse" acknowledgement variants. Exactly one wake in each block
 * of four eligible wakes gets the fast ack snap; the other three get
 * the slower curious tilt. Both go up and to Stack-Chan's left. This
 * shuffled bag keeps the 1-in-4 rate Mathias asked for without the long
 * curious runs independent draws produce (11 in a row was seen on
 * hardware): the ack slot inside each block is chosen from one random
 * draw, mixed with a splitmix-style finaliser and its top two bits
 * taken, so the choice never rests on the hardware RNG's low bits
 * alone. Only a wake that actually latches a variant consumes a slot:
 * quiet wakes do (their dimmed colours show the variant), suppressed
 * low/unread/dark wakes and wakes during a call do not. */
typedef enum {
    SC_WAKE_ACK = 0,      /* fast snap, bright blue pulse decaying to a 30% afterglow */
    SC_WAKE_CURIOUS = 1,  /* slower smooth tilt, peaceful blue wave */
} sc_wake_variant_t;

static inline uint32_t sc_wake_variant_bucket(uint32_t draw)
{
    uint32_t x = draw;
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    return x >> 30;
}

static inline sc_wake_variant_t sc_wake_variant_choose(uint32_t draw)
{
    return sc_wake_variant_bucket(draw) == 0 ? SC_WAKE_ACK : SC_WAKE_CURIOUS;
}

/* One shuffled bag of four eligible wakes. ack_slot is the position in
 * the block that gets ack; position is the next slot to hand out. */
typedef struct {
    uint8_t ack_slot;   /* 0..3, valid while remaining is non-zero */
    uint8_t position;   /* 0..3, the next slot in this block */
    uint8_t remaining;  /* slots left in this block, 0: refill on next draw */
} sc_wake_bag_t;

static inline sc_wake_variant_t sc_wake_bag_choose(sc_wake_bag_t *bag, uint32_t draw)
{
    if (!bag->remaining) {
        bag->ack_slot = (uint8_t)sc_wake_variant_bucket(draw);
        bag->position = 0;
        bag->remaining = 4;
    }
    sc_wake_variant_t variant = bag->position == bag->ack_slot ? SC_WAKE_ACK : SC_WAKE_CURIOUS;
    bag->position++;
    bag->remaining--;
    return variant;
}

/* Servo raw-step offsets from centre (0.3125 degrees a step).
 * Ack keeps its long-standing pose, about yaw -18 / pitch +8.
 * Curious is the servo-skill pose, yaw -25 / pitch +10. */
#define SC_WAKE_ACK_YAW_STEPS      (-58)
#define SC_WAKE_ACK_PITCH_STEPS    26
#define SC_WAKE_CURIOUS_YAW_STEPS  (-80)
#define SC_WAKE_CURIOUS_PITCH_STEPS 32

/* Curious eases in over this long. Ack travels over SC_WAKE_ACK_MS,
 * the Developer animation's look travel, so the wake and Developer
 * versions move the same way. */
#define SC_WAKE_CURIOUS_MS 700
#define SC_WAKE_ACK_MS 120

/* Smoothstep progress 0..1 over duration_ms, from elapsed milliseconds. */
static inline float sc_wake_ease(int64_t elapsed_ms, int duration_ms)
{
    if (elapsed_ms <= 0) {
        return 0.0f;
    }
    if (elapsed_ms >= duration_ms) {
        return 1.0f;
    }
    float x = (float)elapsed_ms / (float)duration_ms;
    return x * x * (3.0f - 2.0f * x);
}

static inline float sc_wake_curious_ease(int64_t elapsed_ms)
{
    return sc_wake_ease(elapsed_ms, SC_WAKE_CURIOUS_MS);
}

static inline int sc_wake_lerp(int from, int to, float ease)
{
    float v = (float)from + ((float)to - (float)from) * ease;
    return (int)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

/* LED colours. Ack and curious share the listening blue #1A2CFF
 * (26,44,255). Ack: a bright pulse at that colour, decaying smoothly over
 * SC_WAKE_ACK_DECAY_MS to a dim afterglow hold at
 * SC_WAKE_ACK_AFTERGLOW_PERCENT (30%) of the peak while the wake is
 * armed or speech is being captured. When that ends and the head
 * eases back, the afterglow fades from its current level to dark over
 * SC_WAKE_ACK_FADE_MS. Curious: peaceful blue wave, gentler and
 * dimmer, unchanged; its wave is a 0..1 phase from the board's clock. */
#define SC_LISTENING_BLUE_R             26   /* #1A2CFF */
#define SC_LISTENING_BLUE_G             44
#define SC_LISTENING_BLUE_B             255
#define SC_WAKE_ACK_AFTERGLOW_PERCENT   30
#define SC_WAKE_ACK_DECAY_MS            900
#define SC_WAKE_ACK_FADE_MS             700

/* Smoothstep 0..1 for x clamped to 0..1: gentle at both ends, so the
 * decay settles into the hold and the fade lands on dark softly. */
static inline float sc_wake_smoothstep(float x)
{
    if (x <= 0.0f) {
        return 0.0f;
    }
    if (x >= 1.0f) {
        return 1.0f;
    }
    return x * x * (3.0f - 2.0f * x);
}

/* Ack level as a percent of the peak, from milliseconds since the wake
 * armed: 100 at the pulse, decaying to the 30% afterglow hold, then
 * holding there for as long as the wake stays armed or listening. */
static inline int sc_wake_ack_level_percent(int64_t elapsed_ms)
{
    float decay = sc_wake_smoothstep((float)elapsed_ms / (float)SC_WAKE_ACK_DECAY_MS);
    float level = (float)SC_WAKE_ACK_AFTERGLOW_PERCENT +
                  (100.0f - (float)SC_WAKE_ACK_AFTERGLOW_PERCENT) * (1.0f - decay);
    return (int)(level + 0.5f);
}

/* Fade-out level: from_percent (clamped 0..100, wherever the decay or
 * hold had reached when the wake ended) down to 0 over
 * SC_WAKE_ACK_FADE_MS, as the head eases back. */
static inline int sc_wake_ack_fade_percent(int from_percent, int64_t elapsed_ms)
{
    if (from_percent < 0) from_percent = 0;
    if (from_percent > 100) from_percent = 100;
    float fade = sc_wake_smoothstep((float)elapsed_ms / (float)SC_WAKE_ACK_FADE_MS);
    return (int)((float)from_percent * (1.0f - fade) + 0.5f);
}

/* Ack colour at a level percent of the peak (clamped 0..100), rounded
 * so the 30% hold is exactly 8,13,77. */
static inline void sc_wake_ack_rgb(int level_percent, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (level_percent < 0) level_percent = 0;
    if (level_percent > 100) level_percent = 100;
    *r = (uint8_t)((SC_LISTENING_BLUE_R * level_percent + 50) / 100);
    *g = (uint8_t)((SC_LISTENING_BLUE_G * level_percent + 50) / 100);
    *b = (uint8_t)((SC_LISTENING_BLUE_B * level_percent + 50) / 100);
}

static inline void sc_wake_curious_rgb(float wave, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (wave < 0.0f) wave = 0.0f;
    if (wave > 1.0f) wave = 1.0f;
    /* The same #1A2CFF, swelling between about 24% and 51% of it. */
    int level = 24 + (int)(27.0f * wave + 0.5f);
    sc_wake_ack_rgb(level, r, g, b);
}
