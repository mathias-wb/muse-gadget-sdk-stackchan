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

#include "stackchan_wake_ack.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The named Stack-Chan animations, as one small catalogue the
 * Developer menu and the boot greet share. The board queues the head
 * move for each one and draws this LED timeline over the mode patterns
 * while it runs; celebration's rainbow is the existing dance's own, so
 * its timeline here is only its duration. Colours are nominal 0..255:
 * the board scales them to its LED maximum as it does Muse's colours.
 *
 * Greet is green and runs once when Stack-Chan first turns on. Nod is
 * Purrito orange, #FF7A1A. Shake is the no/error sign: two red pulses
 * that settle to a 30% red rest before the previous colour returns.
 * Curious and ack are the wake variants, on demand. Listening,
 * thinking and speaking are the conversation states, on demand: the
 * same timelines the board draws while those states run. Speaking is
 * Purrito orange too.
 */
typedef enum {
    SC_ANIMATION_DEFAULT_POSE,
    SC_ANIMATION_GREET,
    SC_ANIMATION_NOD,
    SC_ANIMATION_SHAKE,
    SC_ANIMATION_CURIOUS,
    SC_ANIMATION_CELEBRATION,
    SC_ANIMATION_ACK,
    SC_ANIMATION_LISTENING,
    SC_ANIMATION_THINKING,
    SC_ANIMATION_SPEAKING,
    SC_ANIMATION_COUNT,
} sc_animation_t;

#define SC_PURRITO_ORANGE_R 255   /* #FF7A1A */
#define SC_PURRITO_ORANGE_G 122
#define SC_PURRITO_ORANGE_B 26
#define SC_ANIMATION_SHAKE_REST_PERCENT 30

static inline int sc_animation_duration_ms(sc_animation_t kind)
{
    switch (kind) {
    case SC_ANIMATION_DEFAULT_POSE: return 600;  /* travel back to centre */
    case SC_ANIMATION_GREET: return 1200;        /* centre, then one nod */
    case SC_ANIMATION_NOD: return 2000;          /* two nods, then back to centre */
    case SC_ANIMATION_SHAKE: return 2400;        /* two shakes, short red rest, centre */
    case SC_ANIMATION_CURIOUS: return 2000;      /* ease up-left, hold, back to centre */
    case SC_ANIMATION_CELEBRATION: return 4200;  /* three dance repeats, then centre */
    case SC_ANIMATION_ACK: return 2400;          /* pulse, afterglow hold, fade, centre */
    case SC_ANIMATION_LISTENING: return 2400;    /* blue swell, hold, centre */
    case SC_ANIMATION_THINKING: return 2400;     /* purple shimmer, hold, centre */
    case SC_ANIMATION_SPEAKING: return 2400;     /* orange pulse, hold, centre */
    default: return 0;
    }
}

static inline int sc_animation_scale(int value, int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    return (value * percent + 50) / 100;
}

/* A gentle in/out envelope, percent, over the first and last fade_ms. */
static inline int sc_animation_envelope(int64_t elapsed_ms, int duration_ms, int fade_ms)
{
    if (elapsed_ms < 0 || elapsed_ms >= duration_ms) return 0;
    int64_t left = duration_ms - elapsed_ms;
    int64_t edge = elapsed_ms < left ? elapsed_ms : left;
    if (edge >= fade_ms) return 100;
    float x = (float)edge / (float)fade_ms;
    return (int)(100.0f * sc_wake_smoothstep(x) + 0.5f);
}

/* Shake's red level, percent: a pulse in each 900 ms shake, peaking
 * mid-shake, settling to the 30% rest it then holds. */
static inline int sc_animation_shake_percent(int64_t elapsed_ms)
{
    if (elapsed_ms < 0) return 0;
    if (elapsed_ms >= 1800) return SC_ANIMATION_SHAKE_REST_PERCENT;
    int64_t phase = elapsed_ms % 900;
    float x = phase <= 450 ? (float)phase / 450.0f : (float)(900 - phase) / 450.0f;
    float pulse = sc_wake_smoothstep(x);
    return SC_ANIMATION_SHAKE_REST_PERCENT +
           (int)((100 - SC_ANIMATION_SHAKE_REST_PERCENT) * pulse + 0.5f);
}

/* Curious's peaceful blue wave, shared by the Developer animation and
 * the wake/listening variant so the two look the same: one swell about
 * every 1.4 s from when the tilt starts. The caller applies any
 * fade-in or fade-out envelope. */
static inline void sc_animation_curious_rgb(int64_t elapsed_ms, uint8_t rgb[3])
{
    int64_t phase = elapsed_ms < 0 ? 0 : elapsed_ms % 1400;
    float x = phase <= 700 ? (float)phase / 700.0f : (float)(1400 - phase) / 700.0f;
    sc_wake_curious_rgb(sc_wake_smoothstep(x), &rgb[0], &rgb[1], &rgb[2]);
}

/* A 0..1 swell over period_ms, smooth at both ends, from elapsed_ms.
 * The state patterns below share it, so a Developer preview and the
 * live state draw the same timeline. */
static inline float sc_animation_swell(int64_t elapsed_ms, int period_ms)
{
    int64_t phase = elapsed_ms < 0 ? 0 : elapsed_ms % period_ms;
    int64_t half = period_ms / 2;
    float x = phase <= half ? (float)phase / (float)half
                            : (float)(period_ms - phase) / (float)half;
    return sc_wake_smoothstep(x);
}

/* Generic listening (no wake variant latched): the listening blue
 * #1A2CFF swelling gently, as the board draws it while capturing. */
static inline void sc_animation_listening_rgb(int64_t elapsed_ms, uint8_t rgb[3])
{
    sc_wake_curious_rgb(sc_animation_swell(elapsed_ms, 1800), &rgb[0], &rgb[1], &rgb[2]);
}

/* Thinking: the soft purple shimmer. */
static inline void sc_animation_thinking_rgb(int64_t elapsed_ms, uint8_t rgb[3])
{
    float pulse = sc_animation_swell(elapsed_ms, 1600);
    rgb[0] = (uint8_t)(70.0f * pulse + 0.5f);
    rgb[1] = (uint8_t)(15.0f * pulse + 0.5f);
    rgb[2] = (uint8_t)(75.0f * pulse + 0.5f);
}

/* Speaking: Purrito orange #FF7A1A at a level percent (the voice level
 * while a reply is audible, an envelope in the Developer preview). */
static inline void sc_animation_speaking_rgb(int level_percent, uint8_t rgb[3])
{
    rgb[0] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_R, level_percent);
    rgb[1] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_G, level_percent);
    rgb[2] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_B, level_percent);
}

/* The animation's LED colour elapsed_ms in. False when it is over, and
 * for celebration, whose rainbow the dance itself draws. */
static inline bool sc_animation_rgb(sc_animation_t kind, int64_t elapsed_ms, uint8_t rgb[3])
{
    int duration = sc_animation_duration_ms(kind);
    if (duration <= 0 || elapsed_ms < 0 || elapsed_ms >= duration) return false;
    switch (kind) {
    case SC_ANIMATION_DEFAULT_POSE: {
        int level = sc_animation_envelope(elapsed_ms, duration, 200);
        rgb[0] = rgb[1] = rgb[2] = (uint8_t)sc_animation_scale(160, level);
        return true;
    }
    case SC_ANIMATION_GREET: {
        int level = sc_animation_envelope(elapsed_ms, duration, 250);
        rgb[0] = 0;
        rgb[1] = (uint8_t)sc_animation_scale(255, level);
        rgb[2] = 0;
        return true;
    }
    case SC_ANIMATION_NOD: {
        int level = sc_animation_envelope(elapsed_ms, duration, 200);
        rgb[0] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_R, level);
        rgb[1] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_G, level);
        rgb[2] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_B, level);
        return true;
    }
    case SC_ANIMATION_SHAKE: {
        int level = sc_animation_shake_percent(elapsed_ms);
        rgb[0] = (uint8_t)sc_animation_scale(255, level);
        rgb[1] = 0;
        rgb[2] = 0;
        return true;
    }
    case SC_ANIMATION_CURIOUS: {
        uint8_t wave_rgb[3];
        sc_animation_curious_rgb(elapsed_ms, wave_rgb);
        int level = sc_animation_envelope(elapsed_ms, duration, 250);
        rgb[0] = (uint8_t)sc_animation_scale(wave_rgb[0], level);
        rgb[1] = (uint8_t)sc_animation_scale(wave_rgb[1], level);
        rgb[2] = (uint8_t)sc_animation_scale(wave_rgb[2], level);
        return true;
    }
    case SC_ANIMATION_ACK: {
        int level = elapsed_ms < 1800
                        ? sc_wake_ack_level_percent(elapsed_ms)
                        : sc_wake_ack_fade_percent(SC_WAKE_ACK_AFTERGLOW_PERCENT,
                                                   elapsed_ms - 1800);
        sc_wake_ack_rgb(level, &rgb[0], &rgb[1], &rgb[2]);
        return true;
    }
    case SC_ANIMATION_LISTENING: {
        uint8_t state_rgb[3];
        sc_animation_listening_rgb(elapsed_ms, state_rgb);
        int level = sc_animation_envelope(elapsed_ms, duration, 250);
        rgb[0] = (uint8_t)sc_animation_scale(state_rgb[0], level);
        rgb[1] = (uint8_t)sc_animation_scale(state_rgb[1], level);
        rgb[2] = (uint8_t)sc_animation_scale(state_rgb[2], level);
        return true;
    }
    case SC_ANIMATION_THINKING: {
        uint8_t state_rgb[3];
        sc_animation_thinking_rgb(elapsed_ms, state_rgb);
        int level = sc_animation_envelope(elapsed_ms, duration, 250);
        rgb[0] = (uint8_t)sc_animation_scale(state_rgb[0], level);
        rgb[1] = (uint8_t)sc_animation_scale(state_rgb[1], level);
        rgb[2] = (uint8_t)sc_animation_scale(state_rgb[2], level);
        return true;
    }
    case SC_ANIMATION_SPEAKING: {
        /* A speaking pulse: never fully dark mid-preview, swelling
         * with the envelope as a voice level would drive it live. */
        int swell = (int)(100.0f * sc_animation_swell(elapsed_ms, 900) + 0.5f);
        int level = sc_animation_envelope(elapsed_ms, duration, 250);
        sc_animation_speaking_rgb(sc_animation_scale(35 + 65 * swell / 100, level), rgb);
        return true;
    }
    default:
        return false;
    }
}

#ifdef __cplusplus
}
#endif
