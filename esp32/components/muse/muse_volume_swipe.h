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
#include <stdlib.h>

/* Coordinate-only recognizer, shared by every LVGL screen size. Horizontal
 * intent rejects the entire touch; a claimed vertical drag stays claimed.
 * The value runs lo..hi in steps of 1 (the Settings sliders' step), three
 * quarters of the screen height for the whole range, up increasing: the
 * volume slider's feel (0..100), and brightness mirrors it over its own
 * range (its floor..100). */
typedef struct {
    int x, y, origin, value, span, threshold, lo, hi;
    bool tracking, claimed;
} muse_volume_swipe_t;

static inline void muse_volume_swipe_begin_range(muse_volume_swipe_t *s, int x, int y,
                                                 int height, int lo, int hi, int value)
{
    if (hi < lo) hi = lo;
    *s = (muse_volume_swipe_t){
        .x = x, .y = y, .origin = value < lo ? lo : value > hi ? hi : value,
        .span = height * 3 / 4 > 0 ? height * 3 / 4 : 1,
        .threshold = height / 40 > 8 ? height / 40 : 8,
        .lo = lo, .hi = hi,
        .tracking = true,
    };
    s->value = s->origin;
}

static inline void muse_volume_swipe_begin(muse_volume_swipe_t *s, int x, int y,
                                           int height, int volume)
{
    muse_volume_swipe_begin_range(s, x, y, height, 0, 100, volume);
}

static inline bool muse_volume_swipe_move(muse_volume_swipe_t *s, int x, int y)
{
    if (!s->tracking) return false;
    int dx = abs(x - s->x), dy = abs(y - s->y);
    if (!s->claimed) {
        if (dx >= s->threshold && dx >= dy) {
            s->tracking = false;
            return false;
        }
        if (dy < s->threshold || dy * 2 < dx * 3) return false;
        s->claimed = true;
    }
    int value = s->origin + (s->y - y) * (s->hi - s->lo) / s->span;
    s->value = value < s->lo ? s->lo : value > s->hi ? s->hi : value;
    /* Re-anchor at the limits so reversing direction responds immediately. */
    if (value <= s->lo || value >= s->hi) {
        s->origin = s->value;
        s->y = y;
    }
    return true;
}

/* Stack-Chan's split front screen: a vertical drag starting on the left
 * half is volume, on the right half brightness. The side is where the
 * finger went down, so crossing the middle mid-drag changes nothing. */
typedef enum { MUSE_SWIPE_LEFT, MUSE_SWIPE_RIGHT } muse_swipe_side_t;

static inline muse_swipe_side_t muse_swipe_side(int x, int width)
{
    return x * 2 < width ? MUSE_SWIPE_LEFT : MUSE_SWIPE_RIGHT;
}
