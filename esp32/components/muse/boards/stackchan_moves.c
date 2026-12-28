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

#include "stackchan_moves.h"

#include <math.h>
#include <string.h>

/* The gestures, in steps and milliseconds. */
#define NOD_DIP        38     /* ~12 degrees down and back */
#define NOD_PERIOD     700
#define SHAKE_SWING    64     /* ~20 degrees each way */
#define SHAKE_PERIOD   900
#define AROUND_SWING   144    /* ~45 degrees each way */
#define AROUND_LIFT    19     /* ~6 degrees up at either side */
#define AROUND_PERIOD  3600
#define RAMP_MS        300    /* a gesture eases from where it starts onto its centre, and back at its end */
#define CELEBRATE_SWING 96    /* ~30 degrees each way, swaying */
#define CELEBRATE_LIFT  38    /* ~12 degrees of bounce, twice a repeat */
#define CELEBRATE_PERIOD 1200 /* half a rainbow wheel a repeat */

static const float TWO_PI = 6.28318531f;

static int clamp(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static int rnd(float v)
{
    return (int)lroundf(v);
}

/* 0..1 to 0..1, slow at both ends. */
static float ease(float x)
{
    x = x < 0 ? 0 : (x > 1 ? 1 : x);
    return (1.0f - cosf(3.14159265f * x)) * 0.5f;
}

int sc_deg_to_steps(int deg)
{
    int x = deg * SC_STEPS_PER_5_DEG;
    return (x + (x < 0 ? -2 : 2)) / 5;   /* to the nearest */
}

static int period_ms(sc_move_kind_t kind)
{
    switch (kind) {
    case SC_MOVE_NOD: return NOD_PERIOD;
    case SC_MOVE_SHAKE: return SHAKE_PERIOD;
    case SC_MOVE_LOOK_AROUND: return AROUND_PERIOD;
    case SC_MOVE_CELEBRATE: return CELEBRATE_PERIOD;
    default: return 0;
    }
}

int sc_move_duration_ms(const sc_move_t *m)
{
    return m->kind == SC_MOVE_LOOK ? m->move_ms : m->count * period_ms(m->kind);
}

void sc_head_init(sc_head_plan_t *p, const sc_window_t *win)
{
    memset(p, 0, sizeof(*p));
    p->win = *win;
}

bool sc_head_push(sc_head_plan_t *p, sc_move_t m, int64_t now_us, int *starts_in_ms)
{
    if (p->n >= SC_MOVES_MAX) {
        return false;
    }
    if (m.kind == SC_MOVE_LOOK) {
        m.yaw = clamp(m.yaw, p->win.yaw.min, p->win.yaw.max);
        m.pitch = clamp(m.pitch, p->win.pitch.min, p->win.pitch.max);
        m.move_ms = m.move_ms < 1 ? 1 : m.move_ms;
        m.hold_ms = m.hold_ms < 0 ? 0 : m.hold_ms;
    } else {
        m.count = clamp(m.count, 1, 5);
    }
    /* When it starts: after what runs and waits before it, a look also after the hold of the look before it. */
    int64_t t = now_us, hold_end = p->owned && !p->blending ? p->hold_until_us : 0;
    if (p->running) {
        int64_t end = p->cur_start_us + (int64_t)sc_move_duration_ms(&p->cur) * 1000;
        t = end > now_us ? end : now_us;
        if (p->cur.kind == SC_MOVE_LOOK) {
            hold_end = t + (int64_t)p->cur.hold_ms * 1000;   /* from its end, or from now if that's overdue */
        }
    }
    for (int i = 0; i <= p->n; i++) {
        const sc_move_t *q = i < p->n ? &p->queue[(p->first + i) % SC_MOVES_MAX] : &m;
        if (q->kind == SC_MOVE_LOOK && hold_end > t) {
            t = hold_end;
        }
        if (i == p->n) {
            break;
        }
        t += (int64_t)sc_move_duration_ms(q) * 1000;
        if (q->kind == SC_MOVE_LOOK) {
            hold_end = t + (int64_t)q->hold_ms * 1000;
        }
    }
    p->queue[(p->first + p->n) % SC_MOVES_MAX] = m;
    p->n++;
    if (starts_in_ms) {
        *starts_in_ms = (int)((t - now_us) / 1000);
    }
    return true;
}

bool sc_head_has_room(const sc_head_plan_t *p)
{
    return p->n < SC_MOVES_MAX;
}

bool sc_head_needs_pose(const sc_head_plan_t *p)
{
    return !p->owned && !p->running && p->n > 0;
}

bool sc_head_busy(const sc_head_plan_t *p)
{
    return p->owned || p->running || p->n > 0;
}

/* The plan lets go of the head: what it held ends with it. */
static void let_go(sc_head_plan_t *p)
{
    p->owned = false;
    p->blending = false;
    p->hold_until_us = 0;
}

void sc_head_cancel(sc_head_plan_t *p)
{
    p->n = 0;
    p->running = false;
    let_go(p);
}

/* The next waiting move starts from (yaw, pitch). */
static void start_next(sc_head_plan_t *p, int64_t now_us, int yaw, int pitch)
{
    const sc_window_t *w = &p->win;
    p->cur = p->queue[p->first];
    p->first = (p->first + 1) % SC_MOVES_MAX;
    p->n--;
    p->running = true;
    p->owned = true;
    p->blending = false;
    p->starts++;
    p->cur_start_us = now_us;
    /* The window as it is now (the board narrows its pitch to the stall limits): a move after a stall sets out from
     * where the limit stopped the head, and a look's goal comes inside it too. */
    p->from_yaw = clamp(yaw, w->yaw.min, w->yaw.max);
    p->from_pitch = clamp(pitch, w->pitch.min, w->pitch.max);
    if (p->cur.kind == SC_MOVE_LOOK) {
        p->cur.yaw = clamp(p->cur.yaw, w->yaw.min, w->yaw.max);
        p->cur.pitch = clamp(p->cur.pitch, w->pitch.min, w->pitch.max);
    }
    /* A gesture plays around a centre with room for its whole swing. */
    p->base_yaw = p->from_yaw;
    p->base_pitch = p->from_pitch;
    switch (p->cur.kind) {
    case SC_MOVE_NOD:
        p->base_pitch = clamp(p->from_pitch, w->pitch.min + NOD_DIP, w->pitch.max);
        break;
    case SC_MOVE_SHAKE:
        p->base_yaw = clamp(p->from_yaw, w->yaw.min + SHAKE_SWING, w->yaw.max - SHAKE_SWING);
        break;
    case SC_MOVE_LOOK_AROUND:
        p->base_yaw = clamp(p->from_yaw, w->yaw.min + AROUND_SWING, w->yaw.max - AROUND_SWING);
        p->base_pitch = clamp(p->from_pitch, w->pitch.min, w->pitch.max - AROUND_LIFT);
        break;
    case SC_MOVE_CELEBRATE:
        p->base_yaw = clamp(p->from_yaw, w->yaw.min + CELEBRATE_SWING, w->yaw.max - CELEBRATE_SWING);
        p->base_pitch = clamp(p->from_pitch, w->pitch.min, w->pitch.max - CELEBRATE_LIFT);
        break;
    default:
        break;
    }
}

/* The running move's pose, elapsed_ms into it. */
static void pose_at(const sc_head_plan_t *p, float elapsed_ms, int *yaw, int *pitch)
{
    const sc_move_t *m = &p->cur;
    if (m->kind == SC_MOVE_LOOK) {
        float k = ease(elapsed_ms / (float)m->move_ms);
        *yaw = rnd(p->from_yaw + (m->yaw - p->from_yaw) * k);
        *pitch = rnd(p->from_pitch + (m->pitch - p->from_pitch) * k);
        return;
    }
    float phase = TWO_PI * elapsed_ms / (float)period_ms(m->kind);
    float y = (float)p->base_yaw, q = (float)p->base_pitch;
    switch (m->kind) {
    case SC_MOVE_NOD:
        q -= NOD_DIP * (1.0f - cosf(phase)) * 0.5f;
        break;
    case SC_MOVE_SHAKE:
        y += SHAKE_SWING * sinf(phase);
        break;
    case SC_MOVE_LOOK_AROUND: {
        float s = sinf(phase);
        y += AROUND_SWING * s;
        q += AROUND_LIFT * s * s;
        break;
    }
    case SC_MOVE_CELEBRATE: {
        /* A sway with a bounce on each side: yaw swings once a repeat,
         * pitch lifts twice, so the head bobs as it sways. */
        y += CELEBRATE_SWING * sinf(phase);
        q += CELEBRATE_LIFT * (0.5f - 0.5f * cosf(2.0f * phase));
        break;
    }
    default:
        break;
    }
    /* From where it started onto its centre over the first RAMP_MS, and back over the last. */
    float left_ms = (float)sc_move_duration_ms(m) - elapsed_ms;
    float rest = elapsed_ms < RAMP_MS ? 1.0f - elapsed_ms / RAMP_MS : (left_ms < RAMP_MS ? 1.0f - left_ms / RAMP_MS : 0.0f);
    y += (p->from_yaw - p->base_yaw) * rest;
    q += (p->from_pitch - p->base_pitch) * rest;
    *yaw = clamp(rnd(y), p->win.yaw.min, p->win.yaw.max);
    *pitch = clamp(rnd(q), p->win.pitch.min, p->win.pitch.max);
}

bool sc_head_step(sc_head_plan_t *p, int64_t now_us, int head_yaw, int head_pitch, int auto_yaw, int auto_pitch,
                  int *yaw, int *pitch)
{
    for (;;) {
        /* A look waits out the hold of the look before it; a gesture plays in it. */
        if (!p->running && p->n > 0 &&
            !(p->owned && !p->blending && now_us < p->hold_until_us &&
              p->queue[p->first].kind == SC_MOVE_LOOK)) {
            if (p->owned) {
                start_next(p, now_us, p->out_yaw, p->out_pitch);   /* on from Muse's last pose */
            } else {
                start_next(p, now_us, head_yaw, head_pitch);
            }
        }
        if (!p->running) {
            break;
        }
        int64_t elapsed_us = now_us - p->cur_start_us;
        int64_t duration_us = (int64_t)sc_move_duration_ms(&p->cur) * 1000;
        if (elapsed_us < duration_us) {
            pose_at(p, elapsed_us / 1000.0f, &p->out_yaw, &p->out_pitch);
            *yaw = p->out_yaw;
            *pitch = p->out_pitch;
            return true;
        }
        /* Done: a look leaves its goal and starts its hold; a gesture ends where it started, in the hold before
         * it. The hold counts from this step, which gives the last pose. */
        p->running = false;
        if (p->cur.kind == SC_MOVE_LOOK) {
            p->pose_yaw = p->cur.yaw;
            p->pose_pitch = p->cur.pitch;
            p->hold_until_us = now_us + (int64_t)p->cur.hold_ms * 1000;
        } else {
            p->pose_yaw = p->from_yaw;
            p->pose_pitch = p->from_pitch;
        }
        p->out_yaw = p->pose_yaw;
        p->out_pitch = p->pose_pitch;
    }
    if (!p->owned) {
        return false;
    }
    /* The pose held and blended from, inside the window as it is now: a stall since may have narrowed it. */
    p->pose_yaw = clamp(p->pose_yaw, p->win.yaw.min, p->win.yaw.max);
    p->pose_pitch = clamp(p->pose_pitch, p->win.pitch.min, p->win.pitch.max);
    if (!p->blending && now_us < p->hold_until_us) {
        *yaw = p->out_yaw = p->pose_yaw;
        *pitch = p->out_pitch = p->pose_pitch;
        return true;
    }
    if (!p->blending) {
        p->blending = true;
        p->blend_start_us = now_us;
    }
    float k = (now_us - p->blend_start_us) / (SC_BLEND_MS * 1000.0f);
    if (k >= 1.0f) {
        let_go(p);
        return false;
    }
    float e = ease(k);
    p->out_yaw = rnd(p->pose_yaw + (auto_yaw - p->pose_yaw) * e);
    p->out_pitch = rnd(p->pose_pitch + (auto_pitch - p->pose_pitch) * e);
    *yaw = p->out_yaw;
    *pitch = p->out_pitch;
    return true;
}

void sc_light_set(sc_light_t *l, uint8_t r, uint8_t g, uint8_t b, int hold_ms, int64_t now_us)
{
    if (hold_ms <= 0) {
        sc_light_cancel(l);
        return;
    }
    l->on = true;
    l->shown = false;
    l->ended = false;
    l->r = r;
    l->g = g;
    l->b = b;
    l->until_us = now_us + (int64_t)hold_ms * 1000;
}

sc_light_step_t sc_light_step(sc_light_t *l, int64_t now_us, uint8_t rgb[3])
{
    if (l->on && now_us >= l->until_us) {
        sc_light_cancel(l);
    }
    if (!l->on) {
        if (l->ended) {
            l->ended = false;
            return SC_LIGHT_END;
        }
        return SC_LIGHT_NONE;
    }
    rgb[0] = l->r;
    rgb[1] = l->g;
    rgb[2] = l->b;
    if (!l->shown) {
        l->shown = true;
        return SC_LIGHT_SHOW;
    }
    return SC_LIGHT_HOLD;
}

void sc_light_cancel(sc_light_t *l)
{
    if (l->on) {
        l->on = false;
        l->ended = true;
    }
}

void sc_light_redraw(sc_light_t *l)
{
    if (l->on) {
        l->shown = false;
    }
}

/* Hue 0..1535 (six sectors of 256) at full saturation/value, scaled to
 * max_level: the standard HSV wheel, integer throughout so each
 * millisecond moves a channel by at most a step or two. */
static void hue_rgb(int hue, int max_level, uint8_t rgb[3])
{
    hue = ((hue % 1536) + 1536) % 1536;
    int sector = hue / 256, f = hue % 256;
    int up = f, down = 255 - f;
    int r = 0, g = 0, b = 0;
    switch (sector) {
    case 0: r = 255; g = up; break;
    case 1: r = down; g = 255; break;
    case 2: g = 255; b = up; break;
    case 3: g = down; b = 255; break;
    case 4: r = up; b = 255; break;
    default: r = 255; b = down; break;
    }
    rgb[0] = (uint8_t)(r * max_level / 255);
    rgb[1] = (uint8_t)(g * max_level / 255);
    rgb[2] = (uint8_t)(b * max_level / 255);
}

void sc_rainbow_rgb(int64_t elapsed_ms, int64_t total_ms, int led, int max_level, uint8_t rgb[3])
{
    if (elapsed_ms < 0 || total_ms <= 0 || elapsed_ms >= total_ms || max_level <= 0) {
        rgb[0] = rgb[1] = rgb[2] = 0;
        return;
    }
    max_level = max_level > 255 ? 255 : max_level;
    led = ((led % SC_RAINBOW_LEDS) + SC_RAINBOW_LEDS) % SC_RAINBOW_LEDS;
    /* Ease in and out (cosine, as the head's ease) over the fade, or over
     * half the dance when a short one leaves no room for both. */
    int64_t fade = SC_RAINBOW_FADE_MS;
    if (fade * 2 > total_ms) {
        fade = total_ms / 2;
    }
    float level = 1.0f;
    if (elapsed_ms < fade) {
        level = ease((float)elapsed_ms / (float)fade);
    } else if (total_ms - elapsed_ms < fade) {
        level = ease((float)(total_ms - elapsed_ms) / (float)fade);
    }
    int hue = (int)((elapsed_ms % SC_RAINBOW_PERIOD_MS) * 1536 / SC_RAINBOW_PERIOD_MS) +
              led * (1536 / SC_RAINBOW_LEDS);
    hue_rgb(hue, (int)(max_level * level), rgb);
}

bool sc_celebration_shows(bool quiet_hours, bool low_battery, bool unread)
{
    /* The rainbow takes priority over every other light setting while
     * the dance runs: an explicit Muse colour (the yellow notification
     * or a manual colour), a wake's ack/curious/afterglow and the
     * error/listening patterns all give way, and the board redraws an
     * explicit colour afterwards if it is still on. Quiet hours refuse
     * the celebration outright, and a low or unread battery keeps the
     * LEDs dark for safety. */
    return !quiet_hours && !low_battery && !unread;
}

sc_top_tap_action_t sc_top_tap_classify(sc_top_tap_classifier_t *c, bool tap,
                                        int64_t tap_down_since_us, bool contact_down,
                                        int64_t contact_down_since_us, int64_t now_us)
{
    if (tap) {
        if (c->pending && tap_down_since_us >= c->pending_since_us &&
            tap_down_since_us - c->pending_since_us <= SC_TOP_DOUBLE_TAP_GAP_US) {
            c->pending = false;
            return SC_TOP_TAP_DOUBLE;
        }
        if (c->pending) {
            /* Polls were missed while the gap passed: the held tap is a
             * single, and this tap starts a new wait of its own. */
            c->pending_since_us = now_us;
            return SC_TOP_TAP_SINGLE;
        }
        c->pending = true;
        c->pending_since_us = now_us;
        return SC_TOP_TAP_NONE;
    }
    if (!c->pending) {
        return SC_TOP_TAP_NONE;
    }
    if (contact_down && contact_down_since_us >= c->pending_since_us &&
        contact_down_since_us - c->pending_since_us <= SC_TOP_DOUBLE_TAP_GAP_US) {
        /* A possible second tap is still down: wait for its release,
         * unless it has already lasted too long to be a tap. */
        if (now_us - contact_down_since_us <= SC_TOP_TAP_MAX_US) {
            return SC_TOP_TAP_NONE;
        }
    } else if (now_us - c->pending_since_us <= SC_TOP_DOUBLE_TAP_GAP_US) {
        return SC_TOP_TAP_NONE;
    }
    c->pending = false;
    return SC_TOP_TAP_SINGLE;
}

bool sc_top_touch_tap(sc_top_touch_t *t, uint8_t output1, int64_t now_us, bool head_moving)
{
    int zone = -1, strength = 0;
    for (int i = 0; i < 3; i++) {
        int s = (output1 >> (i * 2)) & 0x03;
        if (s > strength) {
            strength = s;
            zone = i;
        }
    }
    if (strength == 0) {
        if (!t->down) {
            return false;
        }
        bool tap = t->samples >= 2 && t->peak >= 2 &&
                   now_us - t->down_since_us <= SC_TOP_TAP_MAX_US &&
                   t->max_zone - t->min_zone <= (head_moving ? 2 : 1);
        t->down = false;
        t->samples = 0;
        t->peak = 0;
        return tap;
    }
    if (!t->down) {
        t->down = true;
        t->samples = 1;
        t->peak = strength;
        t->min_zone = t->max_zone = zone;
        t->down_since_us = now_us;
    } else {
        if (t->samples < 1000000) t->samples++;
        if (strength > t->peak) t->peak = strength;
        if (zone < t->min_zone) t->min_zone = zone;
        if (zone > t->max_zone) t->max_zone = zone;
    }
    return false;
}
