# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Muse's plans for Stack-Chan's head and LEDs (boards/stackchan_moves.c),
compiled on the host as the board builds them: the queue and its start
times, a look waiting out the hold before it, late steps, a move during the
blend back, cancelling, any moves staying inside the servos' window, and the
light's steps."""

import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
BOARDS = ROOT / "components/muse/boards"

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stackchan_animations/registry.h"
#include "stackchan_moves.h"
#include "stackchan_animations/presentation.h"

/* board_m5stack_stackchan.c's window */
static const sc_window_t WIN = { .yaw = { 200, 460, 720 }, .pitch = { 636, 690, 880 } };
#define MS 1000LL

static sc_head_plan_t p;
static int y, q;

static bool step(int64_t t_ms, int auto_yaw, int auto_pitch) {
    return sc_head_step(&p, t_ms * MS, 460, 690, auto_yaw, auto_pitch, &y, &q);
}
static sc_move_t look(int yaw, int pitch, int move_ms, int hold_ms) {
    return (sc_move_t){ .kind = SC_MOVE_LOOK, .yaw = yaw, .pitch = pitch, .move_ms = move_ms, .hold_ms = hold_ms };
}
static sc_move_t gesture(sc_move_kind_t kind, int count) {
    return (sc_move_t){ .kind = kind, .count = count };
}
static bool inside(void) {
    return y >= WIN.yaw.min && y <= WIN.yaw.max && q >= WIN.pitch.min && q <= WIN.pitch.max;
}

/* Four wait behind the running one; a fifth is refused. A move's start: what runs and waits before it, holds
 * not counted. A look's goal past the window is clamped into it. */
static void queue_and_start_times(void) {
    sc_head_init(&p, &WIN);
    int starts;
    assert(sc_head_push(&p, look(0, 2000, 500, 5000), 0, &starts) && starts == 0);
    assert(sc_head_push(&p, gesture(SC_MOVE_NOD, 2), 0, &starts) && starts == 500);
    assert(sc_head_push(&p, gesture(SC_MOVE_SHAKE, 1), 0, &starts) && starts == 500 + 1400);
    assert(sc_head_push(&p, gesture(SC_MOVE_LOOK_AROUND, 9), 0, &starts) && starts == 500 + 1400 + 900);
    assert(!sc_head_push(&p, gesture(SC_MOVE_NOD, 1), 0, &starts));
    assert(step(100, 460, 690));   /* the look starts at its first step: room for one more */
    assert(sc_head_push(&p, gesture(SC_MOVE_NOD, 1), 300 * MS, &starts));
    assert(starts == 300 + 1400 + 900 + 5 * 3600);   /* 300 ms of the look left; the sweep's 9 repeats as 5 */
    assert(step(600, 460, 690) && y == 200 && q == 880);   /* clamped: the corner of the window */
}

/* A look queued after another waits out its hold (its start says so); a gesture between them plays in the hold. */
static void a_look_waits_out_the_hold(void) {
    sc_head_init(&p, &WIN);
    int starts;
    assert(sc_head_push(&p, look(560, 720, 300, 2000), 0, &starts) && starts == 0);
    assert(sc_head_push(&p, gesture(SC_MOVE_NOD, 1), 0, &starts) && starts == 300);
    assert(sc_head_push(&p, look(360, 690, 400, 0), 0, &starts) && starts == 300 + 2000);
    assert(step(0, 460, 690) && step(300, 460, 690) && y == 560);
    assert(step(1000, 460, 690) && y == 560 && q == 720);   /* the nod is over, the hold goes on */
    assert(sc_head_push(&p, gesture(SC_MOVE_SHAKE, 1), 1000 * MS, &starts) && starts == 2300 + 400 - 1000);
    assert(step(2290, 460, 690) && y == 560 && q == 720);
    assert(step(2300, 460, 690) && y == 560);               /* the hold's end: the second look sets off */
    assert(step(2500, 460, 690) && y < 560 && y > 360);
    assert(step(2700, 460, 690) && y == 360 && q == 690);    /* there: the shake starts from it */
    assert(step(2925, 460, 690) && y > 360);
}

/* A hold counts from the step that reached the pose, however late that step was, and the start estimate counts it. */
static void estimates_and_late_steps(void) {
    int starts;
    sc_head_init(&p, &WIN);
    assert(sc_head_push(&p, look(550, 690, 400, 1000), 0, NULL));
    assert(step(0, 460, 690));
    assert(sc_head_push(&p, look(400, 690, 400, 0), 100 * MS, &starts) && starts == 300 + 1000);
    assert(step(700, 460, 690) && y == 550);   /* there 300 ms late: the hold runs from here */
    assert(step(1690, 460, 690) && y == 550);
    assert(step(1700, 460, 690) && y == 550 && step(1900, 460, 690) && y < 550);
    /* Behind a look already overdue, the estimate counts its hold from now. */
    sc_head_init(&p, &WIN);
    assert(sc_head_push(&p, look(550, 690, 400, 500), 0, NULL));
    assert(step(0, 460, 690));
    assert(sc_head_push(&p, look(400, 690, 400, 0), 600 * MS, &starts) && starts == 500);
}

/* A move queued while the head blends back starts from where the blend has it, not from the head's reading. */
static void a_move_during_the_blend(void) {
    sc_head_init(&p, &WIN);
    assert(sc_head_push(&p, look(300, 690, 200, 0), 0, NULL));
    assert(step(0, 460, 690));
    assert(step(200, 460, 690) && y == 300);
    assert(step(500, 460, 690) && y > 300 && y < 460);
    int blended = y;
    assert(sc_head_push(&p, look(600, 690, 400, 0), 500 * MS, NULL));
    assert(!sc_head_needs_pose(&p));
    assert(sc_head_step(&p, 540 * MS, 700, 800, 460, 690, &y, &q) && y == blended && q == 690);
}

/* Cancel lets go at once and drops what waits, a look's hold too: a gesture after it holds nothing. */
static void cancel(void) {
    sc_head_init(&p, &WIN);
    assert(sc_head_push(&p, gesture(SC_MOVE_NOD, 3), 0, NULL) && sc_head_push(&p, look(500, 700, 300, 1000), 0, NULL));
    assert(step(0, 460, 690) && step(500, 460, 690));
    sc_head_cancel(&p);
    assert(!sc_head_busy(&p) && !step(540, 460, 690) && !step(5000, 460, 690));
    sc_head_init(&p, &WIN);
    assert(sc_head_push(&p, look(500, 700, 300, 60000), 0, NULL));
    assert(step(0, 460, 690) && step(300, 460, 690) && step(1000, 460, 690) && y == 500);
    sc_head_cancel(&p);
    assert(sc_head_push(&p, gesture(SC_MOVE_NOD, 1), 2000 * MS, NULL));
    assert(step(2000, 500, 700) && step(2700, 500, 700));   /* the nod's end: the blend begins */
    assert(!step(2700 + SC_BLEND_MS, 500, 700));
    /* So does the plan letting go after its blend: the next gesture holds nothing either. */
    assert(sc_head_push(&p, gesture(SC_MOVE_NOD, 1), 4000 * MS, NULL));
    assert(step(4000, 500, 700) && step(4700, 500, 700) && !step(4700 + SC_BLEND_MS, 500, 700));
}

/* Any moves at any times: every pose inside the window. */
static void anything_stays_inside(void) {
    srand(7);
    for (int round = 0; round < 200; round++) {
        sc_head_init(&p, &WIN);
        int64_t t = 0;
        int head_y = 100 + rand() % 800, head_q = 500 + rand() % 500;
        for (int i = 0; i < 40; i++) {
            if (rand() % 3 == 0) {
                sc_move_t m = rand() % 2 ? look(rand() % 1200 - 100, rand() % 1200 - 100, rand() % 3000, rand() % 3000)
                                         : gesture((sc_move_kind_t)(1 + rand() % 4), rand() % 9 - 2);
                (void)sc_head_push(&p, m, t * MS, NULL);
            }
            if (rand() % 17 == 0) sc_head_cancel(&p);
            t += rand() % 400;
            if (sc_head_step(&p, t * MS, head_y, head_q, 200 + rand() % 520, 636 + rand() % 244, &y, &q)) {
                assert(inside());
            }
        }
    }
}

/* The light: its colour once, held, then its end once; 0 s ends it now; a redraw shows it again. */
static void light(void) {
    sc_light_t l;
    memset(&l, 0, sizeof(l));
    uint8_t rgb[3];
    assert(sc_light_step(&l, 0, rgb) == SC_LIGHT_NONE);
    sc_light_set(&l, 168, 0, 21, 400, 0);
    assert(sc_light_step(&l, 0, rgb) == SC_LIGHT_SHOW && rgb[0] == 168 && rgb[1] == 0 && rgb[2] == 21);
    assert(sc_light_step(&l, 100 * MS, rgb) == SC_LIGHT_HOLD);
    sc_light_redraw(&l);
    assert(sc_light_step(&l, 200 * MS, rgb) == SC_LIGHT_SHOW && sc_light_step(&l, 300 * MS, rgb) == SC_LIGHT_HOLD);
    assert(sc_light_step(&l, 400 * MS, rgb) == SC_LIGHT_END && sc_light_step(&l, 440 * MS, rgb) == SC_LIGHT_NONE);
    sc_light_redraw(&l);
    assert(sc_light_step(&l, 480 * MS, rgb) == SC_LIGHT_NONE);
    sc_light_set(&l, 1, 2, 3, 10000, 0);
    assert(sc_light_step(&l, 0, rgb) == SC_LIGHT_SHOW);
    sc_light_set(&l, 0, 0, 0, 0, 10 * MS);
    assert(sc_light_step(&l, 20 * MS, rgb) == SC_LIGHT_END && sc_light_step(&l, 30 * MS, rgb) == SC_LIGHT_NONE);
    sc_light_set(&l, 0, 0, 0, 0, 40 * MS);   /* nothing on: no end to report */
    sc_light_cancel(&l);
    assert(sc_light_step(&l, 50 * MS, rgb) == SC_LIGHT_NONE);
}

/* The celebration: a dance that sways and bounces inside the window and ends
 * where it started, its rainbow smooth in time, across the LEDs and over the
 * hue wrap, capped, faded at both ends, and suppressed by every guard. */
static void celebration(void) {
    sc_head_init(&p, &WIN);
    int starts;
    sc_move_t m = gesture(SC_MOVE_CELEBRATE, 3);
    assert(sc_move_duration_ms(&m) == 3600);
    assert(sc_head_push(&p, m, 0, &starts) && starts == 0);
    int min_y = 10000, max_y = -10000, min_q = 10000, max_q = -10000;
    for (int t = 0; t < 3600; t += 40) {
        assert(step(t, 460, 690) && inside());
        if (y < min_y) min_y = y;
        if (y > max_y) max_y = y;
        if (q < min_q) min_q = q;
        if (q > max_q) max_q = q;
    }
    assert(max_y - min_y > 120 && max_q - min_q > 20);   /* it really sways and bounces */
    assert(step(3600, 460, 690) && y == 460 && q == 690);   /* ends where it started, then blends */

    uint8_t a[3], b[3];
    /* Smooth in time, including over the hue wrap (2400 ms) and at the fades. */
    for (int t = 0; t < 3600; t++) {
        sc_rainbow_rgb(t, 3600, 0, 168, a);
        sc_rainbow_rgb(t + 1, 3600, 0, 168, b);
        for (int c = 0; c < 3; c++) {
            int d = (int)b[c] - (int)a[c];
            assert(d >= -2 && d <= 2);
            assert(a[c] <= 168);
        }
    }
    /* Neighbouring LEDs differ (a travelling rainbow, not one colour), and
     * the colour comes back round after one wheel. */
    sc_rainbow_rgb(1200, 3600, 0, 168, a);
    sc_rainbow_rgb(1200, 3600, 1, 168, b);
    assert(memcmp(a, b, 3) != 0);
    sc_rainbow_rgb(600, 7200, 3, 168, a);
    sc_rainbow_rgb(600 + SC_RAINBOW_PERIOD_MS, 7200, 3, 168, b);
    assert(memcmp(a, b, 3) == 0);
    /* Faded at both ends, full in the middle, black outside the dance. */
    sc_rainbow_rgb(0, 3600, 0, 168, a);
    assert(a[0] == 0 && a[1] == 0 && a[2] == 0);
    sc_rainbow_rgb(3599, 3600, 0, 168, a);
    assert(a[0] <= 2 && a[1] <= 2 && a[2] <= 2);
    sc_rainbow_rgb(1800, 3600, 0, 168, a);
    assert(a[0] == 168 || a[1] == 168 || a[2] == 168);
    sc_rainbow_rgb(3600, 3600, 0, 168, a);
    assert(a[0] == 0 && a[1] == 0 && a[2] == 0);
    sc_rainbow_rgb(-40, 3600, 0, 168, a);
    assert(a[0] == 0 && a[1] == 0 && a[2] == 0);

    /* It shows unless quiet hours or the battery guards suppress it:
     * every other light setting gives way to the rainbow. */
    assert(sc_celebration_shows(false, false, false));
    assert(!sc_celebration_shows(true, false, false));   /* quiet hours */
    assert(!sc_celebration_shows(false, true, false));   /* low battery */
    assert(!sc_celebration_shows(false, false, true));   /* unread gauge */
}

/* The top touch panel: a short tap in one zone (or drifting to its
 * neighbour) counts once, on release; one stray sample, a long pet and a
 * swipe across all three zones do not. OUTPUT1: two bits a zone. */
static void top_touch(void) {
    sc_top_touch_t t;
    memset(&t, 0, sizeof(t));
    assert(!sc_top_touch_tap(&t, 0x00, 0, false));
    assert(!sc_top_touch_tap(&t, 0x04, 0, false));          /* middle zone, strength 1 */
    assert(!sc_top_touch_tap(&t, 0x08, 40 * MS, false));    /* middle, strength 2 */
    assert(sc_top_touch_tap(&t, 0x00, 120 * MS, false));    /* released: a tap */
    assert(!sc_top_touch_tap(&t, 0x00, 160 * MS, false));   /* once only */

    memset(&t, 0, sizeof(t));
    assert(!sc_top_touch_tap(&t, 0x02, 0, false));
    assert(!sc_top_touch_tap(&t, 0x00, 40 * MS, false));    /* one sample: noise, not a tap */

    memset(&t, 0, sizeof(t));
    assert(!sc_top_touch_tap(&t, 0x04, 0, false));          /* weak burst, strength 1 */
    assert(!sc_top_touch_tap(&t, 0x04, 80 * MS, false));
    assert(!sc_top_touch_tap(&t, 0x00, 160 * MS, false));   /* untouched noise: no tap */

    memset(&t, 0, sizeof(t));
    assert(!sc_top_touch_tap(&t, 0x20, 0, false));          /* right zone, strength 2 */
    assert(!sc_top_touch_tap(&t, 0x20, 400 * MS, false));
    assert(!sc_top_touch_tap(&t, 0x00, 900 * MS, false));   /* a long pet */

    memset(&t, 0, sizeof(t));
    assert(!sc_top_touch_tap(&t, 0x02, 0, false));          /* left, strength 2 */
    assert(!sc_top_touch_tap(&t, 0x08, 80 * MS, false));    /* middle */
    assert(!sc_top_touch_tap(&t, 0x20, 160 * MS, false));   /* right: a swipe */
    assert(!sc_top_touch_tap(&t, 0x00, 240 * MS, false));

    /* The same drift while the head moves in a call is a tap: the
     * panel travels under the finger. */
    memset(&t, 0, sizeof(t));
    assert(!sc_top_touch_tap(&t, 0x02, 0, true));
    assert(!sc_top_touch_tap(&t, 0x08, 80 * MS, true));
    assert(!sc_top_touch_tap(&t, 0x20, 160 * MS, true));
    assert(sc_top_touch_tap(&t, 0x00, 240 * MS, true));

    memset(&t, 0, sizeof(t));
    assert(!sc_top_touch_tap(&t, 0x08, 0, false));
    assert(!sc_top_touch_tap(&t, 0x21, 80 * MS, false));    /* strongest zone wins: right */
    assert(sc_top_touch_tap(&t, 0x00, 160 * MS, false));    /* neighbour drift still taps */

    /* Single against double: a lone tap is held for the gap, then single. */
    sc_top_tap_classifier_t c;
    memset(&c, 0, sizeof(c));
    assert(sc_top_tap_classify(&c, true, 0, false, 0, 120 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, false, 0, false, 0, 900 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, false, 0, false, 0, 940 * MS) == SC_TOP_TAP_SINGLE);
    assert(sc_top_tap_classify(&c, false, 0, false, 0, 1000 * MS) == SC_TOP_TAP_NONE);

    /* A second tap beginning inside the gap is a double, even released
     * after it; the held single never fires. */
    memset(&c, 0, sizeof(c));
    assert(sc_top_tap_classify(&c, true, 0, false, 0, 120 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, false, 0, true, 500 * MS, 640 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, true, 500 * MS, false, 500 * MS, 900 * MS) == SC_TOP_TAP_DOUBLE);
    assert(sc_top_tap_classify(&c, false, 0, false, 0, 1500 * MS) == SC_TOP_TAP_NONE);

    /* A second contact that becomes a long pet releases the held single. */
    memset(&c, 0, sizeof(c));
    assert(sc_top_tap_classify(&c, true, 0, false, 0, 120 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, false, 0, true, 300 * MS, 900 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, false, 0, true, 300 * MS, 1040 * MS) == SC_TOP_TAP_SINGLE);

    /* A second tap beginning 680 ms after the first release is
     * still a double: the gap is a forgiving 800 ms. */
    memset(&c, 0, sizeof(c));
    assert(sc_top_tap_classify(&c, true, 0, false, 0, 120 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, true, 800 * MS, false, 800 * MS, 920 * MS) == SC_TOP_TAP_DOUBLE);

    /* Two taps further apart are two singles. */
    memset(&c, 0, sizeof(c));
    assert(sc_top_tap_classify(&c, true, 0, false, 0, 120 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, false, 0, true, 1000 * MS, 1040 * MS) == SC_TOP_TAP_SINGLE);
    assert(sc_top_tap_classify(&c, true, 1000 * MS, false, 1000 * MS, 1120 * MS) == SC_TOP_TAP_NONE);
    assert(sc_top_tap_classify(&c, false, 0, false, 0, 1960 * MS) == SC_TOP_TAP_SINGLE);
}


/* The registered animations: one descriptor each, with durations,
 * colours, head steps and live-state functions. Developer settings
 * and callers by ID both read this same registry. */
static const sc_animation_descriptor_t *animation(const char *id) {
    const sc_animation_descriptor_t *a = sc_animation_registry_find(id);
    assert(a);
    return a;
}
static void animations(void) {
    uint8_t rgb[3];
    assert(sc_animation_registry_count() == 12);
    assert(sc_animation_registry_visible_count() == 12);
    assert(!sc_animation_registry_find("nope"));
    assert(!sc_animation_registry_at(-1));
    assert(!sc_animation_registry_at(sc_animation_registry_count()));
    for (int i = 0; i < sc_animation_registry_count(); i++) {
        const sc_animation_descriptor_t *a = sc_animation_registry_at(i);
        assert(a && a->id && a->name && a->detail && a->developer_visible);
        assert(a->duration_ms > 0);
        if (a->live_pose) {
            assert(a->step_count == 0 && !a->return_to_default);
            assert(a->entry_ms > 0 && a->pose_hold_ms >= a->entry_ms);
            assert(a->pose_hold_ms < a->duration_ms);
            assert(a->live_rgb || a->live_frame);
            assert(a->led_rgb || a->led_frame);
        } else {
            assert(a->steps && a->step_count >= 1 && a->step_count <= 4);
            assert(!a->return_to_default || a->step_count < 4);
        }
        for (int j = i + 1; j < sc_animation_registry_count(); j++) {
            assert(strcmp(a->id, sc_animation_registry_at(j)->id));
        }
    }
    assert(animation("default")->duration_ms == 600);
    assert(animation("greet")->duration_ms == 1200);
    assert(animation("nod")->duration_ms == 2000);
    assert(animation("shake")->duration_ms == 2400);
    assert(animation("curious")->duration_ms == 2000);
    assert(animation("celebration")->duration_ms == 4200);
    assert(animation("ack")->duration_ms == 2400);
    assert(animation("listening")->duration_ms == 2400);
    assert(animation("thinking")->duration_ms == 4500);
    assert(animation("speaking")->duration_ms == 3000);
    assert(animation("sleep")->duration_ms == 3600);
    assert(!animation("sleep")->return_to_default);
    assert(animation("surprised")->duration_ms == 2001);
    assert(animation("surprised")->return_to_default);
    assert(sc_animation_descriptor_rgb(animation("sleep"), 200, rgb));
    assert(rgb[0] == 255 && rgb[1] == 122 && rgb[2] == 26);
    assert(sc_animation_descriptor_rgb(animation("sleep"), 3599, rgb));
    assert(rgb[0] == 0 && rgb[1] == 0 && rgb[2] == 0);
    assert(animation("speaking")->entry_ms == 1200);   /* gentle entry */
    assert(animation("speaking")->pose_hold_ms == 2200);
    assert(sc_animation_descriptor_rgb(animation("greet"), 600, rgb));
    assert(rgb[0] == 0 && rgb[1] == 255 && rgb[2] == 0);
    assert(sc_animation_descriptor_rgb(animation("nod"), 700, rgb));
    assert(rgb[0] == 255 && rgb[1] == 122 && rgb[2] == 26);   /* #FF7A1A */
    assert(sc_animation_descriptor_rgb(animation("shake"), 450, rgb));
    assert(rgb[0] == 255 && rgb[1] == 0 && rgb[2] == 0);
    assert(sc_animation_descriptor_rgb(animation("shake"), 2000, rgb));
    assert(rgb[0] == 77 && rgb[1] == 0 && rgb[2] == 0);   /* 30% red rest */
    assert(sc_animation_descriptor_rgb(animation("ack"), 0, rgb));
    assert(rgb[0] == 26 && rgb[1] == 44 && rgb[2] == 255);   /* #1A2CFF */
    assert(sc_animation_descriptor_rgb(animation("ack"), 1200, rgb));
    assert(rgb[0] == 8 && rgb[1] == 13 && rgb[2] == 77);   /* 30% hold */
    assert(sc_animation_descriptor_rgb(animation("curious"), 700, rgb));
    assert(rgb[2] > rgb[1] && rgb[1] > rgb[0] && rgb[2] <= 130);
    assert(sc_animation_descriptor_rgb(animation("listening"), 900, rgb));
    assert(rgb[2] > rgb[1] && rgb[1] > rgb[0]);   /* blue swell */
    assert(animation("listening")->live_rgb);     /* push-to-talk lights only */
    assert(!sc_animation_descriptor_rgb(animation("thinking"), 400, rgb));
    assert(!animation("thinking")->live_rgb && animation("thinking")->live_frame);
    uint8_t frame[SC_ANIMATION_LED_COUNT][3];
    assert(sc_animation_descriptor_frame(animation("thinking"), 400, frame));
    assert(frame[0][0] == 147 && frame[0][1] == 51 && frame[0][2] == 234);
    assert(frame[6][0] == 26 && frame[6][1] == 9 && frame[6][2] == 42);
    uint8_t live_frame[SC_ANIMATION_LED_COUNT][3];
    animation("thinking")->live_frame(400, live_frame);
    assert(!memcmp(frame, live_frame, sizeof(frame)));   /* #9333EA chase */
    assert(sc_animation_descriptor_rgb(animation("speaking"), 450, rgb));
    assert(rgb[0] == 255 && rgb[1] == 122 && rgb[2] == 26);   /* Purrito orange peak */
    assert(!sc_animation_descriptor_rgb(animation("celebration"), 100, rgb));
    assert(!sc_animation_descriptor_rgb(animation("nod"), 2000, rgb));
    assert(!sc_animation_descriptor_rgb(animation("nod"), -1, rgb));

    /* Thinking enters up-left, arcs up-right and back, repeating,
     * with the pitch rising through each arc. */
    float yaw_deg, pitch_deg;
    animation("thinking")->live_pose(0, &yaw_deg, &pitch_deg);
    assert(yaw_deg == -26.0f && pitch_deg == 10.0f);
    animation("thinking")->live_pose(700, &yaw_deg, &pitch_deg);
    assert(yaw_deg == -26.0f && pitch_deg == 10.0f);
    animation("thinking")->live_pose(1500, &yaw_deg, &pitch_deg);
    assert(yaw_deg == 0.0f && pitch_deg == 14.0f);
    animation("thinking")->live_pose(2300, &yaw_deg, &pitch_deg);
    assert(yaw_deg == 26.0f && pitch_deg == 10.0f);
    animation("thinking")->live_pose(3100, &yaw_deg, &pitch_deg);
    assert(yaw_deg == 0.0f && pitch_deg == 14.0f);
    animation("thinking")->live_pose(3900, &yaw_deg, &pitch_deg);
    assert(yaw_deg == -26.0f && pitch_deg == 10.0f);
    animation("thinking")->live_pose(5500, &yaw_deg, &pitch_deg);
    assert(yaw_deg == 26.0f && pitch_deg == 10.0f);

    /* The live LED timelines are the Developer timelines, apart
     * from the preview's fade-out at the very end. */
    const char *live_ids[] = { "curious", "listening", "speaking" };
    for (unsigned i = 0; i < sizeof(live_ids) / sizeof(live_ids[0]); i++) {
        const sc_animation_descriptor_t *a = animation(live_ids[i]);
        for (int elapsed = 0; elapsed <= 1800 && elapsed <= a->duration_ms - 250;
             elapsed += 100) {
            uint8_t preview[3], live[3];
            assert(sc_animation_descriptor_rgb(a, elapsed, preview));
            a->live_rgb(elapsed, 0, live);
            assert(!memcmp(preview, live, sizeof(preview)));
        }
    }
}

/* One presentation owner: safety, celebration, Developer preview,
 * speaking, thinking, wake curious/ack, push-to-talk listening,
 * explicit colour, then legacy.
 * Legacy and explicit colour never overwrite an animation owner. */
static void presentation(void) {
    sc_presentation_inputs_t in = { 0 };
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_LEGACY);
    in.explicit_colour = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_EXPLICIT);
    in.listening = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_LISTENING);
    in.wake_animation = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_WAKE);
    in.thinking = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_THINKING);
    in.speaking = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_SPEAKING);
    in.developer_animation = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_DEVELOPER);
    in.celebration = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_CELEBRATION);
    in.safety = true;
    assert(sc_presentation_owner(&in) == SC_PRESENTATION_SAFETY);
    assert(sc_presentation_is_animation(SC_PRESENTATION_WAKE));
    assert(sc_presentation_is_animation(SC_PRESENTATION_LISTENING));
    assert(sc_presentation_is_animation(SC_PRESENTATION_THINKING));
    assert(sc_presentation_is_animation(SC_PRESENTATION_SPEAKING));
    assert(!sc_presentation_is_animation(SC_PRESENTATION_EXPLICIT));
    assert(!sc_presentation_is_animation(SC_PRESENTATION_LEGACY));
}

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    if (!strcmp(argv[1], "queue")) queue_and_start_times();
    else if (!strcmp(argv[1], "wait")) a_look_waits_out_the_hold();
    else if (!strcmp(argv[1], "estimates")) estimates_and_late_steps();
    else if (!strcmp(argv[1], "blend")) a_move_during_the_blend();
    else if (!strcmp(argv[1], "cancel")) cancel();
    else if (!strcmp(argv[1], "fuzz")) anything_stays_inside();
    else if (!strcmp(argv[1], "light")) light();
    else if (!strcmp(argv[1], "celebration")) celebration();
    else if (!strcmp(argv[1], "top_touch")) top_touch();
    else if (!strcmp(argv[1], "animations")) animations();
    else if (!strcmp(argv[1], "presentation")) presentation();
    else return 2;
    return 0;
}
"""


class StackChanMovesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cc = shlex.split(os.environ.get("CC", "cc"))
        if not cc or not shutil.which(cc[0]):
            raise unittest.SkipTest("C compiler unavailable")
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        out = Path(tmp.name)
        (out / "harness.c").write_text(HARNESS)
        cls.exe = out / "moves"
        subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-g", *sanitizer_flags(), "-I", str(BOARDS),
                        str(out / "harness.c"), str(BOARDS / "stackchan_moves.c"),
                        str(BOARDS / "stackchan_animations" / "registry.c"), "-o", str(cls.exe), "-lm"],
                       check=True)

    def run_case(self, case):
        result = subprocess.run([str(self.exe), case], capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_four_moves_wait_and_each_knows_when_it_starts(self):
        self.run_case("queue")

    def test_a_look_waits_out_the_hold_of_the_look_before_it(self):
        self.run_case("wait")

    def test_holds_count_from_the_pose_and_the_start_estimates_count_them(self):
        self.run_case("estimates")

    def test_a_move_during_the_blend_starts_from_the_blend(self):
        self.run_case("blend")

    def test_cancel_lets_go_at_once(self):
        self.run_case("cancel")

    def test_any_moves_at_any_times_stay_inside_the_window(self):
        self.run_case("fuzz")

    def test_the_light_shows_once_holds_and_ends_once(self):
        self.run_case("light")

    def test_celebration_dance_and_rainbow(self):
        self.run_case("celebration")

    def test_top_touch_tap(self):
        self.run_case("top_touch")

    def test_the_named_animations_have_their_colours_and_durations(self):
        self.run_case("animations")

    def test_one_presentation_owner_wins_over_legacy_and_explicit_colour(self):
        self.run_case("presentation")


if __name__ == "__main__":
    unittest.main()
