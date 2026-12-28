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

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Muse's moves of Stack-Chan's head and the colour of its 12 LEDs, as plans the
 * motion task follows on its own clock (board_m5stack_stackchan.c, the only
 * writer of the servos and the LEDs). Plain C, no locks and no hardware: the
 * board holds its lock around every call, and the host tests run it as is.
 * Positions are raw servo steps (0.3125 degrees each), times microseconds.
 *
 * A head plan is a queue of moves. A look travels to a pose and holds it; a
 * gesture plays around the pose it starts from and ends there. A look's hold
 * lasts through the gestures queued after it; a look queued after it waits it
 * out. Once nothing runs and the hold is over, the head blends back to what
 * the motion task's own patterns ask for, and the plan lets go of it, its hold
 * with it. The window may change meanwhile (the board's pitch stall limits): a
 * move starts from, and a pose holds and blends back from, inside it as it is
 * then.
 */

#define SC_STEPS_PER_5_DEG 16   /* 0.3125 degrees a step */
#define SC_MOVES_MAX 4          /* moves waiting behind the running one */
#define SC_BLEND_MS 600         /* from Muse's pose back to the motion task's own */

typedef enum { SC_MOVE_LOOK, SC_MOVE_NOD, SC_MOVE_SHAKE, SC_MOVE_LOOK_AROUND, SC_MOVE_CELEBRATE } sc_move_kind_t;

typedef struct {
    int min, center, max;
} sc_axis_t;

typedef struct {
    sc_axis_t yaw, pitch;
} sc_window_t;

typedef struct {
    sc_move_kind_t kind;
    int yaw, pitch;   /* a look's goal, clamped into the window when it's queued and again when it starts */
    int move_ms;      /* a look's travel */
    int hold_ms;      /* how long a look's pose stays after it arrives */
    int count;        /* a gesture's repeats */
} sc_move_t;

typedef struct {
    sc_window_t win;
    sc_move_t queue[SC_MOVES_MAX];
    int first, n;
    bool running;
    sc_move_t cur;
    int64_t cur_start_us;
    int from_yaw, from_pitch;   /* where the running move set out from */
    int base_yaw, base_pitch;   /* a gesture's centre, inside the window by its amplitude */
    bool owned;                 /* a move runs, a pose holds or the head blends back */
    int pose_yaw, pose_pitch;   /* the pose the last finished move left */
    int64_t hold_until_us;
    unsigned starts;            /* moves started, ever (for the board's log) */
    bool blending;
    int64_t blend_start_us;
    int out_yaw, out_pitch;     /* the pose the last step gave */
} sc_head_plan_t;

void sc_head_init(sc_head_plan_t *p, const sc_window_t *win);
/* Degrees from the centre to steps (to the nearest). */
int sc_deg_to_steps(int deg);
/* A move's own time: a look's travel, a gesture's repeats. */
int sc_move_duration_ms(const sc_move_t *m);
/* Queues m (a look's goal clamped into the window first). False when SC_MOVES_MAX wait already. *starts_in_ms:
 * when it starts, after the running move and the ones before it, a look after the hold of the look before it too
 * (an estimate). */
bool sc_head_push(sc_head_plan_t *p, sc_move_t m, int64_t now_us, int *starts_in_ms);

/* Room for another move. */
bool sc_head_has_room(const sc_head_plan_t *p);
/* A move waits and nothing of Muse's has the head: the next step needs where the head really is. */
bool sc_head_needs_pose(const sc_head_plan_t *p);
/* The pose for now. head_*: where the head is (only read when sc_head_needs_pose); auto_*: what the motion task's
 * own patterns ask for. True while the plan has the head, with the pose in *yaw, *pitch. */
bool sc_head_step(sc_head_plan_t *p, int64_t now_us, int head_yaw, int head_pitch, int auto_yaw, int auto_pitch,
                  int *yaw, int *pitch);
/* Drops every move and lets go of the head at once. */
void sc_head_cancel(sc_head_plan_t *p);
bool sc_head_busy(const sc_head_plan_t *p);

/* The LEDs' colour: one colour Muse set, for a while. */
typedef struct {
    bool on, shown, ended;
    uint8_t r, g, b;
    int64_t until_us;
} sc_light_t;

typedef enum {
    SC_LIGHT_NONE,   /* not Muse's: the motion task's own colours */
    SC_LIGHT_SHOW,   /* write this colour */
    SC_LIGHT_HOLD,   /* Muse's colour, already shown */
    SC_LIGHT_END,    /* Muse's colour just ended: the motion task's own colours again (black when it shows none) */
} sc_light_step_t;

/* hold_ms 0: Muse's colour ends now (if it was on). */
void sc_light_set(sc_light_t *l, uint8_t r, uint8_t g, uint8_t b, int hold_ms, int64_t now_us);
sc_light_step_t sc_light_step(sc_light_t *l, int64_t now_us, uint8_t rgb[3]);
/* As if it had run out: the next step reports the end once, if it was on. */
void sc_light_cancel(sc_light_t *l);
/* Something else wrote the LEDs: the next step shows Muse's colour again, if it's on. */
void sc_light_redraw(sc_light_t *l);

/*
 * The celebration rainbow: a smooth travelling hue across the 12 LEDs
 * (each LED its own colour, a twelfth of the wheel from its neighbour),
 * one full wheel every SC_RAINBOW_PERIOD_MS, easing in and out over
 * SC_RAINBOW_FADE_MS at each end of the dance so it neither pops on nor
 * cuts off. Integer hue math: neighbouring milliseconds and the wrap
 * from the last hue back to the first differ by a step or two of 255,
 * never a jump. max_level caps every channel (the board's 168).
 */
#define SC_RAINBOW_LEDS      12
#define SC_RAINBOW_PERIOD_MS 2400   /* one full hue wheel; a dance repeat is half of it */
#define SC_RAINBOW_FADE_MS   240

/* One LED's colour elapsed_ms into a celebration of total_ms. */
void sc_rainbow_rgb(int64_t elapsed_ms, int64_t total_ms, int led, int max_level, uint8_t rgb[3]);
/* Whether the rainbow may show now: it takes priority over every other
 * light setting while the dance runs, overriding an explicit Muse colour
 * (the yellow notification or a manual colour), a wake's
 * ack/curious/afterglow and the error/listening patterns; the board
 * redraws an explicit colour afterwards if it is still on. Only quiet
 * hours (which refuse the celebration) and a low or unread battery
 * (LEDs dark for safety) suppress it. */
bool sc_celebration_shows(bool quiet_hours, bool low_battery, bool unread);

/*
 * The three-zone Si12T touch panel on top of the head. Its OUTPUT1 register
 * carries a two-bit strength (0 none to 3 high) for each zone. A tap is a
 * contact seen in at least two polls, reaching strength 2 (weak strength-1
 * bursts happen untouched and must not clear a notification), released
 * within 700 ms, without travelling across all three zones: a long pet or
 * a full swipe is not a tap.
 * The board polls it and uses a tap to clear an explicit notification colour.
 */
typedef struct {
    bool down;
    int samples;
    int peak;
    int min_zone, max_zone;
    int64_t down_since_us;
} sc_top_touch_t;

/* Feed one OUTPUT1 sample. True once, on the release that completes a tap.
 * head_moving (a live call's Listening/Speaking animation): the panel
 * travels under the finger, so a tap may drift across all three zones
 * and still count; at rest that drift is a swipe, not a tap. */
bool sc_top_touch_tap(sc_top_touch_t *t, uint8_t output1, int64_t now_us, bool head_moving);

/* Two taps whose second contact begins within this long of the first tap's
 * release are a double tap. A single tap is held back for that long (longer
 * while a possible second contact is still down) so it can be told apart. */
#define SC_TOP_DOUBLE_TAP_GAP_US 800000
#define SC_TOP_TAP_MAX_US        700000

typedef enum {
    SC_TOP_TAP_NONE,
    SC_TOP_TAP_SINGLE,
    SC_TOP_TAP_DOUBLE,
} sc_top_tap_action_t;

typedef struct {
    bool pending;              /* a first tap waiting out the gap */
    int64_t pending_since_us;  /* when that tap was released */
} sc_top_tap_classifier_t;

/* Classify top-panel taps on each good poll. tap: sc_top_touch_tap() just
 * fired, with tap_down_since_us that contact's start. contact_down and
 * contact_down_since_us: a contact in progress now. Returns SINGLE once
 * the gap passes with no second tap, DOUBLE on the second tap, else NONE.
 * A second contact that turns into a long pet or swipe releases the held
 * single instead of swallowing it. */
sc_top_tap_action_t sc_top_tap_classify(sc_top_tap_classifier_t *c, bool tap,
                                        int64_t tap_down_since_us, bool contact_down,
                                        int64_t contact_down_since_us, int64_t now_us);

#ifdef __cplusplus
}
#endif
