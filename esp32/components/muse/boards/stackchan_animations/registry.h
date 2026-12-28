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
 * Stack-Chan's animation registry: the single declaration of every
 * named animation.
 *
 * To add an animation, add one descriptor (and any small LED, pose
 * or step data it needs) to registry.c. Developer > Animations is
 * built from the registry, so a developer-visible descriptor appears
 * there with no settings code to edit. Any firmware code can run it
 * by stable ID through stackchan_animation_run_id() in
 * ../stackchan_commands.h, or pass the descriptor itself to
 * stackchan_animation_run().
 *
 * The board remains the only physical writer of the servos and LEDs.
 * A descriptor is data and pure timeline functions; it never touches
 * hardware, locks, modes or settings. IDs are unique slugs, name and
 * detail are required, at most four steps queue (fewer with
 * return_to_default), and duration_ms must cover the steps. A
 * pose-driven animation instead declares live_pose, entry_ms and
 * pose_hold_ms: the board blends in over entry_ms, renders the same
 * pose timeline in the Developer preview and the live state, then
 * blends back to centre over the rest of duration_ms in the preview.
 * A new live_rgb/live_pose does not by itself create a live
 * conversation state; the board maps modes to descriptors explicitly.
 */

#define SC_PURRITO_ORANGE_R 255   /* #FF7A1A */
#define SC_PURRITO_ORANGE_G 122
#define SC_PURRITO_ORANGE_B 26
#define SC_THINKING_PURPLE_R 147  /* #9333EA, as in the project space */
#define SC_THINKING_PURPLE_G 51
#define SC_THINKING_PURPLE_B 234
#define SC_ANIMATION_LED_COUNT 12
#define SC_ANIMATION_SHAKE_REST_PERCENT 30

/* Thinking's sky-searching pose: entry up and to Stack-Chan's left,
 * then an arc to up-right and back, repeating until another
 * animation takes over. Pitch rises a little through each arc. */
#define SC_THINKING_YAW_LEFT_DEG   (-26)
#define SC_THINKING_YAW_RIGHT_DEG  26
#define SC_THINKING_PITCH_DEG      10
#define SC_THINKING_ARC_LIFT_DEG   4
#define SC_THINKING_ENTRY_MS       700
#define SC_THINKING_LEG_MS         1600
#define SC_THINKING_PERIOD_MS      (2 * SC_THINKING_LEG_MS)

/* Speaking's canonical pose: centred and slightly raised. Its entry
 * is deliberately slower than the other state entries: arriving from
 * Thinking's wide arc in 600 ms read as a snap, so it eases over
 * 1.2 s in both the Developer preview and the live reply. */
#define SC_SPEAKING_YAW_DEG    0
#define SC_SPEAKING_PITCH_DEG  3
#define SC_SPEAKING_ENTRY_MS   1200

typedef enum {
    SC_ANIMATION_STEP_LOOK,
    SC_ANIMATION_STEP_NOD,
    SC_ANIMATION_STEP_SHAKE,
    SC_ANIMATION_STEP_CELEBRATE,
} sc_animation_step_kind_t;

/* One queued head step. Degrees are from centre, yaw negative to
 * Stack-Chan's left and pitch positive up. */
typedef struct {
    sc_animation_step_kind_t kind;
    int yaw_deg;
    int pitch_deg;
    int move_ms;
    int hold_ms;
    int count;
} sc_animation_step_t;

/* A Developer-preview LED timeline. False when the animation has no
 * uniform LED timeline of its own (celebration's rainbow is drawn by
 * the dance) or when elapsed_ms is outside the animation. */
typedef bool (*sc_animation_led_fn)(int64_t elapsed_ms, int duration_ms,
                                    uint8_t rgb[3]);

/* The canonical live colour timeline. The Developer preview uses
 * this same timeline, with only a fade-out added at its end, so the
 * preview and the live state animate alike. level_percent is kept
 * for callers that have a voice level; the named timelines do not
 * restate a separate voice-reactive pattern. */
typedef void (*sc_animation_live_rgb_fn)(int64_t elapsed_ms, int level_percent,
                                         uint8_t rgb[3]);

/* A per-LED preview timeline, for an animation whose light travels
 * round the ring instead of showing one uniform colour. False when
 * elapsed_ms is outside the animation. */
typedef bool (*sc_animation_led_frame_fn)(
    int64_t elapsed_ms, int duration_ms,
    uint8_t rgb[SC_ANIMATION_LED_COUNT][3]);

/* The same per-LED timeline live, with no preview fade-out. */
typedef void (*sc_animation_live_frame_fn)(
    int64_t elapsed_ms, uint8_t rgb[SC_ANIMATION_LED_COUNT][3]);

/* The canonical pose timeline, in degrees from centre. For a
 * pose-driven animation the board blends from the starting pose to
 * this timeline over entry_ms; the timeline itself then holds or
 * repeats for as long as the live state lasts. */
typedef void (*sc_animation_pose_fn)(int64_t elapsed_ms,
                                     float *yaw_deg, float *pitch_deg);

typedef struct {
    const char *id;              /* stable slug: "thinking", "ack", ... */
    const char *name;            /* Developer settings row title */
    const char *detail;          /* Developer settings row value */
    int duration_ms;
    bool developer_visible;
    bool return_to_default;      /* queue the centre look after the steps */
    const sc_animation_step_t *steps;
    int step_count;
    int entry_ms;                /* pose-driven: blend-in time */
    int pose_hold_ms;            /* pose-driven: return starts here */
    sc_animation_led_fn led_rgb;
    sc_animation_led_frame_fn led_frame; /* per-LED preview, if any */
    sc_animation_live_rgb_fn live_rgb;   /* NULL when not a live state */
    sc_animation_live_frame_fn live_frame; /* per-LED live timeline */
    sc_animation_pose_fn live_pose;      /* NULL when the pose is fixed */
} sc_animation_descriptor_t;

int sc_animation_registry_count(void);
const sc_animation_descriptor_t *sc_animation_registry_at(int index);
const sc_animation_descriptor_t *sc_animation_registry_find(const char *id);
int sc_animation_registry_visible_count(void);

/* The descriptor's preview LED colour elapsed_ms in. */
bool sc_animation_descriptor_rgb(const sc_animation_descriptor_t *animation,
                                 int64_t elapsed_ms, uint8_t rgb[3]);

/* The descriptor's preview LED frame elapsed_ms in. */
bool sc_animation_descriptor_frame(
    const sc_animation_descriptor_t *animation, int64_t elapsed_ms,
    uint8_t rgb[SC_ANIMATION_LED_COUNT][3]);

static inline int sc_animation_scale(int value, int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    return (value * percent + 50) / 100;
}

#ifdef __cplusplus
}
#endif
