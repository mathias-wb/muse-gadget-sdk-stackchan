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
 * return_to_default), and duration_ms must cover the steps. A new
 * live_rgb/live_pose does not by itself create a live conversation
 * state; the board maps modes to descriptors explicitly.
 */

#define SC_PURRITO_ORANGE_R 255   /* #FF7A1A */
#define SC_PURRITO_ORANGE_G 122
#define SC_PURRITO_ORANGE_B 26
#define SC_ANIMATION_SHAKE_REST_PERCENT 30

/* Thinking's pondering pose: up and to Stack-Chan's left, swinging
 * repeatedly between these yaw endpoints until another animation
 * takes over. */
#define SC_THINKING_YAW_LEFT_DEG   (-26)
#define SC_THINKING_YAW_RIGHT_DEG  (-10)
#define SC_THINKING_PITCH_DEG      10
#define SC_THINKING_PERIOD_MS      1600

/* Speaking's canonical pose: centred and slightly raised. */
#define SC_SPEAKING_YAW_DEG    0
#define SC_SPEAKING_PITCH_DEG  3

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

/* A live conversation-state colour. level_percent is the voice level
 * for speaking and is ignored by the other states. */
typedef void (*sc_animation_live_rgb_fn)(int64_t elapsed_ms, int level_percent,
                                         uint8_t rgb[3]);

/* A live conversation-state pose, in degrees from centre. */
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
    sc_animation_led_fn led_rgb;
    sc_animation_live_rgb_fn live_rgb;   /* NULL when not a live state */
    sc_animation_pose_fn live_pose;      /* NULL when the pose is fixed */
} sc_animation_descriptor_t;

int sc_animation_registry_count(void);
const sc_animation_descriptor_t *sc_animation_registry_at(int index);
const sc_animation_descriptor_t *sc_animation_registry_find(const char *id);
int sc_animation_registry_visible_count(void);

/* The descriptor's preview LED colour elapsed_ms in. */
bool sc_animation_descriptor_rgb(const sc_animation_descriptor_t *animation,
                                 int64_t elapsed_ms, uint8_t rgb[3]);

static inline int sc_animation_scale(int value, int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    return (value * percent + 50) / 100;
}

#ifdef __cplusplus
}
#endif
