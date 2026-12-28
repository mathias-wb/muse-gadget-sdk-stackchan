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

#include "registry.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "wake.h"

/*
 * Every named Stack-Chan animation, declared once.
 *
 * Curious and ack are the wake variants and the listening
 * presentation after a wake. Push-to-talk uses only Listening's
 * light pulse, with no generic listening motion; a live call's user
 * turn runs the Listening animation itself. Thinking arcs
 * up-left to up-right and back until another animation takes over.
 * Speaking is Purrito orange. Celebration's rainbow is drawn by the
 * dance itself, so it has no uniform LED timeline here. For the
 * pose-driven states, the Developer preview and the live state use
 * the same pose and LED timelines; the preview only adds its
 * return to centre and LED fade-out at the end.
 */

static int envelope(int64_t elapsed_ms, int duration_ms, int fade_ms)
{
    if (elapsed_ms < 0 || elapsed_ms >= duration_ms) return 0;
    int64_t left = duration_ms - elapsed_ms;
    int64_t edge = elapsed_ms < left ? elapsed_ms : left;
    if (edge >= fade_ms) return 100;
    float x = (float)edge / (float)fade_ms;
    return (int)(100.0f * sc_wake_smoothstep(x) + 0.5f);
}

static int fade_in_percent(int64_t elapsed_ms, int fade_ms)
{
    if (elapsed_ms <= 0) return 0;
    if (elapsed_ms >= fade_ms) return 100;
    return (int)(100.0f * sc_wake_smoothstep((float)elapsed_ms / (float)fade_ms) +
                 0.5f);
}

static int fade_out_percent(int64_t elapsed_ms, int duration_ms, int fade_ms)
{
    int64_t left = (int64_t)duration_ms - elapsed_ms;
    if (left <= 0) return 0;
    if (left >= fade_ms) return 100;
    return (int)(100.0f * sc_wake_smoothstep((float)left / (float)fade_ms) + 0.5f);
}

static float swell(int64_t elapsed_ms, int period_ms)
{
    int64_t phase = elapsed_ms < 0 ? 0 : elapsed_ms % period_ms;
    int64_t half = period_ms / 2;
    float x = phase <= half ? (float)phase / (float)half
                            : (float)(period_ms - phase) / (float)half;
    return sc_wake_smoothstep(x);
}

static void scale_rgb(const uint8_t in[3], int percent, uint8_t rgb[3])
{
    rgb[0] = (uint8_t)sc_animation_scale(in[0], percent);
    rgb[1] = (uint8_t)sc_animation_scale(in[1], percent);
    rgb[2] = (uint8_t)sc_animation_scale(in[2], percent);
}

static bool default_pose_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    int level = envelope(elapsed_ms, duration_ms, 200);
    rgb[0] = rgb[1] = rgb[2] = (uint8_t)sc_animation_scale(160, level);
    return true;
}

static bool greet_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    int level = envelope(elapsed_ms, duration_ms, 250);
    rgb[0] = 0;
    rgb[1] = (uint8_t)sc_animation_scale(255, level);
    rgb[2] = 0;
    return true;
}

static bool sleep_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    /* Purrito orange at full strength briefly, then a slow smooth
     * fade to black across the droop and hold. */
    int level = elapsed_ms < 400 ? 100 : fade_out_percent(elapsed_ms - 400, duration_ms - 400, duration_ms - 400);
    const uint8_t orange[3] = { SC_PURRITO_ORANGE_R, SC_PURRITO_ORANGE_G,
                                SC_PURRITO_ORANGE_B };
    scale_rgb(orange, level, rgb);
    return true;
}

static bool surprised_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    int level = envelope(elapsed_ms, duration_ms, 180);
    rgb[0] = (uint8_t)sc_animation_scale(255, level);
    rgb[1] = (uint8_t)sc_animation_scale(210, level);
    rgb[2] = (uint8_t)sc_animation_scale(64, level);
    return true;
}

static bool nod_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    const uint8_t orange[3] = { SC_PURRITO_ORANGE_R, SC_PURRITO_ORANGE_G,
                                SC_PURRITO_ORANGE_B };
    scale_rgb(orange, envelope(elapsed_ms, duration_ms, 200), rgb);
    return true;
}

static int shake_percent(int64_t elapsed_ms)
{
    if (elapsed_ms < 0) return 0;
    if (elapsed_ms >= 1800) return SC_ANIMATION_SHAKE_REST_PERCENT;
    int64_t phase = elapsed_ms % 900;
    float x = phase <= 450 ? (float)phase / 450.0f : (float)(900 - phase) / 450.0f;
    float pulse = sc_wake_smoothstep(x);
    return SC_ANIMATION_SHAKE_REST_PERCENT +
           (int)((100 - SC_ANIMATION_SHAKE_REST_PERCENT) * pulse + 0.5f);
}

static bool shake_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    (void)duration_ms;
    rgb[0] = (uint8_t)sc_animation_scale(255, shake_percent(elapsed_ms));
    rgb[1] = 0;
    rgb[2] = 0;
    return true;
}

static void curious_live_rgb(int64_t elapsed_ms, int level_percent, uint8_t rgb[3])
{
    (void)level_percent;
    int64_t phase = elapsed_ms < 0 ? 0 : elapsed_ms % 1400;
    float x = phase <= 700 ? (float)phase / 700.0f : (float)(1400 - phase) / 700.0f;
    uint8_t wave[3];
    sc_wake_curious_rgb(sc_wake_smoothstep(x), &wave[0], &wave[1], &wave[2]);
    scale_rgb(wave, fade_in_percent(elapsed_ms, 250), rgb);
}

static bool curious_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    uint8_t wave[3];
    curious_live_rgb(elapsed_ms, 0, wave);
    scale_rgb(wave, fade_out_percent(elapsed_ms, duration_ms, 250), rgb);
    return true;
}

static void curious_pose(int64_t elapsed_ms, float *yaw_deg, float *pitch_deg)
{
    (void)elapsed_ms;
    *yaw_deg = -25.0f;
    *pitch_deg = 10.0f;
}

static void ack_live_rgb(int64_t elapsed_ms, int level_percent, uint8_t rgb[3])
{
    (void)level_percent;
    sc_wake_ack_rgb(sc_wake_ack_level_percent(elapsed_ms),
                    &rgb[0], &rgb[1], &rgb[2]);
}

static bool ack_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    uint8_t blue[3];
    ack_live_rgb(elapsed_ms, 0, blue);
    scale_rgb(blue, fade_out_percent(elapsed_ms, duration_ms, 250), rgb);
    return true;
}

static void ack_pose(int64_t elapsed_ms, float *yaw_deg, float *pitch_deg)
{
    (void)elapsed_ms;
    *yaw_deg = -18.0f;
    *pitch_deg = 8.0f;
}

static void listening_live_rgb(int64_t elapsed_ms, int level_percent, uint8_t rgb[3])
{
    (void)level_percent;
    uint8_t blue[3];
    sc_wake_curious_rgb(swell(elapsed_ms, 1800), &blue[0], &blue[1], &blue[2]);
    scale_rgb(blue, fade_in_percent(elapsed_ms, 250), rgb);
}

static bool listening_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    uint8_t blue[3];
    listening_live_rgb(elapsed_ms, 0, blue);
    scale_rgb(blue, fade_out_percent(elapsed_ms, duration_ms, 250), rgb);
    return true;
}

static void listening_pose(int64_t elapsed_ms, float *yaw_deg, float *pitch_deg)
{
    (void)elapsed_ms;
    *yaw_deg = 0.0f;
    *pitch_deg = 0.0f;
}

/* Thinking's lights are the project space's purple chase, not a
 * uniform pulse: #9333EA travelling round the twelve LEDs, one
 * circuit every 1.6 s, each LED at 18% plus 82% of the cubed chase
 * wave. The Developer preview adds only its end fade-out. */
static void thinking_live_frame(int64_t elapsed_ms,
                                uint8_t rgb[SC_ANIMATION_LED_COUNT][3])
{
    float t = (float)(elapsed_ms < 0 ? 0 : elapsed_ms) / 1000.0f;
    for (int i = 0; i < SC_ANIMATION_LED_COUNT; i++) {
        float chase = 0.5f + 0.5f * sinf(6.28318531f *
                                          (t / 1.6f - (float)i / (float)SC_ANIMATION_LED_COUNT));
        float intensity = 0.18f + 0.82f * chase * chase * chase;
        rgb[i][0] = (uint8_t)(SC_THINKING_PURPLE_R * intensity + 0.5f);
        rgb[i][1] = (uint8_t)(SC_THINKING_PURPLE_G * intensity + 0.5f);
        rgb[i][2] = (uint8_t)(SC_THINKING_PURPLE_B * intensity + 0.5f);
    }
}

static bool thinking_led_frame(int64_t elapsed_ms, int duration_ms,
                               uint8_t rgb[SC_ANIMATION_LED_COUNT][3])
{
    thinking_live_frame(elapsed_ms, rgb);
    int fade = fade_out_percent(elapsed_ms, duration_ms, 250);
    for (int i = 0; i < SC_ANIMATION_LED_COUNT; i++) {
        uint8_t lit[3] = { rgb[i][0], rgb[i][1], rgb[i][2] };
        scale_rgb(lit, fade, rgb[i]);
    }
    return true;
}

static void thinking_pose(int64_t elapsed_ms, float *yaw_deg, float *pitch_deg)
{
    if (elapsed_ms < SC_THINKING_ENTRY_MS) {
        *yaw_deg = (float)SC_THINKING_YAW_LEFT_DEG;
        *pitch_deg = (float)SC_THINKING_PITCH_DEG;
        return;
    }
    int64_t arc_ms = elapsed_ms - SC_THINKING_ENTRY_MS;
    float swing = swell(arc_ms, SC_THINKING_PERIOD_MS);
    *yaw_deg = (float)SC_THINKING_YAW_LEFT_DEG +
               (float)(SC_THINKING_YAW_RIGHT_DEG - SC_THINKING_YAW_LEFT_DEG) * swing;
    int64_t leg_ms = arc_ms % SC_THINKING_LEG_MS;
    float leg = (float)leg_ms / (float)SC_THINKING_LEG_MS;
    *pitch_deg = (float)SC_THINKING_PITCH_DEG +
                 (float)SC_THINKING_ARC_LIFT_DEG * sinf(3.14159265f * leg);
}

static void speaking_live_rgb(int64_t elapsed_ms, int level_percent, uint8_t rgb[3])
{
    (void)level_percent;
    int swell_percent = (int)(100.0f * swell(elapsed_ms, 900) + 0.5f);
    int level = sc_animation_scale(35 + 65 * swell_percent / 100,
                                   fade_in_percent(elapsed_ms, 250));
    rgb[0] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_R, level);
    rgb[1] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_G, level);
    rgb[2] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_B, level);
}

static bool speaking_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    uint8_t orange[3];
    speaking_live_rgb(elapsed_ms, 0, orange);
    scale_rgb(orange, fade_out_percent(elapsed_ms, duration_ms, 250), rgb);
    return true;
}

static void speaking_pose(int64_t elapsed_ms, float *yaw_deg, float *pitch_deg)
{
    (void)elapsed_ms;
    *yaw_deg = (float)SC_SPEAKING_YAW_DEG;
    *pitch_deg = (float)SC_SPEAKING_PITCH_DEG;
}

#define LOOK(yaw, pitch, move, hold) \
    { SC_ANIMATION_STEP_LOOK, (yaw), (pitch), (move), (hold), 1 }
#define GESTURE(kind, repeats) \
    { (kind), 0, 0, 0, 0, (repeats) }
#define STEPS(...) \
    .steps = (const sc_animation_step_t[]){ __VA_ARGS__ }, \
    .step_count = (int)(sizeof((const sc_animation_step_t[]){ __VA_ARGS__ }) / \
                        sizeof(sc_animation_step_t))

static const sc_animation_descriptor_t REGISTRY[] = {
    {
        .id = "default", .name = "Default pose", .detail = "Centre",
        .duration_ms = 600, .developer_visible = true,
        STEPS(LOOK(0, 0, 600, 0)),
        .led_rgb = default_pose_led,
    },
    {
        .id = "greet", .name = "Greet", .detail = "Green, at boot",
        .duration_ms = 1200, .developer_visible = true,
        STEPS(LOOK(0, 0, 500, 0), GESTURE(SC_ANIMATION_STEP_NOD, 1)),
        .led_rgb = greet_led,
    },
    {
        .id = "sleep", .name = "Sleep", .detail = "#FF7A1A to black",
        .duration_ms = 3600, .developer_visible = true,
        STEPS(LOOK(0, -15, 2000, 1600)),
        .led_rgb = sleep_led,
    },
    {
        .id = "surprised", .name = "Surprised jump", .detail = "Notification tap",
        .duration_ms = 2001, .developer_visible = true, .return_to_default = true,
        /* A gesture plays during the preceding look's hold, so the
         * dummy same-pose look makes the 250 ms hold happen first. */
        STEPS(LOOK(0, 25, 250, 250), LOOK(0, 25, 1, 0),
              GESTURE(SC_ANIMATION_STEP_SHAKE, 1)),
        .led_rgb = surprised_led,
    },
    {
        .id = "nod", .name = "Nod", .detail = "#FF7A1A",
        .duration_ms = 2000, .developer_visible = true, .return_to_default = true,
        STEPS(GESTURE(SC_ANIMATION_STEP_NOD, 2)),
        .led_rgb = nod_led,
    },
    {
        .id = "shake", .name = "Shake", .detail = "Red, rests 30%",
        .duration_ms = 2400, .developer_visible = true, .return_to_default = true,
        STEPS(GESTURE(SC_ANIMATION_STEP_SHAKE, 2)),
        .led_rgb = shake_led,
    },
    {
        .id = "curious", .name = "Curious", .detail = "#1A2CFF",
        .duration_ms = 2000, .developer_visible = true,
        .entry_ms = 700, .pose_hold_ms = 1400,
        .led_rgb = curious_led, .live_rgb = curious_live_rgb,
        .live_pose = curious_pose,
    },
    {
        .id = "celebration", .name = "Celebration", .detail = "Rainbow",
        .duration_ms = 4200, .developer_visible = true, .return_to_default = true,
        STEPS(GESTURE(SC_ANIMATION_STEP_CELEBRATE, 3)),
    },
    {
        .id = "ack", .name = "Ack", .detail = "#1A2CFF",
        .duration_ms = 2400, .developer_visible = true,
        .entry_ms = 120, .pose_hold_ms = 1800,
        .led_rgb = ack_led, .live_rgb = ack_live_rgb,
        .live_pose = ack_pose,
    },
    {
        /* Push-to-talk uses only this light pulse in the normal
         * flow. Its centre pose is for the Developer preview; a
         * wake still listens as curious or ack. */
        .id = "listening", .name = "Listening", .detail = "#1A2CFF",
        .duration_ms = 2400, .developer_visible = true,
        .entry_ms = 600, .pose_hold_ms = 1800,
        .led_rgb = listening_led, .live_rgb = listening_live_rgb,
        .live_pose = listening_pose,
    },
    {
        .id = "thinking", .name = "Thinking", .detail = "#9333EA chase",
        .duration_ms = 4500, .developer_visible = true,
        .entry_ms = SC_THINKING_ENTRY_MS,
        .pose_hold_ms = SC_THINKING_ENTRY_MS + SC_THINKING_PERIOD_MS,
        .led_frame = thinking_led_frame, .live_frame = thinking_live_frame,
        .live_pose = thinking_pose,
    },
    {
        .id = "speaking", .name = "Speaking", .detail = "#FF7A1A",
        .duration_ms = 3000, .developer_visible = true,
        .entry_ms = SC_SPEAKING_ENTRY_MS, .pose_hold_ms = 2200,
        .led_rgb = speaking_led, .live_rgb = speaking_live_rgb,
        .live_pose = speaking_pose,
    },
};

int sc_animation_registry_count(void)
{
    return (int)(sizeof(REGISTRY) / sizeof(REGISTRY[0]));
}

const sc_animation_descriptor_t *sc_animation_registry_at(int index)
{
    if (index < 0 || index >= sc_animation_registry_count()) return NULL;
    return &REGISTRY[index];
}

const sc_animation_descriptor_t *sc_animation_registry_find(const char *id)
{
    if (!id) return NULL;
    for (int i = 0; i < sc_animation_registry_count(); i++) {
        if (strcmp(REGISTRY[i].id, id) == 0) return &REGISTRY[i];
    }
    return NULL;
}

int sc_animation_registry_visible_count(void)
{
    int count = 0;
    for (int i = 0; i < sc_animation_registry_count(); i++) {
        count += REGISTRY[i].developer_visible;
    }
    return count;
}

bool sc_animation_descriptor_rgb(const sc_animation_descriptor_t *animation,
                                 int64_t elapsed_ms, uint8_t rgb[3])
{
    if (!animation || !animation->led_rgb || elapsed_ms < 0 ||
        elapsed_ms >= animation->duration_ms) {
        return false;
    }
    return animation->led_rgb(elapsed_ms, animation->duration_ms, rgb);
}

bool sc_animation_descriptor_frame(
    const sc_animation_descriptor_t *animation, int64_t elapsed_ms,
    uint8_t rgb[SC_ANIMATION_LED_COUNT][3])
{
    if (!animation || !animation->led_frame || elapsed_ms < 0 ||
        elapsed_ms >= animation->duration_ms) {
        return false;
    }
    return animation->led_frame(elapsed_ms, animation->duration_ms, rgb);
}
