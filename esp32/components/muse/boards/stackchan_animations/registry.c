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

#include <stddef.h>
#include <string.h>

#include "wake.h"

/*
 * Every named Stack-Chan animation, declared once.
 *
 * Curious and ack are the wake variants and the listening
 * presentation in the normal flow. Listening is a Developer preview
 * only. Thinking ponders up-left until another animation takes over.
 * Speaking is Purrito orange. Celebration's rainbow is drawn by the
 * dance itself, so it has no uniform LED timeline here.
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
    sc_wake_curious_rgb(sc_wake_smoothstep(x), &rgb[0], &rgb[1], &rgb[2]);
}

static bool curious_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    uint8_t wave[3];
    curious_live_rgb(elapsed_ms, 0, wave);
    scale_rgb(wave, envelope(elapsed_ms, duration_ms, 250), rgb);
    return true;
}

static void ack_live_rgb(int64_t elapsed_ms, int level_percent, uint8_t rgb[3])
{
    (void)level_percent;
    sc_wake_ack_rgb(sc_wake_ack_level_percent(elapsed_ms),
                    &rgb[0], &rgb[1], &rgb[2]);
}

static bool ack_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    (void)duration_ms;
    int level = elapsed_ms < 1800
                    ? sc_wake_ack_level_percent(elapsed_ms)
                    : sc_wake_ack_fade_percent(SC_WAKE_ACK_AFTERGLOW_PERCENT,
                                               elapsed_ms - 1800);
    sc_wake_ack_rgb(level, &rgb[0], &rgb[1], &rgb[2]);
    return true;
}

static bool listening_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    uint8_t blue[3];
    sc_wake_curious_rgb(swell(elapsed_ms, 1800), &blue[0], &blue[1], &blue[2]);
    scale_rgb(blue, envelope(elapsed_ms, duration_ms, 250), rgb);
    return true;
}

static void thinking_live_rgb(int64_t elapsed_ms, int level_percent, uint8_t rgb[3])
{
    (void)level_percent;
    float pulse = swell(elapsed_ms, SC_THINKING_PERIOD_MS);
    rgb[0] = (uint8_t)(70.0f * pulse + 0.5f);
    rgb[1] = (uint8_t)(15.0f * pulse + 0.5f);
    rgb[2] = (uint8_t)(75.0f * pulse + 0.5f);
}

static bool thinking_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    uint8_t purple[3];
    thinking_live_rgb(elapsed_ms, 0, purple);
    scale_rgb(purple, envelope(elapsed_ms, duration_ms, 250), rgb);
    return true;
}

static void thinking_pose(int64_t elapsed_ms, float *yaw_deg, float *pitch_deg)
{
    float swing = swell(elapsed_ms, SC_THINKING_PERIOD_MS);
    *yaw_deg = (float)SC_THINKING_YAW_LEFT_DEG +
               (float)(SC_THINKING_YAW_RIGHT_DEG - SC_THINKING_YAW_LEFT_DEG) * swing;
    *pitch_deg = (float)SC_THINKING_PITCH_DEG;
}

static void speaking_live_rgb(int64_t elapsed_ms, int level_percent, uint8_t rgb[3])
{
    (void)elapsed_ms;
    rgb[0] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_R, level_percent);
    rgb[1] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_G, level_percent);
    rgb[2] = (uint8_t)sc_animation_scale(SC_PURRITO_ORANGE_B, level_percent);
}

static bool speaking_led(int64_t elapsed_ms, int duration_ms, uint8_t rgb[3])
{
    int swell_percent = (int)(100.0f * swell(elapsed_ms, 900) + 0.5f);
    int level = envelope(elapsed_ms, duration_ms, 250);
    speaking_live_rgb(elapsed_ms,
                      sc_animation_scale(35 + 65 * swell_percent / 100, level), rgb);
    return true;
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
        .duration_ms = 2000, .developer_visible = true, .return_to_default = true,
        STEPS(LOOK(-25, 10, 700, 700)),
        .led_rgb = curious_led, .live_rgb = curious_live_rgb,
    },
    {
        .id = "celebration", .name = "Celebration", .detail = "Rainbow",
        .duration_ms = 4200, .developer_visible = true, .return_to_default = true,
        STEPS(GESTURE(SC_ANIMATION_STEP_CELEBRATE, 3)),
    },
    {
        .id = "ack", .name = "Ack", .detail = "#1A2CFF",
        .duration_ms = 2400, .developer_visible = true, .return_to_default = true,
        STEPS(LOOK(-18, 8, 120, 1680)),
        .led_rgb = ack_led, .live_rgb = ack_live_rgb,
    },
    {
        /* Developer preview only: the normal flow listens as curious
         * or ack, never as this generic listening animation. */
        .id = "listening", .name = "Listening", .detail = "#1A2CFF",
        .duration_ms = 2400, .developer_visible = true, .return_to_default = true,
        STEPS(LOOK(0, 0, 600, 1200)),
        .led_rgb = listening_led,
    },
    {
        .id = "thinking", .name = "Thinking", .detail = "Purple",
        .duration_ms = 3800, .developer_visible = true,
        STEPS(LOOK(SC_THINKING_YAW_LEFT_DEG, SC_THINKING_PITCH_DEG, 700, 0),
              LOOK(SC_THINKING_YAW_RIGHT_DEG, SC_THINKING_PITCH_DEG, 800, 0),
              LOOK(SC_THINKING_YAW_LEFT_DEG, SC_THINKING_PITCH_DEG, 800, 0),
              LOOK(SC_THINKING_YAW_RIGHT_DEG, SC_THINKING_PITCH_DEG, 800, 0)),
        .led_rgb = thinking_led, .live_rgb = thinking_live_rgb,
        .live_pose = thinking_pose,
    },
    {
        .id = "speaking", .name = "Speaking", .detail = "#FF7A1A",
        .duration_ms = 2400, .developer_visible = true, .return_to_default = true,
        STEPS(LOOK(SC_SPEAKING_YAW_DEG, SC_SPEAKING_PITCH_DEG, 600, 1200)),
        .led_rgb = speaking_led, .live_rgb = speaking_live_rgb,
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
