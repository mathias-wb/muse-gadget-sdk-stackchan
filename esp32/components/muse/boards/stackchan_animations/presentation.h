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

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The one presentation priority for Stack-Chan's head and LEDs.
 *
 * The board is the only physical writer. It samples the inputs once
 * per motion loop, asks this module who owns the presentation, and
 * then renders only that owner. Legacy boot/idle/error patterns are
 * deliberately last: they may fill an otherwise unused loop, but
 * they never draw over a named animation or a conversation state.
 * An explicit notification colour waits underneath a named or state
 * animation and is redrawn when that animation ends.
 *
 * Quiet hours, an unread battery gauge and similar output limits do
 * not change the owner; the board masks or dims the owner's output.
 * A dark screen, power-off and a low battery are safety owners.
 */
typedef enum {
    SC_PRESENTATION_SAFETY,
    SC_PRESENTATION_CELEBRATION,
    SC_PRESENTATION_DEVELOPER,
    SC_PRESENTATION_SPEAKING,
    SC_PRESENTATION_THINKING,
    SC_PRESENTATION_WAKE,
    SC_PRESENTATION_LISTENING,
    SC_PRESENTATION_EXPLICIT,
    SC_PRESENTATION_LEGACY,
} sc_presentation_owner_t;

typedef struct {
    bool safety;
    bool celebration;
    bool developer_animation;
    bool wake_animation;
    bool thinking;
    bool speaking;
    bool listening;              /* push-to-talk: lights only, no motion */
    bool explicit_colour;
} sc_presentation_inputs_t;

static inline sc_presentation_owner_t
sc_presentation_owner(const sc_presentation_inputs_t *in)
{
    if (in->safety) return SC_PRESENTATION_SAFETY;
    if (in->celebration) return SC_PRESENTATION_CELEBRATION;
    if (in->developer_animation) return SC_PRESENTATION_DEVELOPER;
    if (in->speaking) return SC_PRESENTATION_SPEAKING;
    if (in->thinking) return SC_PRESENTATION_THINKING;
    if (in->wake_animation) return SC_PRESENTATION_WAKE;
    if (in->listening) return SC_PRESENTATION_LISTENING;
    if (in->explicit_colour) return SC_PRESENTATION_EXPLICIT;
    return SC_PRESENTATION_LEGACY;
}

/* A named animation or conversation state owns both the head target
 * and the LEDs. The explicit colour is held, not drawn, meanwhile. */
static inline bool sc_presentation_is_animation(sc_presentation_owner_t owner)
{
    return owner == SC_PRESENTATION_CELEBRATION ||
           owner == SC_PRESENTATION_DEVELOPER ||
           owner == SC_PRESENTATION_WAKE ||
           owner == SC_PRESENTATION_LISTENING ||
           owner == SC_PRESENTATION_THINKING ||
           owner == SC_PRESENTATION_SPEAKING;
}

#ifdef __cplusplus
}
#endif
