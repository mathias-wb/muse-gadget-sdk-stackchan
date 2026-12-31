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

#include "muse_latest_reply.h"
#include "muse_theme_lvgl.h"

#include <string.h>
#if LV_USE_SNAPSHOT
#include <stdatomic.h>
#endif

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "muse_lang.h"
#include "muse_review.h"
#include "muse_scdiag.h"   /* SCDIAG diagnostic lines (logging only) */
#include "muse_state.h"
#include "muse_text.h"
#include "muse_ui.h"
#include "muse_voice.h"

static lv_obj_t *s_tile, *s_scroll, *s_label, *s_new, *s_previous_label;
static char *s_display, *s_previous_display, *s_reveal;
static bool s_transition;
static bool s_visible;
static bool s_shown_available;   /* the copy on screen is a reply, not "No reply yet" */
static uint32_t s_revision;
static uint32_t s_shown_turn;
static bool s_shown_streaming;
static size_t s_reveal_len, s_full_len, s_reveal_base;   /* base: already-read prefix of a same-turn appended segment */
static uint32_t s_reveal_started;   /* lv_tick speech/timed reveal began; 0 = not started */
static uint32_t s_reply_loaded;     /* lv_tick this reply arrived; audio grace starts here */
static bool s_audio_started;        /* actual native/clip playback has begun for this segment */
static uint32_t s_audio_session;    /* sound session bound to this segment, 0 = none yet */
static bool s_reveal_complete, s_was_speaking, s_reveal_timing;
static bool s_follow_bottom = true;
static bool s_reader_scrolled_away;   /* manual scroll latch for this reply */
static bool s_programmatic_scroll;    /* internal scroll: never reader choice */
static float s_last_progress;   /* last audio progress seen for this segment */
static uint32_t s_epoch;   /* the account the copy shown is from (muse_review_snapshot_t.epoch) */
static uint32_t s_withdrawn;   /* muse_review_snapshot_t.withdrawn when the copy shown was taken */
static muse_latest_reply_font_t s_font_for;
static int s_label_width = 308;
#if LV_USE_SNAPSHOT
static atomic_int s_bench_action;
bool muse_latest_reply_bench(const char *command)
{
    int action = !strcmp(command, "ui=reply") ? 1
        : !strcmp(command, "ui.reply=down") ? 2
        : !strcmp(command, "ui.reply=new") ? 3
        : !strcmp(command, "ui.reply=test-long") ? 4
        : !strcmp(command, "ui.reply=end") ? 5 : 0;
    if (action) atomic_store(&s_bench_action, action);
    return action != 0;
}
#endif

/* Mark truncation in the display copy without growing its fixed buffer. */
static void prepare_display(char *text, bool shortened)
{
    muse_text_strip_markdown(text, 0);
    muse_text_to_caption(text, MUSE_REVIEW_CAP);
    if (!shortened) return;
    size_t end = strlen(text);
    if (end > MUSE_REVIEW_CAP - 4) {
        end = MUSE_REVIEW_CAP - 4; // three dots and the terminating NUL
        while (end && ((unsigned char)text[end] & 0xc0) == 0x80) end--;
    }
    memcpy(text + end, "...", 4);
}

/* Keep the main screen's caption font and let LVGL measure the full label. */
static void scroll_internal(int32_t y)
{
    s_programmatic_scroll = true;
    lv_obj_scroll_to_y(s_scroll, y, LV_ANIM_OFF);
    s_programmatic_scroll = false;
}
static void layout_reply(void)
{
    lv_obj_update_layout(s_scroll);
    scroll_internal(0);
}


static size_t word_boundary(size_t at)
{
    if (!at) return 0;
    if (at >= s_full_len) return s_full_len;
    while (at < s_full_len && s_display[at] && s_display[at] != ' ' && s_display[at] != '\n' && s_display[at] != '\t') at++;
    return at;
}

static void show_reveal(bool follow_bottom)
{
    if (!s_reveal) {
        s_reveal = heap_caps_malloc(MUSE_REVIEW_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_reveal) return;
    }
    size_t at = s_reveal_complete ? s_full_len : word_boundary(s_reveal_len);
    memcpy(s_reveal, s_display, at);
    s_reveal[at] = '\0';
    lv_label_set_text_static(s_label, s_reveal);
    lv_obj_update_layout(s_label);
    lv_obj_update_layout(s_scroll);
    if (follow_bottom && !s_reader_scrolled_away) {
        scroll_internal(LV_COORD_MAX);
        lv_obj_update_layout(s_scroll);
    }
}

/* Reveal only with actual audio. Native replies use muse_state_progress()
 * (PCM cursor); generated MP3 replies use muse_voice_sound_progress()
 * (sound.play clip cursor). Text often lands while TTS is still being
 * generated/downloaded, so idle alone must not start a timed reveal: that
 * showed the whole reply before the MP3 began. Hold blank for a grace
 * period waiting for playback, then fall back to timed reveal for a
 * genuinely text-only reply. */
#define AUDIO_GRACE_MS 45000
static void update_reveal(void)
{
    if (!s_shown_available || s_reveal_complete) return;
    muse_mode_t mode = muse_state_mode(NULL);
    bool speaking = mode == MUSE_MODE_SPEAKING;
    float clip_progress = muse_voice_sound_progress();
    bool clip_playing = clip_progress >= 0.0f;
    uint32_t session = muse_voice_sound_session();
    if (clip_playing && session && session != s_audio_session) {
        /* A new spoken segment (even same chat turn): rebind reveal to this
         * audio from its start, whatever a previous segment left behind. */
        s_audio_session = session;
        SCDIAG("latest_audio_bind", "session=%u turn=%u bytes=%u reveal_base=%u reveal_len=%u loaded_age_ms=%u clip_progress_permille=%d visible=%d",
               (unsigned)session, (unsigned)s_shown_turn, (unsigned)s_full_len,
               (unsigned)s_reveal_base, (unsigned)s_reveal_len,
               (unsigned)lv_tick_diff(lv_tick_get(), s_reply_loaded),
               (int)(clip_progress * 1000.0f), (int)s_visible);
        s_last_progress = 0;
        s_audio_started = false;
        s_reveal_complete = false;
        s_reveal_timing = false;
        if (s_reveal_len < s_reveal_base) s_reveal_len = s_reveal_base;   /* monotonic: appended segment never rewinds */
        s_reply_loaded = lv_tick_get();
    }
    if (clip_playing && clip_progress > s_last_progress) s_last_progress = clip_progress;
    if ((speaking || clip_playing) && !s_audio_started) {
        SCDIAG("latest_audio_start", "session=%u turn=%u bytes=%u reveal_base=%u reveal_len=%u loaded_age_ms=%u speaking=%d clip_playing=%d clip_progress_permille=%d mode=%d visible=%d",
               (unsigned)s_audio_session, (unsigned)s_shown_turn,
               (unsigned)s_full_len, (unsigned)s_reveal_base,
               (unsigned)s_reveal_len,
               (unsigned)lv_tick_diff(lv_tick_get(), s_reply_loaded),
               (int)speaking, (int)clip_playing,
               (int)(clip_progress * 1000.0f), (int)mode, (int)s_visible);
    }
    if (speaking || clip_playing) s_audio_started = true;
    if (s_audio_started && !speaking && !clip_playing && mode == MUSE_MODE_IDLE) {
        if (s_last_progress >= 0.999f || !s_last_progress) {
            s_reveal_complete = true;
            s_reveal_len = s_full_len;
            SCDIAG("latest_reveal_complete", "reason=audio_ended turn=%u bytes=%u last_progress_permille=%d loaded_age_ms=%u visible=%d",
                   (unsigned)s_shown_turn, (unsigned)s_full_len,
                   (int)(s_last_progress * 1000.0f),
                   (unsigned)lv_tick_diff(lv_tick_get(), s_reply_loaded),
                   (int)s_visible);
            show_reveal(s_follow_bottom);
            return;
        }
        /* Audio ended part-way (synthesis failed): do not jump to the
         * end. Reveal the unspoken rest at reading pace from here. */
        s_audio_started = false;
        s_reveal_timing = true;
        SCDIAG("latest_reveal_timed", "reason=audio_ended_partial turn=%u bytes=%u reveal_len=%u last_progress_permille=%d loaded_age_ms=%u",
               (unsigned)s_shown_turn, (unsigned)s_full_len,
               (unsigned)s_reveal_len, (int)(s_last_progress * 1000.0f),
               (unsigned)lv_tick_diff(lv_tick_get(), s_reply_loaded));
        s_reveal_started = lv_tick_get() -
            (uint32_t)((s_reveal_len - s_reveal_base) * 1000 / 14);
    }
    s_was_speaking = speaking;
    if (!s_audio_started && !s_reveal_timing && (mode == MUSE_MODE_THINKING || mode == MUSE_MODE_LISTENING || s_shown_streaming)) {
        if (s_reveal_len != s_reveal_base) { s_reveal_len = s_reveal_base; show_reveal(false); }
        return;   /* nothing before talking */
    }
    uint32_t now = lv_tick_get();
    size_t target;
    if (speaking || clip_playing) {
        float progress = clip_playing ? clip_progress : muse_state_progress();
        if (progress <= 0.001f) return;   /* playback just started: first words only as progress moves */
        target = progress >= 0.999f ? s_full_len : s_reveal_base + (size_t)(progress * (float)(s_full_len - s_reveal_base));
    } else {
        if (!s_audio_started && !s_reveal_timing && lv_tick_diff(now, s_reply_loaded) < AUDIO_GRACE_MS) {
            if (s_reveal_len != s_reveal_base) { s_reveal_len = s_reveal_base; show_reveal(false); }
            return;   /* wait for TTS generation/download/playback */
        }
        if (!s_reveal_timing) {
            s_reveal_timing = true; s_reveal_started = now;
            SCDIAG("latest_reveal_timed", "reason=grace_expired turn=%u bytes=%u reveal_base=%u loaded_age_ms=%u streaming=%d",
                   (unsigned)s_shown_turn, (unsigned)s_full_len,
                   (unsigned)s_reveal_base,
                   (unsigned)lv_tick_diff(now, s_reply_loaded),
                   (int)s_shown_streaming);
        }
        uint32_t elapsed = lv_tick_diff(now, s_reveal_started);
        target = s_reveal_base + (size_t)((uint64_t)elapsed * 14 / 1000);
    }
    if (target > s_full_len) target = s_full_len;
    if (target <= s_reveal_len) return;
    bool follow = s_follow_bottom;
    int y = lv_obj_get_scroll_y(s_scroll);
    s_reveal_len = target;
    if (target >= s_full_len && !s_shown_streaming && !s_reveal_complete) {
        s_reveal_complete = true;
        SCDIAG("latest_reveal_complete", "reason=progress turn=%u bytes=%u reveal_base=%u loaded_age_ms=%u speaking=%d clip_playing=%d visible=%d",
               (unsigned)s_shown_turn, (unsigned)s_full_len,
               (unsigned)s_reveal_base,
               (unsigned)lv_tick_diff(lv_tick_get(), s_reply_loaded),
               (int)speaking, (int)clip_playing, (int)s_visible);
    }
    show_reveal(follow);
    if (!follow) scroll_internal(y);
}

static void load_reply_at(int scroll_y, bool follow_bottom)
{
    if (!s_display) {
        s_display = heap_caps_malloc(MUSE_REVIEW_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_display) {
            ESP_LOGW("latest_reply", "display snapshot allocation failed");
            /* Leave an existing view intact; retry on the next visit. */
            lv_label_set_text(s_label, muse_lang_menu("Latest reply unavailable"));
            layout_reply();
            return;
        }
    }
    muse_review_snapshot_t snapshot;
    size_t old_full_len = s_full_len;
    uint32_t old_revision = s_revision;
    /* Keep the old prefix to tell a same-turn append from a replacement. */
    static char *old_prefix;
    if (!old_prefix) old_prefix = heap_caps_malloc(MUSE_REVIEW_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (old_prefix && old_full_len < MUSE_REVIEW_CAP) memcpy(old_prefix, s_display, old_full_len + 1);
    memset(s_display, 0, MUSE_REVIEW_CAP);   /* nothing of an earlier copy stays past the new one */
    uint32_t old_turn = s_shown_turn;
    bool was_available = s_shown_available;
    muse_review_snapshot(s_display, MUSE_REVIEW_CAP, &snapshot);
    s_revision = snapshot.revision;
    s_shown_turn = snapshot.turn;
    s_shown_streaming = snapshot.streaming;
    s_epoch = snapshot.epoch;
    s_withdrawn = snapshot.withdrawn;
    bool same_turn = was_available && snapshot.available && snapshot.turn == old_turn;
    bool diag_append = false, diag_new_segment = false, diag_revision_changed = false;
    s_shown_available = snapshot.available;
    if (snapshot.available) {
        prepare_display(s_display, snapshot.shortened);
        s_full_len = strlen(s_display);
        bool revision_changed = snapshot.revision != old_revision;
        diag_revision_changed = revision_changed;
        /* Reset per spoken segment, not per chat turn. One turn can hold
         * several messages: partials stream in, audio plays, then more text
         * lands. Keying reset on turn alone left s_audio_started/grace from
         * the previous segment, so later text completed instantly or the
         * 45 s grace (started at the first partial) expired before its MP3.
         * Streaming partials before audio restart the grace; a final or an
         * append after audio ended starts a fresh segment. Partials during
         * audio keep the running reveal. */
        bool audio_live = muse_state_mode(NULL) == MUSE_MODE_SPEAKING || muse_voice_sound_progress() >= 0.0f;
        bool append = was_available && old_prefix && old_full_len && old_full_len < s_full_len &&
                      !memcmp(old_prefix, s_display, old_full_len);
        diag_append = append;
        bool new_segment = (!same_turn && !append) ||
            (revision_changed && (!audio_live ? (!snapshot.streaming || !s_audio_started || s_reveal_complete)
                                              : s_reveal_complete));
        diag_new_segment = new_segment;
        if (new_segment) {
            if (!append) { s_reader_scrolled_away = false; s_follow_bottom = true; follow_bottom = true; }
            s_reveal_base = append ? old_full_len : 0;
            s_reveal_len = append && s_reveal_len > s_reveal_base ? s_reveal_len : s_reveal_base;
            s_reveal_started = 0; s_reveal_timing = false;
            s_reveal_complete = false;
            s_was_speaking = false;
            s_audio_started = false;
            s_last_progress = 0;
            s_audio_session = 0;
            s_reply_loaded = lv_tick_get();
        }
        lv_obj_set_style_text_font(s_label, s_font_for(s_display), 0);
        show_reveal(follow_bottom);
        update_reveal();
    } else {
        const char *none = muse_lang_menu(snapshot.failed ? "Latest reply unavailable" : "No reply yet");
        lv_obj_set_style_text_font(s_label, s_font_for(none), 0);
        lv_label_set_text(s_label, none);
    }
    lv_obj_add_flag(s_new, LV_OBJ_FLAG_HIDDEN);
    lv_obj_update_layout(s_label);
    lv_obj_update_layout(s_scroll);
    if (snapshot.available && !(same_turn || (was_available && old_prefix && old_full_len && old_full_len <= s_full_len && !memcmp(old_prefix, s_display, old_full_len)))) {
        scroll_y = 0;
        if (!s_reader_scrolled_away) { follow_bottom = true; s_follow_bottom = true; }
    }
    SCDIAG("latest_load", "revision=%u turn=%u bytes=%u available=%d streaming=%d same_turn=%d append=%d new_segment=%d revision_changed=%d reveal_base=%u reveal_len=%u audio_started=%d session=%u scroll_y=%d follow=%d visible=%d",
           (unsigned)s_revision, (unsigned)s_shown_turn, (unsigned)s_full_len,
           (int)s_shown_available, (int)s_shown_streaming, (int)same_turn,
           (int)diag_append, (int)diag_new_segment, (int)diag_revision_changed,
           (unsigned)s_reveal_base, (unsigned)s_reveal_len,
           (int)s_audio_started, (unsigned)s_audio_session, scroll_y,
           (int)follow_bottom, (int)s_visible);
    if (follow_bottom && !s_reader_scrolled_away) {
        scroll_internal(LV_COORD_MAX);
    } else {
        scroll_internal(scroll_y);
    }
}

static void load_reply(void) { load_reply_at(s_scroll ? lv_obj_get_scroll_y(s_scroll) : 0, s_follow_bottom); }

/* A streaming update of the reply on show: replace the text in place, keeping
 * the reader's place; follow the tail only if they were already at the end. */
static void load_streaming(void)
{
    if (!s_scroll) { load_reply(); return; }
    load_reply_at(lv_obj_get_scroll_y(s_scroll), s_follow_bottom);
}

static void scroll_event_cb(lv_event_t *event)
{
    (void)event;
    if (s_programmatic_scroll || !lv_indev_get_act()) return;
    s_follow_bottom = lv_obj_get_scroll_bottom(s_scroll) <= 24;
    s_reader_scrolled_away = !s_follow_bottom;
}

static void scroll_reply(void *object, int32_t value)
{
    (void)object;
    scroll_internal(value);
}

static void finish_transition(lv_anim_t *animation)
{
    (void)animation;
    if (s_previous_label) lv_obj_delete(s_previous_label);
    if (s_previous_display) heap_caps_free(s_previous_display);
    s_previous_label = NULL;
    s_previous_display = NULL;
    s_transition = false;
    lv_obj_update_layout(s_scroll);
    scroll_internal(0);
}

static void new_reply_cb(lv_event_t *event)
{
    (void)event;
    if (s_transition) return;
    char *incoming = heap_caps_malloc(MUSE_REVIEW_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!incoming) {
        ESP_LOGW("latest_reply", "new reply snapshot allocation failed");
        return; // keep the existing answer and offer a retry
    }
    muse_review_snapshot_t snapshot;
    muse_review_snapshot(incoming, MUSE_REVIEW_CAP, &snapshot);
    if (!snapshot.available) { heap_caps_free(incoming); return; }
    SCDIAG("latest_new_reply", "revision=%u turn=%u bytes=%u streaming=%d shortened=%d visible=%d",
           (unsigned)snapshot.revision, (unsigned)snapshot.turn,
           (unsigned)strlen(incoming), (int)snapshot.streaming,
           (int)snapshot.shortened, (int)s_visible);
    prepare_display(incoming, snapshot.shortened);

    int old_y = lv_obj_get_scroll_y(s_scroll);
    s_previous_label = s_label;
    s_previous_display = s_display;
    s_display = incoming;
    s_revision = snapshot.revision;
    s_shown_turn = snapshot.turn;
    s_shown_streaming = snapshot.streaming;
    s_epoch = snapshot.epoch;
    s_withdrawn = snapshot.withdrawn;
    s_shown_available = true;
    s_reader_scrolled_away = false;
    s_follow_bottom = true;
    /* Put the new answer before the old one. Offset the viewport by the same
     * amount, so tapping doesn't jump the text under the reader's finger.
     * Scrolling to zero then brings the new answer into view naturally. */
    s_label = lv_label_create(s_scroll);
    lv_obj_set_width(s_label, s_label_width);
    lv_label_set_long_mode(s_label, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_label, s_font_for(s_display), 0);
    muse_theme_set_style_text_color(s_label, lv_color_hex(0xd8d2ff), 0);
    lv_obj_set_style_text_line_space(s_label, 6, 0);
    lv_obj_set_style_text_align(s_label, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_remove_flag(s_label, LV_OBJ_FLAG_CLICKABLE);
    lv_label_set_text_static(s_label, s_display);
    lv_obj_update_layout(s_label);
    int shift = lv_obj_get_height(s_label) + 24;
    lv_obj_set_y(s_previous_label, shift);
    lv_obj_update_layout(s_scroll);
    scroll_internal(old_y + shift);
    lv_obj_add_flag(s_new, LV_OBJ_FLAG_HIDDEN);
    s_transition = true;
    lv_anim_t animation;
    lv_anim_init(&animation);
    lv_anim_set_var(&animation, s_scroll);
    lv_anim_set_exec_cb(&animation, scroll_reply);
    lv_anim_set_values(&animation, lv_obj_get_scroll_y(s_scroll), 0);
    lv_anim_set_duration(&animation, 350);
    lv_anim_set_path_cb(&animation, lv_anim_path_ease_in_out);
    lv_anim_set_completed_cb(&animation, finish_transition);
    lv_anim_start(&animation);
}

void muse_latest_reply_build(lv_obj_t *tileview, muse_latest_reply_font_t font_for)
{
    s_font_for = font_for;
    s_tile = lv_tileview_add_tile(tileview, 0, 0, LV_DIR_RIGHT);
    muse_theme_set_style_bg_color(s_tile, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_tile, LV_OPA_COVER, 0);
    lv_obj_set_scrollbar_mode(s_tile, LV_SCROLLBAR_MODE_OFF);

    /* The Waveshare 1.75C layout is the tall reference. Shorter panels
     * (StackChan's 320x240) keep the same reading page, with the title,
     * scroll area and New reply button fitted inside the display. */
    const int width = lv_display_get_horizontal_resolution(NULL);
    const int height = lv_display_get_vertical_resolution(NULL);
    const bool tall = height >= 430;
    const int scroll_width = width < 320 ? width : 320;
    const int title_y = tall ? 55 : 12;
    const int scroll_y = tall ? 106 : 42;
    const int button_y = tall ? 372 : height - 54;
    const int scroll_height = tall ? 280 : button_y - scroll_y - 8;
    s_label_width = scroll_width - 12;

    lv_obj_t *title = lv_label_create(s_tile);
    lv_label_set_text(title, muse_lang_menu("LATEST REPLY"));
    lv_obj_set_style_text_font(title, muse_lang_label_font(lv_label_get_text(title), &lv_font_unscii_16), 0);
    muse_theme_set_style_text_color(title, lv_color_hex(0x8b84a8), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, title_y);

    s_scroll = lv_obj_create(s_tile);
    lv_obj_remove_style_all(s_scroll);
    lv_obj_set_size(s_scroll, scroll_width, scroll_height);
    lv_obj_align(s_scroll, LV_ALIGN_TOP_MID, 0, scroll_y);
    lv_obj_set_scroll_dir(s_scroll, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_scroll, LV_SCROLLBAR_MODE_ACTIVE);
    lv_obj_remove_flag(s_scroll, LV_OBJ_FLAG_SCROLL_ELASTIC);
    lv_obj_set_style_pad_all(s_scroll, 4, 0);
    muse_theme_set_style_bg_color(s_scroll, lv_color_hex(0x8b84a8), LV_PART_SCROLLBAR);
    lv_obj_set_style_bg_opa(s_scroll, LV_OPA_COVER, LV_PART_SCROLLBAR);
    lv_obj_set_style_width(s_scroll, 2, LV_PART_SCROLLBAR);
    lv_obj_add_event_cb(s_scroll, scroll_event_cb, LV_EVENT_SCROLL, NULL);

    s_label = lv_label_create(s_scroll);
    lv_obj_set_width(s_label, s_label_width);
    lv_label_set_long_mode(s_label, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_label, s_font_for(muse_lang_menu("No reply yet")), 0);
    muse_theme_set_style_text_color(s_label, lv_color_hex(0xd8d2ff), 0);
    lv_obj_set_style_text_line_space(s_label, 6, 0);
    lv_obj_set_style_text_align(s_label, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_text(s_label, muse_lang_menu("No reply yet"));
    lv_obj_remove_flag(s_label, LV_OBJ_FLAG_CLICKABLE);


    s_new = lv_button_create(s_tile);
    lv_obj_set_size(s_new, width < 214 ? width - 24 : 190, 42);
    lv_obj_align(s_new, LV_ALIGN_TOP_MID, 0, button_y);
    muse_theme_set_style_bg_color(s_new, lv_color_hex(0xa77dff), 0);
    lv_obj_set_style_radius(s_new, 21, 0);
    lv_obj_set_style_shadow_width(s_new, 0, 0);
    lv_obj_t *new_label = lv_label_create(s_new);
    lv_label_set_text(new_label, muse_lang_menu("New reply"));
    lv_obj_set_style_text_font(new_label, muse_lang_label_font(lv_label_get_text(new_label), &lv_font_unscii_16), 0);
    lv_obj_align(new_label, LV_ALIGN_CENTER, -16, 0);
    lv_obj_t *arrow = lv_label_create(s_new);
    lv_label_set_text(arrow, LV_SYMBOL_DOWN);
    lv_obj_set_style_text_font(arrow, &lv_font_montserrat_20, 0);
    lv_obj_align(arrow, LV_ALIGN_CENTER, 76, 0);
    lv_obj_add_event_cb(s_new, new_reply_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(s_new, LV_OBJ_FLAG_HIDDEN);
}

lv_obj_t *muse_latest_reply_tile(void) { return s_tile; }

void muse_latest_reply_set_visible(bool visible)
{
    /* Returning shows the newest answer; no New Reply button step. */
    if (!visible && s_transition) {
        lv_anim_delete(s_scroll, scroll_reply);
        finish_transition(NULL);
    }
    if (visible && !s_visible) {
        muse_review_snapshot_t snapshot;
        muse_review_snapshot(NULL, 0, &snapshot);
        /* The kept answer forgotten (another account, muse_review_forget()): the copy shown goes with it, whatever
         * the new account has stored since. */
        if (!s_display || !s_revision || snapshot.epoch != s_epoch || snapshot.withdrawn != s_withdrawn ||
            snapshot.revision != s_revision) load_reply();
    }
    s_visible = visible;
}

void muse_latest_reply_tick(void)
{
#if LV_USE_SNAPSHOT
    int action = atomic_exchange(&s_bench_action, 0);
    if (action && s_tile) {
        lv_tileview_set_tile(lv_obj_get_parent(s_tile), s_tile, LV_ANIM_OFF);
        if (action == 2) lv_obj_scroll_by(s_scroll, 0, -200, LV_ANIM_OFF);
        if (action == 4) {
            /* A synthetic oversized answer for repeatable hardware checks. */
            uint32_t turn = muse_review_turn();
            char part[512];
            memset(part, 'a', sizeof(part) - 1);
            for (size_t i = 31; i < sizeof(part) - 1; i += 32) part[i] = '\n';
            part[sizeof(part) - 1] = '\0';
            for (unsigned i = 0; i < 80; i++) muse_review_store(turn, part);
        }
        if (action == 3 || action == 4) new_reply_cb(NULL);
        if (action == 5) lv_obj_scroll_to_y(s_scroll, LV_COORD_MAX, LV_ANIM_OFF);
    }
#endif
    if (s_transition) return;
    muse_review_snapshot_t snapshot;
    muse_review_snapshot(NULL, 0, &snapshot);
    if (snapshot.epoch != s_epoch || snapshot.withdrawn != s_withdrawn ||
        (snapshot.available && snapshot.revision != s_revision)) {
        /* Newest reply replaces the old automatically, visible or not. */
        load_streaming();   /* append detection inside preserves place across turn ids */
        return;
    }
    if (s_visible) update_reveal();
    lv_obj_add_flag(s_new, LV_OBJ_FLAG_HIDDEN);   /* no button in normal flow */
}

void muse_latest_reply_show_newest(void)
{
    if (!s_tile) return;
    s_visible = true;   /* auto-navigation is authoritative even if tile event lags */
    muse_review_snapshot_t snapshot;
    muse_review_snapshot(NULL, 0, &snapshot);
    if (!snapshot.available) return;
    if (!s_display || !s_shown_available || snapshot.revision != s_revision ||
        snapshot.epoch != s_epoch || snapshot.withdrawn != s_withdrawn) {
        load_reply();
    } else {
        update_reveal();
    }
}
