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

#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <pthread.h>
#include "sim_board.h"
#include "sim_platform.h"
#include "sim_services.h"
#include "../../components/muse/muse_ui.c"
static bool fail_display_alloc;
static void *display_alloc(size_t size, uint32_t caps)
{
    return fail_display_alloc ? NULL : heap_caps_malloc(size, caps);
}
#define heap_caps_malloc display_alloc
#include "../../components/muse/muse_latest_reply.c"
#undef heap_caps_malloc

static lv_point_t pointer;
static bool pointer_down;
static void read_pointer(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    data->point = pointer;
    data->state = pointer_down ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

static void swipe(int x1, int y1, int x2, int y2)
{
    pointer_down = true;
    for (int i = 0; i <= 12; i++) {
        pointer.x = x1 + (x2 - x1) * i / 12;
        pointer.y = y1 + (y2 - y1) * i / 12;
        sim_time_advance_us(20000);
        lv_indev_read(s_indev);
        lv_timer_handler();
    }
    pointer_down = false;
    lv_indev_read(s_indev);
    for (int i = 0; i < 30; i++) {
        sim_time_advance_us(20000);
        lv_timer_handler();
    }
}

static void advance_reply(unsigned ms)
{
    for (unsigned elapsed = 0; elapsed < ms; elapsed += 20) {
        sim_time_advance_us(20000);
        lv_timer_handler();
    }
}

static void finish_reveal(void)
{
    muse_state_set_mode(MUSE_MODE_SPEAKING);
    muse_state_set_progress(1.0f);
    muse_latest_reply_tick();
    muse_state_set_mode(MUSE_MODE_IDLE);
    muse_state_set_progress(0);
    muse_latest_reply_tick();
    lv_obj_scroll_to_y(s_scroll, 0, LV_ANIM_OFF);
}

static void open_latest(void)
{
    lv_tileview_set_tile(s_tv, muse_latest_reply_tile(), LV_ANIM_OFF);
    lv_obj_update_layout(lv_screen_active());
    assert(!muse_ui_face_active());
}

static void screenshot(const char *path)
{
    lv_obj_update_layout(lv_screen_active());
    lv_draw_buf_t *buf = lv_snapshot_take(lv_screen_active(), LV_COLOR_FORMAT_RGB565);
    assert(buf);
    FILE *file = fopen(path, "wb");
    assert(file);
    fprintf(file, "P6\n%u %u\n255\n", (unsigned)buf->header.w, (unsigned)buf->header.h);
    for (unsigned y = 0; y < buf->header.h; y++) {
        const uint16_t *row = (const uint16_t *)(buf->data + y * buf->header.stride);
        for (unsigned x = 0; x < buf->header.w; x++) {
            uint16_t pixel = row[x];
            unsigned char rgb[] = {(pixel >> 11) * 255 / 31, ((pixel >> 5) & 63) * 255 / 63, (pixel & 31) * 255 / 31};
            fwrite(rgb, 1, 3, file);
        }
    }
    fclose(file);
    lv_draw_buf_destroy(buf);
}

static char concurrent_text[2049];
static void *writer(void *unused)
{
    (void)unused;
    for (int i = 0; i < 400; i++) {
        memset(concurrent_text, i % 2 ? 'a' : 'b', sizeof(concurrent_text) - 1);
        muse_review_store(muse_review_turn(), concurrent_text);
    }
    return NULL;
}

int main(int argc, char **argv)
{
    sim_time_reset();
    sim_services_reset();
    lv_init();
    muse_state_init();
    assert(muse_review_init() == ESP_OK);
    muse_board = sim_board_get();
    assert(muse_ui_start() == ESP_OK);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    fail_display_alloc = true;
    open_latest();
    assert(!strcmp(lv_label_get_text(s_label), "Latest reply unavailable"));
    lv_tileview_set_tile(s_tv, s_face, LV_ANIM_OFF);
    fail_display_alloc = false;
    open_latest();
    assert(!strcmp(lv_label_get_text(s_label), "No reply yet"));
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));
    /* The first reply arriving while the empty page is open replaces it directly. */
    muse_review_store(muse_review_turn(), "First reply");
    muse_latest_reply_tick();
    assert(lv_label_get_text(s_label)[0] == '\0');   /* no audio yet: text must not run ahead */
    advance_reply(5000);
    muse_latest_reply_tick();
    assert(lv_label_get_text(s_label)[0] == '\0');   /* still waiting for TTS/playback grace */
    sim_services_set_sound_progress(0.5f);
    muse_latest_reply_tick();
    assert(strlen(lv_label_get_text(s_label)) > 0);
    assert(strlen(lv_label_get_text(s_label)) < strlen("First reply"));
    sim_services_set_sound_progress(1.0f);
    muse_latest_reply_tick();
    assert(!strcmp(lv_label_get_text(s_label), "First reply"));
    sim_services_set_sound(false);
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));
    muse_review_forget();
    muse_latest_reply_tick();
    assert(!strcmp(lv_label_get_text(s_label), "No reply yet"));
    muse_ui_show_face();
    lv_tileview_set_tile(s_tv, s_face, LV_ANIM_OFF);
    lv_obj_update_layout(lv_screen_active());
    static char answer[6000];
    for (int i = 0; i < 30; i++) strcat(answer, "A long answer stays available after its captions disappear. Scroll to read at your own pace.\n\n");
    uint32_t turn = muse_review_turn();
    muse_review_store(turn, answer);
    open_latest();
    finish_reveal();
    assert(!strcmp(lv_label_get_text(s_label), answer));
    lv_area_t area;
    lv_obj_get_coords(s_scroll, &area);
    if (muse_board->width == 320 && muse_board->height == 240) {
        assert(area.x1 == 0 && area.x2 == 319 && area.y1 == 42 && area.y2 == 177);
        lv_area_t button;
        lv_obj_get_coords(s_new, &button);
        assert(button.y1 == 186 && button.y2 == 227);
    } else {
        assert(area.x1 >= 70 && area.x2 <= 396 && area.y1 >= 100 && area.y2 <= 390);
    }
    assert(lv_obj_get_scroll_bottom(s_scroll) > 0);
    assert(lv_obj_get_style_text_font(s_label, 0) == caption_font());
    assert(lv_obj_get_style_transform_scale_x(s_label, 0) == 256);
    const bool stackchan = muse_board->width == 320 && muse_board->height == 240;
    if (!stackchan) {
        /* The simulator's board has the v1.0 home: the latest reply, Status, the
         * home and Settings, four dots, the page on show's lit. */
        assert(s_home && s_status && s_ndots == 4);
        s_next_settings_tick = 0;
        update_chrome(1.0f);
        assert(lv_obj_get_style_bg_color(s_dots[0], 0).red == lv_color_hex(COLOR_DOT_ON).red);
        assert(lv_obj_get_style_bg_color(s_dots[2], 0).red == lv_color_hex(COLOR_DOT_OFF).red);
        assert(!lv_obj_has_flag(s_dots[0], LV_OBJ_FLAG_HIDDEN));
    }
    assert(!muse_latest_reply_bench("invalid"));
    assert(muse_latest_reply_bench("ui.reply=down"));
    muse_latest_reply_tick();
    assert(lv_obj_get_scroll_y(s_scroll) > 0);
    assert(muse_latest_reply_bench("ui.reply=new"));
    muse_latest_reply_tick();
    advance_reply(420);
    assert(lv_obj_get_scroll_y(s_scroll) == 0);
    lv_indev_set_read_cb(s_indev, read_pointer);
    if (stackchan) {
        swipe(160, 160, 160, 60);
        assert(lv_obj_get_scroll_y(s_scroll) > 0);
        assert(lv_tileview_get_tile_active(s_tv) == s_tile);
        int reread_y = lv_obj_get_scroll_y(s_scroll);
        swipe(280, 120, 40, 120);
        assert(lv_tileview_get_tile_active(s_tv) == s_face);
        swipe(40, 120, 280, 120);
        assert(lv_tileview_get_tile_active(s_tv) == s_tile);
        assert(lv_obj_get_scroll_y(s_scroll) == reread_y);
    } else {
        swipe(230, 320, 230, 150);
        assert(lv_obj_get_scroll_y(s_scroll) > 0);
        assert(lv_tileview_get_tile_active(s_tv) == s_tile);
        int reread_y = lv_obj_get_scroll_y(s_scroll);
        swipe(350, 220, 100, 220);
        assert(lv_tileview_get_tile_active(s_tv) == s_status);   /* the next page right: Status */
        swipe(100, 220, 350, 220);
        assert(lv_tileview_get_tile_active(s_tv) == s_tile);
        assert(lv_obj_get_scroll_y(s_scroll) == reread_y);
    }

    lv_obj_scroll_to_y(s_scroll, 240, LV_ANIM_OFF);
    int scroll = lv_obj_get_scroll_y(s_scroll);
    assert(scroll > 0);
    muse_review_store(muse_review_turn(), "A new answer\n\nSecond paragraph.");
    muse_latest_reply_tick();
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));   /* auto-replaced, no button */
    assert(strcmp(lv_label_get_text(s_label), answer));
    finish_reveal();
    assert(!strcmp(lv_label_get_text(s_label), "A new answer\n\nSecond paragraph."));
    assert(lv_obj_get_scroll_y(s_scroll) == 0);
    muse_review_store(muse_review_turn(), "“café” — a reply");
    muse_latest_reply_tick();
    finish_reveal();
    assert(!strcmp(lv_label_get_text(s_label), "\"cafe\" -- a reply"));
    char original[64];
    muse_review_snapshot_t original_info;
    muse_review_snapshot(original, sizeof(original), &original_info);
    assert(!strcmp(original, "“café” — a reply"));
    turn = muse_review_turn();
    muse_review_store(turn, "First part");
    muse_review_store(turn, "Second part");
    muse_latest_reply_tick();
    finish_reveal();
    assert(!strcmp(lv_label_get_text(s_label), "First part\n\nSecond part"));
    muse_review_store(muse_review_turn(), "");
    muse_latest_reply_tick();
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));
    muse_review_store_complete(muse_review_turn(), "A shortened reply", true);
    muse_latest_reply_tick();
    finish_reveal();
    assert(!strcmp(lv_label_get_text(s_label), "A shortened reply..."));
    muse_review_snapshot(original, sizeof(original), &original_info);
    assert(!strcmp(original, "A shortened reply"));
    muse_review_store(muse_review_turn(), "Selected before leaving");
    muse_latest_reply_tick();
    finish_reveal();
    lv_tileview_set_tile(s_tv, s_face, LV_ANIM_OFF);
    open_latest();
    assert(!strcmp(lv_label_get_text(s_label), "Selected before leaving"));
    assert(lv_obj_get_scroll_y(s_scroll) == 0);
    /* A full buffer must remain scrollable through its final line. */
    char *full = malloc(40000);
    for (int i = 0; i < 39999; i++) full[i] = i % 32 == 31 ? '\n' : 'a';
    full[39999] = 0;
    muse_review_store(muse_review_turn(), full);
    muse_latest_reply_tick();
    finish_reveal();
    lv_obj_update_layout(s_scroll);
    assert(strlen(lv_label_get_text(s_label)) == MUSE_REVIEW_CAP - 1);
    assert(!strcmp(lv_label_get_text(s_label) + MUSE_REVIEW_CAP - 4, "..."));
    lv_obj_scroll_to_y(s_scroll, LV_COORD_MAX, LV_ANIM_OFF);
    assert(lv_obj_get_scroll_bottom(s_scroll) == 0);
    free(full);
    muse_state_set_asleep(true);
    assert(update_sleep());
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    muse_state_set_asleep(false);
    update_sleep();
    open_latest();
    assert(strlen(lv_label_get_text(s_label)) == MUSE_REVIEW_CAP - 1);
    assert(!strcmp(lv_label_get_text(s_label) + MUSE_REVIEW_CAP - 4, "..."));
    muse_ui_show_face();
    if (!stackchan) {
        s_next_settings_tick = 0;
        update_chrome(2.0f);
        assert(lv_obj_get_style_bg_color(s_dots[2], 0).red == lv_color_hex(COLOR_DOT_ON).red);
        assert(lv_obj_get_style_bg_color(s_dots[0], 0).red == lv_color_hex(COLOR_DOT_OFF).red);
        lv_tileview_set_tile(s_tv, s_status, LV_ANIM_OFF);
        s_next_settings_tick = 0;
        update_chrome(2.5f);
        assert(lv_obj_get_style_bg_color(s_dots[1], 0).red == lv_color_hex(COLOR_DOT_ON).red);
        lv_tileview_set_tile(s_tv, s_settings, LV_ANIM_OFF);
        s_next_settings_tick = 0;
        update_chrome(3.0f);
        /* None on the home's Settings list (the cards run to the bottom). */
        for (int i = 0; i < s_ndots; i++) assert(lv_obj_has_flag(s_dots[i], LV_OBJ_FLAG_HIDDEN));
    }
    assert(!muse_ui_face_active());
    muse_ui_show_face();
    lv_obj_update_layout(lv_screen_active());
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    /* The hardware bench fixture must truncate and keep the end reachable. */
    assert(muse_latest_reply_bench("ui.reply=test-long"));
    muse_latest_reply_tick();
    finish_reveal();
    assert(strlen(lv_label_get_text(s_label)) == MUSE_REVIEW_CAP - 1);
    assert(!strcmp(lv_label_get_text(s_label) + MUSE_REVIEW_CAP - 4, "..."));
    assert(muse_latest_reply_bench("ui.reply=end"));
    muse_latest_reply_tick();
    assert(lv_obj_get_scroll_bottom(s_scroll) == 0);
    int full_y = lv_obj_get_scroll_y(s_scroll);
    muse_ui_show_face();
    open_latest();
    assert(lv_obj_get_scroll_y(s_scroll) == full_y);
    /* Snapshot copies must never mix two answers during a concurrent store. */
    memset(concurrent_text, 'a', sizeof(concurrent_text) - 1);
    muse_review_store(muse_review_turn(), concurrent_text);
    pthread_t thread;
    assert(!pthread_create(&thread, NULL, writer, NULL));
    static char copy[MUSE_REVIEW_CAP];
    for (int i = 0; i < 400; i++) {
        muse_review_snapshot_t snapshot;
        muse_review_snapshot(copy, sizeof(copy), &snapshot);
        assert(snapshot.available && strlen(copy) == sizeof(concurrent_text) - 1);
        for (size_t j = 0; j < strlen(copy); j++) assert(copy[j] == copy[0]);
    }
    assert(!pthread_join(thread, NULL));
    /* Read-along: an idle/app reply auto-shows and reveals at timed pace;
     * speaking from Settings does not steal the screen. */
    muse_ui_show_face();
    lv_obj_update_layout(lv_screen_active());
    muse_state_set_asleep(false);
    muse_state_set_mode(MUSE_MODE_IDLE);
    frame_tick(NULL);
    muse_review_store(muse_review_turn(), "Read along with me now please");
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);   /* text landing alone never navs */
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));
    assert(lv_label_get_text(s_label)[0] == '\0');   /* app text waits for its MP3 */
    sim_services_set_sound_progress(0.0f);   /* queued/prebuffering: still not audible */
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    sim_services_set_sound_progress(0.25f);
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_tile);   /* nav at audible audio */
    muse_latest_reply_tick();
    assert(strlen(lv_label_get_text(s_label)) > 0);
    assert(strlen(lv_label_get_text(s_label)) < strlen("Read along with me now please"));
    sim_services_set_sound_progress(1.0f);
    muse_latest_reply_tick();
    assert(!strcmp(lv_label_get_text(s_label), "Read along with me now please"));
    sim_services_set_sound(false);
    lv_tileview_set_tile(s_tv, s_settings, LV_ANIM_OFF);
    muse_review_store(muse_review_turn(), "Settings reply");
    muse_state_set_mode(MUSE_MODE_SPEAKING);
    frame_tick(NULL);
    assert(lv_tileview_get_tile_active(s_tv) == s_settings);
    muse_state_set_mode(MUSE_MODE_IDLE);
    frame_tick(NULL);
    /* Streaming/thinking: no text and no auto-nav before talking. Speaking
     * auto-navigates and reveals by playback progress, whole words only;
     * the final replaces the partial with no button; swipe-back is kept. */
    muse_ui_show_face();
    lv_obj_update_layout(lv_screen_active());
    uint32_t stream_turn = muse_review_turn();
    muse_review_store_partial(stream_turn, "msg-stream", "Streaming first part now", false);
    muse_review_snapshot_t stream_info;
    muse_review_snapshot(NULL, 0, &stream_info);
    assert(stream_info.streaming && stream_info.turn == stream_turn);
    muse_state_set_mode(MUSE_MODE_THINKING);
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    muse_state_set_progress(0.25f);
    muse_state_set_mode(MUSE_MODE_SPEAKING);
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_tile);
    assert(strlen(lv_label_get_text(s_label)) > 0);
    assert(strlen(lv_label_get_text(s_label)) < strlen("Streaming first part now"));
    muse_review_store_partial(stream_turn, "msg-stream", "Streaming first part, now longer still", false);
    muse_state_set_progress(0.5f);
    muse_latest_reply_tick();
    assert(strlen(lv_label_get_text(s_label)) < strlen("Streaming first part, now longer still"));
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));
    muse_review_store_reply(stream_turn, "msg-stream", "Streaming final answer", false);
    muse_review_snapshot(NULL, 0, &stream_info);
    assert(!stream_info.streaming);
    muse_state_set_progress(1.0f);
    muse_latest_reply_tick();
    assert(!strcmp(lv_label_get_text(s_label), "Streaming final answer"));
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));
    muse_ui_show_face();
    lv_obj_update_layout(lv_screen_active());
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);   /* once per turn */
    muse_state_set_mode(MUSE_MODE_IDLE);
    muse_state_set_progress(0);
    frame_tick(NULL);
    /* A long partial follows the tail only when the reader is at the end. */
    static char long_partial[6000];
    long_partial[0] = '\0';
    for (int i = 0; i < 30; i++) strcat(long_partial, "Partial line that keeps arriving while Muse formulates the reply.\n\n");
    uint32_t long_turn = muse_review_turn();
    muse_review_store_partial(long_turn, "msg-long", long_partial, false);
    open_latest();
    muse_latest_reply_show_newest();
    finish_reveal();
    lv_obj_scroll_to_y(s_scroll, LV_COORD_MAX, LV_ANIM_OFF);
    assert(lv_obj_get_scroll_bottom(s_scroll) == 0);
    strcat(long_partial, "Tail line.\n\n");
    muse_review_store_partial(long_turn, "msg-long", long_partial, false);
    muse_latest_reply_tick();
    assert(lv_obj_get_scroll_bottom(s_scroll) == 0);   /* followed */
    lv_obj_scroll_to_y(s_scroll, 0, LV_ANIM_OFF);
    strcat(long_partial, "Another tail line.\n\n");
    muse_review_store_partial(long_turn, "msg-long", long_partial, false);
    muse_latest_reply_tick();
    assert(lv_obj_get_scroll_y(s_scroll) == 0);   /* reader's place kept */
    muse_review_store_reply(long_turn, "msg-long", long_partial, false);
    muse_latest_reply_tick();
    assert(lv_obj_get_scroll_y(s_scroll) == 0);
    assert(lv_obj_has_flag(s_new, LV_OBJ_FLAG_HIDDEN));
    /* Sequence: push-to-talk turn with several spoken segments, then an
     * app-typed reply. Each segment must auto-nav and stay blank until its
     * own audio, even though segments share one chat turn. */
    muse_state_set_mode(MUSE_MODE_IDLE);
    sim_services_set_sound(false);
    frame_tick(NULL);   /* previous reply handled */
    lv_tileview_set_tile(s_tv, s_face, LV_ANIM_OFF);
    lv_obj_update_layout(lv_screen_active());
    frame_tick(NULL);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    uint32_t ptt_turn = muse_review_turn();
    muse_review_store_partial(ptt_turn, "msg-wx", "Weather segment one is sunny", false);
    muse_state_set_mode(MUSE_MODE_THINKING);
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);   /* no nav before audio */
    muse_review_store_reply(ptt_turn, "msg-wx", "Weather segment one is sunny", false);
    sim_services_set_sound_progress(0.0f);   /* stream prebuffering/queued, not audible */
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);   /* no early scroll */
    assert(lv_label_get_text(s_label)[0] == '\0');         /* blank before audio */
    sim_services_set_sound_progress(0.05f);   /* first chunk audible */
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_tile);   /* auto-nav segment 1 at audio */
    sim_services_set_sound_progress(0.5f);
    muse_latest_reply_tick();
    assert(strlen(lv_label_get_text(s_label)) > 0);
    assert(strlen(lv_label_get_text(s_label)) < strlen("Weather segment one is sunny"));
    sim_services_set_sound_progress(1.0f);
    muse_latest_reply_tick();
    assert(!strcmp(lv_label_get_text(s_label), "Weather segment one is sunny"));
    sim_services_set_sound(false);
    muse_state_set_mode(MUSE_MODE_IDLE);
    frame_tick(NULL);
    /* User swipes back to face; second segment same turn appends. */
    muse_ui_show_face();
    lv_obj_update_layout(lv_screen_active());
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    muse_review_store(ptt_turn, "Segment two follows later on");
    frame_tick(NULL);
    advance_reply(420);
    /* Same-turn idle final does not nav on text; its audio session does. */
    assert(lv_tileview_get_tile_active(s_tv) == s_face);
    assert(!strstr(lv_label_get_text(s_label), "Segment two"));
    advance_reply(5000);
    muse_latest_reply_tick();
    assert(!strstr(lv_label_get_text(s_label), "Segment two"));   /* grace restarted */
    sim_services_set_sound_progress(0.0f);   /* segment 2 prebuffering, same turn */
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);   /* no nav before its audio */
    assert(!strstr(lv_label_get_text(s_label), "Segment two"));
    sim_services_set_sound_progress(0.05f);   /* segment 2 audible */
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_tile);   /* auto-nav segment 2 at audio */
    sim_services_set_sound_progress(0.5f);
    muse_latest_reply_tick();
    assert(strstr(lv_label_get_text(s_label), "Segment") || strlen(lv_label_get_text(s_label)) > strlen("Weather segment one is sunny"));
    sim_services_set_sound_progress(1.0f);
    muse_latest_reply_tick();
    assert(strstr(lv_label_get_text(s_label), "Segment two follows later on"));
    sim_services_set_sound(false);
    frame_tick(NULL);
    /* App-typed reply: one idle final, auto-nav + blank until MP3. */
    muse_ui_show_face();
    lv_obj_update_layout(lv_screen_active());
    frame_tick(NULL);
    muse_review_store(muse_review_turn(), "Typed app reply arrives now");
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);   /* idle final alone: no nav */
    assert(lv_label_get_text(s_label)[0] == '\0');
    sim_services_set_sound_progress(0.0f);
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_face);   /* queued: no nav */
    sim_services_set_sound_progress(0.5f);
    frame_tick(NULL);
    advance_reply(420);
    assert(lv_tileview_get_tile_active(s_tv) == s_tile);   /* audible: nav */
    sim_services_set_sound_progress(1.0f);
    muse_latest_reply_tick();
    assert(!strcmp(lv_label_get_text(s_label), "Typed app reply arrives now"));
    sim_services_set_sound(false);
    return 0;
}
