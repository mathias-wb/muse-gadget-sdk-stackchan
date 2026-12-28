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
#include <stddef.h>
#include <stdint.h>

#include "ww_runner.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Wake word ("Hey Muse") session orchestration. This header is the
 * host-testable core: the session state machine, the audio rings, and
 * the energy fallback, all pure C with no ESP-IDF types so
 * tests/test_muse_wakeword.py can drive them on the host. The
 * firmware glue (tap in muse_voice.c, wake word task, NVS, gadget
 * commands) lives in components/muse; see this component's README.md.
 *
 * The core is ticked once per audio chunk (320 frames / 20 ms at
 * 16 kHz). All timers are chunk counts owned here; the runner
 * only emits events. Actions tell the caller which synthetic PTT
 * events to post to the muse_input queue: a turn is opened
 * (POST_PTT_DOWN) only once speech actually starts, so a T_start
 * cancel never opens a Muse turn and uploads nothing.
 */

typedef enum {
    MUSE_WW_IDLE = 0,
    MUSE_WW_ARMED,           /* heard the wake word; waiting for speech */
    MUSE_WW_CAPTURING,       /* synthetic hold open; speech being captured */
    MUSE_WW_CAPTURING_PTT,   /* the real button took over the open capture */
} muse_ww_state_t;

enum {
    MUSE_WW_ACTION_NONE = 0,
    MUSE_WW_ACTION_POST_PTT_DOWN = 1u << 0,
    MUSE_WW_ACTION_POST_PTT_UP = 1u << 1,
    MUSE_WW_ACTION_CANCELLED = 1u << 2,        /* a wake ended unsent (with POST_PTT_UP: its note is dropped) */
    MUSE_WW_ACTION_SUBMITTED = 1u << 3,        /* a capture ended and goes to Muse */
    MUSE_WW_ACTION_CONVERTED_TO_PTT = 1u << 4,
};

/* Timer counts in 20 ms chunks. A zero count is clamped to 1 chunk by
 * muse_wakeword_core_init, so degenerate configs cannot make a timer
 * fire on the first tick. */
typedef struct {
    uint32_t start_timeout_chunks;   /* T_start: no speech after wake -> cancel */
    uint32_t end_silence_chunks;     /* trailing silence -> end of capture (energy tier) */
    uint32_t max_capture_chunks;     /* hard cap from speech start; may exceed push-to-talk */
    bool energy_endpointing;         /* judge speech from `voiced`, not just runner events */
} muse_wakeword_config_t;

/* Defaults: 2.5 s / 700 ms / 15 s at 20 ms chunks, rounded up. */
muse_wakeword_config_t muse_wakeword_default_config(void);

/* Milliseconds to whole 20 ms chunks, rounded up (0 stays 0). */
uint32_t muse_wakeword_ms_to_chunks(uint32_t ms);

/* Programmable quiet hours, stored as minutes after local midnight.
 * The window is [start,end), wrapping midnight (22:00 to 07:00). Equal
 * start/end is invalid for an enabled window (never silently all day or
 * no window); disabling is explicit. Invalid values are not quiet. */
typedef struct muse_wakeword_quiet_hours {
    bool enabled;
    uint16_t start_min;   /* 0..1439 */
    uint16_t end_min;     /* 0..1439, != start_min while enabled */
    bool speak_override;  /* speech may play in quiet hours; dim/minimal output still applies */
} muse_wakeword_quiet_hours_t;

static inline bool muse_wakeword_quiet_hours_valid(muse_wakeword_quiet_hours_t q)
{
    return q.start_min < 1440 && q.end_min < 1440 && (!q.enabled || q.start_min != q.end_min);
}

static inline bool muse_wakeword_quiet_minute(int minute, muse_wakeword_quiet_hours_t q)
{
    if (!q.enabled || minute < 0 || minute >= 1440 || !muse_wakeword_quiet_hours_valid(q)) {
        return false;
    }
    return q.start_min < q.end_min ? (minute >= q.start_min && minute < q.end_min)
                                   : (minute >= q.start_min || minute < q.end_min);
}

/* One NVS word, so enabled/start/end change atomically. The top byte is a
 * format marker; anything else is rejected and the caller uses defaults. */
#define MUSE_WAKEWORD_QUIET_PACKED_MARKER 0x51u
static inline uint32_t muse_wakeword_quiet_pack(muse_wakeword_quiet_hours_t q)
{
    return (MUSE_WAKEWORD_QUIET_PACKED_MARKER << 24) | ((uint32_t)q.enabled << 23) |
           ((uint32_t)q.speak_override << 22) | ((uint32_t)q.start_min << 11) | q.end_min;
}
static inline bool muse_wakeword_quiet_unpack(uint32_t packed, muse_wakeword_quiet_hours_t *out)
{
    if (!out || (packed >> 24) != MUSE_WAKEWORD_QUIET_PACKED_MARKER) return false;
    muse_wakeword_quiet_hours_t q = {
        .enabled = (packed >> 23) & 1u,
        .speak_override = (packed >> 22) & 1u,
        .start_min = (uint16_t)((packed >> 11) & 0x7ffu),
        .end_min = (uint16_t)(packed & 0x7ffu),
    };
    if (!muse_wakeword_quiet_hours_valid(q)) return false;
    *out = q;
    return true;
}

/* Compatibility for hour-only callers/tests. */
static inline bool muse_wakeword_quiet_hour(int hour, int start, int end)
{
    if (hour < 0 || hour > 23 || start < 0 || start > 23 || end < 0 || end > 23) return false;
    return muse_wakeword_quiet_minute(hour * 60, (muse_wakeword_quiet_hours_t){
        .enabled = true, .start_min = (uint16_t)(start * 60), .end_min = (uint16_t)(end * 60)});
}

typedef struct {
    ww_event_t event;
    bool voiced;      /* confirmed speech judgement of this chunk */
    bool voiced_raw;  /* this chunk itself is over threshold, no hangover */
    bool speech_candidate; /* unconfirmed speech-like run: timers may pause briefly */
    bool ptt_down;    /* a real talk-button press arrived this chunk */
    bool ptt_up;      /* a real talk-button release arrived this chunk */
    bool playback;    /* reply audio playing: wakes are discarded */
    bool enabled;     /* runtime listening opt-in */
} muse_wakeword_input_t;

typedef struct {
    uint32_t wakes;
    uint32_t cancels;
    uint32_t submits;
    uint32_t conversions;
    uint32_t suppressed_wakes;   /* wakes discarded during playback */
} muse_wakeword_stats_t;

typedef struct {
    muse_wakeword_config_t cfg;
    muse_ww_state_t state;
    uint32_t armed_chunks;
    uint32_t armed_grace_chunks;
    uint32_t capture_chunks;
    uint32_t silence_chunks;
    uint32_t candidate_pause_chunks;
    uint32_t armed_quiet_chunks;
    uint32_t armed_speech_chunks;
    uint32_t armed_speech_total_chunks;
    bool armed_gap_seen;
    muse_wakeword_stats_t stats;
} muse_wakeword_core_t;

void muse_wakeword_core_init(muse_wakeword_core_t *core, const muse_wakeword_config_t *cfg);
void muse_wakeword_core_reset(muse_wakeword_core_t *core);
/* One chunk through the state machine; returns MUSE_WW_ACTION_* flags. */
uint32_t muse_wakeword_core_tick(muse_wakeword_core_t *core, const muse_wakeword_input_t *in);
/* The turn a POST_PTT_DOWN asked for could not be opened (the input queue
 * was full): back to idle, counted as a cancel, with nothing left to post. */
void muse_wakeword_core_abort(muse_wakeword_core_t *core);
muse_ww_state_t muse_wakeword_core_state(const muse_wakeword_core_t *core);
muse_wakeword_stats_t muse_wakeword_core_stats(const muse_wakeword_core_t *core);

/*
 * Energy fallback: voiced when the chunk's mean square reaches
 * rms_threshold^2, in integer arithmetic so host and device agree
 * bit for bit. An empty chunk is never voiced.
 */
#define MUSE_WAKEWORD_ENERGY_RMS_DEFAULT 512   /* about -36 dBFS */
bool muse_wakeword_energy_voiced(const int16_t *pcm, size_t frames, int32_t rms_threshold);
/* Chunk RMS and peak, for endpoint smoothing that must tell sustained
 * speech from a click and its ringing decay. Either output may be NULL. */
void muse_wakeword_energy_levels(const int16_t *pcm, size_t frames,
                                 uint32_t *rms_out, uint32_t *peak_out);

/*
 * End-of-speech onset filter. A click can ring above the energy
 * threshold for several 20 ms chunks, so three voiced chunks are not
 * enough to call it speech resuming. Resumed speech must sustain ten
 * voiced chunks without decaying below half of the run's slowly
 * decaying peak RMS, while a fresh capture may confirm in three so a
 * short first command still starts. Real speech is not ten
 * consecutive chunks over one RMS threshold: syllables dip under it,
 * so a candidate may bridge gaps of up to four quiet chunks, and a
 * candidate that reaches the confirm count on a quiet syllable gets
 * a short window for a louder one instead of restarting at once.
 * A chunk whose peak is over twelve times its RMS is treated as an
 * impulse, not a voiced chunk. Once confirmed, speech stays active
 * through gaps under fifteen chunks (300 ms), so ordinary word gaps
 * do not make the trailing-silence timer flicker; a click after that
 * hangover still faces the strict ten-chunk onset. The pre-roll
 * covers the onset delay at capture start.
 *
 * Intermittent speech is the exception: counting "one ... two ..."
 * can produce two short, non-decaying bursts, neither long enough
 * for the ten-chunk resume rule. Two bursts of at least four voiced
 * chunks within 1.5 s therefore confirm resumed speech on the
 * second burst. One click and its ringing remain one burst and do
 * not confirm. While a burst is only a candidate, the core may
 * pause its armed/silence timers for a bounded grace, so a command
 * that starts just before the five-second deadline is not cancelled
 * merely because confirmation crosses that deadline.
 */
#define MUSE_WAKEWORD_VOICED_CONFIRM_CHUNKS 10
#define MUSE_WAKEWORD_VOICED_START_CHUNKS 3
#define MUSE_WAKEWORD_VOICED_RELEASE_CHUNKS 15
#define MUSE_WAKEWORD_VOICED_GAP_CHUNKS 4
#define MUSE_WAKEWORD_VOICED_WINDOW_CHUNKS 10
#define MUSE_WAKEWORD_VOICED_BURST_CHUNKS 4
#define MUSE_WAKEWORD_VOICED_BURST_GAP_CHUNKS 75
#define MUSE_WAKEWORD_CANDIDATE_GRACE_CHUNKS 50
typedef struct {
    unsigned run_chunks;
    unsigned quiet_chunks;
    uint32_t peak_rms;
    uint32_t last_rms;
    unsigned prev_burst_chunks;
    unsigned prev_burst_ttl_chunks;
    bool active;
} muse_wakeword_voiced_filter_t;

static inline void muse_wakeword_voiced_filter_reset(muse_wakeword_voiced_filter_t *f)
{
    if (f) {
        f->run_chunks = 0;
        f->quiet_chunks = 0;
        f->peak_rms = 0;
        f->last_rms = 0;
        f->prev_burst_chunks = 0;
        f->prev_burst_ttl_chunks = 0;
        f->active = false;
    }
}

static inline bool muse_wakeword_voiced_filter_tick(muse_wakeword_voiced_filter_t *f,
                                                    uint32_t rms, uint32_t peak,
                                                    uint32_t rms_threshold,
                                                    unsigned confirm_chunks)
{
    if (!f) {
        return false;
    }
    if (f->prev_burst_ttl_chunks && f->run_chunks == 0 && !f->active) {
        f->prev_burst_ttl_chunks--;
        if (!f->prev_burst_ttl_chunks) {
            f->prev_burst_chunks = 0;
        }
    }
    bool voiced = rms >= rms_threshold && peak <= rms * 12;
    if (!voiced) {
        if (f->active) {
            if (++f->quiet_chunks >= MUSE_WAKEWORD_VOICED_RELEASE_CHUNKS) {
                f->active = false;
                f->quiet_chunks = 0;
            }
            return f->active;
        }
        /* A candidate bridges brief syllable dips; only a longer gap
         * ends it, so resumed speech need not be ten consecutive
         * chunks over the threshold. */
        if (f->run_chunks && ++f->quiet_chunks > MUSE_WAKEWORD_VOICED_GAP_CHUNKS) {
            if (f->run_chunks >= MUSE_WAKEWORD_VOICED_BURST_CHUNKS &&
                f->last_rms * 2 >= f->peak_rms) {
                /* Only a non-decaying burst counts: a click's ringing
                 * tail is far below its peak by the time it ends. */
                f->prev_burst_chunks = f->run_chunks;
                f->prev_burst_ttl_chunks = MUSE_WAKEWORD_VOICED_BURST_GAP_CHUNKS;
            }
            f->run_chunks = 0;
            f->peak_rms = 0;
            f->last_rms = 0;
            f->quiet_chunks = 0;
        }
        return false;
    }
    f->quiet_chunks = 0;
    f->last_rms = rms;
    if (f->active) {
        return true;
    }
    if (confirm_chunks == 0) {
        confirm_chunks = 1;
    }
    f->run_chunks++;
    if (rms > f->peak_rms) {
        f->peak_rms = rms;
    } else {
        /* Let a loud first syllable fade slowly, so quieter sustained
         * speech is not judged against it forever. A click's ringing
         * falls far faster than this and still fails the half-peak
         * check below. */
        f->peak_rms -= f->peak_rms / 64;
    }
    if (f->run_chunks >= confirm_chunks && rms * 2 >= f->peak_rms) {
        f->active = true;
        f->run_chunks = 0;
        f->peak_rms = 0;
        f->prev_burst_chunks = 0;
        f->prev_burst_ttl_chunks = 0;
        return true;
    }
    if (confirm_chunks > MUSE_WAKEWORD_VOICED_START_CHUNKS &&
        f->prev_burst_chunks >= MUSE_WAKEWORD_VOICED_BURST_CHUNKS &&
        f->prev_burst_ttl_chunks > 0 &&
        f->run_chunks >= MUSE_WAKEWORD_VOICED_BURST_CHUNKS &&
        rms * 2 >= f->peak_rms) {
        /* The second short burst of intermittent speech. A single
         * click never reaches this branch because it has no earlier
         * burst inside the gap window. */
        f->active = true;
        f->run_chunks = 0;
        f->peak_rms = 0;
        f->prev_burst_chunks = 0;
        f->prev_burst_ttl_chunks = 0;
        return true;
    }
    unsigned window_chunks = confirm_chunks <= MUSE_WAKEWORD_VOICED_START_CHUNKS
                                 ? 0
                                 : MUSE_WAKEWORD_VOICED_WINDOW_CHUNKS;
    if (f->run_chunks >= confirm_chunks + window_chunks) {
        /* A whole window under half the decayed peak is a decaying
         * run, not speech: it must not poison the next onset with
         * its peak, so start a fresh candidate here. Sustained
         * quieter speech confirms from this fresh candidate. A
         * capture start gets no window, so a short command with a
         * loud onset still confirms promptly. */
        f->run_chunks = 1;
        f->peak_rms = rms;
        f->prev_burst_chunks = 0;
        f->prev_burst_ttl_chunks = 0;
    }
    return false;
}

/*
 * Caller-owned frame ring for the upload pre-roll. Storage is the
 * caller's (allocated once at init from MUSE_BIG_CAPS in firmware);
 * nothing here allocates. Push never blocks: on overflow the oldest
 * frames are dropped and counted. Not thread safe: one task owns a
 * ring (the cross-task tap is a FreeRTOS stream buffer in the glue).
 */
typedef struct {
    int16_t *storage;
    size_t capacity_frames;
    size_t head;        /* index of the oldest frame */
    size_t fill_frames;
    uint32_t dropped_frames;
} muse_ww_ring_t;

void muse_ww_ring_init(muse_ww_ring_t *ring, int16_t *storage, size_t capacity_frames);
void muse_ww_ring_clear(muse_ww_ring_t *ring);
void muse_ww_ring_push(muse_ww_ring_t *ring, const int16_t *pcm, size_t frames);
/* Removes up to `frames` oldest frames into out; returns how many. */
size_t muse_ww_ring_pop(muse_ww_ring_t *ring, int16_t *out, size_t frames);
/* Copies the held frames oldest-first without removing them (pre-roll). */
size_t muse_ww_ring_snapshot(const muse_ww_ring_t *ring, int16_t *out, size_t out_frames);
size_t muse_ww_ring_fill(const muse_ww_ring_t *ring);
uint32_t muse_ww_ring_drops(const muse_ww_ring_t *ring);

/* The tapped audio skipped chunks (the voice side dropped some while the
 * tap was full). Nothing from before the gap may seed a turn: clears the
 * pre-roll and ends a wake still waiting for speech (ARMED). A capture
 * already running is left alone. Returns true if it ended a wake. */
bool muse_wakeword_core_gap(muse_wakeword_core_t *core, muse_ww_ring_t *preroll);

/*
 * Numbered audio chunks for the hand-off from the wake task to the
 * recorder. The glue numbers every chunk it taps and keeps the latest
 * ones here (the voice task's own copy); the wake task learns each
 * chunk's number with it. When the wake task seeds a hands-free turn
 * with the pre-roll ending at chunk M, the recorder appends the chunks
 * numbered M+1 onward that it had already tapped, so the note has no gap
 * however far the wake task trails. Caller-owned storage, one task.
 * Give it a power-of-two capacity: a slot is seq % capacity, which only
 * stays continuous across the uint32 wrap of the numbers then.
 */
#define MUSE_WW_CHUNK_FRAMES 320   /* muse_audio's 20 ms chunk at 16 kHz */

typedef struct {
    uint32_t seq;
    int16_t pcm[MUSE_WW_CHUNK_FRAMES];
} muse_ww_chunk_t;

typedef struct {
    muse_ww_chunk_t *slots;
    size_t capacity;
    size_t held;         /* chunks held, up to capacity */
    uint32_t next_seq;   /* the number the next pushed chunk gets */
} muse_ww_history_t;

void muse_ww_history_init(muse_ww_history_t *h, muse_ww_chunk_t *slots, size_t capacity);
/* Copies one chunk in, numbers it, and returns its slot (overwriting the oldest). */
const muse_ww_chunk_t *muse_ww_history_push(muse_ww_history_t *h, const int16_t *pcm);
/* The held chunks numbered `from` or later, oldest first, at most max:
 * pointers into the slots, valid until the next push. *complete (if not
 * NULL) says whether that is every chunk from `from` to the newest: false
 * when some were already overwritten, don't fit in max, or `from` is past
 * the newest. A caller that needs continuous audio must not use an
 * incomplete run. */
size_t muse_ww_history_since(const muse_ww_history_t *h, uint32_t from, const int16_t *out[], size_t max,
                             bool *complete);

#ifdef __cplusplus
}
#endif
