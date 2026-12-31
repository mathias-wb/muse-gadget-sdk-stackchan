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

/*
 * StackChan call/conversation diagnostic logging (logging only, no
 * behaviour). One line per event on the serial log, tag and prefix
 * SCDIAG, so a capture greps cleanly:
 *
 *   I (123456) SCDIAG: SCDIAG seq=42 t_ms=123400 ev=call_view old=listening new=working why="awaiting reply" ...
 *
 * seq is a global sequence number (a gap means the rate limit dropped
 * lines; the next line then carries dropped=N). t_ms is monotonic
 * milliseconds since boot (esp_timer), so lines from different tasks
 * and files order and diff directly. ev names the event; the fields
 * after it are key=value, lengths/counts/timing/queue depths only.
 * Never log private content here: no transcript, reply or caption
 * text, no ids in clear (muse_scdiag_hash() for an id that must be
 * told apart), no audio. Reason/why fields are this firmware's own
 * static strings only. Server strings (status, code, type) go
 * out as length and hash only, never in clear. The tag is deliberately not an mg.* tag, so
 * the unpaired Nordic UART log mirror does not carry these lines;
 * serial (USB) only.
 *
 * Bounds, so logging cannot worsen the timing it measures:
 * - Event-bound lines only (transitions, starts, ends). Anything
 *   per-chunk goes through muse_scdiag_agg_t, which emits at most
 *   one summary line per second per stream plus one at flush.
 *   Repeated retry/unknown-event lines are coalesced by their
 *   callers (first line, then at most one per second with a count).
 * - A global rate limit of MUSE_SCDIAG_RATE_MAX normal lines per
 *   second; excess lines are dropped and counted, never queued.
 *   Critical lines (call close) bypass the limit.
 * - Lines are formatted into a fixed stack buffer and printed with
 *   ESP_LOGI; the last MUSE_SCDIAG_RING_N lines are also kept in a
 *   fixed in-RAM ring (no allocation, each slot a whole line) and
 *   dumped on call close, so the context survives even if serial
 *   was attached late. Dumped lines keep their original seq/t_ms,
 *   so duplicates dedupe. The dump is the one costly operation:
 *   MUSE_SCDIAG_RING_N + 2 ESP_LOGI lines, up to about 6 KB on the
 *   serial log, bypassing the rate limit. It runs once at call
 *   close, never on a hot path. Do not call it in a loop.
 * - Task context only. This is not ISR-safe: the lock is a portMUX
 *   critical section taken with the task variant, and formatting
 *   plus ESP_LOGI must never run in an interrupt handler.
 *
 * The one entry point is a weak reference at call sites, with a
 * strong definition in muse_scdiag.c (it defines
 * MUSE_SCDIAG_DEFINE before including this header, which drops the
 * weak attribute there; a weak declaration would otherwise make
 * the definition weak too). muse_scdiag.c sits in the muse
 * component, which links whole (WHOLE_ARCHIVE) whenever
 * CONFIG_MUSE_ENABLED. Callers that also build without that option
 * (main/sound_play.c) or alone in a host harness get no lines
 * instead of a link error. Call through the SCDIAG macros, which
 * null-check the reference.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MUSE_SCDIAG_RATE_MAX 60        /* normal lines per second, all tasks */
#define MUSE_SCDIAG_RATE_WINDOW_MS 1000
#define MUSE_SCDIAG_RING_N 24          /* lines kept for the call-close dump */
#define MUSE_SCDIAG_LINE_MAX 256       /* one line, prefix and fields */
#define MUSE_SCDIAG_AGG_WINDOW_MS 1000 /* chunk summaries: at most 1/s/stream */

enum {
    MUSE_SCDIAG_NORMAL = 0,    /* rate-limited */
    MUSE_SCDIAG_CRITICAL = 1,  /* never dropped (call close) */
    MUSE_SCDIAG_DUMP = 2,      /* ev is the dump reason; fmt unused */
};

/* The entry point (see above): weak at call sites, strong in
 * muse_scdiag.c. fmt is the key=value fields, or NULL/"" for none.
 * Prefer the macros. Task context only, not ISR-safe. */
#ifdef MUSE_SCDIAG_DEFINE
#define MUSE_SCDIAG_WEAK
#else
#define MUSE_SCDIAG_WEAK __attribute__((weak))
#endif
void muse_scdiag_emit(int kind, const char *ev, const char *fmt, ...) MUSE_SCDIAG_WEAK __attribute__((format(printf, 3, 4)));

#ifdef MUSE_SCDIAG_DEFINE
/* In muse_scdiag.c the definition is strong: no null check (the
 * check would warn that the address is always true). */
#define SCDIAG(ev, ...) \
    muse_scdiag_emit(MUSE_SCDIAG_NORMAL, (ev), __VA_ARGS__)
#define SCDIAG_CRIT(ev, ...) \
    muse_scdiag_emit(MUSE_SCDIAG_CRITICAL, (ev), __VA_ARGS__)
#define SCDIAG_DUMP(why) \
    muse_scdiag_emit(MUSE_SCDIAG_DUMP, (why), NULL)
#else
#define SCDIAG(ev, ...)                                                        \
    do {                                                                       \
        if (muse_scdiag_emit)                                                  \
            muse_scdiag_emit(MUSE_SCDIAG_NORMAL, (ev), __VA_ARGS__);           \
    } while (0)
#define SCDIAG_CRIT(ev, ...)                                                   \
    do {                                                                       \
        if (muse_scdiag_emit)                                                  \
            muse_scdiag_emit(MUSE_SCDIAG_CRITICAL, (ev), __VA_ARGS__);         \
    } while (0)
#define SCDIAG_DUMP(why)                                                       \
    do {                                                                       \
        if (muse_scdiag_emit)                                                  \
            muse_scdiag_emit(MUSE_SCDIAG_DUMP, (why), NULL);                   \
    } while (0)
#endif

/* FNV-1a of an id, for telling ids apart without logging them.
 * 0 for NULL/empty. Log as %08x. */
static inline uint32_t muse_scdiag_hash(const char *s)
{
    if (!s || !*s) return 0;
    uint32_t h = 2166136261u;
    while (*s) {
        h ^= (uint8_t)*s++;
        h *= 16777619u;
    }
    return h;
}

/*
 * Per-stream chunk aggregation: arrivals are counted, never logged
 * one by one. add() emits the previous second's summary when the
 * window rolls; flush() emits what is left (stream/call end, a
 * transition worth pinning). One agg per stream, touched by one
 * task (the stream's own), so no locking. now_ms is the caller's
 * monotonic clock in milliseconds (esp_timer_get_time()/1000).
 * qdepth is a sampled queue depth (-1: no sample this chunk; see
 * muse_scdiag_agg_wants_qdepth); the summary carries it as
 * queue/queue_max, last and largest sampled in the window, in
 * the caller's unit (frames, bytes or jobs; see the call site).
 */
typedef struct {
    int64_t window_start_ms;  /* 0: no window open */
    int64_t first_ms, last_ms, prev_ms;
    int64_t qdepth_ms;        /* when qdepth was last sampled */
    uint32_t chunks, dropped, max_gap_ms;
    uint64_t bytes, frames;
    int32_t qdepth, qdepth_max;
} muse_scdiag_agg_t;

static inline void muse_scdiag_agg_reset(muse_scdiag_agg_t *a,
                                         int64_t window_start_ms,
                                         int64_t now_ms)
{
    a->window_start_ms = window_start_ms;
    a->first_ms = now_ms;
    a->last_ms = now_ms;
    a->prev_ms = 0;
    a->qdepth_ms = 0;
    a->chunks = 0;
    a->dropped = 0;
    a->max_gap_ms = 0;
    a->bytes = 0;
    a->frames = 0;
    a->qdepth = -1;
    a->qdepth_max = -1;
}

static inline void muse_scdiag_agg_flush(muse_scdiag_agg_t *a, const char *ev,
                                         const char *reason)
{
    if (!a->window_start_ms) return;
    if (a->chunks || a->dropped || a->frames) {
        /* queue/queue_max carry the caller's unit (frames, bytes or
         * jobs; see the call site), sampled, not per chunk. */
        SCDIAG(ev, "reason=%s chunks=%u bytes=%llu frames=%llu dropped=%u "
                   "span_ms=%lld max_gap_ms=%u queue=%d queue_max=%d",
               reason ? reason : "-", (unsigned)a->chunks,
               (unsigned long long)a->bytes, (unsigned long long)a->frames,
               (unsigned)a->dropped, (long long)(a->last_ms - a->first_ms),
               (unsigned)a->max_gap_ms, (int)a->qdepth, (int)a->qdepth_max);
    }
    muse_scdiag_agg_reset(a, 0, 0);
}

static inline void muse_scdiag_agg_open(muse_scdiag_agg_t *a, const char *ev,
                                        int64_t now_ms)
{
    if (a->window_start_ms && now_ms - a->window_start_ms >= MUSE_SCDIAG_AGG_WINDOW_MS) {
        muse_scdiag_agg_flush(a, ev, "window");
    }
    if (!a->window_start_ms) {
        muse_scdiag_agg_reset(a, now_ms ? now_ms : 1, now_ms);
    }
}

/* True when a fresh queue-depth sample is due: no window yet, the
 * window is about to roll, or the last sample is 250 ms old. Hot
 * paths pass -1 otherwise, so reading a queue depth (a stream
 * buffer or queue query) costs at most 4 samples a second per
 * stream, not one per chunk. */
#define MUSE_SCDIAG_QDEPTH_SAMPLE_MS 250
static inline bool muse_scdiag_agg_wants_qdepth(const muse_scdiag_agg_t *a,
                                                int64_t now_ms)
{
    if (!a->window_start_ms) return true;
    if (now_ms - a->window_start_ms >= MUSE_SCDIAG_AGG_WINDOW_MS) return true;
    return now_ms - a->qdepth_ms >= MUSE_SCDIAG_QDEPTH_SAMPLE_MS;
}

static inline void muse_scdiag_agg_qdepth(muse_scdiag_agg_t *a, int64_t now_ms,
                                          int32_t qdepth)
{
    if (qdepth < 0) return;
    a->qdepth = qdepth;
    a->qdepth_ms = now_ms;
    if (qdepth > a->qdepth_max) a->qdepth_max = qdepth;
}

/* One chunk arrived (bytes/frames either may be 0 when only one is
 * known at the arrival point; see agg_frames for the other half). */
static inline void muse_scdiag_agg_add(muse_scdiag_agg_t *a, const char *ev,
                                       int64_t now_ms, uint32_t bytes,
                                       uint32_t frames, int32_t qdepth)
{
    muse_scdiag_agg_open(a, ev, now_ms);
    if (a->chunks && now_ms > a->prev_ms &&
        now_ms - a->prev_ms > (int64_t)a->max_gap_ms) {
        a->max_gap_ms = (uint32_t)(now_ms - a->prev_ms);
    }
    a->prev_ms = now_ms;
    a->last_ms = now_ms;
    a->chunks++;
    a->bytes += bytes;
    a->frames += frames;
    muse_scdiag_agg_qdepth(a, now_ms, qdepth);
}

/* Frames decoded/queued for chunks already counted by add(). */
static inline void muse_scdiag_agg_frames(muse_scdiag_agg_t *a, const char *ev,
                                          int64_t now_ms, uint32_t frames,
                                          int32_t qdepth)
{
    muse_scdiag_agg_open(a, ev, now_ms);
    a->frames += frames;
    a->last_ms = now_ms;
    muse_scdiag_agg_qdepth(a, now_ms, qdepth);
}

/* Chunks dropped/refused since the last summary. */
static inline void muse_scdiag_agg_drop(muse_scdiag_agg_t *a, const char *ev,
                                        int64_t now_ms, uint32_t n)
{
    muse_scdiag_agg_open(a, ev, now_ms);
    a->dropped += n;
    a->last_ms = now_ms;
}

#ifdef __cplusplus
}
#endif
