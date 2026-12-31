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

/* See muse_scdiag.h: format, bounds and the no-private-content rule.
 * Overhead per line: one vsnprintf into a stack buffer, two short
 * portMUX critical sections (rate decision + seq, then the ring
 * copy), one ESP_LOGI. No allocation, no queue, no task. Dropped
 * lines cost the rate decision only, which is taken before
 * formatting. The dump is the costly case (see the header): up to
 * MUSE_SCDIAG_RING_N + 2 ESP_LOGI lines at call close.
 *
 * The lock is a portMUX critical section, not a spinlock on an
 * atomic_flag: a high-priority task that finds the lock held must
 * not spin while the low-priority holder is pre-empted (priority
 * inversion with no bound). portENTER_CRITICAL on ESP32 takes the
 * mux and masks interrupts on this core for the hold, so the hold
 * is short and bounded: a few integer ops, or one bounded copy of
 * at most MUSE_SCDIAG_LINE_MAX bytes. Formatting and ESP_LOGI run
 * outside the lock. Task context only; not ISR-safe (the task
 * variant of the critical section, and ESP_LOGI, must not run in
 * an interrupt handler). */

#define MUSE_SCDIAG_DEFINE   /* strong definition; callers hold a weak ref */
#include "muse_scdiag.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define TAG "SCDIAG"
/* Each ring slot holds a whole line, so a dumped line is never a
 * shorter copy of the serial line. */
#define RING_LINE_MAX MUSE_SCDIAG_LINE_MAX

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static unsigned s_seq;         /* under s_mux */
static char s_ring[MUSE_SCDIAG_RING_N][RING_LINE_MAX];
static unsigned s_ring_head;   /* next slot to write; under s_mux */
static unsigned s_ring_n;      /* lines held, up to MUSE_SCDIAG_RING_N */
static int64_t s_rate_window_ms;
static unsigned s_rate_count;
static unsigned s_dropped;     /* since the last emitted line */

/* Bounded string length: strnlen is POSIX, not C11, and a strict
 * host build hides it. */
static size_t bounded_len(const char *s, size_t max)
{
    size_t n = 0;
    while (n < max && s[n]) n++;
    return n;
}

static void dump_ring(const char *why)
{
    portENTER_CRITICAL(&s_mux);
    unsigned n = s_ring_n;
    unsigned head = s_ring_head;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "SCDIAG ev=dump_begin why=%s lines=%u", why ? why : "-", n);
    for (unsigned i = 0; i < n; i++) {
        char line[RING_LINE_MAX];
        portENTER_CRITICAL(&s_mux);
        /* Oldest first. A line written during the dump may replace
         * one not yet read; its seq says so. Copy the string only,
         * bounded: never the uninitialised tail of the slot. */
        const char *src = s_ring[(head + MUSE_SCDIAG_RING_N - n + i) % MUSE_SCDIAG_RING_N];
        size_t len = bounded_len(src, RING_LINE_MAX - 1);
        memcpy(line, src, len);
        line[len] = '\0';
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGI(TAG, "SCDIAG dump %s", line);
    }
    ESP_LOGI(TAG, "SCDIAG ev=dump_end why=%s lines=%u", why ? why : "-", n);
}

void muse_scdiag_emit(int kind, const char *ev, const char *fmt, ...)
{
    if (kind == MUSE_SCDIAG_DUMP) {
        dump_ring(ev);
        return;
    }
    int64_t now_ms = esp_timer_get_time() / 1000;

    /* Rate decision first: a dropped line never pays for formatting.
     * seq is taken inside the same critical section, so seq order
     * is lock order; a dropped line still spends its seq, so the
     * gap is visible in the capture. */
    unsigned dropped = 0;
    unsigned seq;
    portENTER_CRITICAL(&s_mux);
    seq = ++s_seq;
    if (now_ms - s_rate_window_ms >= MUSE_SCDIAG_RATE_WINDOW_MS) {
        s_rate_window_ms = now_ms;
        s_rate_count = 0;
    }
    if (kind != MUSE_SCDIAG_CRITICAL && s_rate_count >= MUSE_SCDIAG_RATE_MAX) {
        s_dropped++;
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    if (kind != MUSE_SCDIAG_CRITICAL) s_rate_count++;
    dropped = s_dropped;
    s_dropped = 0;
    portEXIT_CRITICAL(&s_mux);

    /* Fields get the line minus room for the prefix and a dropped=
     * suffix, so a truncation marker in the fields survives into
     * the printed line. Callers put key fields first. */
    char fields[MUSE_SCDIAG_LINE_MAX - 64];
    fields[0] = '\0';
    if (fmt && *fmt) {
        va_list ap;
        va_start(ap, fmt);
        int wrote = vsnprintf(fields, sizeof(fields), fmt, ap);
        va_end(ap);
        if (wrote >= (int)sizeof(fields)) {
            /* Truncated fields: mark it, never silently. */
            memcpy(fields + sizeof(fields) - 3, " ~", 3);
        }
    }

    char line[MUSE_SCDIAG_LINE_MAX];
    int wrote = snprintf(line, sizeof(line), "SCDIAG seq=%u t_ms=%lld ev=%s%s%s%s",
                         seq, (long long)now_ms, ev ? ev : "-",
                         fields[0] ? " " : "", fields,
                         dropped ? " dropped=" : "");
    if (dropped && wrote > 0 && wrote < (int)sizeof(line)) {
        int tail = snprintf(line + wrote, sizeof(line) - (size_t)wrote, "%u", dropped);
        if (tail > 0) wrote += tail;
    }
    if (wrote >= (int)sizeof(line)) {
        /* The whole line truncated (long ev name): mark it too. */
        memcpy(line + sizeof(line) - 3, " ~", 3);
    }
    line[sizeof(line) - 1] = '\0';

    portENTER_CRITICAL(&s_mux);
    /* Copy the string only, bounded by its length: the bytes past
     * the NUL in the stack buffer are uninitialised and must not
     * be read into the ring. */
    size_t len = bounded_len(line, RING_LINE_MAX - 1);
    memcpy(s_ring[s_ring_head], line, len);
    s_ring[s_ring_head][len] = '\0';
    s_ring_head = (s_ring_head + 1) % MUSE_SCDIAG_RING_N;
    if (s_ring_n < MUSE_SCDIAG_RING_N) s_ring_n++;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "%s", line);
}
