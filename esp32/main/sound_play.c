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

/*
 * sound.play (sound_play.h). Logs on link.sound: sizes and timings, never the
 * audio or the path. One download at a time.
 */

#include "sound_play.h"

#include "sdkconfig.h"

#if CONFIG_MUSE_SOUND_PLAY

#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mg_face_core.h"
#include "muse_chat.h"
#if CONFIG_MUSE_AVATAR_ANIMATIONS
#include "muse_avatar_motion.h"
#endif
#include "muse_scdiag.h"   /* SCDIAG diagnostic lines (logging only) */
#include "muse_settings.h"
#include "muse_voice.h"
#if CONFIG_MUSE_MEDIA_STREAM_FILE
#include "muse_review.h"
#endif
#include "vm_file_path.h"

#define TAG "link.sound"
#define SOUND_MAX_BYTES (512 * 1024)        /* the MP3: about 30 s at 128 kb/s */
#define SOUND_RATE 16000                    /* the decoder's output, mono */
#define SOUND_MAX_S 30                      /* decoded: 960 KB of PSRAM at most */
#define SOUND_PATH_MAX 255
#define SOUND_TIMEOUT_US (45 * 1000000LL)   /* the whole download */
#define SOUND_ANSWER_US (55 * 1000000LL)    /* queued by then, or not at all: inside timeout_ms (60 s) */
#define SOUND_POLL_MS 20
#if CONFIG_MUSE_MEDIA_STREAM_FILE
#define SOUND_TASK_STACK 32768   /* minimp3 streaming decode runs on this task */
#else
#define SOUND_TASK_STACK 6144
#endif
#define SOUND_DECODE_WORKSPACE (64 * 1024)   /* its task, decoder and frame buffers */

typedef struct job {
    noise_ctrl_session_generation_t generation;
    uint32_t session;   /* noise_ctrl_session_live() when it was asked */
    unsigned owner;     /* muse_voice_owner() then */
    uint32_t drops;     /* muse_voice_clip_drops() then */
    int64_t asked_us;
    int64_t queued_us;  /* when it joined the job queue (SCDIAG wait) */
    uint32_t diag_id;   /* SCDIAG job sequence, lengths/timing only */
    bool stream;        /* media.stream_file, not sound.play */
    bool append;        /* stream only: append text to previous segment's reply */
    uint32_t turn;      /* stream only: Latest Reply turn shared by append segments */
    struct job *next;   /* queued stream segment behind this one */
    char *text;         /* stream only: Latest Reply text, or NULL */
    char kind[8];       /* stream only: "page" or "caption" */
    char path[SOUND_PATH_MAX + 1];
    char request_id[];
} job_t;

/* The reply to the one GET in flight, written on the session task. Frames of
 * an earlier request carry an older generation and are dropped. */
static struct {
    SemaphoreHandle_t lock;
    uint32_t gen;
    uint8_t *buf;
    size_t cap, len;
    int status;
    bool done, complete, too_large;
    face_head_t head;   /* its Content-Range */
} s_rx;

typedef struct {
    size_t len;
    int status;
    bool complete, too_large, not_sent, timed_out;
    bool sized, start_ok;   /* Content-Range gave the file's size, and the range's start */
    uint32_t total, start, end, content_length;
    bool have_length;
    char etag[FACE_ETAG_MAX];   /* strong only */
} reply_t;

static atomic_bool s_busy;   /* legacy single-job gate for sound.play */
static TaskHandle_t s_worker;
static SemaphoreHandle_t s_queue_lock;
static job_t *s_queue_head, *s_queue_tail;
static int s_queue_count;    /* waiting jobs, not the one the worker runs */
static int s_reserved;       /* commands allocating a job, not yet queued */
static bool s_worker_active;
#define STREAM_QUEUE_MAX 8
#if CONFIG_MUSE_MEDIA_STREAM_FILE
static uint32_t s_stream_turn;
#endif
static void queue_lock(void) { if (s_queue_lock) xSemaphoreTake(s_queue_lock, portMAX_DELAY); }
static void queue_unlock(void) { if (s_queue_lock) xSemaphoreGive(s_queue_lock); }
static void worker_finishing(void) {
    /* Busy clears before the answer when nothing is queued behind this job:
     * Muse may ask again the moment it has the result. */
    queue_lock();
    if (!s_queue_count && !s_reserved) { s_worker_active = false; atomic_store(&s_busy, false); }
    queue_unlock();
}
static uint32_t s_diag_job_seq;   /* under s_queue_lock */
static int queue_waiting(void) {
    queue_lock(); int n = s_queue_count; queue_unlock(); return n;
}
static bool queue_has_stream(void) {
    queue_lock(); bool has = false;
    for (job_t *j = s_queue_head; j; j = j->next) if (j->stream) has = true;
    queue_unlock(); return has;
}

#define MSG_MUTED "the gadget's speaker is off, at volume 0, quiet face down, or in quiet hours (generic sounds stay muted; spoken replies are text only)"
#define MSG_UNSUPPORTED "this gadget's speaker isn't available"
#define MSG_STALE "the gadget's connection changed: nothing was played"
#define MSG_TOO_LARGE "the MP3 is over 512 KB: make it shorter or lower its bitrate"
#define MSG_BUSY "another sound is playing or waiting to play: try again when it ends"
#define MSG_CHANGED "the file changed during the download: try again"
#define MSG_OTHER_PART "the VM sent another part of the file than was asked for"

/* Why a sound wasn't queued, apart from its JSON, which can fail to allocate. Only the message reaches Muse, so it
 * starts with the code. */
typedef struct {
    const char *code;
    char message[192];
} outcome_t;

static void vfail(outcome_t *o, const char *code, const char *fmt, va_list ap)
{
    int n = snprintf(o->message, sizeof(o->message), "%s: ", code);
    vsnprintf(o->message + n, sizeof(o->message) - n, fmt, ap);
    o->code = code;
}

static bool fail(outcome_t *o, const char *code, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vfail(o, code, fmt, ap);
    va_end(ap);
    return false;
}

static cJSON *failure_json(const outcome_t *o)
{
    cJSON *result = cJSON_CreateObject();
    cJSON *error = NULL;
    if (!cJSON_AddBoolToObject(result, "ok", false) || !(error = cJSON_AddObjectToObject(result, "error")) ||
        !cJSON_AddStringToObject(error, "code", o->code) ||
        !cJSON_AddStringToObject(error, "message", o->message)) {
        cJSON_Delete(result);   /* no answer beats one without its ok or its message */
        return NULL;
    }
    return result;
}

static cJSON *error_result(const char *code, const char *fmt, ...)
{
    outcome_t o;
    va_list ap;
    va_start(ap, fmt);
    vfail(&o, code, fmt, ap);
    va_end(ap);
    return failure_json(&o);
}

/* NULL if path names a file on the VM, else why not. */
static const char *path_problem(const char *path)
{
    if (!path) {
        return "path is required: the MP3's path on this VM, e.g. workspace/chime.mp3";
    }
    if (strlen(path) > SOUND_PATH_MAX) {
        return "path is too long: 255 characters at most";
    }
    for (const unsigned char *c = (const unsigned char *)path; *c; c++) {
        if (*c < 0x20 || *c == 0x7f) {
            return "path has a control character";
        }
    }
    const char *at = path + strspn(path, "/");
    if (!*at) {
        return "path names no file: e.g. workspace/chime.mp3";
    }
    while (*at) {
        size_t n = strcspn(at, "/");
        if (n == 2 && at[0] == '.' && at[1] == '.') {
            return "path must not have a .. segment";
        }
        at += n;
        at += strspn(at, "/");
    }
    return NULL;
}

static bool session_is(uint32_t session)
{
    return noise_ctrl_session_live() == session;
}

static bool session_current(const job_t *job)
{
    return session_is(job->session);
}

static void on_frame(void *ctx, int status, const uint8_t *data, size_t len, bool end)
{
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    if ((uint32_t)(uintptr_t)ctx == s_rx.gen && !s_rx.done) {
        if (status) s_rx.status = status;
        bool ok = true;
        /* Only a 206's body is the range, or a 200's the whole file. */
        if (len && (s_rx.status == 200 || s_rx.status == 206)) {
            if (len > s_rx.cap - s_rx.len) {
                s_rx.too_large = true;
                ok = false;
            } else {
                memcpy(s_rx.buf + s_rx.len, data, len);
                s_rx.len += len;
            }
        }
        s_rx.complete = end && status >= 0 && ok;
        s_rx.done = end || status < 0 || !ok;
    }
    xSemaphoreGive(s_rx.lock);
}

static void on_header(void *ctx, const char *name, size_t name_len, const char *value, size_t value_len)
{
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    if ((uint32_t)(uintptr_t)ctx == s_rx.gen && !s_rx.done) {
        face_head_header(&s_rx.head, name, name_len, value, value_len);
    }
    xSemaphoreGive(s_rx.lock);
}

static bool rx_done(void)
{
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    bool done = s_rx.done;
    xSemaphoreGive(s_rx.lock);
    return done;
}

/* GETs [off, off + want) of url into buf on the job's session alone, and waits for the whole reply or the
 * deadline. No If-Range: a miss would send the whole new file, in a frame that can be larger than the session
 * takes, which ends it. */
static void get_range(const job_t *job, const char *url, size_t off, uint8_t *buf, size_t want, int64_t deadline_us,
                      reply_t *out)
{
    memset(out, 0, sizeof(*out));
    char range[48];
    snprintf(range, sizeof(range), "bytes=%u-%u", (unsigned)off, (unsigned)(off + want - 1));
    const char *headers[] = { "Range", range, NULL };
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    uint32_t token = ++s_rx.gen;
    s_rx.buf = buf;
    s_rx.cap = want;
    s_rx.len = 0;
    s_rx.status = 0;
    s_rx.done = s_rx.complete = s_rx.too_large = false;
    face_head_reset(&s_rx.head);
    xSemaphoreGive(s_rx.lock);

    int64_t id = noise_ctrl_req_open_bound_hdr(job->session, false, "GET", url, headers, true, on_frame, on_header,
                                               (void *)(uintptr_t)token);
    while (id && !rx_done() && session_current(job)) {
        if (esp_timer_get_time() >= deadline_us) {
            out->timed_out = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(SOUND_POLL_MS));
    }

    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    s_rx.gen++;   /* drop anything still to come for this request */
    s_rx.buf = NULL;
    out->len = s_rx.len;
    out->status = s_rx.status;
    out->complete = s_rx.complete;
    out->too_large = s_rx.too_large;
    out->sized = s_rx.head.have_total;
    out->total = s_rx.head.total;
    out->start_ok = s_rx.head.range_start_ok;
    out->start = s_rx.head.range_start;
    out->end = s_rx.head.range_end;
    out->content_length = s_rx.head.content_length;
    out->have_length = s_rx.head.have_length;
    snprintf(out->etag, sizeof(out->etag), "%s", s_rx.head.etag);
    xSemaphoreGive(s_rx.lock);
    out->not_sent = !id;
    if (id && !out->complete) noise_ctrl_req_cancel(id);
}

/* Reads the file into mp3 (SOUND_MAX_BYTES) range by range, each on the session that asked. The first range's
 * Content-Range gives the file's size, which every later range must name, and its ETag, when it had one, which every
 * later reply must name too; without Content-Range, a full buffer reads one byte past it. */
static bool download(const job_t *job, const char *url, uint8_t *mp3, size_t *len_out, outcome_t *o)
{
    int64_t deadline = job->asked_us + SOUND_TIMEOUT_US;
    size_t chunk = noise_ctrl_req_max_body(), len = 0;
    bool sized = false;
    uint32_t total = 0;
    char etag[FACE_ETAG_MAX] = "";
    uint8_t probe;
    for (;;) {
        if (!session_current(job)) {
            return fail(o, "session_changed", MSG_STALE);
        }
        size_t room = SOUND_MAX_BYTES - len;
        size_t want = !room ? 1 : chunk < room ? chunk : room;
        reply_t r;
        get_range(job, url, len, room ? mp3 + len : &probe, want, deadline, &r);
        if (!session_current(job)) {
            return fail(o, "session_changed", MSG_STALE);
        }
        if (r.not_sent) {
            return fail(o, "download_failed", "couldn't send the request to the VM");
        }
        if (r.timed_out) {
            return fail(o, "download_failed", "the download timed out");
        }
        if (len && etag[0] && r.etag[0] && strcmp(r.etag, etag)) {
            return fail(o, "download_failed", MSG_CHANGED);   /* another file's answer, whatever its status */
        }
        if (!room && (r.too_large || (r.complete && r.len))) {
            return fail(o, "too_large", MSG_TOO_LARGE);
        }
        if (r.too_large) {
            return fail(o, "download_failed", "the VM ignored Range and sent more than was asked for");
        }
        if (!r.complete) {
            return fail(o, "download_failed", r.status == NOISE_CTRL_REQ_TOO_LARGE
                                                  ? "the VM sent a frame too large for this gadget"
                                                  : "the connection to the VM dropped");
        }
        if (r.status == 416) {
            if (sized || (r.sized && r.total != len)) {
                return fail(o, "download_failed", MSG_CHANGED);
            }
            break;   /* starts at the end: an empty file, or the last range was full */
        }
        if (r.status == 404) {
            return fail(o, "not_found", "no such file on this VM: check the path");
        }
        if (r.status != 206 && !(r.status == 200 && len == 0)) {
            return fail(o, "download_failed", "the VM answered HTTP %d", r.status);
        }
        if (!etag[0]) {
            snprintf(etag, sizeof(etag), "%s", r.etag);
        } else if (strcmp(r.etag, etag)) {
            return fail(o, "download_failed", MSG_CHANGED);
        }
        if (r.status == 206 && (sized || r.sized)) {
            if (sized && r.sized && r.total != total) {
                return fail(o, "download_failed", MSG_CHANGED);
            }
            if (!r.sized || !r.start_ok || r.start != len || r.total < len) {
                return fail(o, "download_failed", MSG_OTHER_PART);
            }
            sized = true;
            total = r.total;
            if (total > SOUND_MAX_BYTES) {
                return fail(o, "too_large", MSG_TOO_LARGE);
            }
            if (r.len != (total - len < want ? total - len : want) || !r.len || r.end != len + r.len - 1) {
                return fail(o, "download_failed", MSG_OTHER_PART);
            }
        }
        if (r.status == 200 && r.have_length && r.content_length != r.len) {
            return fail(o, "download_failed", MSG_OTHER_PART);
        }
        if (!room) {
            break;   /* the byte past the cap: none */
        }
        len += r.len;
        if (r.status == 200 || !r.len || (sized && len == total)) {
            break;
        }
    }
    if (sized && len != total) {
        return fail(o, "download_failed", MSG_OTHER_PART);
    }
    *len_out = len;
    return true;
}

static bool queue_clip_by(const job_t *job, int16_t **pcm, size_t frames, outcome_t *o, bool answer_deadline, bool next)
{
    if (answer_deadline && esp_timer_get_time() - job->asked_us > SOUND_ANSWER_US) {
        return fail(o, "timed_out", "the sound took too long to get ready: nothing was played");
    }
    switch ((next ? muse_voice_request_clip_next : muse_voice_request_clip)(*pcm, frames, job->owner, job->drops, session_is, job->session)) {
    case MUSE_VOICE_CLIP_QUEUED:
        *pcm = NULL;
        return true;
    case MUSE_VOICE_CLIP_FENCED:
        return fail(o, "session_changed", MSG_STALE);
    case MUSE_VOICE_CLIP_BUSY:
        return fail(o, "busy", MSG_BUSY);
    case MUSE_VOICE_CLIP_MUTED:
        return fail(o, "muted", MSG_MUTED);
    case MUSE_VOICE_CLIP_STALE:
        return fail(o, "owner_changed", "the gadget changed hands: nothing was played");
    case MUSE_VOICE_CLIP_DROPPED:
        return fail(o, "interrupted", "a talk press, a call or a mute came while it got ready: nothing was played");
    default:
        return fail(o, "unsupported", MSG_UNSUPPORTED);
    }
}

/* The answer to a sound that will play, made before it's queued: without one Muse would wait it out (and might ask
 * again) while it plays. NULL if it couldn't be made. */
static cJSON *queued_json(size_t len, int duration_ms, bool truncated, bool voice_reply)
{
    cJSON *result = cJSON_CreateObject();
    cJSON *payload = NULL;
    bool audible = voice_reply ? !muse_settings_voice_replies_muted()
                               : !muse_settings_quiet_hours_active();
    if (!cJSON_AddBoolToObject(result, "ok", true) || !(payload = cJSON_AddObjectToObject(result, "payload")) ||
        !cJSON_AddBoolToObject(payload, "queued", true) || !cJSON_AddNumberToObject(payload, "duration_ms", duration_ms) ||
        !cJSON_AddBoolToObject(payload, "truncated", truncated) || !cJSON_AddNumberToObject(payload, "bytes", (double)len) ||
        !cJSON_AddBoolToObject(payload, "audible", audible) ||
        !cJSON_AddBoolToObject(payload, "text_only", voice_reply && !audible)) {
        cJSON_Delete(result);
        return NULL;
    }
    return result;
}

/* An avatar clip steps aside only when its memory makes a stage fit; the yield
 * then holds through the rest, so playback can't restart under the decoder. */
static void avatar_aside(bool *aside, size_t need)
{
#if CONFIG_MUSE_AVATAR_ANIMATIONS
    if (!*aside && muse_avatar_motion_frees(need)) {
        muse_avatar_motion_yield(true);
        *aside = true;
    }
    if (*aside && heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < need) {
        muse_avatar_motion_drop_frame();
    }
#else
    (void)aside;
    (void)need;
#endif
}

static void avatar_back(bool aside)
{
#if CONFIG_MUSE_AVATAR_ANIMATIONS
    if (aside) {
        muse_avatar_motion_yield(false);
    }
#else
    (void)aside;
#endif
}

static void run(job_t *job)
{
    int64_t t0 = esp_timer_get_time();
    outcome_t o = { 0 };
    size_t len = 0, frames = 0;
    bool truncated = false;
    int16_t *pcm = NULL;
    bool aside = false;
    avatar_aside(&aside, SOUND_MAX_BYTES);
    uint8_t *mp3 = heap_caps_malloc(SOUND_MAX_BYTES, MALLOC_CAP_SPIRAM);
    char *url = vm_file_request_path(job->path);
    bool ok = mp3 && url ? download(job, url, mp3, &len, &o)
                         : fail(&o, "out_of_memory", "the gadget couldn't allocate the download");
    free(url);
    int download_ms = (int)((esp_timer_get_time() - t0) / 1000);
    if (ok && !len) {
        ok = fail(&o, "empty", "the file is empty");
    }
    if (ok && len < SOUND_MAX_BYTES) {
        uint8_t *fit = heap_caps_realloc(mp3, len, MALLOC_CAP_SPIRAM);   /* its PSRAM back while it decodes */
        if (fit) {
            mp3 = fit;
        }
    }
    if (ok) {
        avatar_aside(&aside, (size_t)SOUND_RATE * SOUND_MAX_S * sizeof(int16_t) + SOUND_DECODE_WORKSPACE);
        frames = muse_chat_mp3_decode(mp3, len, (size_t)SOUND_RATE * SOUND_MAX_S, &pcm, &truncated,
                                      job->asked_us + SOUND_ANSWER_US);
        if (pcm && truncated && esp_timer_get_time() >= job->asked_us + SOUND_ANSWER_US) {
            ok = fail(&o, "timed_out", "the sound took too long to get ready: nothing was played");
        } else if (!pcm) {
            ok = fail(&o, "out_of_memory", "the gadget couldn't allocate the sound");
        } else if (!frames) {
            ok = fail(&o, "not_mp3", "it couldn't be decoded as MP3: save an MP3 file at 11 kHz or more");
        }
    }
    free(mp3);
    int duration_ms = (int)(frames * 1000 / SOUND_RATE);
    cJSON *answer = NULL;
    if (ok && !(answer = queued_json(len, duration_ms, truncated, false))) {
        ok = fail(&o, "out_of_memory", "the gadget couldn't allocate the answer: nothing was played");
    }
    if (ok) {
        ok = queue_clip_by(job, &pcm, frames, &o, true, false);
    }
    free(pcm);
    cJSON *result;
    if (ok) {
        SCDIAG("sound_queued", "id=%u bytes=%u duration_ms=%d truncated=%d download_ms=%d ask_age_ms=%lld waiting=%d",
               (unsigned)job->diag_id, (unsigned)len, duration_ms,
               (int)truncated, download_ms,
               (long long)((esp_timer_get_time() - job->asked_us) / 1000),
               queue_waiting());
        result = answer;
    } else {
        SCDIAG("sound_not_played", "id=%u code=%s bytes=%u download_ms=%d ask_age_ms=%lld waiting=%d",
               (unsigned)job->diag_id, o.code ? o.code : "?", (unsigned)len,
               download_ms,
               (long long)((esp_timer_get_time() - job->asked_us) / 1000),
               queue_waiting());
        cJSON_Delete(answer);
        result = failure_json(&o);
    }
    /* Free before the answer: Muse may ask again as soon as it has it. */
    avatar_back(aside);
    worker_finishing();
    noise_ctrl_send_command_result(job->generation, job->request_id, result);
    free(job->text);
    free(job);
}

#if CONFIG_MUSE_MEDIA_STREAM_FILE
/* ---- media.stream_file: a growing MP3, played before synthesis ends ---- */
#define STREAM_MAX_BYTES (8 * 1024 * 1024)
#define STREAM_OVERALL_US (10 * 60 * 1000000LL)
#define STREAM_NO_GROWTH_US (90 * 1000000LL)   /* covers VM retry backoff on an overloaded piece */
/* First-speech latency versus underruns: the first segment is 1 s, the
 * second is also 1 s, and later segments are 2 s. A 0.25 s first
 * segment underran for 850 ms when segment 2's fetch/decode arrived
 * late, and a 1 s first segment still underran by 278-690 ms while
 * segment 2 waited to accumulate a full 2 s before it could queue.
 * Queueing segment 2 after 1 s decoded, and flushing a partial segment
 * when less than 1.5 s is buffered ahead of the speaker, keeps the
 * first-speech latency and removes that artificial boundary wait.
 * Burst arrival does not prove sustained delivery, so later segments
 * stay deep. Segments queue into the voice task's next slot while the
 * current one plays, and whole sentence jobs queue behind the running
 * stream, so the first sentence can speak while later sentences are
 * still synthesizing. */
#define STREAM_SEGMENT_FRAMES (2 * SOUND_RATE)
#define STREAM_FIRST_FAST_FRAMES (SOUND_RATE)           /* 1 s */
#define STREAM_FIRST_SLOW_FRAMES (SOUND_RATE)           /* 1 s */
#define STREAM_SECOND_FRAMES (SOUND_RATE)               /* 1 s: queue sooner */
#define STREAM_LATER_FRAMES (2 * SOUND_RATE)            /* 2 s */
#define STREAM_PARTIAL_MIN_FRAMES (SOUND_RATE / 2)      /* 0.5 s: fewer tiny partials */
#define STREAM_LOW_BUFFER_FRAMES (SOUND_RATE * 3 / 2)   /* 1.5 s ahead: queue earlier */
/* muse_mp3_stream_feed() decodes whole MP3 frames, so it may return up to one
 * frame more than asked for (max_frames is a target, not a cap). The pending
 * buffer must hold that overshoot: sizing it at exactly one segment overflowed
 * PSRAM heap at every segment boundary and queued more frames than the
 * allocation held, so playback read into adjacent heap and whole lines were
 * skipped or garbled. Excess frames are carried into the next segment. */
#define STREAM_PENDING_CAP (STREAM_SEGMENT_FRAMES + 8192)
#define STREAM_POLL_MS 25
#define STREAM_FIRST_POLL_MS 5
#define STREAM_SIDE_POLL_US (1000 * 1000LL)
#define STREAM_SIDE_FIRST_POLL_US (250 * 1000LL)
#define STREAM_TEXT_MAX 8192
#define STREAM_QUEUED_MAX 4

typedef struct {
    job_t *job;
    outcome_t *o;
    bool result_sent;
    size_t offset;          /* MP3 bytes fetched */
    size_t decoded_frames;  /* PCM frames decoded so far */
    size_t base_frames;     /* frames of segments fully played */
    size_t current_frames;  /* segment playing now */
    size_t queued_frames[STREAM_QUEUED_MAX];   /* segments in the next slot / not yet started */
    uint32_t queued_seq[STREAM_QUEUED_MAX];
    int queued_head, queued_count;
    uint32_t next_seq;      /* stream segment sequence, for loss logging */
    uint32_t current_seq;
    int skipped;            /* segments started with no queue record / records lost */
    int16_t *pending;       /* accumulating segment, STREAM_PENDING_CAP */
    size_t pending_frames;
    size_t estimate_frames; /* total duration estimate for reveal progress */
    uint32_t segment_seen;  /* muse_voice_clip_segment() last synced */
    bool started;           /* first segment queued */
    bool text_stored;
    bool finishing;         /* final bytes fed: silence after is the end, not underrun */
    int64_t underrun_since;
    int underruns;
    int64_t first_byte_us;
    int64_t first_queued_us;
    int64_t audible_us;
    int last_fetch_ms, max_fetch_ms, last_sidecar_ms, max_sidecar_ms;
    int partial_flushes;
    int kbps;
    bool truncated;
    muse_scdiag_agg_t chunk_agg;   /* fetched chunks, 1 summary line/s */
} stream_t;

static size_t stream_segment_target(stream_t *st)
{
    if (st->next_seq == 0) return STREAM_FIRST_FAST_FRAMES;
    if (st->next_seq == 1) return STREAM_SECOND_FRAMES;
    return STREAM_LATER_FRAMES;
}

static void stream_sync_segments(stream_t *st)
{
    uint32_t segment = muse_voice_clip_segment();
    while (segment > st->segment_seen) {
        st->segment_seen++;
        if (st->current_frames) {
            SCDIAG("stream_seg_end", "id=%u seq=%u frames=%u base_frames=%u queued_segs=%d waiting_jobs=%d",
                   (unsigned)st->job->diag_id, (unsigned)st->current_seq,
                   (unsigned)st->current_frames, (unsigned)st->base_frames,
                   st->queued_count, queue_waiting());
            st->base_frames += st->current_frames;
        }
        st->current_frames = 0;
        st->current_seq = 0;
        if (st->queued_count) {
            st->current_frames = st->queued_frames[st->queued_head];
            st->current_seq = st->queued_seq[st->queued_head];
            st->queued_head = (st->queued_head + 1) % STREAM_QUEUED_MAX;
            st->queued_count--;
            if (!st->audible_us) {
                st->audible_us = esp_timer_get_time();
                SCDIAG("stream_audible_poll", "id=%u after_ask_ms=%lld after_first_byte_ms=%lld text_bytes=%u waiting_jobs=%d",
                       (unsigned)st->job->diag_id,
                       (long long)((st->audible_us - st->job->asked_us) / 1000),
                       (long long)(st->first_byte_us ? (st->audible_us - st->first_byte_us) / 1000 : -1),
                       (unsigned)(st->job->text ? strlen(st->job->text) : 0),
                       queue_waiting());
            }
            SCDIAG("stream_seg_start", "id=%u seq=%u frames=%u queued_segs=%d waiting_jobs=%d",
                   (unsigned)st->job->diag_id, (unsigned)st->current_seq,
                   (unsigned)st->current_frames, st->queued_count,
                   queue_waiting());
        } else {
            st->skipped++;
            SCDIAG("stream_seg_no_record", "id=%u skipped=%d queued_segs=%d",
                   (unsigned)st->job->diag_id, st->skipped, st->queued_count);
        }
    }
}

/* Decoded audio still ahead of the speaker: the unplayed part of the
 * current segment plus every queued segment. Pending frames are not
 * counted until they queue, which is the point of the partial flush. */
static size_t stream_buffered_ahead_frames(stream_t *st)
{
    stream_sync_segments(st);
    float clip = muse_voice_clip_progress();
    size_t played_current = clip > 0.0f ? (size_t)(clip * (float)st->current_frames) : 0;
    if (played_current > st->current_frames) played_current = st->current_frames;
    size_t ahead = st->current_frames - played_current;
    for (int i = 0; i < st->queued_count; i++) {
        ahead += st->queued_frames[(st->queued_head + i) % STREAM_QUEUED_MAX];
    }
    return ahead;
}

static void stream_check_underrun(stream_t *st)
{
    if (!st->started || st->finishing) return;
    if (!muse_voice_clip_pending()) {
        if (!st->underrun_since) {
            st->underrun_since = esp_timer_get_time();
            st->underruns++;
            SCDIAG("stream_underrun_start", "id=%u n=%d ahead_ms=%u pending_frames=%u queued_segs=%d decoded_frames=%u offset=%u current_frames=%u last_fetch_ms=%d max_fetch_ms=%d last_sidecar_ms=%d max_sidecar_ms=%d partial_flushes=%d waiting_jobs=%d",
                   (unsigned)st->job->diag_id, st->underruns,
                   (unsigned)(stream_buffered_ahead_frames(st) * 1000 / SOUND_RATE),
                   (unsigned)st->pending_frames, st->queued_count,
                   (unsigned)st->decoded_frames, (unsigned)st->offset,
                   (unsigned)st->current_frames,
                   st->last_fetch_ms, st->max_fetch_ms,
                   st->last_sidecar_ms, st->max_sidecar_ms, st->partial_flushes,
                   queue_waiting());
        }
    } else if (st->underrun_since) {
        SCDIAG("stream_underrun_end", "id=%u gap_ms=%lld decoded_frames=%u queued_segs=%d waiting_jobs=%d",
               (unsigned)st->job->diag_id,
               (long long)((esp_timer_get_time() - st->underrun_since) / 1000),
               (unsigned)st->decoded_frames, st->queued_count, queue_waiting());
        st->underrun_since = 0;
    }
}

static void stream_progress(stream_t *st, bool complete)
{
    stream_sync_segments(st);
    float progress;
    if (complete) {
        progress = 1.0f;
    } else {
        float clip = muse_voice_clip_progress();
        size_t played = st->base_frames + (clip > 0.0f ? (size_t)(clip * (float)st->current_frames) : 0);
        size_t total = st->estimate_frames;
        if (total < st->decoded_frames) total = st->decoded_frames;
        progress = total ? (float)played / (float)total : 0.0f;
        if (progress > 0.99f) progress = 0.99f;
        if (progress < 0.0f) progress = 0.0f;
    }
    muse_voice_set_stream_progress(progress);
}

static bool stream_send_queued(stream_t *st)
{
    if (st->result_sent) return true;
    int duration_ms = (int)(st->estimate_frames * 1000 / SOUND_RATE);
    cJSON *answer = queued_json(st->offset, duration_ms, st->truncated, true);
    if (!answer) return fail(st->o, "out_of_memory", "the gadget couldn't allocate the answer");
    noise_ctrl_send_command_result(st->job->generation, st->job->request_id, answer);
    st->result_sent = true;
    return true;
}

/* Queues a full segment into the voice task's next slot, waiting only while
 * that slot is taken (one segment playing, one waiting, this one in hand:
 * about 4 s buffered ahead of the speaker). Backpressure, never loss: a busy
 * refusal (next slot taken by a race) retries instead of dropping the segment,
 * bounded by the stream deadline and the usual session/drop checks. Ownership
 * passes to the voice task only on QUEUED (queue_clip_by nulls pcm then). */
static bool stream_queue_segment(stream_t *st, int16_t *pcm, size_t frames)
{
    job_t *job = st->job;
    uint32_t seq = ++st->next_seq;
    int64_t wait_since_us = 0;
    /* Busy retries run every 10 ms. Coalesce their log line: the
     * first at once, then at most one a second, with the retry
     * count and the busy span so far. */
    unsigned busy_retries = 0;
    int64_t busy_since_us = 0, busy_logged_us = 0;
    for (;;) {
        while (muse_voice_clip_queued()) {
            if (!wait_since_us) wait_since_us = esp_timer_get_time();
            stream_progress(st, false);
            stream_check_underrun(st);
            if (!session_current(job)) {
                free(pcm);
                return fail(st->o, "session_changed", MSG_STALE);
            }
            if (muse_voice_clip_drops() != job->drops) {
                free(pcm);
                return fail(st->o, "interrupted", "a talk press, a call or a mute stopped the stream");
            }
            if (esp_timer_get_time() >= job->asked_us + STREAM_OVERALL_US) {
                free(pcm);
                return fail(st->o, "timed_out", "the stream took too long");
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (wait_since_us) {
            SCDIAG("stream_seg_wait", "id=%u seq=%u wait_ms=%lld frames=%u waiting_jobs=%d",
                   (unsigned)job->diag_id, (unsigned)seq,
                   (long long)((esp_timer_get_time() - wait_since_us) / 1000),
                   (unsigned)frames, queue_waiting());
            wait_since_us = 0;
        }
        if (queue_clip_by(job, &pcm, frames, st->o, false, true)) break;
        if (!pcm || !st->o->code || strcmp(st->o->code, "busy")) {
            free(pcm);
            SCDIAG("stream_seg_not_queued", "id=%u seq=%u code=%s frames=%u waiting_jobs=%d",
                   (unsigned)job->diag_id, (unsigned)seq,
                   st->o->code ? st->o->code : "?", (unsigned)frames,
                   queue_waiting());
            return false;
        }
        st->o->code = NULL;   /* busy: the segment is still ours, wait and retry */
        {
            int64_t busy_now_us = esp_timer_get_time();
            if (!busy_since_us) busy_since_us = busy_now_us;
            busy_retries++;
            if (!busy_logged_us || busy_now_us - busy_logged_us >= 1000000) {
                busy_logged_us = busy_now_us;
                SCDIAG("stream_seg_busy", "id=%u seq=%u retries=%u busy_ms=%lld frames=%u waiting_jobs=%d",
                       (unsigned)job->diag_id, (unsigned)seq, busy_retries,
                       (long long)((busy_now_us - busy_since_us) / 1000),
                       (unsigned)frames, queue_waiting());
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (st->queued_count < STREAM_QUEUED_MAX) {
        int at = (st->queued_head + st->queued_count) % STREAM_QUEUED_MAX;
        st->queued_frames[at] = frames;
        st->queued_seq[at] = seq;
        st->queued_count++;
    } else {
        st->skipped++;
        SCDIAG("stream_seg_no_record", "id=%u seq=%u skipped=%d queued_segs=%d",
               (unsigned)job->diag_id, (unsigned)seq, st->skipped,
               st->queued_count);
    }
    SCDIAG("stream_seg_queued", "id=%u seq=%u frames=%u queued_segs=%d ahead_ms=%u pending_frames=%u decoded_frames=%u ask_age_ms=%lld waiting_jobs=%d",
           (unsigned)job->diag_id, (unsigned)seq, (unsigned)frames,
           st->queued_count,
           (unsigned)(stream_buffered_ahead_frames(st) * 1000 / SOUND_RATE),
           (unsigned)st->pending_frames, (unsigned)st->decoded_frames,
           (long long)((esp_timer_get_time() - job->asked_us) / 1000),
           queue_waiting());
    if (!st->started) {
        st->first_queued_us = esp_timer_get_time();
        SCDIAG("stream_first_queued", "id=%u after_ask_ms=%lld frames=%u text_bytes=%u waiting_jobs=%d",
               (unsigned)job->diag_id,
               (long long)((st->first_queued_us - job->asked_us) / 1000),
               (unsigned)frames,
               (unsigned)(job->text ? strlen(job->text) : 0), queue_waiting());
    }
    if (!st->started && job->append && job->text && !st->text_stored) {
        /* Append only once this sentence is queued behind the previous one:
         * storing earlier would stretch the previous segment's reveal over
         * text it is not speaking yet. Same turn appends in muse_review. */
        muse_review_store(job->turn, job->text);
        st->text_stored = true;
        SCDIAG("stream_text_stored", "id=%u phase=first_segment append=1 turn=%u text_bytes=%u ask_age_ms=%lld waiting_jobs=%d",
               (unsigned)job->diag_id, (unsigned)job->turn,
               (unsigned)strlen(job->text),
               (long long)((esp_timer_get_time() - job->asked_us) / 1000),
               queue_waiting());
    }
    st->started = true;
    stream_progress(st, false);   /* 0 until audible: no auto-nav yet */
    stream_check_underrun(st);
    return stream_send_queued(st);
}

static bool stream_flush_pending(stream_t *st, bool final)
{
    if (!st->pending_frames) return true;
    size_t target = stream_segment_target(st);
    if (!final && st->pending_frames < target) {
        /* Adaptive boundary: decoded audio sitting in pending does the
         * speaker no good. If less than 1.5 s is buffered ahead and at
         * least 0.5 s is decoded, queue that partial segment now rather
         * than waiting for a full segment while the speaker runs dry. */
        if (!st->started || st->pending_frames < STREAM_PARTIAL_MIN_FRAMES ||
            muse_voice_clip_queued() ||
            stream_buffered_ahead_frames(st) >= STREAM_LOW_BUFFER_FRAMES) {
            return true;
        }
        st->partial_flushes++;
        SCDIAG("stream_partial_flush", "id=%u pending_frames=%u ahead_ms=%u queued_segs=%d waiting_jobs=%d",
               (unsigned)st->job->diag_id, (unsigned)st->pending_frames,
               (unsigned)(stream_buffered_ahead_frames(st) * 1000 / SOUND_RATE),
               st->queued_count, queue_waiting());
    }
    /* Queue exactly one segment; decoder overshoot past it is the next
     * segment's start, carried over, never dropped and never played from
     * beyond the allocation. */
    int16_t *pcm = st->pending;
    size_t frames = st->pending_frames > target ? target : st->pending_frames;
    if (final && st->pending_frames > STREAM_SEGMENT_FRAMES) frames = STREAM_SEGMENT_FRAMES;
    size_t excess = st->pending_frames - frames;
    st->pending = heap_caps_malloc(STREAM_PENDING_CAP * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!st->pending && excess) {
        free(pcm);
        st->pending_frames = 0;
        return fail(st->o, "out_of_memory", "the gadget couldn't allocate the stream");
    }
    if (excess) memcpy(st->pending, pcm + frames, excess * sizeof(int16_t));
    st->pending_frames = excess;
    return stream_queue_segment(st, pcm, frames);
}

static bool stream_feed(stream_t *st, muse_mp3_stream_t *dec, const uint8_t *data, size_t len, bool final)
{
    size_t at = 0;
    for (;;) {
        int16_t *pcm = NULL;
        size_t consumed = 0;
        bool truncated = false;
        size_t target = stream_segment_target(st);
        size_t want = target > st->pending_frames ? target - st->pending_frames : 1;
        size_t frames = muse_mp3_stream_feed(dec, data ? data + at : NULL, len - at, final, want,
                                             &pcm, &consumed, &truncated, &st->kbps);
        at += consumed;
        if (truncated) st->truncated = true;
        if (frames) {
            if (!st->pending) { free(pcm); return fail(st->o, "out_of_memory", "the gadget couldn't allocate the stream"); }
            if (frames > STREAM_PENDING_CAP - st->pending_frames) {
                /* Decoder overshoot beyond one frame: refuse rather than
                 * overflow the pending buffer into adjacent heap. */
                ESP_LOGE(TAG, "media.stream_file decoder returned %u frames with %u pending (cap %u)",
                         (unsigned)frames, (unsigned)st->pending_frames,
                         (unsigned)STREAM_PENDING_CAP);
                free(pcm);
                return fail(st->o, "stream_error", "the stream decoder overran its segment");
            }
            memcpy(st->pending + st->pending_frames, pcm, frames * sizeof(int16_t));
            free(pcm);
            st->pending_frames += frames;
            st->decoded_frames += frames;
            if (!stream_flush_pending(st, false)) return false;
            continue;   /* drain more from the same bytes / final tail */
        }
        if (at >= len && !final) return true;
        if (final) return true;   /* decoder drained */
        if (!consumed) {
            /* The decoder took nothing and produced nothing, but bytes of
             * this chunk remain: returning would drop them silently (the
             * Range offset has already advanced past them), skipping spoken
             * words. Fail loudly instead; the segment log shows where. */
            ESP_LOGE(TAG, "media.stream_file decoder wedged: %u of %u chunk bytes unconsumed at offset %u",
                     (unsigned)(len - at), (unsigned)len, (unsigned)st->offset);
            return fail(st->o, "stream_error", "the stream decoder stopped taking bytes");
        }
    }
}

/* Sidecar state: 1 done, 0 streaming/unknown, -1 error. */
static int stream_sidecar(job_t *job, const char *url, uint32_t *final_size, bool *seen)
{
    char buf[1024];
    reply_t r;
    get_range(job, url, 0, (uint8_t *)buf, sizeof(buf) - 1, esp_timer_get_time() + 10 * 1000000LL, &r);
    if (!r.complete || (r.status != 200 && r.status != 206) || !r.len || r.len >= sizeof(buf)) return 0;
    buf[r.len] = '\0';
    cJSON *json = cJSON_Parse(buf);
    if (!json) return 0;
    *seen = true;
    const char *state = cJSON_GetStringValue(cJSON_GetObjectItem(json, "state"));
    cJSON *size = cJSON_GetObjectItem(json, "final_size");
    if (cJSON_IsNumber(size) && size->valuedouble > 0) *final_size = (uint32_t)size->valuedouble;
    int out = 0;
    if (state && !strcmp(state, "done")) out = 1;
    if (state && !strcmp(state, "error")) {
        out = -1;
        /* The partial prefix size: the gadget plays what was made. */
        cJSON *bytes = cJSON_GetObjectItem(json, "bytes");
        if (cJSON_IsNumber(bytes) && bytes->valuedouble > 0)
            *final_size = (uint32_t)bytes->valuedouble;
    }
    cJSON_Delete(json);
    return out;
}

static void run_stream(job_t *job)
{
    outcome_t o = { 0 };
    stream_t st = { .job = job, .o = &o };
    if (job->text) {
        st.estimate_frames = strlen(job->text) * SOUND_RATE / 14;   /* speech pace until audio says otherwise */
        if (!job->append) {
            muse_review_store(job->turn, job->text);
            st.text_stored = true;
            SCDIAG("stream_text_stored", "id=%u phase=start append=0 turn=%u text_bytes=%u ask_age_ms=%lld waiting_jobs=%d",
                   (unsigned)job->diag_id, (unsigned)job->turn,
                   (unsigned)strlen(job->text),
                   (long long)((esp_timer_get_time() - job->asked_us) / 1000),
                   queue_waiting());
        }
    }
    SCDIAG("stream_start", "id=%u append=%d turn=%u text_bytes=%u kind=%s ask_age_ms=%lld queue_wait_ms=%lld waiting_jobs=%d",
           (unsigned)job->diag_id, (int)job->append, (unsigned)job->turn,
           (unsigned)(job->text ? strlen(job->text) : 0), job->kind,
           (long long)((esp_timer_get_time() - job->asked_us) / 1000),
           (long long)(job->queued_us ? (esp_timer_get_time() - job->queued_us) / 1000 : -1),
           queue_waiting());
    /* No progress/session yet: text is stored blank under Latest Reply's
     * audio grace, and auto-nav waits for audible playback, not this command
     * landing or the 2 s prebuffer filling. */
    st.segment_seen = muse_voice_clip_segment();
    char *url = vm_file_request_path(job->path);
    char side_path[SOUND_PATH_MAX + 8];
    snprintf(side_path, sizeof(side_path), "%s.json", job->path);
    char *side_url = vm_file_request_path(side_path);
    size_t chunk_cap = noise_ctrl_req_max_body();
    if (chunk_cap > 32768) chunk_cap = 32768;   /* larger Range when behind the writer */
    uint8_t *chunk = heap_caps_malloc(chunk_cap, MALLOC_CAP_SPIRAM);
    muse_mp3_stream_t *dec = muse_mp3_stream_create();
    st.pending = heap_caps_malloc(STREAM_PENDING_CAP * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    bool ok = url && side_url && chunk && dec && st.pending;
    if (!ok) fail(&o, "out_of_memory", "the gadget couldn't allocate the stream");

    int64_t deadline = job->asked_us + STREAM_OVERALL_US;
    int64_t last_growth = esp_timer_get_time();
    int64_t last_side = esp_timer_get_time();   /* MP3 first: sidecar must not delay first byte */
    uint32_t final_size = 0, current_total = 0;
    bool side_seen = false, side_done = false, side_error = false, final = false;
    while (ok && !final) {
        if (st.started) {
            stream_progress(&st, false);
            stream_check_underrun(&st);
            /* No new bytes may be coming this pass: a decoded partial
             * segment still queues if the speaker buffer is running low. */
            ok = stream_flush_pending(&st, false);
            if (!ok) break;
        }
        if (!session_current(job)) { ok = fail(&o, "session_changed", MSG_STALE); break; }
        if (muse_voice_clip_drops() != job->drops) {
            ok = fail(&o, "interrupted", "a talk press, a call or a mute stopped the stream");
            break;
        }
        int64_t now = esp_timer_get_time();
        if (now >= deadline) { ok = fail(&o, "timed_out", "the stream took too long"); break; }
        if (now - last_side >= (st.started ? STREAM_SIDE_POLL_US : STREAM_SIDE_FIRST_POLL_US)) {
            last_side = now;
            int64_t side_since_us = esp_timer_get_time();
            int side = stream_sidecar(job, side_url, &final_size, &side_seen);
            st.last_sidecar_ms = (int)((esp_timer_get_time() - side_since_us) / 1000);
            if (st.last_sidecar_ms > st.max_sidecar_ms) st.max_sidecar_ms = st.last_sidecar_ms;
            if (st.last_sidecar_ms > 250) {
                SCDIAG("stream_slow_sidecar", "id=%u sidecar_ms=%d ahead_ms=%u pending_frames=%u waiting_jobs=%d",
                       (unsigned)job->diag_id, st.last_sidecar_ms,
                       (unsigned)(stream_buffered_ahead_frames(&st) * 1000 / SOUND_RATE),
                       (unsigned)st.pending_frames, queue_waiting());
            }
            if (side < 0 && !side_error) {
                /* Synthesis failed part-way (voice service overloaded is
                 * the seen case). Aborting here cut speech after the
                 * first phrase and jumped Latest Reply to the end: play
                 * the partial MP3 that exists, marked truncated, and let
                 * progress drain with the speaker. */
                side_error = true;
                st.truncated = true;
                ESP_LOGW(TAG, "media.stream_file synthesis failed on the VM: playing %u partial bytes",
                         (unsigned)final_size);
            }
            if (side != 0) side_done = true;
        }
        if (side_done && st.offset >= final_size) { final = true; break; }
        if (st.offset >= STREAM_MAX_BYTES) { st.truncated = true; final = true; break; }
        size_t want = chunk_cap;
        if (want > STREAM_MAX_BYTES - st.offset) want = STREAM_MAX_BYTES - st.offset;
        reply_t r;
        int64_t fetch_since_us = esp_timer_get_time();
        get_range(job, url, st.offset, chunk, want, now + 10 * 1000000LL, &r);
        st.last_fetch_ms = (int)((esp_timer_get_time() - fetch_since_us) / 1000);
        if (st.last_fetch_ms > st.max_fetch_ms) st.max_fetch_ms = st.last_fetch_ms;
        if (st.started && st.last_fetch_ms > 250) {
            SCDIAG("stream_slow_fetch", "id=%u fetch_ms=%d offset=%u ahead_ms=%u pending_frames=%u waiting_jobs=%d",
                   (unsigned)job->diag_id, st.last_fetch_ms, (unsigned)st.offset,
                   (unsigned)(stream_buffered_ahead_frames(&st) * 1000 / SOUND_RATE),
                   (unsigned)st.pending_frames, queue_waiting());
        }
        if (!session_current(job)) { ok = fail(&o, "session_changed", MSG_STALE); break; }
        if (r.timed_out || r.not_sent) {
            vTaskDelay(pdMS_TO_TICKS(st.first_byte_us ? STREAM_POLL_MS : STREAM_FIRST_POLL_MS));
            continue;
        }
        if (r.status == 404 || r.status == 416) {
            /* Not created yet, or caught up with the writer: poll again. */
            if (side_error && (!final_size || st.offset >= final_size)) final = true;
            else if (!side_seen && st.offset && now - last_growth > 5 * 1000000LL) final = true;
            else if (now - last_growth > STREAM_NO_GROWTH_US)
                ok = fail(&o, "timed_out", "the MP3 stopped growing and never finished");
            else vTaskDelay(pdMS_TO_TICKS(st.first_byte_us ? STREAM_POLL_MS : STREAM_FIRST_POLL_MS));
            continue;
        }
        if (!r.complete || r.too_large || (r.status != 206 && !(r.status == 200 && st.offset == 0))) {
            ok = fail(&o, "download_failed", "the VM answered HTTP %d for the stream", r.status);
            break;
        }
        if (r.status == 206 && r.sized) {
            current_total = r.total;
            if (!r.start_ok || r.start != st.offset) {
                ok = fail(&o, "download_failed", MSG_OTHER_PART);
                break;
            }
        }
        if (!r.len) {
            if (side_done) final = true;
            else vTaskDelay(pdMS_TO_TICKS(st.first_byte_us ? STREAM_POLL_MS : STREAM_FIRST_POLL_MS));
            continue;
        }
        if (!st.first_byte_us) {
            st.first_byte_us = esp_timer_get_time();
            SCDIAG("stream_first_byte", "id=%u after_ask_ms=%lld bytes=%u text_bytes=%u waiting_jobs=%d",
                   (unsigned)job->diag_id,
                   (long long)((st.first_byte_us - job->asked_us) / 1000),
                   (unsigned)r.len,
                   (unsigned)(job->text ? strlen(job->text) : 0),
                   queue_waiting());
        }
        /* queue unit here: waiting jobs, sampled, not per chunk. */
        int64_t chunk_now_ms = esp_timer_get_time() / 1000;
        muse_scdiag_agg_add(&st.chunk_agg, "stream_chunk_agg",
                            chunk_now_ms, (uint32_t)r.len, 0,
                            muse_scdiag_agg_wants_qdepth(&st.chunk_agg, chunk_now_ms)
                                ? queue_waiting() : -1);
        st.offset += r.len;
        last_growth = esp_timer_get_time();
        if (st.kbps > 0 && final_size) {
            size_t by_bytes = (size_t)((uint64_t)final_size * 8 * SOUND_RATE / ((uint64_t)st.kbps * 1000));
            if (by_bytes > st.estimate_frames) st.estimate_frames = by_bytes;
        }
        {
            size_t decoded_before = st.decoded_frames;
            ok = stream_feed(&st, dec, chunk, r.len, false);
            muse_scdiag_agg_frames(&st.chunk_agg, "stream_chunk_agg",
                                   chunk_now_ms,
                                   (uint32_t)(st.decoded_frames - decoded_before),
                                   muse_scdiag_agg_wants_qdepth(&st.chunk_agg, chunk_now_ms)
                                       ? queue_waiting() : -1);
        }
        if (ok && st.kbps > 0 && final_size) {
            size_t by_bytes = (size_t)((uint64_t)final_size * 8 * SOUND_RATE / ((uint64_t)st.kbps * 1000));
            if (by_bytes > st.estimate_frames) st.estimate_frames = by_bytes;
        }
        if (ok && st.started) { stream_progress(&st, false); stream_check_underrun(&st); }
        if (ok && side_done && st.offset >= final_size) final = true;
        if (ok && r.len < want && !(current_total > st.offset))
            vTaskDelay(pdMS_TO_TICKS(STREAM_POLL_MS));   /* caught up: don't spin Range requests */
    }
    if (ok && final) {
        st.finishing = true;
        ok = stream_feed(&st, dec, NULL, 0, true);
        while (ok && st.pending_frames)   /* short reply / tail, excess included */
            ok = stream_flush_pending(&st, true);
    }
    if (ok && !st.decoded_frames)
        ok = fail(&o, "not_mp3", "the stream produced no MP3 audio");
    bool chained = ok && queue_has_stream();
    if (ok && !chained) {
        /* Wait out the last segment, following progress to the end. With a
         * sentence queued behind us, return at once instead: the worker then
         * prefetches/decodes it and queues it into the voice next slot while
         * this segment still plays, so sentence boundaries have no gap. */
        while (muse_voice_clip_pending()) {
            stream_progress(&st, false);
            if (muse_voice_clip_drops() != job->drops || !session_current(job)) break;
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        /* A truncated stream must not report progress 1: Latest Reply
         * would jump to the end of text that was never spoken. It keeps
         * the played fraction and reveals the rest at reading pace. */
        stream_progress(&st, !side_error);
        vTaskDelay(pdMS_TO_TICKS(300));   /* Latest Reply completes its reveal */
    }
    muse_scdiag_agg_flush(&st.chunk_agg, "stream_chunk_agg", "stream_end");
    if (ok) {
        SCDIAG("stream_end", "id=%u kind=%s truncated=%d underruns=%d bytes=%u frames=%u segments=%u skipped=%d partial_flushes=%d max_fetch_ms=%d max_sidecar_ms=%d text_bytes=%u waiting_jobs=%d",
               (unsigned)job->diag_id, job->kind, (int)st.truncated,
               st.underruns, (unsigned)st.offset,
               (unsigned)st.decoded_frames, (unsigned)st.next_seq,
               st.skipped, st.partial_flushes, st.max_fetch_ms,
               st.max_sidecar_ms,
               (unsigned)(job->text ? strlen(job->text) : 0), queue_waiting());
        SCDIAG("stream_timing", "id=%u total_ms=%lld first_byte_ms=%lld first_queued_ms=%lld audible_ms=%lld",
               (unsigned)job->diag_id,
               (long long)((esp_timer_get_time() - job->asked_us) / 1000),
               (long long)(st.first_byte_us ? (st.first_byte_us - job->asked_us) / 1000 : -1),
               (long long)(st.first_queued_us ? (st.first_queued_us - job->asked_us) / 1000 : -1),
               (long long)(st.audible_us ? (st.audible_us - job->asked_us) / 1000 : -1));
    } else {
        SCDIAG("stream_not_played", "id=%u code=%s bytes=%u frames=%u total_ms=%lld first_byte_ms=%lld waiting_jobs=%d",
               (unsigned)job->diag_id, o.code ? o.code : "?",
               (unsigned)st.offset, (unsigned)st.decoded_frames,
               (long long)((esp_timer_get_time() - job->asked_us) / 1000),
               (long long)(st.first_byte_us ? (st.first_byte_us - job->asked_us) / 1000 : -1),
               queue_waiting());
    }
    if (!chained && !queue_has_stream()) muse_voice_set_stream_progress(-1.0f);
    free(st.pending);
    muse_mp3_stream_destroy(dec);
    free(chunk);
    free(url);
    free(side_url);
    if (!st.result_sent) {
        worker_finishing();
        noise_ctrl_send_command_result(job->generation, job->request_id,
                                       ok ? queued_json(st.offset, (int)(st.decoded_frames * 1000 / SOUND_RATE),
                                                        st.truncated, true)
                                          : failure_json(&o));
    }
    free(job->text);
    free(job);
}
#endif /* CONFIG_MUSE_MEDIA_STREAM_FILE */

/* One task for every sound, never deleted: deleting a task made with caps can need internal RAM, and abort
 * without it. */
static void worker(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        for (;;) {
            queue_lock();
            job_t *job = s_queue_head;
            if (job) {
                s_queue_head = job->next;
                if (!s_queue_head) s_queue_tail = NULL;
                s_queue_count--;
                job->next = NULL;
                s_worker_active = true;
            } else {
                s_worker_active = false;
                atomic_store(&s_busy, false);
            }
            queue_unlock();
            if (!job) break;
            {
                uint32_t diag_id = job->diag_id;
                bool diag_stream = job->stream;
                int64_t diag_asked_us = job->asked_us;
                int64_t diag_queued_us = job->queued_us;
                int64_t diag_start_us = esp_timer_get_time();
                SCDIAG("media_job_start", "id=%u stream=%d append=%d text_bytes=%u queue_wait_ms=%lld ask_age_ms=%lld waiting=%d",
                       (unsigned)diag_id, (int)diag_stream, (int)job->append,
                       (unsigned)(job->text ? strlen(job->text) : 0),
                       (long long)(diag_queued_us ? (diag_start_us - diag_queued_us) / 1000 : -1),
                       (long long)((diag_start_us - diag_asked_us) / 1000),
                       queue_waiting());
#if CONFIG_MUSE_MEDIA_STREAM_FILE
                if (job->stream) run_stream(job);
                else
#endif
                run(job);
                SCDIAG("media_job_end", "id=%u stream=%d run_ms=%lld total_ms=%lld waiting=%d",
                       (unsigned)diag_id, (int)diag_stream,
                       (long long)((esp_timer_get_time() - diag_start_us) / 1000),
                       (long long)((esp_timer_get_time() - diag_asked_us) / 1000),
                       queue_waiting());
            }
        }
    }
}

static cJSON *start_command(cJSON *params, const char *request_id,
                            noise_ctrl_session_generation_t session_generation,
                            bool stream, const char *text, const char *kind, bool append)
{
    const char *path = cJSON_GetStringValue(cJSON_GetObjectItem(params, "path"));
    const char *problem = path_problem(path);
    if (problem) {
        return error_result("bad_params", "%s", problem);
    }
    if (!muse_voice_clip_supported()) {
        return error_result("unsupported", MSG_UNSUPPORTED);
    }
    /* media.stream_file is a spoken reply: quiet hours / Voice replies off
     * still accept it and play silence at pace so Latest Reply text reveals.
     * Generic sound.play is refused while quiet speech is muted. */
    if (stream ? muse_voice_stream_muted() : muse_voice_clip_muted()) {
        return error_result("muted", MSG_MUTED);
    }
    uint32_t session = noise_ctrl_session_live();
    if (!session) {
        return error_result("session_changed", MSG_STALE);
    }
    if (!s_queue_lock) s_queue_lock = xSemaphoreCreateMutex();
    if (!s_queue_lock) {
        return error_result("out_of_memory", "the gadget couldn't start the download");
    }
    /* Sentence segments queue: media.stream_file accepts up to
     * STREAM_QUEUE_MAX waiting jobs behind the running stream, so Muse can
     * start sentence one speaking and queue the rest while they synthesize.
     * sound.play keeps the old single-job gate. A reservation holds the slot
     * while the job allocates, so racing commands cannot overfill the queue. */
    queue_lock();
    bool active = s_worker_active || s_queue_count || s_reserved;
    bool full = s_queue_count + s_reserved >= STREAM_QUEUE_MAX + (s_worker_active ? 0 : 1);
    if ((!stream && active) || (stream && full)) {
        int waiting = s_queue_count, reserved = s_reserved;
        queue_unlock();
        SCDIAG("media_job_refused", "stream=%d reason=busy waiting=%d reserved=%d active=%d text_bytes=%u append=%d",
               (int)stream, waiting, reserved, (int)active,
               (unsigned)(text ? strlen(text) : 0), (int)append);
        return error_result("busy", stream ? "too many spoken segments are queued: try again in a moment"
                                           : "a sound is still downloading: try again in a moment");
    }
    s_reserved++;
    atomic_store(&s_busy, true);
    queue_unlock();
    if (!stream && muse_voice_clip_pending()) {
        queue_lock(); s_reserved--; if (!s_worker_active && !s_queue_count && !s_reserved) atomic_store(&s_busy, false); queue_unlock();
        return error_result("busy", MSG_BUSY);
    }
    /* Its stack in PSRAM: the task writes no flash, and internal RAM is the Noise session's. */
    if (!s_worker && xTaskCreateWithCaps(worker, "sound_play", SOUND_TASK_STACK, NULL, 4, &s_worker,
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_worker = NULL;
        queue_lock(); s_reserved--; if (!s_worker_active && !s_queue_count && !s_reserved) atomic_store(&s_busy, false); queue_unlock();
        return error_result("out_of_memory", "the gadget couldn't start the download");
    }
    if (!request_id) request_id = "";
    if (!s_rx.lock) s_rx.lock = xSemaphoreCreateMutex();
    job_t *job = s_rx.lock ? calloc(1, sizeof(*job) + strlen(request_id) + 1) : NULL;
    if (!job) {
        queue_lock(); s_reserved--; if (!s_worker_active && !s_queue_count && !s_reserved) atomic_store(&s_busy, false); queue_unlock();
        return error_result("out_of_memory", "the gadget couldn't allocate the download");
    }
    job->generation = session_generation;
    job->session = session;
    job->owner = muse_voice_owner();
    job->drops = muse_voice_clip_drops();   /* a press, a call or a mute from here on refuses it */
    job->asked_us = esp_timer_get_time();
    job->stream = stream;
    job->append = stream && append;
#if CONFIG_MUSE_MEDIA_STREAM_FILE
    if (stream && text) {
        if (!job->append || !s_stream_turn) s_stream_turn = muse_review_turn();
        job->turn = s_stream_turn;
    }
#endif
    if (text) {
        job->text = malloc(strlen(text) + 1);
        if (job->text) memcpy(job->text, text, strlen(text) + 1);
        if (!job->text) {
            free(job);
            queue_lock(); s_reserved--; if (!s_worker_active && !s_queue_count && !s_reserved) atomic_store(&s_busy, false); queue_unlock();
            return error_result("out_of_memory", "the gadget couldn't allocate the download");
        }
    }
    snprintf(job->kind, sizeof(job->kind), "%s", kind ? kind : "page");
    strcpy(job->path, path);
    strcpy(job->request_id, request_id);
    /* Before the worker has it: once it does, its result follows, and a failed answer here would be a second. */
    cJSON *async = cJSON_CreateObject();
    if (!cJSON_AddBoolToObject(async, "_async", true)) {
        cJSON_Delete(async);
        free(job->text);
        free(job);
        queue_lock(); s_reserved--; if (!s_worker_active && !s_queue_count && !s_reserved) atomic_store(&s_busy, false); queue_unlock();
        return error_result("out_of_memory", "the gadget couldn't start the download");
    }
    queue_lock();
    s_reserved--;
    job->diag_id = ++s_diag_job_seq;
    job->queued_us = esp_timer_get_time();
    if (s_queue_tail) s_queue_tail->next = job; else s_queue_head = job;
    s_queue_tail = job;
    int waiting = ++s_queue_count;
    int reserved = s_reserved;
    bool worker_active = s_worker_active;
    /* Capture before the notify: the worker may run and free the job
     * before the log line below reads it. */
    uint32_t diag_id = job->diag_id;
    bool diag_append = job->append;
    unsigned diag_turn = job->turn;
    unsigned diag_text_bytes = (unsigned)(job->text ? strlen(job->text) : 0);
    queue_unlock();
    xTaskNotifyGive(s_worker);
    SCDIAG("media_job_queued", "id=%u stream=%d waiting=%d reserved=%d worker_active=%d append=%d turn=%u text_bytes=%u path_bytes=%u",
           (unsigned)diag_id, (int)stream, waiting, reserved,
           (int)worker_active, (int)diag_append, diag_turn,
           diag_text_bytes, (unsigned)strlen(path));
    return async;
}

cJSON *sound_play_command(cJSON *params, const char *request_id,
                          noise_ctrl_session_generation_t session_generation)
{
    return start_command(params, request_id, session_generation, false, NULL, NULL, false);
}

#if CONFIG_MUSE_MEDIA_STREAM_FILE
cJSON *media_stream_file_command(cJSON *params, const char *request_id,
                                 noise_ctrl_session_generation_t session_generation)
{
    cJSON *text_item = cJSON_GetObjectItem(params, "text");
    const char *text = cJSON_GetStringValue(text_item);
    if (text_item && !text)
        return error_result("bad_params", "text must be a string");
    if (text && strlen(text) > STREAM_TEXT_MAX)
        return error_result("bad_params", "text is too long: %d bytes at most", STREAM_TEXT_MAX);
    cJSON *kind_item = cJSON_GetObjectItem(params, "kind");
    const char *kind = cJSON_GetStringValue(kind_item);
    if (kind_item && (!kind || (strcmp(kind, "page") && strcmp(kind, "caption"))))
        return error_result("bad_params", "kind must be \"page\" or \"caption\"");
    cJSON *append_item = cJSON_GetObjectItem(params, "append");
    if (append_item && !cJSON_IsBool(append_item))
        return error_result("bad_params", "append must be a boolean");
    return start_command(params, request_id, session_generation, true, text, kind,
                         cJSON_IsTrue(append_item));
}
#endif

#endif /* CONFIG_MUSE_SOUND_PLAY */
