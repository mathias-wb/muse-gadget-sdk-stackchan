#!/usr/bin/env python3
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""SCDIAG diagnostic logging (components/muse/muse_scdiag.{h,c}): line
format, sequence numbers, the rate limit and its dropped count, the
in-RAM ring dump, per-stream chunk aggregation, truncation marking,
the weak-reference no-op when muse_scdiag.c is not linked, the
strong definition in muse_scdiag.c, a clean C++ header, and the
vc_events_q queue-depth helper in muse_voice_call.cpp."""

import os
import re
import shutil
import shlex
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MUSE = ROOT / "components" / "muse"

FAKE_TIMER = """
#pragma once
#include <stdint.h>
int64_t esp_timer_get_time(void);
"""

FAKE_LOG = """
#pragma once
void esp_log_write_stub(const char *tag, const char *fmt, ...);
#define ESP_LOGI(tag, ...) esp_log_write_stub(tag, __VA_ARGS__)
"""

# The portMUX critical section, as the simulator fakes it: a mutex.
FAKE_FREERTOS = """
#pragma once
#include <pthread.h>
typedef pthread_mutex_t portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED PTHREAD_MUTEX_INITIALIZER
#define portENTER_CRITICAL(mux) ((void)pthread_mutex_lock(mux))
#define portEXIT_CRITICAL(mux) ((void)pthread_mutex_unlock(mux))
"""

HARNESS = r"""
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "muse_scdiag.h"

static int64_t g_now_us;
int64_t esp_timer_get_time(void) { return g_now_us; }
void esp_log_write_stub(const char *tag, const char *fmt, ...)
{
    printf("LOG %s ", tag);
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
}

int main(int argc, char **argv)
{
    const char *mode = argc > 1 ? argv[1] : "";
    if (!strcmp(mode, "basic")) {
        g_now_us = 1234000;
        SCDIAG("call_view", "old=%s new=%s prev_duration_ms=%lld", "listening", "working", 42LL);
        SCDIAG_CRIT("call_close", "reason=%s", "local");
        printf("hash_empty %08x hash_a %08x hash_b %08x\n",
               muse_scdiag_hash(""), muse_scdiag_hash("call-a"),
               muse_scdiag_hash("call-b"));
    } else if (!strcmp(mode, "rate")) {
        g_now_us = 1000000;
        for (int i = 0; i < 70; i++) SCDIAG("burst", "i=%d", i);
        SCDIAG_CRIT("call_close", "reason=%s", "local");
        g_now_us += 1001000;
        SCDIAG("after", "ok=%d", 1);
    } else if (!strcmp(mode, "ring")) {
        g_now_us = 5000000;
        for (int i = 1; i <= 30; i++) {
            g_now_us += 20000;
            SCDIAG("tick", "i=%d", i);
        }
        SCDIAG_DUMP("call_close");
    } else if (!strcmp(mode, "agg")) {
        muse_scdiag_agg_t a = {0};
        g_now_us = 10000000;
        muse_scdiag_agg_add(&a, "vc_audio_agg", 10000, 100, 0, 3);
        muse_scdiag_agg_frames(&a, "vc_audio_agg", 10000, 160, 5);
        muse_scdiag_agg_add(&a, "vc_audio_agg", 10250, 100, 160, 2);
        muse_scdiag_agg_drop(&a, "vc_audio_agg", 10300, 2);
        /* Window rolls at +1000 ms: the summary goes out first. */
        g_now_us = 11001000;
        muse_scdiag_agg_add(&a, "vc_audio_agg", 11001, 50, 80, 1);
        muse_scdiag_agg_flush(&a, "vc_audio_agg", "call_end");
        muse_scdiag_agg_flush(&a, "vc_audio_agg", "call_end");   /* empty: silent */
    } else if (!strcmp(mode, "ringlong")) {
        /* A line longer than the old 160-byte ring slot: the dump
         * must carry it whole (the slot is a whole line now). */
        char pad[181];
        memset(pad, 'y', sizeof(pad) - 1);
        pad[sizeof(pad) - 1] = '\0';
        g_now_us = 6000000;
        SCDIAG("longline", "pad=%s end=1", pad);
        SCDIAG_DUMP("call_close");
    } else if (!strcmp(mode, "qsample")) {
        muse_scdiag_agg_t a = {0};
        printf("wants_new %d\n", muse_scdiag_agg_wants_qdepth(&a, 10000));
        muse_scdiag_agg_add(&a, "agg", 10000, 10, 0, 5);
        printf("wants_same %d\n", muse_scdiag_agg_wants_qdepth(&a, 10100));
        printf("wants_250 %d\n", muse_scdiag_agg_wants_qdepth(&a, 10250));
        muse_scdiag_agg_add(&a, "agg", 10250, 10, 0, 9);
        printf("wants_roll %d\n", muse_scdiag_agg_wants_qdepth(&a, 11000));
        muse_scdiag_agg_flush(&a, "agg", "end");
    } else if (!strcmp(mode, "trunc")) {
        char big[400];
        memset(big, 'x', sizeof(big) - 1);
        big[sizeof(big) - 1] = '\0';
        g_now_us = 2000000;
        SCDIAG("long", "why=%s", big);
    }
    return 0;
}
"""

WEAK_HARNESS = r"""
#include <stdio.h>
#include "muse_scdiag.h"
int main(void)
{
    /* No muse_scdiag.c linked: the weak reference is null and the
     * macros are no-ops, as in a one-file host harness. */
    SCDIAG("never", "x=%d", 1);
    SCDIAG_CRIT("never", "x=%d", 2);
    SCDIAG_DUMP("never");
    printf("weak ok\n");
    return 0;
}
"""


class ScdiagTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.tmp = tempfile.TemporaryDirectory()
        tmp = Path(cls.tmp.name)
        (tmp / "esp_timer.h").write_text(FAKE_TIMER)
        (tmp / "esp_log.h").write_text(FAKE_LOG)
        (tmp / "freertos").mkdir()
        (tmp / "freertos" / "FreeRTOS.h").write_text(FAKE_FREERTOS)
        src = tmp / "h.c"
        src.write_text(HARNESS)
        cls.exe = tmp / "h"
        cc = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run([*cc, "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror",
                        *sanitizer_flags(), "-I", str(tmp), "-I", str(MUSE),
                        str(src), str(MUSE / "muse_scdiag.c"),
                        "-o", str(cls.exe)], check=True)
        weak_src = tmp / "weak.c"
        weak_src.write_text(WEAK_HARNESS)
        cls.weak_exe = tmp / "weak"
        subprocess.run([*cc, "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror",
                        *sanitizer_flags(), "-I", str(MUSE), str(weak_src),
                        "-o", str(cls.weak_exe)], check=True)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.tmp.cleanup()

    def run_mode(self, mode):
        return subprocess.run([str(self.exe), mode], check=True,
                              capture_output=True, text=True).stdout.splitlines()

    def test_basic_format_and_hash(self):
        lines = self.run_mode("basic")
        self.assertEqual(
            lines[0],
            "LOG SCDIAG SCDIAG seq=1 t_ms=1234 ev=call_view "
            "old=listening new=working prev_duration_ms=42")
        self.assertEqual(
            lines[1],
            "LOG SCDIAG SCDIAG seq=2 t_ms=1234 ev=call_close reason=local")
        parts = lines[2].split(" ")
        hashes = dict(zip(parts[::2], parts[1::2]))
        self.assertEqual(hashes["hash_empty"], "00000000")
        self.assertNotEqual(hashes["hash_a"], hashes["hash_b"])
        self.assertNotEqual(hashes["hash_a"], "00000000")

    def test_rate_limit_drops_and_counts_critical_bypasses(self):
        lines = self.run_mode("rate")
        burst = [line for line in lines if "ev=burst" in line]
        self.assertEqual(len(burst), 60)
        self.assertIn("ev=call_close", lines[60])
        self.assertIn("seq=71", lines[60])          # dropped seqs are spent
        # The critical line carries the dropped count it bypassed.
        self.assertTrue(lines[60].endswith("dropped=10"), lines[60])
        self.assertIn("ev=after", lines[61])
        self.assertIn("seq=72", lines[61])

    def test_ring_dump_keeps_last_lines_oldest_first(self):
        lines = self.run_mode("ring")
        dump = [line for line in lines if "SCDIAG dump " in line]
        self.assertEqual(len(dump), 24)
        self.assertIn("seq=7", dump[0])
        self.assertIn("i=7", dump[0])
        self.assertIn("seq=30", dump[-1])
        self.assertTrue(any("ev=dump_begin why=call_close lines=24" in line
                            for line in lines))
        self.assertTrue(any("ev=dump_end why=call_close lines=24" in line
                            for line in lines))

    def test_aggregation_window_gap_and_flush(self):
        lines = self.run_mode("agg")
        self.assertEqual(len(lines), 2)
        self.assertIn("ev=vc_audio_agg reason=window chunks=2 bytes=200 "
                      "frames=320 dropped=2 span_ms=300 max_gap_ms=250 "
                      "queue=2 queue_max=5", lines[0])
        self.assertIn("ev=vc_audio_agg reason=call_end chunks=1 bytes=50 "
                      "frames=80 dropped=0", lines[1])

    def test_truncation_is_marked_and_bounded(self):
        lines = self.run_mode("trunc")
        self.assertEqual(len(lines), 1)
        self.assertTrue(lines[0].endswith(" ~"), lines[0])
        self.assertLessEqual(len(lines[0]), len("LOG SCDIAG ") + 256)

    def test_weak_reference_is_a_noop_unlinked(self):
        out = subprocess.run([str(self.weak_exe)], check=True,
                             capture_output=True, text=True).stdout
        self.assertEqual(out, "weak ok\n")

    def test_ring_dump_carries_a_long_line_whole(self):
        lines = self.run_mode("ringlong")
        dump = [line for line in lines if "SCDIAG dump " in line]
        self.assertEqual(len(dump), 1)
        self.assertGreater(len(dump[0]), 160)
        self.assertTrue(dump[0].endswith("end=1"), dump[0])

    def test_qdepth_is_sampled_not_per_chunk(self):
        lines = self.run_mode("qsample")
        self.assertIn("wants_new 1", lines)
        self.assertIn("wants_same 0", lines)
        self.assertIn("wants_250 1", lines)
        self.assertIn("wants_roll 1", lines)
        self.assertTrue(any("queue=9 queue_max=9" in line for line in lines),
                        lines)

    def test_definition_is_strong_reference_is_weak(self):
        # muse_scdiag.c defines MUSE_SCDIAG_DEFINE, so the symbol it
        # defines is strong (T), while call sites hold a weak ref.
        header = (MUSE / "muse_scdiag.h").read_text()
        source = (MUSE / "muse_scdiag.c").read_text()
        self.assertIn("#define MUSE_SCDIAG_DEFINE", source)
        self.assertIn("MUSE_SCDIAG_WEAK", header)
        nm = shutil.which("nm")
        if not nm:
            self.skipTest("no nm")
        tmp = Path(self.tmp.name)
        obj = tmp / "scdiag.o"
        cc = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run([*cc, "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror",
                        "-I", str(tmp), "-I", str(MUSE), "-c",
                        str(MUSE / "muse_scdiag.c"), "-o", str(obj)],
                       check=True)
        out = subprocess.run([nm, str(obj)], check=True,
                             capture_output=True, text=True).stdout
        kinds = [line.split()[-2] for line in out.splitlines()
                 if line.split() and
                 line.split()[-1].lstrip("_") == "muse_scdiag_emit"]
        self.assertEqual(kinds, ["T"], out)

    def test_header_is_clean_cpp_under_wextra(self):
        tmp = Path(self.tmp.name)
        src = tmp / "cpp_check.cpp"
        src.write_text(
            '#include "muse_scdiag.h"\n'
            'int main() { muse_scdiag_agg_t a = {};\n'
            '  muse_scdiag_agg_add(&a, "x", 1000, 1, 1,'
            ' muse_scdiag_agg_wants_qdepth(&a, 1000) ? 3 : -1);\n'
            '  muse_scdiag_agg_flush(&a, "x", "end");\n'
            '  SCDIAG("x", "n=%u", 1u);\n'
            '  return (int)muse_scdiag_hash("a") == 0; }\n')
        cxx = shlex.split(os.environ.get("CXX", "c++"))
        subprocess.run([*cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                        "-I", str(MUSE), "-c", str(src),
                        "-o", str(tmp / "cpp_check.o")], check=True)

    def test_vc_events_q_reads_the_queue(self):
        # Exercise the helper itself, extracted from the source: it
        # must return uxQueueMessagesWaiting(s_events), 0 with no
        # queue, and must not call itself.
        source = (MUSE / "muse_voice_call.cpp").read_text()
        m = re.search(r"static unsigned vc_events_q\(void\)\s*\{[^}]*\}",
                      source)
        self.assertIsNotNone(m)
        body = m.group(0)
        self.assertEqual(body.count("vc_events_q"), 1, body)
        self.assertIn("uxQueueMessagesWaiting(s_events)", body)
        tmp = Path(self.tmp.name)
        src = tmp / "vc_events_q.cpp"
        src.write_text(
            "#include <cstdio>\n"
            "typedef void *QueueHandle_t;\n"
            "static QueueHandle_t s_events;\n"
            "static unsigned uxQueueMessagesWaiting(QueueHandle_t q)"
            " { return q ? 7u : 99u; }\n"
            + body + "\n"
            "int main() {\n"
            "  if (vc_events_q() != 0) return 1;\n"
            "  s_events = (QueueHandle_t)1;\n"
            "  if (vc_events_q() != 7) return 2;\n"
            '  printf("vc_events_q ok\\n"); return 0; }\n')
        exe = tmp / "vc_events_q"
        cxx = shlex.split(os.environ.get("CXX", "c++"))
        subprocess.run([*cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                        *sanitizer_flags(), str(src), "-o", str(exe)],
                       check=True)
        out = subprocess.run([str(exe)], check=True,
                             capture_output=True, text=True).stdout
        self.assertEqual(out, "vc_events_q ok\n")

    def test_server_strings_and_floods_are_not_logged_raw(self):
        voice_call = (MUSE / "muse_voice_call.cpp").read_text()
        # Server status/code/type: length and hash only.
        for field in ("status_len=%u", "status_hash=%08x", "code_len=%u",
                      "code_hash=%08x", "type_len=%u", "type_hash=%08x"):
            self.assertIn(field, voice_call)
        for raw in ("kind=response_done status=%s", "kind=error code=%s"):
            self.assertNotIn(raw, voice_call)
        # Unknown events and busy retries coalesce with a count.
        self.assertIn("coalesced=%u", voice_call)
        sound = (ROOT / "main" / "sound_play.c").read_text()
        self.assertIn('"stream_seg_busy", "id=%u seq=%u retries=%u', sound)
        # No spinlock left in the diagnostic core.
        core = (MUSE / "muse_scdiag.c").read_text()
        self.assertNotIn("atomic_flag_test_and_set", core)
        self.assertNotIn("stdatomic.h", core)
        self.assertIn("portENTER_CRITICAL", core)

    def test_key_events_are_hooked(self):
        # One line per fault area the diagnostic build must cover.
        expect = {
            "components/muse/muse_voice.c": [
                "call_view", "mic_ring", "call_flags", "call_close",
                "clip_queued", "clip_start", "clip_end", "caption"],
            "components/muse/muse_voice_call.cpp": [
                "vc_event", "vc_audio_agg", "vc_status",
                "call_close_session", "vc_playback_start",
                "vc_audio_after_text"],
            "main/sound_play.c": [
                "media_job_queued", "media_job_start", "media_job_end",
                "stream_chunk_agg", "stream_seg_queued", "stream_end",
                "stream_text_stored"],
            "components/muse/boards/board_m5stack_stackchan.c": [
                "servo_owner", "servo_timeline", "servo_jump",
                "anim_start", "anim_stop", "board_mode"],
            "components/muse/muse_latest_reply.c": [
                "latest_load", "latest_audio_start",
                "latest_reveal_complete"],
            "components/muse/muse_mic_ring.c": ["mic_ring_set"],
            "components/muse/muse_call.c": ["phone_call_phase"],
        }
        for rel, events in expect.items():
            source = (ROOT / rel).read_text()
            for ev in events:
                self.assertIn(f'"{ev}"', source, f"{rel}: no {ev} line")


if __name__ == "__main__":
    unittest.main()
