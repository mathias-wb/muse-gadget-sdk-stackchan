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
"""media.stream_file's incremental MP3 decoder must not lose frames.

muse_mp3_stream_feed() greedily buffers a whole Range chunk (32 KB) into its
32 KB input buffer, then decodes only up to max_frames (the rest of the
current 2 s segment). Stopping at max_frames with a full buffer used to fall
into the undecodable-junk tail discard, throwing away most of the buffered
chunk: whole spoken lines vanished at moving segment boundaries, only when
the writer was far enough ahead for a full 32 KB Range reply. The real
resampler and stream decoder are extracted from muse_chat_session.cpp and
driven exactly as sound_play.c drives them, against a direct decode of the
same synthetic frames.
"""

import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SESSION = ROOT / "components" / "muse" / "muse_chat_session.cpp"
MINIMP3 = ROOT / "components" / "minimp3" / "include"

HARNESS = r"""
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define MINIMP3_IMPLEMENTATION
#define MINIMP3_ONLY_MP3
#define MINIMP3_NO_SIMD
#include "minimp3.h"
#define MIC_RATE 16000
#define MP3_HOLD (1441 + 4)
#define MP3_DECODE_BACKUP (2 * 2304 + 8)
#define MP3_DECODE_JUNK_MAX (32 * 1024)
typedef struct muse_mp3_stream muse_mp3_stream_t;
static void *psram_alloc(size_t n) { return malloc(n); }
#define heap_caps_realloc(p, n, caps) realloc(p, n)
#define MALLOC_CAP_SPIRAM 0
#define MALLOC_CAP_8BIT 0
/*__EXTRACTED__*/
/* sound_play.c's side: 2 s segments, decoder overshoot carried over. */
#define SEGMENT 32000
#define PENDING_CAP (SEGMENT + 8192)
static int16_t pending[PENDING_CAP];
static size_t pending_frames;
static int16_t *out_pcm;
static size_t out_n, out_cap;
static void out_add(const int16_t *p, size_t n) {
    if (out_n + n > out_cap) { out_cap = (out_n + n) * 2 + 1024; out_pcm = realloc(out_pcm, out_cap * 2); }
    memcpy(out_pcm + out_n, p, n * 2);
    out_n += n;
}
static void flush_pending(bool final) {
    if (!pending_frames || (!final && pending_frames < SEGMENT)) return;
    size_t frames = pending_frames > SEGMENT ? SEGMENT : pending_frames;
    size_t excess = pending_frames - frames;
    static int16_t carry[PENDING_CAP];
    memcpy(carry, pending + frames, excess * 2);
    out_add(pending, frames);
    memcpy(pending, carry, excess * 2);
    pending_frames = excess;
}
static int stream_feed(muse_mp3_stream_t *dec, const uint8_t *data, size_t len, bool final) {
    size_t at = 0;
    for (;;) {
        int16_t *pcm = NULL;
        size_t consumed = 0;
        bool truncated = false;
        int kbps = 0;
        size_t want = SEGMENT - pending_frames;
        size_t frames = muse_mp3_stream_feed(dec, data ? data + at : NULL, len - at, final, want,
                                             &pcm, &consumed, &truncated, &kbps);
        at += consumed;
        if (frames) {
            if (frames > PENDING_CAP - pending_frames) { printf("overrun\n"); return -1; }
            memcpy(pending + pending_frames, pcm, frames * 2);
            free(pcm);
            pending_frames += frames;
            flush_pending(false);
            continue;
        }
        if (at >= len && !final) return 0;
        if (final) return 0;
        if (!consumed) { printf("dropped %zu unconsumed bytes\n", len - at); return 1; }
    }
}
int main(int argc, char **argv) {
    FILE *f = fopen(argv[1], "rb");
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *mp3 = malloc(sz);
    if (fread(mp3, 1, sz, f) != (size_t)sz) return 2;
    fclose(f);
    /* Reference: every frame decoded directly, same resampler. */
    static int16_t ref[1 << 20];
    size_t ref_n = 0;
    {
        mp3dec_t d;
        mp3dec_init(&d);
        resampler_t rs = {0};
        int rate = 0;
        size_t off = 0;
        static int16_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
        static int16_t fr[MINIMP3_MAX_SAMPLES_PER_FRAME + 2];
        while (off < (size_t)sz) {
            mp3dec_frame_info_t info;
            int s = mp3dec_decode_frame(&d, mp3 + off, (int)(sz - off), pcm, &info);
            if (!info.frame_bytes) break;
            off += (size_t)info.frame_bytes;
            if (!s) continue;
            if (info.channels == 2)
                for (int k = 0; k < s; k++) pcm[k] = (pcm[2 * k] + pcm[2 * k + 1]) / 2;
            if (rate != info.hz) { rate = info.hz; resampler_init(&rs, info.hz, MIC_RATE); }
            size_t got = resample(&rs, pcm, (size_t)s, fr);
            memcpy(ref + ref_n, fr, got * 2);
            ref_n += got;
        }
    }
    const size_t chunks[] = {32768, 16384, 8192, 1000, 384};
    for (size_t t = 0; t < sizeof(chunks) / sizeof(chunks[0]); t++) {
        muse_mp3_stream_t *dec = muse_mp3_stream_create();
        pending_frames = 0;
        out_n = 0;
        size_t off = 0;
        int rc = 0;
        while (off < (size_t)sz && !rc) {
            size_t n = (size_t)sz - off < chunks[t] ? (size_t)sz - off : chunks[t];
            rc = stream_feed(dec, mp3 + off, n, false);
            off += n;
        }
        if (!rc) {
            stream_feed(dec, NULL, 0, true);
            while (pending_frames) flush_pending(true);
        }
        muse_mp3_stream_destroy(dec);
        size_t common = out_n < ref_n ? out_n : ref_n, diff = 0;
        while (diff < common && out_pcm[diff] == ref[diff]) diff++;
        printf("chunk=%zu out=%zu ref=%zu diff=%zu rc=%d\n", chunks[t], out_n, ref_n, diff, rc);
        if (rc || out_n != ref_n || diff != common) { free(mp3); free(out_pcm); return 1; }
    }
    free(mp3);
    free(out_pcm);
    return 0;
}
"""


def extracted(text):
    """The resampler, ID3 size and incremental decoder, as the firmware has them."""
    parts = []
    for anchor in ("struct resampler_t {", "static void resampler_init",
                   "static size_t resample(", "static size_t id3v2_size(",
                   "#define MP3_STREAM_IN", "struct muse_mp3_stream {"):
        at = text.index(anchor)
        if anchor.startswith("#define"):
            parts.append(text[at:text.index("\n", at)])
            continue
        depth = 0
        for i in range(at, len(text)):
            depth += text[i] == "{"
            depth -= text[i] == "}"
            if depth == 0 and text[i] == "}":
                parts.append(text[at:i + 1] + (";" if anchor.startswith("struct") else ""))
                break
    for name in ("muse_mp3_stream_create", "muse_mp3_stream_destroy", "muse_mp3_stream_feed"):
        at = re.search(r'extern "C" [^\n]*\b' + name + r'\(', text).start()
        depth = 0
        for i in range(text.index("{", at), len(text)):
            depth += text[i] == "{"
            depth -= text[i] == "}"
            if depth == 0 and text[i] == "}":
                parts.append(text[at:i + 1].replace('extern "C" ', ""))
                break
    # C++ struct-as-type and nullptr, as C wants them.
    return ("\n".join(parts)
            .replace("struct resampler_t {", "typedef struct {", 1)
            .replace("};", "} resampler_t;", 1)
            .replace("nullptr", "NULL"))


def synthetic_mp3(frames=400):
    """MPEG-2 Layer III, 128 kb/s, 24 kHz mono: 384-byte frames, varying payload."""
    out = bytearray()
    for i in range(frames):
        frame = bytearray(bytes.fromhex("fff3c4c4") + bytes(380))
        for j in range(20, 384):
            frame[j] = (i + j) % 251
        out += frame
    return bytes(out)


class Mp3StreamLoss(unittest.TestCase):
    def test_no_frames_lost_at_any_chunk_size(self):
        cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
        if not cc:
            self.skipTest("no C compiler")
        source = HARNESS.replace("/*__EXTRACTED__*/", extracted(SESSION.read_text()))
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            (tmp / "t.c").write_text(source)
            (tmp / "in.mp3").write_bytes(synthetic_mp3())
            exe = tmp / "t"
            built = subprocess.run(
                [cc, "-std=c11", "-O1", "-g", "-Wall", *sanitizer_flags("-fno-sanitize-recover=all"),
                 "-I", str(MINIMP3), str(tmp / "t.c"), "-o", str(exe), "-lm"],
                capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stderr)
            ran = subprocess.run([str(exe), str(tmp / "in.mp3")],
                                 capture_output=True, text=True, timeout=60)
            self.assertEqual(ran.returncode, 0, ran.stdout + ran.stderr)
            self.assertEqual(len(re.findall(r"chunk=32768 .*diff=(\d+)", ran.stdout)), 1, ran.stdout)


if __name__ == "__main__":
    unittest.main()
