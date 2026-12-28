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

"""Host tests for tools/muse/speak_stream.py, the VM-side half of media.stream_file.

A fake `tts` executable stands in for the real CLI: it records its argv and
stdin, and emits known MP3-ish chunks (optionally slowly, partially, or not
at all) so the growing-file plus sidecar contract can be checked end to end.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "tools" / "muse" / "speak_stream.py"
sys.path.insert(0, str(ROOT / "tools" / "muse"))
import speak_stream  # noqa: E402

FAKE_TTS = r"""#!/usr/bin/env python3
import json, os, sys, time

record = os.environ.get("FAKE_TTS_RECORD")
text = sys.stdin.read()
if record:
    with open(record, "w") as f:
        json.dump({"argv": sys.argv[1:], "stdin": text}, f)
mode = os.environ.get("FAKE_TTS_MODE", "ok")
if mode == "fail":
    sys.stdout.buffer.write(b"PARTIAL")
    sys.stdout.buffer.flush()
    print("synthesis blew up", file=sys.stderr)
    sys.exit(7)
if mode == "flaky":
    marker = os.environ["FAKE_TTS_MARKER"]
    if not os.path.exists(marker):
        open(marker, "w").close()
        print("cTTS synthesis failed (overloaded)", file=sys.stderr)
        sys.exit(1)
if mode == "empty":
    sys.exit(0)
if mode == "slow":
    sys.stdout.buffer.write(b"FIRST-CHUNK")
    sys.stdout.buffer.flush()
    time.sleep(30)
    sys.stdout.buffer.write(b"REST")
    sys.stdout.buffer.flush()
    sys.exit(0)
for chunk in (b"ID3\x03\x00\x00\x00\x00\x00\x00", b"MP3-", b"DATA"):
    sys.stdout.buffer.write(chunk)
    sys.stdout.buffer.flush()
"""

FULL_AUDIO = b"ID3\x03\x00\x00\x00\x00\x00\x00MP3-DATA"


class SpeakStreamTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dir = Path(self._tmp.name)
        self.output = self.dir / "reply.mp3"
        self.sidecar = Path(str(self.output) + ".json")
        self.fake_tts = self.dir / "fake-tts"
        self.fake_tts.write_text(FAKE_TTS)
        self.fake_tts.chmod(0o755)
        self.record = self.dir / "record.json"

    def run_tool(self, *extra: str, stdin: str = "", mode: str = "ok",
                 output: Path | None = None) -> subprocess.CompletedProcess:
        env = dict(os.environ, FAKE_TTS_RECORD=str(self.record),
                   FAKE_TTS_MODE=mode, FAKE_TTS_MARKER=str(self.dir / "flaky"),
                   SPEAK_STREAM_RETRY_DELAYS="0,0,0")
        return subprocess.run(
            [sys.executable, str(TOOL), "--tts", str(self.fake_tts),
             "-o", str(output or self.output), *extra],
            input=stdin, capture_output=True, text=True, env=env, timeout=30,
        )

    def events(self, result: subprocess.CompletedProcess) -> list[dict]:
        return [json.loads(line) for line in result.stdout.splitlines()]

    def sidecar_doc(self) -> dict:
        return json.loads(self.sidecar.read_text())

    def test_success_argv_text_and_sidecar_contract(self) -> None:
        text = "Hello $(touch /tmp/pwned); `id` \"quoted\""
        result = self.run_tool("--text", text, "--voice", "some-voice",
                               "--language", "fr", "--speed", "110")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.output.read_bytes(), FULL_AUDIO)
        # Exactly the three documented keys, final_size == bytes == file size.
        self.assertEqual(self.sidecar_doc(), {
            "state": "done", "bytes": len(FULL_AUDIO),
            "final_size": len(FULL_AUDIO),
        })
        started, first_byte, done = self.events(result)
        self.assertEqual(first_byte["event"], "first_byte")
        self.assertGreater(first_byte["bytes"], 0)
        self.assertGreaterEqual(first_byte["first_byte_ms"], 0)
        self.assertEqual(started["event"], "started")
        self.assertEqual((started["state"], started["bytes"]), ("streaming", 0))
        self.assertEqual(started["path"], str(self.output))
        self.assertEqual(started["sidecar"], str(self.output) + ".json")
        self.assertEqual(done["event"], "done")
        self.assertEqual(done["final_size"], len(FULL_AUDIO))
        # No shell: the metacharacters reached tts verbatim on its stdin,
        # and the argv is exactly the streaming form.
        record = json.loads(self.record.read_text())
        self.assertEqual(record["stdin"], text)
        self.assertEqual(record["argv"], [
            "speak", "--stream", "--format", "mp3", "--text-stdin",
            "--voice", "some-voice", "--language", "fr", "--speed", "110",
        ])

    def test_long_text_splits_short_first_and_strips_later_id3(self) -> None:
        text = " ".join(
            ["Friends, Romans, countrymen, lend me your ears."] * 12)
        pieces = speak_stream.split_text(text)
        self.assertGreater(len(pieces), 1)
        self.assertLessEqual(len(pieces[0]), speak_stream.FIRST_TEXT_CHARS)
        self.assertTrue(all(len(piece) <= speak_stream.LATER_TEXT_CHARS
                            for piece in pieces[1:]))
        result = self.run_tool("--text", text)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.events(result)[0]["pieces"], len(pieces))
        self.assertEqual(
            self.output.read_bytes(),
            FULL_AUDIO + b"MP3-DATA" * (len(pieces) - 1))
        self.assertEqual(json.loads(self.record.read_text())["stdin"],
                         pieces[-1])

    def test_id3_stripper_handles_split_header(self) -> None:
        stripper = speak_stream._Id3Stripper()
        self.assertEqual(stripper.feed(b"ID"), b"")
        self.assertEqual(stripper.feed(b"3\x03\x00\x00\x00"), b"")
        self.assertEqual(stripper.feed(b"\x00\x00\x00MP3"), b"MP3")
        # The 0x10 flag is a footer only in ID3v2.4, not in ID3v2.3.
        stripper = speak_stream._Id3Stripper()
        self.assertEqual(
            stripper.feed(b"ID3\x03\x00\x10\x00\x00\x00\x00MP3"), b"MP3")
        stripper = speak_stream._Id3Stripper()
        self.assertEqual(stripper.feed(b"ID3\x03\x00"), b"")
        self.assertEqual(stripper.flush(), b"")

    def test_text_from_stdin(self) -> None:
        result = self.run_tool("--text-stdin", stdin="  piped reply\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(self.record.read_text())["stdin"],
                         "piped reply")
        self.assertEqual(self.sidecar_doc()["state"], "done")

    def test_first_chunk_visible_while_still_streaming(self) -> None:
        # The gadget must be able to start before synthesis finishes: after
        # the "started" line, the first chunk and a streaming sidecar
        # claiming exactly those bytes are on disk while tts still runs.
        env = dict(os.environ, FAKE_TTS_RECORD=str(self.record),
                   FAKE_TTS_MODE="slow")
        proc = subprocess.Popen(
            [sys.executable, str(TOOL), "--tts", str(self.fake_tts),
             "-o", str(self.output), "--text", "slow reply"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env,
        )
        self.addCleanup(proc.kill)
        started = json.loads(proc.stdout.readline())
        self.assertEqual(started["event"], "started")
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if self.sidecar.exists() and self.sidecar_doc()["bytes"] > 0:
                break
            time.sleep(0.02)
        self.assertIsNone(proc.poll(), "tool finished before slow tts did")
        self.assertEqual(self.output.read_bytes(), b"FIRST-CHUNK")
        self.assertEqual(self.sidecar_doc(), {
            "state": "streaming", "bytes": len(b"FIRST-CHUNK"),
            "final_size": None,
        })
        proc.send_signal(signal.SIGTERM)
        stdout, _ = proc.communicate(timeout=10)
        self.assertEqual(proc.returncode, 128 + signal.SIGTERM)
        self.assertEqual(json.loads(stdout.splitlines()[-1])["event"], "error")
        self.assertEqual(self.sidecar_doc(), {
            "state": "error", "bytes": len(b"FIRST-CHUNK"), "final_size": None,
        })

    def test_detach_returns_at_once_while_synthesis_continues(self) -> None:
        started = time.monotonic()
        result = self.run_tool("--detach", "--text", "hello", mode="slow")
        self.assertLess(time.monotonic() - started, 5)
        self.assertEqual(result.returncode, 0, result.stderr)
        event = self.events(result)[0]
        self.assertEqual(event["event"], "started")
        pid = event["detached_pid"]
        try:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline and \
                    self.output.read_bytes() != b"FIRST-CHUNK":
                time.sleep(0.05)
            self.assertEqual(self.output.read_bytes(), b"FIRST-CHUNK")
            self.assertEqual(self.sidecar_doc()["state"], "streaming")
        finally:
            os.kill(pid, signal.SIGTERM)

    def test_tts_failure_leaves_partial_error_sidecar(self) -> None:
        result = self.run_tool("--text", "boom", mode="fail")
        self.assertEqual(result.returncode, 1)
        self.assertEqual(self.output.read_bytes(), b"PARTIAL")
        self.assertEqual(self.sidecar_doc(), {
            "state": "error", "bytes": len(b"PARTIAL"), "final_size": None,
        })
        error = self.events(result)[-1]
        self.assertEqual(error["event"], "error")
        self.assertEqual(error["tts_exit"], 7)
        self.assertIn("synthesis blew up", error["error"])

    def test_overloaded_piece_with_no_audio_is_retried(self) -> None:
        result = self.run_tool("--text", "hello again", mode="flaky")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.output.read_bytes(), FULL_AUDIO)
        self.assertEqual([e["event"] for e in self.events(result)],
                         ["started", "retry", "first_byte", "done"])
        self.assertEqual(self.sidecar_doc()["state"], "done")

    def test_empty_tts_output_is_an_error(self) -> None:
        result = self.run_tool("--text", "silence", mode="empty")
        self.assertEqual(result.returncode, 1)
        self.assertEqual(self.sidecar_doc(), {
            "state": "error", "bytes": 0, "final_size": None,
        })

    def test_missing_tts_creates_nothing(self) -> None:
        result = subprocess.run(
            [sys.executable, str(TOOL), "--tts", str(self.dir / "nope"),
             "-o", str(self.output), "--text", "hi"],
            capture_output=True, text=True, timeout=30,
        )
        self.assertEqual(result.returncode, 1)
        self.assertFalse(self.output.exists())
        self.assertFalse(self.sidecar.exists())

    def test_refuses_overwrite_without_force_then_force_replaces(self) -> None:
        self.output.write_bytes(b"OLD")
        self.sidecar.write_text('{"state": "done", "bytes": 3, "final_size": 3}\n')
        refused = self.run_tool("--text", "new")
        self.assertEqual(refused.returncode, 2)
        self.assertEqual(self.output.read_bytes(), b"OLD")
        self.assertEqual(self.sidecar_doc()["final_size"], 3)

        forced = self.run_tool("--text", "new", "--force")
        self.assertEqual(forced.returncode, 0, forced.stderr)
        self.assertEqual(self.output.read_bytes(), FULL_AUDIO)
        self.assertEqual(self.sidecar_doc()["state"], "done")

    def test_refuses_symlink_even_with_force(self) -> None:
        target = self.dir / "elsewhere.mp3"
        target.write_bytes(b"KEEP")
        self.output.symlink_to(target)
        result = self.run_tool("--text", "hi", "--force")
        self.assertEqual(result.returncode, 2)
        self.assertEqual(target.read_bytes(), b"KEEP")

    def test_usage_errors_write_nothing(self) -> None:
        for extra, stdin in (
            (("--text", "   "), ""),
            (("--text-stdin",), "\n"),
            (("--text", "hi", "--speed", "0"), ""),
            (("--text", "hi", "--speed", "201"), ""),
        ):
            with self.subTest(extra=extra):
                result = self.run_tool(*extra, stdin=stdin)
                self.assertEqual(result.returncode, 2)
                self.assertFalse(self.output.exists())
                self.assertFalse(self.sidecar.exists())
        not_mp3 = self.run_tool("--text", "hi", output=self.dir / "reply.wav")
        self.assertEqual(not_mp3.returncode, 2)
        self.assertFalse((self.dir / "reply.wav").exists())

    def test_creates_parent_directory(self) -> None:
        nested = self.dir / "a" / "b" / "reply.mp3"
        result = self.run_tool("--text", "hi", output=nested)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(nested.read_bytes(), FULL_AUDIO)

    def test_sidecar_document_shape(self) -> None:
        self.assertEqual(speak_stream.sidecar_document("streaming", 5),
                         {"state": "streaming", "bytes": 5, "final_size": None})
        self.assertEqual(speak_stream.sidecar_document("done", 5),
                         {"state": "done", "bytes": 5, "final_size": 5})
        self.assertEqual(speak_stream.sidecar_document("error", 5),
                         {"state": "error", "bytes": 5, "final_size": None})


if __name__ == "__main__":
    unittest.main()
