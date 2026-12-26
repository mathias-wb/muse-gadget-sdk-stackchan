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

"""Stream synthesized speech into a growing MP3 a gadget can start playing early.

  tools/muse/speak_stream.py --output ~/workspace/reply.mp3 --text "Hello"
  printf '%s' "$reply" | tools/muse/speak_stream.py -o ~/workspace/reply.mp3 --text-stdin

This is the VM-side half of the firmware's ``media.stream_file`` command. It
creates an empty MP3 plus a sidecar JSON file at ``<output>.json``, runs
``tts speak --stream --format mp3``, appends each stdout chunk to the MP3 as
it arrives, and keeps the sidecar current. The gadget Range-polls the MP3
and the sidecar, so playback (and the Latest Reply text reveal, paced by
playback progress) can start before synthesis finishes.

Sidecar contract (exactly these three keys, no others):

  {"state": "streaming", "bytes": 12345, "final_size": null}
  {"state": "done",      "bytes": 54321, "final_size": 54321}
  {"state": "error",     "bytes": 12345, "final_size": null}

- ``state``: "streaming" while synthesis runs, then exactly one of "done"
  or "error".
- ``bytes``: MP3 bytes written and flushed so far. Monotonic within a run,
  and never more than the MP3's size on disk when the sidecar was written.
- ``final_size``: null unless ``state`` is "done", when it equals ``bytes``
  and the finished MP3's size. On "error" the MP3 holds a partial prefix
  of ``bytes`` bytes and must not be treated as complete.

The sidecar is replaced atomically (temp file in the same directory, fsync,
rename), so a poller never reads a torn document. The MP3 itself only ever
grows by appends within a run.

Stdout carries one JSON object per line and nothing else, so the tool is
safe to run in the background with stdout redirected to a log or pipe:

  {"event": "started", "path": ..., "sidecar": ..., "state": "streaming",
   "bytes": 0, "final_size": null}
  {"event": "first_byte", ..., "first_byte_ms": 607}
  {"event": "done", ...}    or    {"event": "error", ..., "error": "..."}

The "started" line is printed (and flushed) only after the empty MP3 and
its sidecar exist on disk: a caller that waits for that line before issuing
``media.stream_file`` never points the gadget at a missing file. Optional
"progress" lines mirror sidecar updates when --progress is given.

Exit codes: 0 done; 1 synthesis or I/O failure (sidecar left at "error"
when it could be written); 2 usage error or refused overwrite (nothing
written); 130/143 interrupted by SIGINT/SIGTERM (sidecar left at "error").

No shell is involved anywhere: ``tts`` is exec'd from an argv list and the
text reaches it on its stdin, so reply text can contain quotes, ``$(...)``
or anything else without being interpreted.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

EXIT_OK = 0
EXIT_FAILED = 1
EXIT_USAGE = 2

DEFAULT_UPDATE_INTERVAL_MS = 25
DEFAULT_CHUNK_SIZE = 1024   # smaller reads flush first bytes sooner
STDERR_TAIL_BYTES = 4096


class Refused(Exception):
    """A usage-level refusal: exit 2, nothing written."""


def sidecar_path(output: Path) -> Path:
    return Path(str(output) + ".json")


def sidecar_document(state: str, byte_count: int) -> dict:
    return {
        "state": state,
        "bytes": byte_count,
        "final_size": byte_count if state == "done" else None,
    }


def write_sidecar(output: Path, state: str, byte_count: int) -> None:
    """Atomically replace <output>.json with the current stream state."""
    target = sidecar_path(output)
    payload = (json.dumps(sidecar_document(state, byte_count)) + "\n").encode()
    fd, tmp_name = tempfile.mkstemp(
        dir=str(target.parent), prefix=target.name + ".", suffix=".tmp"
    )
    try:
        with os.fdopen(fd, "wb") as tmp:
            tmp.write(payload)
            tmp.flush()
            os.fsync(tmp.fileno())
        os.replace(tmp_name, target)
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    _fsync_dir(target.parent)


def _fsync_dir(directory: Path) -> None:
    """Best-effort directory fsync so a rename/truncate survives a crash."""
    try:
        fd = os.open(directory, os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


def emit(event: str, output_arg: str, output: Path, state: str,
         byte_count: int, **extra) -> None:
    record = {
        "event": event,
        "path": output_arg,
        "absolute_path": str(output),
        "sidecar": output_arg + ".json",
        "state": state,
        "bytes": byte_count,
        "final_size": byte_count if state == "done" else None,
    }
    record.update(extra)
    sys.stdout.write(json.dumps(record) + "\n")
    sys.stdout.flush()


def build_tts_command(args: argparse.Namespace) -> list[str]:
    """The tts argv list. Text goes on stdin, never in argv, never via a shell."""
    command = [args.tts, "speak", "--stream", "--format", "mp3", "--text-stdin"]
    if args.voice:
        command += ["--voice", args.voice]
    if args.language:
        command += ["--language", args.language]
    if args.speed is not None:
        command += ["--speed", str(args.speed)]
    if args.timeout_secs is not None:
        command += ["--timeout-secs", str(args.timeout_secs)]
    return command


def _check_writable_target(path: Path, force: bool) -> None:
    if path.is_symlink():
        raise Refused(f"refusing to write through symlink: {path}")
    if path.is_dir():
        raise Refused(f"output is a directory: {path}")
    if path.exists() and not force:
        raise Refused(f"already exists (use --force to overwrite): {path}")


def prepare_output(output: Path, force: bool) -> int:
    """Create/truncate the empty MP3 and its "streaming" sidecar.

    Returns an open fd for appending. With --force over an old stream, the
    sidecar is reset to streaming/0 before the MP3 is truncated, so a
    poller still watching the old file never sees the old "done" beside the
    new empty MP3.
    """
    sidecar = sidecar_path(output)
    _check_writable_target(output, force)
    _check_writable_target(sidecar, force)
    output.parent.mkdir(parents=True, exist_ok=True)

    if force and sidecar.exists():
        write_sidecar(output, "streaming", 0)
    flags = os.O_WRONLY | os.O_CREAT | (os.O_TRUNC if force else os.O_EXCL)
    try:
        fd = os.open(output, flags, 0o644)
    except FileExistsError:
        raise Refused(f"already exists (use --force to overwrite): {output}")
    try:
        os.fsync(fd)
        write_sidecar(output, "streaming", 0)
    except BaseException:
        os.close(fd)
        raise
    _fsync_dir(output.parent)
    return fd


def _write_all(fd: int, data: bytes) -> None:
    view = memoryview(data)
    while view:
        written = os.write(fd, view)
        view = view[written:]


class _StderrTail(threading.Thread):
    """Drain the child's stderr, keeping only a tail for the error report."""

    def __init__(self, stream, echo: bool):
        super().__init__(daemon=True)
        self._stream = stream
        self._echo = echo
        self.tail = b""

    def run(self) -> None:
        while True:
            chunk = os.read(self._stream.fileno(), 4096)
            if not chunk:
                return
            if self._echo:
                sys.stderr.buffer.write(chunk)
                sys.stderr.buffer.flush()
            self.tail = (self.tail + chunk)[-STDERR_TAIL_BYTES:]


def _feed_text(stream, text: str) -> None:
    try:
        stream.write(text.encode())
        stream.close()
    except (BrokenPipeError, OSError):
        pass


def stream_speech(args: argparse.Namespace, text: str, output: Path) -> int:
    command = build_tts_command(args)
    if shutil.which(command[0]) is None and not (
        os.path.sep in command[0] and os.access(command[0], os.X_OK)
    ):
        emit("error", args.output, output, "error", 0,
             error=f"tts executable not found: {command[0]}")
        return EXIT_FAILED

    interrupted: list[int] = []
    proc: subprocess.Popen | None = None

    def on_signal(signum, _frame):
        interrupted.append(signum)
        if proc is not None and proc.poll() is None:
            proc.terminate()

    previous_handlers = {
        sig: signal.signal(sig, on_signal)
        for sig in (signal.SIGINT, signal.SIGTERM)
    }
    byte_count = 0
    error: str | None = None
    tts_exit: int | None = None
    fd: int | None = None
    try:
        fd = prepare_output(output, args.force)
        emit("started", args.output, output, "streaming", 0)
        if interrupted:
            error = f"interrupted by signal {interrupted[0]}"
        try:
            if error is None:
                proc = subprocess.Popen(
                    command,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                )
        except OSError as exc:
            error = f"could not start tts: {exc}"
        if proc is not None:
            stderr_tail = _StderrTail(proc.stderr, echo=args.verbose)
            stderr_tail.start()
            writer = threading.Thread(
                target=_feed_text, args=(proc.stdin, text), daemon=True
            )
            writer.start()
            interval = args.update_interval_ms / 1000.0
            last_update = time.monotonic()
            started_at = last_update
            first_byte_at = None
            try:
                while True:
                    chunk = os.read(proc.stdout.fileno(), args.chunk_size)
                    if not chunk:
                        break
                    _write_all(fd, chunk)
                    byte_count += len(chunk)
                    now = time.monotonic()
                    if first_byte_at is None:
                        first_byte_at = now
                        emit("first_byte", args.output, output, "streaming", byte_count,
                             first_byte_ms=round((now - started_at) * 1000))
                    # First bytes go in the sidecar at once so the gadget
                    # can start; after that, throttle the rewrites.
                    if byte_count == len(chunk) or now - last_update >= interval:
                        os.fsync(fd)
                        write_sidecar(output, "streaming", byte_count)
                        last_update = now
                        if args.progress:
                            emit("progress", args.output, output,
                                 "streaming", byte_count)
            except OSError as exc:
                error = f"streaming failed: {exc}"
                if proc.poll() is None:
                    proc.terminate()
            tts_exit = proc.wait()
            stderr_tail.join(timeout=2)
            writer.join(timeout=2)
            if error is None and interrupted:
                error = f"interrupted by signal {interrupted[0]}"
            elif error is None and tts_exit != 0:
                detail = stderr_tail.tail.decode(errors="replace").strip()
                error = f"tts exited {tts_exit}" + (f": {detail}" if detail else "")
            elif error is None and byte_count == 0:
                error = "tts produced no audio"
    finally:
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
        if fd is not None:
            try:
                os.fsync(fd)
            finally:
                os.close(fd)

    if error is not None:
        try:
            write_sidecar(output, "error", byte_count)
        except OSError:
            pass
        extra = {"error": error}
        if tts_exit is not None:
            extra["tts_exit"] = tts_exit
        emit("error", args.output, output, "error", byte_count, **extra)
        if interrupted:
            return 128 + interrupted[0]
        return EXIT_FAILED

    write_sidecar(output, "done", byte_count)
    emit("done", args.output, output, "done", byte_count)
    return EXIT_OK


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Stream tts speech into a growing MP3 plus sidecar JSON "
                    "for the gadget's media.stream_file command.",
    )
    parser.add_argument("-o", "--output", required=True,
                        help="MP3 path to create; sidecar is <output>.json")
    text_group = parser.add_mutually_exclusive_group()
    text_group.add_argument("--text", help="text to speak")
    text_group.add_argument("--text-stdin", action="store_true",
                            help="read the text to speak from stdin "
                                 "(the default when stdin is not a terminal)")
    parser.add_argument("--voice", help="tts voice ID (default: tts's own)")
    parser.add_argument("--language", help="language code (default: tts's own)")
    parser.add_argument("--speed", type=int,
                        help="speech speed, 1-200 (default: tts's own)")
    parser.add_argument("--timeout-secs", type=int,
                        help="tts HTTP timeout in seconds")
    parser.add_argument("--tts", default=os.environ.get("SPEAK_STREAM_TTS", "tts"),
                        help="tts executable (default: $SPEAK_STREAM_TTS or tts)")
    parser.add_argument("--force", action="store_true",
                        help="overwrite an existing MP3/sidecar pair")
    parser.add_argument("--progress", action="store_true",
                        help="also print a JSON progress line per sidecar update")
    parser.add_argument("--verbose", action="store_true",
                        help="echo tts stderr to this tool's stderr")
    parser.add_argument("--update-interval-ms", type=int,
                        default=DEFAULT_UPDATE_INTERVAL_MS,
                        help="minimum ms between sidecar updates after the "
                             f"first chunk (default {DEFAULT_UPDATE_INTERVAL_MS})")
    parser.add_argument("--chunk-size", type=int, default=DEFAULT_CHUNK_SIZE,
                        help=f"stdout read size in bytes (default {DEFAULT_CHUNK_SIZE})")
    args = parser.parse_args(argv)
    if args.speed is not None and not 1 <= args.speed <= 200:
        parser.error("--speed must be between 1 and 200")
    if args.timeout_secs is not None and args.timeout_secs <= 0:
        parser.error("--timeout-secs must be positive")
    if args.update_interval_ms < 0:
        parser.error("--update-interval-ms must not be negative")
    if args.chunk_size <= 0:
        parser.error("--chunk-size must be positive")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    output = Path(args.output).expanduser()
    output = output.absolute()
    if output.suffix.lower() != ".mp3":
        emit("error", args.output, output, "error", 0,
             error=f"output must end in .mp3: {args.output}", refused=True)
        return EXIT_USAGE

    if args.text is not None:
        text = args.text
    elif args.text_stdin or not sys.stdin.isatty():
        text = sys.stdin.read()
    else:
        emit("error", args.output, output, "error", 0,
             error="no text: pass --text or pipe text on stdin", refused=True)
        return EXIT_USAGE
    text = text.strip()
    if not text:
        emit("error", args.output, output, "error", 0,
             error="text is empty", refused=True)
        return EXIT_USAGE

    try:
        return stream_speech(args, text, output)
    except Refused as exc:
        emit("error", args.output, output, "error", 0,
             error=str(exc), refused=True)
        return EXIT_USAGE
    except OSError as exc:
        emit("error", args.output, output, "error", 0, error=str(exc))
        return EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
