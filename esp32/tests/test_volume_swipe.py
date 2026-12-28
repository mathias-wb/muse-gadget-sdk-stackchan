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

"""Exercise the production volume/brightness swipe recognizer without ESP-IDF or a display."""
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include "muse_volume_swipe.h"

int main(void) {
    const int heights[] = {128, 240, 320, 466, 800};
    for (unsigned i = 0; i < sizeof(heights) / sizeof(heights[0]); i++) {
        int h = heights[i], span = h * 3 / 4;
        muse_volume_swipe_t s;
        muse_volume_swipe_begin(&s, 50, h / 2, h, 50);
        assert(!muse_volume_swipe_move(&s, 52, h / 2 - 2));
        assert(!s.claimed && s.value == 50); /* jitter and taps */
        assert(muse_volume_swipe_move(&s, 50, h / 2 - span / 4));
        assert(s.value >= 74 && s.value <= 75); /* up */
        assert(muse_volume_swipe_move(&s, 50, h / 2 + span / 4));
        assert(s.value >= 25 && s.value <= 26); /* reverse down */
        assert(muse_volume_swipe_move(&s, 50, h / 2 - span));
        assert(s.value == 100);
        assert(muse_volume_swipe_move(&s, 50, h / 2 - span + span / 10));
        assert(s.value < 100); /* no dead travel after saturation */
        assert(muse_volume_swipe_move(&s, 50, h / 2 + span));
        assert(s.value == 0);

        muse_volume_swipe_begin(&s, 50, h / 2, h, 50);
        assert(!muse_volume_swipe_move(&s, 50 + s.threshold * 2, h / 2 - 1));
        assert(!s.tracking && !s.claimed);
        assert(!muse_volume_swipe_move(&s, 50, 0)); /* horizontal stays rejected */
        assert(s.value == 50);

        muse_volume_swipe_begin(&s, 50, h / 2, h, 50);
        assert(!muse_volume_swipe_move(&s, 50 + s.threshold, h / 2 - s.threshold));
        assert(!s.claimed); /* ambiguous diagonal does not change volume */
        s.tracking = false;
        assert(!muse_volume_swipe_move(&s, 50, 0)); /* cancelled/finished touch */
    }
    /* Stack-Chan's split screen (320 wide): left half volume, right half
     * brightness, by where the finger went down. */
    assert(muse_swipe_side(0, 320) == MUSE_SWIPE_LEFT);
    assert(muse_swipe_side(159, 320) == MUSE_SWIPE_LEFT);
    assert(muse_swipe_side(160, 320) == MUSE_SWIPE_RIGHT);
    assert(muse_swipe_side(319, 320) == MUSE_SWIPE_RIGHT);

    /* Brightness mirrors the volume feel over its slider's range (floor
     * 10..100): same span for the whole range, steps of 1, up increases,
     * clamped at the floor so the screen never goes black, and reversing
     * off the floor responds at once. */
    muse_volume_swipe_t b;
    int span = 240 * 3 / 4;
    muse_volume_swipe_begin_range(&b, 240, 120, 240, 10, 100, 55);
    assert(!muse_volume_swipe_move(&b, 242, 118)); /* jitter/tap */
    assert(muse_volume_swipe_move(&b, 240, 120 - span / 2));
    assert(b.value >= 99 && b.value <= 100); /* half the span: half the range up */
    assert(muse_volume_swipe_move(&b, 240, 120 + span));
    assert(b.value == 10); /* the floor, never below */
    assert(muse_volume_swipe_move(&b, 240, 120 + span - span / 9));
    assert(b.value > 10); /* no dead travel after the floor */
    muse_volume_swipe_begin_range(&b, 240, 120, 240, 10, 100, 5);
    assert(b.value == 10); /* a start below the floor is clamped into it */
    /* A horizontal-dominant drag on the right half is rejected whole, as
     * on the left: page swipes keep it. */
    muse_volume_swipe_begin_range(&b, 240, 120, 240, 10, 100, 55);
    assert(!muse_volume_swipe_move(&b, 240 + b.threshold * 2, 119));
    assert(!b.tracking && !b.claimed && b.value == 55);
    return 0;
}
'''


class SplitSwipeSource(unittest.TestCase):
    """The face handler's split wiring (muse_ui.c has no host build here):
    Stack-Chan only, side by touch-down, brightness preview/persist, and
    the release/speaker/chirp guards the review asked for."""

    @classmethod
    def setUpClass(cls):
        cls.ui = (ROOT / "components/muse/muse_ui.c").read_text()

    def test_split_is_stackchan_only_and_side_decides(self):
        self.assertIn("#if CONFIG_MUSE_BOARD_M5STACK_STACKCHAN\n#define SWIPE_SPLIT 1", self.ui)
        self.assertIn("s_swipe_brightness = SWIPE_SPLIT && muse_swipe_side(point.x, s_w) == MUSE_SWIPE_RIGHT", self.ui)
        self.assertIn("muse_settings_brightness_min(), 100", self.ui)

    def test_brightness_previews_and_persists_on_release(self):
        self.assertIn("muse_ui_preview_brightness(s_volume_swipe.value)", self.ui)
        self.assertIn("muse_settings_set_brightness(s_volume_swipe.value)", self.ui)
        self.assertIn("muse_ui_preview_brightness(-1)", self.ui)

    def test_release_speaker_and_chirp_guards(self):
        self.assertIn("finish_volume_swipe(volume_swipe_allowed())", self.ui)
        self.assertIn("if (SWIPE_SPLIT && changed)", self.ui)
        pressing = self.ui[self.ui.index("case LV_EVENT_PRESSING:"):self.ui.index("case LV_EVENT_LONG_PRESSED:")]
        self.assertNotIn("muse_settings_set_speaker_on", pressing)   # deferred to commit
        self.assertNotIn("muse_settings_set_volume", pressing)       # no flash per sample
        self.assertNotIn("muse_settings_set_brightness", pressing)
        # The chrome tick keeps the drag's speaker preview, not the setting.
        self.assertIn("s_volume_swiping && !s_swipe_brightness ? s_swipe_speaker_live", self.ui)


class VolumeSwipe(unittest.TestCase):
    def test_direction_limits_reversal_and_screen_sizes(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "volume_swipe.c"
            binary = Path(tmp) / "volume_swipe"
            source.write_text(HARNESS)
            subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11",
                            "-Wall", "-Wextra", "-Werror", *sanitizer_flags(kinds="undefined"),
                            "-I", str(ROOT / "components/muse"), str(source),
                            "-o", str(binary)], check=True, capture_output=True)
            subprocess.run([str(binary)], check=True)
