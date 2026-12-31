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

"""Live-call state owner (SCDIAG logs, 31 Dec 2026).

Captions and playback arrive in pieces. Each short gap used to fall
back to Working, then Speaking again, restarting the servo owner, and
the red mic ring followed capture eligibility into Working and
Speaking gaps. One reply must hold Speaking through short gaps, and
the ring must mean Listening only.
"""

import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VOICE = (ROOT / "components" / "muse" / "muse_voice.c").read_text()


class CallStateOwnerTest(unittest.TestCase):
    def test_speaking_holds_through_reply_gaps(self):
        self.assertIn("speaking_hold_until = now + 2500000", VOICE)
        self.assertIn('view_why = "reply gap hold"', VOICE)
        # The gap hold sits before the Working/Listening fallback, so a
        # 45-60 ms playback gap cannot flap Speaking->Working->Speaking.
        self.assertLess(VOICE.index('"reply gap hold"'),
                        VOICE.index('"assistant busy latch"'))

    def test_speaking_hold_clears_when_reply_owner_ends(self):
        # Server hold, say-again and barge-in flush each clear the hold.
        self.assertGreaterEqual(VOICE.count("speaking_hold_until = 0;"), 4)  # heard, hold, say-again, flush

    def test_mic_ring_only_in_listening(self):
        self.assertIn(
            "bool ring = muse_voice_call_view() == MUSE_VOICE_VIEW_LISTENING &&",
            VOICE)
        # The 800 ms Listening bridge is preserved inside the gate.
        self.assertIn("now < ring_hold_until", VOICE)

    def test_scdiag_kept_with_speaking_hold(self):
        self.assertIn("hold_ms=%lld", VOICE)  # short label: SCDIAG field buffer is 191 chars
        self.assertIn('SCDIAG("call_view"', VOICE)
        self.assertIn('SCDIAG("mic_ring"', VOICE)


if __name__ == "__main__":
    unittest.main()
