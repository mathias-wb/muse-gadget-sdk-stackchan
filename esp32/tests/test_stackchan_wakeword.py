# Copyright (c) Meta Platforms, Inc. and affiliates.
# Licensed under the Apache License, Version 2.0.
"""Stack-Chan Hey Muse: overlay, programmable quiet hours, acknowledgement."""
import os, re, shlex, subprocess, tempfile, unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
def read(*p): return (ROOT.joinpath(*p)).read_text()

class StackChanWakeWordTest(unittest.TestCase):
    def test_overlay_low_sensitivity_quiet_and_timeouts(self):
        cfg = read("devices", "sdkconfig.muse-m5stack-stackchan-wakeword")
        for line in [
            "CONFIG_MUSE_WAKEWORD_SENSITIVITY_LOW=y",
            "CONFIG_MUSE_WAKEWORD_START_TIMEOUT_MS=5000",
            "CONFIG_MUSE_WAKEWORD_END_SILENCE_MS=1200",
            "CONFIG_MUSE_WAKEWORD_MAX_CAPTURE_MS=15000",
            "CONFIG_MUSE_WAKEWORD_QUIET_HOURS=y",
            "CONFIG_MUSE_WAKEWORD_QUIET_START_HOUR=22",
            "CONFIG_MUSE_WAKEWORD_QUIET_END_HOUR=7",
            "CONFIG_ESP_WIFI_STATIC_TX_BUFFER_NUM=5",
        ]:
            self.assertRegex(cfg, rf"(?m)^{re.escape(line)}$")
        # Compiling in is the generic overlay's job; listening stays opt-in.
        self.assertNotIn("CONFIG_MUSE_WAKEWORD_ENABLE=y", cfg)
        self.assertIn("off by default", cfg)
        board = read("tools", "muse", "board.sh")
        self.assertIn("devices/sdkconfig.muse-$profile-wakeword", board)
        self.assertIn("stackchan) profile=m5stack-stackchan", board)

    def test_quiet_hour_helper_wraps_midnight(self):
        header = read("components", "muse_wakeword", "include", "muse_wakeword.h")
        fn = header[header.index("typedef struct muse_wakeword_quiet_hours"):]
        fn = fn[:fn.index("typedef struct {\n    ww_event_t event;")]
        harness = "#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n" + fn + r"""
int main(void) {
    muse_wakeword_quiet_hours_t q = {true, 22*60+30, 7*60+15};
    assert(muse_wakeword_quiet_hours_valid(q));
    assert(!muse_wakeword_quiet_minute(22*60+29, q));
    assert(muse_wakeword_quiet_minute(22*60+30, q));
    assert(muse_wakeword_quiet_minute(0, q));
    assert(muse_wakeword_quiet_minute(7*60+14, q));
    assert(!muse_wakeword_quiet_minute(7*60+15, q));
    q.enabled = false;
    assert(muse_wakeword_quiet_hours_valid(q));
    assert(!muse_wakeword_quiet_minute(0, q));
    q = (muse_wakeword_quiet_hours_t){true, 13*60, 13*60};
    assert(!muse_wakeword_quiet_hours_valid(q));
    assert(!muse_wakeword_quiet_minute(13*60, q));
    q = (muse_wakeword_quiet_hours_t){true, 12*60, 14*60};
    assert(muse_wakeword_quiet_minute(13*60, q));
    muse_wakeword_quiet_hours_t out;
    assert(muse_wakeword_quiet_unpack(muse_wakeword_quiet_pack(q), &out));
    assert(out.enabled && out.start_min == 720 && out.end_min == 840);
    assert(!muse_wakeword_quiet_unpack(0, &out));
    assert(muse_wakeword_quiet_hour(22, 22, 7));
    assert(!muse_wakeword_quiet_hour(7, 22, 7));
    return 0;
}
"""
        cc = shlex.split(os.environ.get("CC", "cc"))
        with tempfile.TemporaryDirectory() as tmp:
            src, exe = Path(tmp)/"q.c", Path(tmp)/"q"
            src.write_text(harness)
            built = subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(exe)],
                                   capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            self.assertEqual(subprocess.run([str(exe)]).returncode, 0)

    def test_glue_quiet_pauses_new_wakes_not_capture_or_ptt(self):
        glue = read("components", "muse", "muse_wakeword_glue.c")
        self.assertIn("muse_clock_local(&tm)", glue)
        self.assertIn("core_state == MUSE_WW_CAPTURING", glue)
        self.assertIn("push-to-talk unchanged", glue)
        self.assertIn("bool muse_wakeword_armed(void)", glue)
        voice = read("components", "muse", "muse_voice.c")
        self.assertIn("muse_wakeword_enabled() && !muse_wakeword_quiet()", voice)

    def test_board_acknowledges_armed_wake(self):
        board = read("components", "muse", "boards", "board_m5stack_stackchan.c")
        self.assertIn('#include "muse_wakeword_glue.h"', board)
        self.assertIn("muse_wakeword_armed() && !low_battery", board)
        self.assertIn("HEY MUSE HEARD", read("devices", "m5stack-stackchan.md"))

    def test_quiet_hours_programmable_in_settings(self):
        settings = read("components", "muse", "muse_settings.c")
        for phrase in ["MUSE_SETTINGS_KEY_WAKEWORD_QUIET", "nvs_get_u32", "nvs_set_u32",
                       "CONFIG_MUSE_WAKEWORD_QUIET_START_HOUR * 60",
                       "CONFIG_MUSE_WAKEWORD_QUIET_END_HOUR * 60",
                       "muse_wakeword_quiet_hours_valid(q)"]:
            self.assertIn(phrase, settings)
        ui = read("components", "muse", "muse_settings_ui.c")
        for phrase in ['switch_row(list, "Quiet hours"', '"Quiet starts"', '"Quiet ends"',
                       "0, 95", "Start and end must differ", "Quiet now until",
                       "muse_settings_set_wakeword_quiet_hours"]:
            self.assertIn(phrase, ui)
        glue = read("components", "muse", "muse_wakeword_glue.c")
        self.assertIn("muse_settings_wakeword_quiet_hours()", glue)
        self.assertIn("muse_wakeword_quiet_minute(tm.tm_hour * 60 + tm.tm_min, q)", glue)
        self.assertIn("s_quiet_recheck", glue)
        self.assertIn("quiet_start", read("components", "muse", "muse_input.c"))

    def test_docs_privacy_and_no_call_streaming(self):
        doc = read("devices", "m5stack-stackchan.md")
        for phrase in ["MUSE_WAKEWORD=1", "Settings > Sound > Wake word",
                       "false wake with no speech sends nothing",
                       "does not add", "22:00-07:00", "Settings > Sound > Quiet hours", "quarter-hour"]:
            self.assertIn(phrase, doc)

if __name__ == "__main__":
    unittest.main()
