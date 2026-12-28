# Copyright (c) Meta Platforms, Inc. and affiliates.
# Licensed under the Apache License, Version 2.0.
"""Stack-Chan Hey Muse: overlay, quiet hours, Voice replies, acknowledgement."""
import os, re, shlex, subprocess, tempfile, unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
def read(*p): return (ROOT.joinpath(*p)).read_text()

class StackChanWakeWordTest(unittest.TestCase):
    def test_overlay_high_sensitivity_quiet_and_timeouts(self):
        cfg = read("devices", "sdkconfig.muse-m5stack-stackchan-wakeword")
        for line in [
            "CONFIG_MUSE_WAKEWORD_SENSITIVITY_HIGH=y",
            "CONFIG_MUSE_WAKEWORD_START_TIMEOUT_MS=5000",
            "CONFIG_MUSE_WAKEWORD_END_SILENCE_MS=2000",
            "CONFIG_MUSE_WAKEWORD_MAX_CAPTURE_MS=30000",
            "CONFIG_MUSE_WAKEWORD_QUIET_HOURS=y",
            "CONFIG_MUSE_WAKEWORD_QUIET_START_HOUR=22",
            "CONFIG_MUSE_WAKEWORD_QUIET_END_HOUR=7",
            "CONFIG_ESP_WIFI_STATIC_TX_BUFFER_NUM=5",
        ]:
            self.assertRegex(cfg, rf"(?m)^{re.escape(line)}$")
        # Compiling in is the generic overlay's job; listening stays opt-in.
        self.assertNotIn("CONFIG_MUSE_WAKEWORD_ENABLE=y", cfg)
        self.assertIn("off by default", cfg)
        glue = read("components", "muse", "muse_wakeword_glue.c")
        self.assertIn("muse_wakeword_voiced_filter_tick", glue)
        self.assertIn("ignored short voiced run", glue)
        self.assertIn("wake phrase itself must not open the capture", glue)
        self.assertIn("end of speech", glue)
        self.assertIn("wake diag: end=%s", glue)
        self.assertIn("speech_candidate", glue)
        self.assertIn("xStreamBufferBytesAvailable(s_tap) == 0", glue)
        voice = read("components", "muse", "muse_voice.c")
        self.assertIn("can_record(synthetic)", voice)
        self.assertIn("CONFIG_MUSE_WAKEWORD_MAX_CAPTURE_MS", voice)
        self.assertIn("s_rec_cap", voice)
        session = read("components", "muse", "muse_chat_session.cpp")
        self.assertIn("CONFIG_MUSE_WAKEWORD_MAX_CAPTURE_MS + 3000", session)
        self.assertIn("voice note upload cap reached", session)
        board = read("components", "muse", "boards", "board_m5stack_stackchan.c")
        self.assertIn("wake_blue_takeover", board)
        self.assertIn("wake_turn_seen", board)
        board = read("tools", "muse", "board.sh")
        self.assertIn("devices/sdkconfig.muse-$profile-wakeword", board)
        self.assertIn("stackchan) profile=m5stack-stackchan", board)

    def test_voiced_filter_rejects_click_ringing(self):
        harness = r'''
#include <assert.h>
#include <string.h>
#include "muse_wakeword.h"
int main(void) {
    muse_wakeword_voiced_filter_t f = {0};
    /* A click ringing for five chunks never confirms speech. */
    for (int i = 0; i < 5; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 2400 >> i, 6000 >> i, 512, 10));
    }
    assert(!muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    /* A longer decaying ring still does not confirm at ten chunks. */
    memset(&f, 0, sizeof(f));
    for (int i = 0; i < 12; i++) {
        uint32_t rms = 4000 - (uint32_t)i * 280;
        assert(!muse_wakeword_voiced_filter_tick(&f, rms, rms * 2, 512, 10));
    }
    assert(!muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    /* Sustained speech confirms on the tenth chunk and bridges word
     * gaps inside the 300 ms hangover, then releases. */
    memset(&f, 0, sizeof(f));
    for (int i = 0; i < 9; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    }
    assert(muse_wakeword_voiced_filter_tick(&f, 1100, 3300, 512, 10));
    for (int i = 0; i < 14; i++) {
        assert(muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    }
    assert(muse_wakeword_voiced_filter_tick(&f, 1000, 3000, 512, 10));
    for (int i = 0; i < 14; i++) {
        assert(muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    }
    assert(!muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    /* Continuous speech after a longer dip: syllables vary and dip
     * under the threshold, so resumed speech confirms from ten
     * voiced chunks with brief gaps, not ten consecutive chunks. */
    memset(&f, 0, sizeof(f));
    {
        static const uint32_t speech[] = {
            2400, 1800, 700, 100, 100, 1600, 900, 2200, 600, 100,
            100, 100, 1400, 800, 2000, 700, 100, 1500, 1000, 1800,
        };
        int confirmed = -1;
        for (unsigned i = 0; i < sizeof(speech) / sizeof(speech[0]); i++) {
            if (muse_wakeword_voiced_filter_tick(&f, speech[i], speech[i] * 3, 512, 10)) {
                confirmed = (int)i;
                break;
            }
        }
        assert(confirmed >= 0 && confirmed < 20);
    }
    /* A loud first syllable then quieter sustained speech still
     * confirms, from the fresh candidate if not the first window. */
    memset(&f, 0, sizeof(f));
    {
        int confirmed = -1;
        for (int i = 0; i < 40; i++) {
            uint32_t rms = i == 0 ? 3200 : 900;
            if (muse_wakeword_voiced_filter_tick(&f, rms, rms * 3, 512, 10)) {
                confirmed = i;
                break;
            }
        }
        assert(confirmed >= 0 && confirmed < 40);
    }
    /* A candidate separated by a longer gap does not accumulate. */
    memset(&f, 0, sizeof(f));
    for (int i = 0; i < 9; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    }
    for (int i = 0; i < 5; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    }
    assert(f.run_chunks == 0);
    assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    /* An impulse chunk does not start a run. */
    memset(&f, 0, sizeof(f));
    assert(!muse_wakeword_voiced_filter_tick(&f, 1000, 20000, 512, 10));
    assert(f.run_chunks == 0);
    /* A short first command confirms in three chunks when armed. */
    memset(&f, 0, sizeof(f));
    assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 3));
    assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 3));
    assert(muse_wakeword_voiced_filter_tick(&f, 1100, 3300, 512, 3));
    /* A loud onset then quieter speech still starts promptly. */
    memset(&f, 0, sizeof(f));
    assert(!muse_wakeword_voiced_filter_tick(&f, 3200, 9600, 512, 3));
    assert(!muse_wakeword_voiced_filter_tick(&f, 900, 2700, 512, 3));
    assert(!muse_wakeword_voiced_filter_tick(&f, 900, 2700, 512, 3));
    assert(!muse_wakeword_voiced_filter_tick(&f, 900, 2700, 512, 3));
    assert(muse_wakeword_voiced_filter_tick(&f, 900, 2700, 512, 3));
    /* Intermittent counting: two short non-decaying bursts inside
     * 1.5 s confirm resumed speech on the second burst, although
     * neither burst reaches the ten-chunk resume rule alone. */
    memset(&f, 0, sizeof(f));
    for (int i = 0; i < 6; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    }
    for (int i = 0; i < 25; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    }
    for (int i = 0; i < 3; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    }
    assert(muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    /* The same bursts too far apart do not confirm. */
    memset(&f, 0, sizeof(f));
    for (int i = 0; i < 6; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    }
    for (int i = 0; i < 90; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    }
    for (int i = 0; i < 6; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 1200, 3600, 512, 10));
    }
    /* A decaying ring burst does not count as the first intermittent
     * burst, even when a quiet sustained burst follows it. */
    memset(&f, 0, sizeof(f));
    {
        static const uint32_t ring[] = {4000, 3000, 2200, 1600, 1100, 700};
        for (unsigned i = 0; i < sizeof(ring) / sizeof(ring[0]); i++) {
            assert(!muse_wakeword_voiced_filter_tick(&f, ring[i], ring[i] * 2, 512, 10));
        }
    }
    for (int i = 0; i < 10; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 100, 200, 512, 10));
    }
    for (int i = 0; i < 6; i++) {
        assert(!muse_wakeword_voiced_filter_tick(&f, 600, 1800, 512, 10));
    }
    /* Delayed command through the real filter: speech onset in the
     * last chunks before the armed deadline confirms after it. The
     * candidate derivation mirrors the glue (run >= 1 while armed). */
    {
        muse_wakeword_config_t cfg = {
            .start_timeout_chunks = 10, .end_silence_chunks = 5,
            .max_capture_chunks = 100, .energy_endpointing = true,
        };
        muse_wakeword_core_t core;
        muse_wakeword_core_init(&core, &cfg);
        muse_wakeword_voiced_filter_t filter = {0};
        muse_wakeword_input_t wake = {.enabled = true, .event = WW_EVENT_WAKE};
        muse_wakeword_input_t quiet = {.enabled = true};
        assert(muse_wakeword_core_tick(&core, &wake) == MUSE_WW_ACTION_NONE);
        for (int i = 0; i < 9; i++) {
            assert(muse_wakeword_core_tick(&core, &quiet) == MUSE_WW_ACTION_NONE);
        }
        uint32_t act = MUSE_WW_ACTION_NONE;
        for (int i = 0; i < 3; i++) {
            bool voiced = muse_wakeword_voiced_filter_tick(
                &filter, 1200, 3600, 512, MUSE_WAKEWORD_VOICED_START_CHUNKS);
            muse_wakeword_input_t in = {
                .enabled = true, .voiced = voiced,
                .speech_candidate = !voiced && filter.run_chunks >= 1,
            };
            act = muse_wakeword_core_tick(&core, &in);
        }
        assert(act == MUSE_WW_ACTION_POST_PTT_DOWN);
        assert(core.armed_grace_chunks > 0);
    }
    /* Delayed command: a candidate that starts before the armed
     * deadline pauses that deadline for a bounded grace, then a
     * confirmed command still opens the capture. */
    {
        muse_wakeword_config_t cfg = {
            .start_timeout_chunks = 10, .end_silence_chunks = 5,
            .max_capture_chunks = 100, .energy_endpointing = true,
        };
        muse_wakeword_core_t core;
        muse_wakeword_core_init(&core, &cfg);
        muse_wakeword_input_t wake = {.enabled = true, .event = WW_EVENT_WAKE};
        muse_wakeword_input_t quiet = {.enabled = true};
        muse_wakeword_input_t candidate = {.enabled = true, .speech_candidate = true};
        muse_wakeword_input_t speech = {.enabled = true, .voiced = true};
        assert(muse_wakeword_core_tick(&core, &wake) == MUSE_WW_ACTION_NONE);
        for (int i = 0; i < 9; i++) {
            assert(muse_wakeword_core_tick(&core, &quiet) == MUSE_WW_ACTION_NONE);
        }
        for (int i = 0; i < 20; i++) {
            assert(muse_wakeword_core_tick(&core, &candidate) == MUSE_WW_ACTION_NONE);
            assert(muse_wakeword_core_state(&core) == MUSE_WW_ARMED);
        }
        assert(muse_wakeword_core_tick(&core, &speech) == MUSE_WW_ACTION_POST_PTT_DOWN);
        /* Candidate bursts pause trailing silence without resetting it. */
        for (int i = 0; i < 4; i++) {
            assert(muse_wakeword_core_tick(&core, &quiet) == MUSE_WW_ACTION_NONE);
        }
        for (int i = 0; i < 10; i++) {
            assert(muse_wakeword_core_tick(&core, &candidate) == MUSE_WW_ACTION_NONE);
            assert(muse_wakeword_core_state(&core) == MUSE_WW_CAPTURING);
        }
        assert(muse_wakeword_core_tick(&core, &quiet) ==
               (MUSE_WW_ACTION_POST_PTT_UP | MUSE_WW_ACTION_SUBMITTED));
    }
    /* Candidate grace is bounded: it cannot hold a wake forever. */
    {
        muse_wakeword_config_t cfg = {
            .start_timeout_chunks = 10, .end_silence_chunks = 5,
            .max_capture_chunks = 100, .energy_endpointing = true,
        };
        muse_wakeword_core_t core;
        muse_wakeword_core_init(&core, &cfg);
        muse_wakeword_input_t wake = {.enabled = true, .event = WW_EVENT_WAKE};
        muse_wakeword_input_t candidate = {.enabled = true, .speech_candidate = true};
        assert(muse_wakeword_core_tick(&core, &wake) == MUSE_WW_ACTION_NONE);
        uint32_t act = MUSE_WW_ACTION_NONE;
        for (int i = 0; i < 70 && act == MUSE_WW_ACTION_NONE; i++) {
            act = muse_wakeword_core_tick(&core, &candidate);
        }
        assert(act == MUSE_WW_ACTION_CANCELLED);
    }
    /* Integrated filter plus core: a raw phrase tail's hangover must
     * not open capture. It cancels at the full 5 s deadline unsent. */
    {
        muse_wakeword_config_t cfg = {.start_timeout_chunks=250,.end_silence_chunks=100,.max_capture_chunks=1500,.energy_endpointing=true};
        const int tails[] = {3, 13, 23};
        for (unsigned t = 0; t < sizeof(tails)/sizeof(tails[0]); t++) {
            muse_wakeword_core_t core; muse_wakeword_core_init(&core,&cfg);
            muse_wakeword_voiced_filter_t filter = {0};
            muse_wakeword_input_t wake={.enabled=true,.event=WW_EVENT_WAKE};
            assert(muse_wakeword_core_tick(&core,&wake)==MUSE_WW_ACTION_NONE);
            uint32_t act=MUSE_WW_ACTION_NONE;
            for(int i=0;i<300 && act==MUSE_WW_ACTION_NONE;i++) {
                bool raw=i<tails[t];
                bool voiced=muse_wakeword_voiced_filter_tick(&filter, raw?1200:100, raw?3600:200, 512, MUSE_WAKEWORD_VOICED_START_CHUNKS);
                muse_wakeword_input_t in={.enabled=true,.voiced=voiced,.voiced_raw=raw,.speech_candidate=!voiced && filter.run_chunks>=1};
                act=muse_wakeword_core_tick(&core,&in);
            }
            assert(act==MUSE_WW_ACTION_CANCELLED);
        }
    }
    /* Long start wait: phrase tail alone must not open capture;
     * delayed speech after a quiet gap does, say-nothing cancels,
     * and sustained immediate speech opens without a gap. */
    {
        muse_wakeword_config_t cfg = {.start_timeout_chunks=250,.end_silence_chunks=100,.max_capture_chunks=1500,.energy_endpointing=true};
        muse_wakeword_core_t core; muse_wakeword_core_init(&core,&cfg);
        muse_wakeword_input_t wake={.enabled=true,.event=WW_EVENT_WAKE}, quiet={.enabled=true}, speech={.enabled=true,.voiced=true,.voiced_raw=true};
        assert(muse_wakeword_core_tick(&core,&wake)==MUSE_WW_ACTION_NONE);
        for(int i=0;i<23;i++) assert(muse_wakeword_core_tick(&core,&speech)==MUSE_WW_ACTION_NONE);
        for(int i=0;i<220;i++) assert(muse_wakeword_core_tick(&core,&quiet)==MUSE_WW_ACTION_NONE);
        assert(muse_wakeword_core_state(&core)==MUSE_WW_ARMED);
        assert(muse_wakeword_core_tick(&core,&speech)==MUSE_WW_ACTION_POST_PTT_DOWN);
        muse_wakeword_core_init(&core,&cfg);
        assert(muse_wakeword_core_tick(&core,&wake)==MUSE_WW_ACTION_NONE);
        for(int i=0;i<23;i++) assert(muse_wakeword_core_tick(&core,&speech)==MUSE_WW_ACTION_NONE);
        uint32_t act=MUSE_WW_ACTION_NONE;
        for(int i=0;i<300 && act==MUSE_WW_ACTION_NONE;i++) act=muse_wakeword_core_tick(&core,&quiet);
        assert(act==MUSE_WW_ACTION_CANCELLED);
        muse_wakeword_core_init(&core,&cfg);
        assert(muse_wakeword_core_tick(&core,&wake)==MUSE_WW_ACTION_NONE);
        act=MUSE_WW_ACTION_NONE;
        for(int i=0;i<34 && act==MUSE_WW_ACTION_NONE;i++) act=muse_wakeword_core_tick(&core,&speech);
        assert(act==MUSE_WW_ACTION_POST_PTT_DOWN);
        /* Short immediate command ending before sustained threshold:
         * speech-then-gap opens from pre-roll. */
        muse_wakeword_core_init(&core,&cfg);
        assert(muse_wakeword_core_tick(&core,&wake)==MUSE_WW_ACTION_NONE);
        for(int i=0;i<28;i++) assert(muse_wakeword_core_tick(&core,&speech)==MUSE_WW_ACTION_NONE);
        act=MUSE_WW_ACTION_NONE;
        for(int i=0;i<15 && act==MUSE_WW_ACTION_NONE;i++) act=muse_wakeword_core_tick(&core,&quiet);
        assert(act==MUSE_WW_ACTION_POST_PTT_DOWN);
    }
    /* An exponentially decaying ring does not confirm either. */
    memset(&f, 0, sizeof(f));
    {
        uint32_t rms = 4000;
        for (int i = 0; i < 12; i++) {
            assert(!muse_wakeword_voiced_filter_tick(&f, rms, rms * 2, 512, 10));
            rms = rms * 9 / 10;
        }
    }
    return 0;
}
'''
        cc = shlex.split(os.environ.get("CC", "cc"))
        with tempfile.TemporaryDirectory() as tmp:
            src, exe = Path(tmp)/"v.c", Path(tmp)/"v"
            src.write_text(harness)
            built = subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                                    "-I", str(ROOT/"components"/"muse_wakeword"/"include"),
                                    str(src), str(ROOT/"components"/"muse_wakeword"/"muse_wakeword_core.c"),
                                    "-o", str(exe)], capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            self.assertEqual(subprocess.run([str(exe)]).returncode, 0)

    def test_quiet_hour_helper_wraps_midnight(self):
        header = read("components", "muse_wakeword", "include", "muse_wakeword.h")
        fn = header[header.index("typedef struct muse_wakeword_quiet_hours"):]
        fn = fn[:fn.index("typedef struct {\n    ww_event_t event;")]
        harness = "#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n" + fn + r"""
int main(void) {
    muse_wakeword_quiet_hours_t q = {true, 22*60+30, 7*60+15, false};
    assert(muse_wakeword_quiet_hours_valid(q));
    assert(!muse_wakeword_quiet_minute(22*60+29, q));
    assert(muse_wakeword_quiet_minute(22*60+30, q));
    assert(muse_wakeword_quiet_minute(0, q));
    assert(muse_wakeword_quiet_minute(7*60+14, q));
    assert(!muse_wakeword_quiet_minute(7*60+15, q));
    q.enabled = false;
    assert(muse_wakeword_quiet_hours_valid(q));
    assert(!muse_wakeword_quiet_minute(0, q));
    q = (muse_wakeword_quiet_hours_t){true, 13*60, 13*60, false};
    assert(!muse_wakeword_quiet_hours_valid(q));
    assert(!muse_wakeword_quiet_minute(13*60, q));
    q = (muse_wakeword_quiet_hours_t){true, 12*60, 14*60, false};
    assert(muse_wakeword_quiet_minute(13*60, q));
    muse_wakeword_quiet_hours_t out;
    assert(muse_wakeword_quiet_unpack(muse_wakeword_quiet_pack(q), &out));
    assert(out.enabled && out.start_min == 720 && out.end_min == 840 && !out.speak_override);
    q.speak_override = true;
    assert(muse_wakeword_quiet_unpack(muse_wakeword_quiet_pack(q), &out));
    assert(out.speak_override);
    /* A record packed before the override existed: spare bit clear. */
    uint32_t old_packed = (0x51u << 24) | (1u << 23) | ((uint32_t)720 << 11) | 840;
    assert(muse_wakeword_quiet_unpack(old_packed, &out) && !out.speak_override);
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

    def test_glue_quiet_never_pauses_wake_capture_or_ptt(self):
        glue = read("components", "muse", "muse_wakeword_glue.c")
        self.assertIn("bool wanted = s_enabled;", glue)
        self.assertNotIn("s_enabled && !quiet", glue)
        self.assertIn("Hey Muse still listens", glue)
        self.assertIn("quiet_speech_muted", glue)
        self.assertIn("voice_replies", glue)
        self.assertIn("bool muse_wakeword_armed(void)", glue)
        settings = read("components", "muse", "muse_settings.c")
        self.assertIn("muse_clock_local(&tm)", settings)
        clock = read("components", "muse", "muse_clock.c")
        self.assertIn("muse_clock_ensure_sntp", clock)
        self.assertIn("1704067200000LL", clock)
        self.assertIn("london_offset_min", clock)
        self.assertIn("muse_clock_ensure_sntp()", glue)
        ui = read("components", "muse", "muse_settings_ui.c")
        self.assertIn("lv_slider_set_value(sl, saved_min / 15", ui)
        self.assertIn("lv_obj_set_ext_click_area(quiet_sliders[i], 24)", ui)
        self.assertIn("muse_settings_quiet_speech_muted", settings)
        voice = read("components", "muse", "muse_voice.c")
        self.assertIn("muse_wakeword_enabled()", voice)
        self.assertNotIn("muse_wakeword_enabled() && !muse_wakeword_quiet()", voice)

    def test_board_acknowledges_armed_wake(self):
        board = read("components", "muse", "boards", "board_m5stack_stackchan.c")
        self.assertIn('#include "muse_wakeword_glue.h"', board)
        self.assertIn("bool wake_armed = muse_wakeword_armed();", board)
        self.assertIn("wake_armed && quiet_hours", board)
        self.assertIn("wake_armed && !quiet_hours", board)
        self.assertIn("quiet_dim_rgb", board)
        self.assertIn("quiet hours: head moves are paused", board)
        self.assertIn("HEY MUSE HEARD", read("devices", "m5stack-stackchan.md"))

    def test_wake_ack_variants_one_in_four(self):
        header = read("components", "muse", "boards", "stackchan_animations", "wake.h")
        harness = header.replace("#pragma once", "") + r"""
#include <assert.h>
int main(void) {
    /* The mixed bucket is uniform: about one draw in four is ack,
     * and the choice does not rest on the draw's low bits (draws
     * sharing low bits land in different buckets). */
    int acks = 0;
    for (uint32_t d = 0; d < 100000; d++) {
        acks += sc_wake_variant_choose(d) == SC_WAKE_ACK;
    }
    assert(acks > 23000 && acks < 27000);
    assert(sc_wake_variant_bucket(0) != sc_wake_variant_bucket(4));
    assert(sc_wake_variant_choose(0) == SC_WAKE_ACK);
    assert(sc_wake_variant_choose(1) == SC_WAKE_CURIOUS);
    assert(sc_wake_variant_choose(2) == SC_WAKE_CURIOUS);
    assert(sc_wake_variant_choose(3) == SC_WAKE_CURIOUS);
    /* Shuffled bag: exactly one ack in each block of four eligible wakes,
     * whatever the draws, so a long curious run cannot happen. The worst
     * run across a block boundary is six (ack first, then ack last). */
    for (uint32_t seed = 0; seed < 500; seed++) {
        sc_wake_bag_t bag = {0};
        int run = 0, worst = 0;
        for (int block = 0; block < 25; block++) {
            int block_acks = 0;
            for (int i = 0; i < 4; i++) {
                uint32_t draw = seed * 2654435761u + (uint32_t)(block * 4 + i) * 40503u;
                if (sc_wake_bag_choose(&bag, draw) == SC_WAKE_ACK) {
                    block_acks++;
                    run = 0;
                } else if (++run > worst) {
                    worst = run;
                }
            }
            assert(block_acks == 1);
        }
        assert(worst <= 6);
    }
    /* Every ack slot occurs: draws 0..3 put the ack in each position. */
    for (uint32_t d = 0; d < 4; d++) {
        sc_wake_bag_t bag = {0};
        int at = -1;
        for (int i = 0; i < 4; i++) {
            if (sc_wake_bag_choose(&bag, d) == SC_WAKE_ACK) at = i;
        }
        assert(at == (int)sc_wake_variant_bucket(d));
    }
    /* Both up-left; curious further, yaw -25/pitch +10 in raw steps. */
    assert(SC_WAKE_ACK_YAW_STEPS == -58 && SC_WAKE_ACK_PITCH_STEPS == 26);
    assert(SC_WAKE_CURIOUS_YAW_STEPS == -80 && SC_WAKE_CURIOUS_PITCH_STEPS == 32);
    /* Curious eases: still at start, done at 700 ms, monotonic. */
    assert(sc_wake_curious_ease(0) == 0.0f);
    assert(sc_wake_curious_ease(-5) == 0.0f);
    assert(sc_wake_curious_ease(SC_WAKE_CURIOUS_MS) == 1.0f);
    assert(sc_wake_curious_ease(100000) == 1.0f);
    float prev = 0.0f;
    for (int ms = 0; ms <= SC_WAKE_CURIOUS_MS; ms += 35) {
        float e = sc_wake_curious_ease(ms);
        assert(e >= prev && e <= 1.0f);
        prev = e;
    }
    assert(sc_wake_lerp(460, 380, 0.0f) == 460);
    assert(sc_wake_lerp(460, 380, 1.0f) == 380);
    assert(sc_wake_lerp(690, 722, 1.0f) == 722);
    /* Ack: bright blue pulse decaying to a 30% afterglow hold. */
    assert(SC_WAKE_ACK_AFTERGLOW_PERCENT == 30);
    assert(SC_WAKE_ACK_DECAY_MS == 900 && SC_WAKE_ACK_FADE_MS == 700);
    assert(sc_wake_ack_level_percent(-5) == 100);
    assert(sc_wake_ack_level_percent(0) == 100);
    assert(sc_wake_ack_level_percent(SC_WAKE_ACK_DECAY_MS / 2) == 65);
    assert(sc_wake_ack_level_percent(SC_WAKE_ACK_DECAY_MS) == 30);
    assert(sc_wake_ack_level_percent(100000) == 30);   /* holds, never pulses again */
    int prev_level = 100;
    for (int ms = 0; ms <= SC_WAKE_ACK_DECAY_MS; ms += 30) {
        int level = sc_wake_ack_level_percent(ms);
        assert(level <= prev_level && level >= 30);
        prev_level = level;
    }
    /* Fade as the head eases back: from the hold, or mid-decay, to dark. */
    assert(sc_wake_ack_fade_percent(30, -5) == 30);
    assert(sc_wake_ack_fade_percent(30, 0) == 30);
    assert(sc_wake_ack_fade_percent(30, SC_WAKE_ACK_FADE_MS / 2) == 15);
    assert(sc_wake_ack_fade_percent(30, SC_WAKE_ACK_FADE_MS) == 0);
    assert(sc_wake_ack_fade_percent(30, 100000) == 0);
    assert(sc_wake_ack_fade_percent(100, SC_WAKE_ACK_FADE_MS / 2) == 50);
    assert(sc_wake_ack_fade_percent(999, 0) == 100);
    assert(sc_wake_ack_fade_percent(-9, 0) == 0);
    uint8_t r, g, b;
    sc_wake_ack_rgb(100, &r, &g, &b);
    assert(r == 26 && g == 44 && b == 255 && g < b);
    sc_wake_ack_rgb(SC_WAKE_ACK_AFTERGLOW_PERCENT, &r, &g, &b);
    assert(r == 8 && g == 13 && b == 77);   /* exactly 30% of the peak, rounded */
    sc_wake_ack_rgb(0, &r, &g, &b);
    assert(r == 0 && g == 0 && b == 0);
    /* Curious peaceful wave unchanged, and dimmer than the ack peak. */
    sc_wake_curious_rgb(1.0f, &r, &g, &b);
    assert(r == 13 && g == 22 && b == 130 && g < b);
    sc_wake_curious_rgb(0.0f, &r, &g, &b);
    assert(r == 6 && g == 11 && b == 61);
    /* Out-of-range levels/phases clamp, never wrap. */
    sc_wake_ack_rgb(999, &r, &g, &b); assert(r == 26 && g == 44 && b == 255);
    sc_wake_ack_rgb(-9, &r, &g, &b); assert(r == 0 && g == 0 && b == 0);
    sc_wake_curious_rgb(-9.0f, &r, &g, &b); assert(r == 6 && g == 11 && b == 61);
    return 0;
}
"""
        cc = shlex.split(os.environ.get("CC", "cc"))
        with tempfile.TemporaryDirectory() as tmp:
            src, exe = Path(tmp)/"w.c", Path(tmp)/"w"
            src.write_text(harness)
            built = subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                                    "-Wformat-truncation=2", str(src), "-o", str(exe)],
                                   capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            self.assertEqual(subprocess.run([str(exe)]).returncode, 0)
        board = read("components", "muse", "boards", "board_m5stack_stackchan.c")
        for phrase in ["sc_wake_bag_choose(&s_wake_bag, draw)", "esp_random()",
                       "s_wake_bag.ack_slot", "wake_armed_was",
                       "animation_pose_target(wake_animation",
                       "wake_animation->live_rgb", "wake_animation->live_pose",
                       "sc_wake_ack_level_percent", "sc_wake_ack_fade_percent",
                       "wake_ack_lit", "wake_curious_lit", "wake_ack_fading",
                       "wake_ack_count", "unread_masked",
                       "wake_armed && unread", "low_battery || unread",
                       "MUSE_MODE_ERROR || mode == MUSE_MODE_OFF",
                       "wake_armed && quiet_hours", "wake_armed_in_quiet",
                       "ptt_lights_only", "leds_frame_pattern"]:
            self.assertIn(phrase, board)
        self.assertNotIn("leds_pattern(0, 4, QUIET_LED_MAX)", board)

    def test_quiet_hours_programmable_in_settings(self):
        settings = read("components", "muse", "muse_settings.c")
        for phrase in ["MUSE_SETTINGS_KEY_WAKEWORD_QUIET", "nvs_get_u32", "nvs_set_u32",
                       "CONFIG_MUSE_WAKEWORD_QUIET_START_HOUR * 60",
                       "CONFIG_MUSE_WAKEWORD_QUIET_END_HOUR * 60",
                       "muse_wakeword_quiet_hours_valid(q)",
                       "muse_settings_voice_replies", "muse_settings_set_voice_replies",
                       "muse_settings_voice_replies_muted"]:
            self.assertIn(phrase, settings)
        self.assertIn("voice_reply", read("components", "muse", "muse_owner_keys.h"))
        ui = read("components", "muse", "muse_settings_ui.c")
        for phrase in ['switch_row(list, "Quiet hours"', '"Quiet starts"', '"Quiet ends"',
                       'switch_row(list, "Voice replies"', 'switch_row(list, "Speak in quiet hours"',
                       "no spoken voice at all", "Hey Muse still listens",
                       "0, 95", "Start and end must differ", "Quiet now until",
                       "muse_settings_set_wakeword_quiet_hours",
                       "muse_settings_set_voice_replies"]:
            self.assertIn(phrase, ui)
        glue = read("components", "muse", "muse_wakeword_glue.c")
        self.assertIn("muse_settings_wakeword_quiet_hours()", glue)
        self.assertIn("muse_settings_quiet_hours_active()", glue)
        self.assertIn("s_quiet_recheck", glue)
        inp = read("components", "muse", "muse_input.c")
        for phrase in ["quiet_start", "quiet_speak_override", "quiet_speech_muted", "voice_replies"]:
            self.assertIn(phrase, inp)

    def test_quiet_and_voice_replies_mute_speech_not_capture(self):
        audio = read("components", "muse", "muse_audio.c")
        voice = read("components", "muse", "muse_voice.c")
        sound = read("main", "sound_play.c")
        self.assertIn("muse_audio_write_voice_chained", audio)
        self.assertIn("muse_settings_voice_replies_muted()", audio)
        self.assertIn("muse_settings_quiet_hours_active()", audio)
        self.assertIn("muse_audio_write_voice_end", audio)
        self.assertIn("muse_voice_stream_muted", voice)
        self.assertIn("muse_voice_clip_muted", voice)
        self.assertIn(".voice_reply = allow_next", voice)
        self.assertIn("stream ? muse_voice_stream_muted() : muse_voice_clip_muted()", sound)
        self.assertIn('"text_only"', sound)
        self.assertIn("generic sounds stay muted", sound)

    def test_docs_privacy_and_no_call_streaming(self):
        doc = read("devices", "m5stack-stackchan.md")
        for phrase in ["MUSE_WAKEWORD=1", "Settings > Sound > Wake word",
                       "false wake with no speech sends nothing",
                       "does not add", "22:00-07:00", "Settings > Sound > Quiet hours", "quarter-hour",
                       "never pause Hey Muse", "Voice replies", "Speak in quiet",
                       "30% afterglow hold", "8,13,77", "fades to dark",
                       "battery gauge is unread", "never the pulse",
                       "go black at once", "error\nends the afterglow"]:
            self.assertIn(phrase, doc)

if __name__ == "__main__":
    unittest.main()
