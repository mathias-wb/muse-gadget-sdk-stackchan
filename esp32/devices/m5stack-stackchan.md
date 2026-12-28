<!--
Copyright (c) Meta Platforms, Inc. and affiliates.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
-->

# M5Stack Stack-Chan (CoreS3 Edition)

![M5Stack Stack-Chan running Muse Gadget](images/m5stack-stackchan.jpg)

Full board support for the **M5Stack Stack-Chan** desktop robot, pairing the **M5Stack CoreS3** controller with the **Stack-Chan motorized pan/tilt base**.

This port brings Muse's conversational AI presence into a physical robot with expressive pan/tilt head kinematics, pitch stall protection, dynamic RGB LED animations, and battery/power-saving management.

---

## Hardware Overview

| Component | Specification |
|---|---|
| **SoC** | ESP32-S3 (Dual-core Xtensa LX7 @ 240 MHz, 2.4 GHz Wi-Fi 4, BLE 5.0) |
| **Memory** | 16 MB Quad SPI Flash, 8 MB Quad PSRAM |
| **Display** | 2.0-inch 320x240 ILI9342C IPS LCD (Capacitive Touch via FT6336U) |
| **Audio Input** | Dual ES7210 PDM Microphones |
| **Audio Output** | AW88298 1W I2S Class-D Power Amplifier + Internal Cavity Speaker |
| **Power Management** | AXP2101 PMIC + AW9523B IO Expander |
| **Battery** | 550 mAh 3.7V Lithium Battery (integrated inside the robot base) |
| **Servos** | 2x Feetech SCS0009 Serial Bus Servos (UART1 @ 1 Mbps, GPIO 6 TX / GPIO 7 RX) |
| **RGB Lighting** | 12x WS2812C RGB LEDs (controlled via PY32L020 base coprocessor at I2C `0x6F`) |
| **Head touch** | Three-zone Si12T capacitive panel on top (I2C `0x68`); a short tap clears the notification colour, a double tap toggles a call (calls builds) |
| **Camera** | GC0308 0.3 MP (I2C `0x21`); present, not used yet, explicit capture only when it comes |
| **Proximity / light** | LTR-553ALS-WA (I2C `0x23`); present, not used yet |
| **IMU** | BMI270 accelerometer/gyroscope (I2C `0x69`) + BMM150 magnetometer behind it; present, not used yet |
| **Storage / expansion** | microSD slot (SPI, shares the LCD bus), three Grove ports (A I2C, B GPIO, C UART); present, not used yet |
| **Base extras** | Infrared transmitter/receiver (GPIO 5 / GPIO 10), ST25R3916 NFC (I2C `0x50`); present, not used yet |

---

## Features

### 1. Expressive Head Movements & Stall Protection
The pan/tilt servos dynamically reflect Muse's conversational state while staying within M5Stack's recommended safe range (`5°–85°` vertical; `Yaw 460`, `Pitch 690`, pitch clamped to `[636, 880]`):
- **Idle (`MUSE_MODE_IDLE`):** Centers smoothly (`Yaw 460`, `Pitch 690`), settling into a natural neutral stance.
- **Listening (`MUSE_MODE_LISTENING`):** A push-to-talk turn sends no servo goals at all, through Thinking and Speaking as well as capture: the head stays where it was, with only each state's lights. That helps a held `PWR` press or on-screen hold stay under the finger: both are on the CoreS3, which is the head. A wake's curious or ack instead finishes its exact Developer travel and holds through capture, then Thinking and Speaking move normally.
- **Thinking (`MUSE_MODE_THINKING`):** Enters up and to Stack-Chan's left, then arcs up-right and back repeatedly, searching the sky, exactly as the Developer Thinking preview shows (lights only in a push-to-talk turn).
- **Speaking (`MUSE_MODE_SPEAKING`):** The Developer Speaking pose, entered gently over 1.2 s, and Purrito orange pulse, for native and streamed replies alike (lights only in a push-to-talk turn).
- **Pitch Stall Protection:** Polls SCS0009 feedback (position, load, and current) during pitch motion and dynamically tightens runtime limits if a mechanical stall is detected inside the fixed window; a stall that contradicts the limit on the other side sends that one back to the fixed window, so the two never cross. Every goal is clamped to that window (pitch 636–880, yaw 200–720) where it is sent.

### 2. Auto-Torque Battery Conservation
Feetech bus servos consume ~300–500 mA when holding PID position. To ensure long battery runtime and prevent servo heating:
- When the robot enters `MUSE_MODE_IDLE`, servos settle in center for ~1.4 seconds before **automatically releasing holding torque** (`scs_set_torque(false)`).
- Released servos stop drawing holding current (servo power stays on).
- Active torque instantly re-engages the moment the user initiates listening, thinking, or speaking, except in quiet hours or a lights-only push-to-talk turn.
- On low battery (≤ 20%, or a sustained voltage at or under its guard, on battery power), servo torque is released and the LEDs turn off automatically. The voltage guard is 3500 mV while no healthy percentage is known, and a critical 3300 mV once the gauge has read over 20%: this cell sits near 3.64 V at over 90%, so loaded sag through 3.5 V is not a low battery by itself. A reading with no percentage (the fuel gauge off, or its control not read) keeps the last percentage's verdict, healthy or low, until a reading with one, or USB.
- While the screen is asleep (or the robot is powering off), torque is released and the LEDs are off, and nothing is written to the servos or LEDs until it wakes (but a black that didn't go, written again until it goes).

### 3. RGB LEDs (12x WS2812C, two rows of 6)
- **Power:** the LEDs run on the CoreS3's 5 V bus. At boot the board switches it on the way M5Stack's own firmware
  does: the CoreS3's boost (`BOOST_EN`, AW9523 P1_7) first, then its switch onto the M-Bus 5 V (`BUS_OUT_EN`, P0_1),
  precharged with eight short pulses. The AXP2101's DCDC under-voltage power-off is held off meanwhile and, unlike
  M5Stack's script, put back on after (to its power-on value, whatever an interrupted switch-on or another firmware
  left). The hold-off, the restore, the boost and the switch's close and open are read back from the chips; the
  pulses go by their writes' status. Without the bus on, the PY32 takes the colours but the LEDs stay dark. The bus
  then stays on for the whole boot, on battery and with the screen dark too (its standby draw hasn't been measured),
  as with M5Stack's firmware; with no body answering, it goes off again.
- **When it fails:** if the bus can't be switched on, the LEDs stay dark and the firmware carries on without them
  (on USB the head still moves with the bus off; not checked on battery alone). If the body's power can't be
  confirmed (the AXP2101 unreadable in three reads, or the bus not confirmed off or the protection not confirmed on
  after about a second of retries), the servos are told to let go and nothing else drives the body until the next
  boot (the LEDs stay as they were); the firmware goes on starting the screen and voice. In SAFE mode the servos are
  told to let go, the bus is switched off (the boost only once the switch reads open), and the protection goes back
  on if it was left off.
- **Dark when it should be:** with the LEDs powered, they go dark at idle's settle even when torque was already
  off, and stay dark through a boot on a low battery or before the first battery reading.
- **Idle:** Off to conserve battery (saves ~80 mA).
- **Listening:** The blue Listening pulse for push-to-talk; curious wave or ack afterglow after a wake.
- **Thinking:** The #9333EA purple chase travelling round the twelve LEDs, in time with the sky-search arc.
- **Speaking:** Purrito orange (#FF7A1A) pulse.

### 4. Dual-Mode Input
- Touch-to-talk: hold the on-screen mic (without live calls).
- Physical push-to-talk: hold the lateral `PWR` button on the CoreS3.
- Conversation mode, in a calls build (below): a bare Phosphor handset
  at the top right of the main screen replaces the mic icon, and a tap on
  it starts a live call; it turns soft red in a call, and a tap ends it. A
  short tap on the `PWR` button also starts a call and the next press
  hangs up, a double tap on the top panel toggles a call, and holding
  `PWR` still sends a voice note.
- Optional wake word: build with `MUSE_WAKEWORD=1` (below), then opt in
  on the device. Push-to-talk is unchanged either way.

### 4a. Wake word "Hey Muse" (opt-in, off by default)

Build the wake profile (its own build directory,
`build-muse-m5stack-stackchan-wakeword/`):

```bash
MUSE_WAKEWORD=1 ./tools/muse/board.sh build stackchan
```

Flashing that build never starts listening. Turn it on at the device:
**Settings > Sound > Wake word**, the quick menu, or serial `>wake.on`
(`>wake.off` turns it off, `>wake` prints status including `quiet`,
`quiet_enabled`, `quiet_speak_override`, `quiet_speech_muted`,
`voice_replies`, `quiet_start`, `quiet_end` and `armed`). The opt-in persists in NVS. Muse can only turn listening off
remotely (`wakeword.disable`); nothing remote turns it on. The screen
shows a mic icon while listening is on (lit while actively listening,
dim while paused by playback, push-to-talk or resting; quiet hours do not pause it).

Stack-Chan's overlay
(`devices/sdkconfig.muse-m5stack-stackchan-wakeword`) chooses High
sensitivity (easiest triggering: Low caught only about one in two of
the owner's "Hey Muse"s on hardware), a 5 s no-speech cancel that uploads
nothing, about 2.3 s trailing silence (a natural pause mid-request does not
cut it short; a click and its ringing do not reset that timer, resumed
speech must sustain ten voiced 20 ms chunks, brief syllable dips aside,
without decaying away, although two short non-decaying bursts within
1.5 s confirm intermittent speech such as counting; a speech candidate
that starts before the 5 s deadline gets a bounded one-second grace to
confirm), a 30 s Hey Muse capture cap
(push-to-talk keeps its 15 s cap), quiet hours
22:00-07:00 local time by default, and Wi-Fi static TX buffers 8 to 5
for Link DMA headroom. Quiet hours are programmable on the device at
**Settings > Sound > Quiet hours**: turn them off, or set **Quiet
starts** / **Quiet ends** in quarter-hour steps (windows may wrap
midnight; equal start/end is rejected, use the switch to disable).
Each wake session ends with one aggregated `wake diag:` serial log line
(armed delay, first raw/candidate/confirmed speech, candidate bursts,
ignored runs, RMS, capture and silence peaks, candidate grace/pause,
tap drops/gaps and backlog), so intermittent failures can be diagnosed
from firmware logs without per-chunk logging. The choice persists in NVS and applies at once; the Sound page note
says when quiet is active now. Quiet hours never pause Hey Muse: it
still arms and captures, and push-to-talk follows the same rule.
Replies are silent and text-only on Latest Reply, other speaker
sounds are muted, LEDs are capped to the dimmest visible step, and
the head stays still. Normal states write no servo goals and change
no torque state in quiet hours, apart from one present-pose hold if
quiet starts mid-travel so the head does not carry on to its last
goal. The screen caption still shows, and the LEDs show a very dim
version of each animation's own colours: the curious wave or ack
pulse in listening blue, the Thinking purple chase, the Speaking
Purrito orange pulse and the push-to-talk Listening pulse. **Speak in quiet
hours** is an explicit override for speech only; generic sounds and
chirps stay muted, and dim/minimal output remains. **Settings > Sound > Voice replies** is independent and
persisted: off means no spoken voice at any time, text only always,
and the quiet override never overrides it. Other sounds still play
when Voice replies is off, unless quiet hours or Speaker off mutes
them. Until the phone sets the gadget clock, quiet hours are
inactive.

Detection is on-device (`hey_muse.pte`, ExecuTorch ESP-NN). Audio leaves
only after a wake plus speech, as the same voice note push-to-talk
sends, including at most 1 s pre-roll (so it includes "Hey Muse"). A
false wake with no speech sends nothing; a false wake followed by
conversation can upload one note, which the 5 s
cancel reduces but does not eliminate. While listening is on, including
quiet hours, mic/codecs stay powered, so battery life is much shorter.

On a wake outside quiet hours, the screen wakes with
`HEY MUSE HEARD - SPEAK NOW` and the head moves up and to its left:
exactly one wake in each block of four eligible wakes gets the fast ack snap, in an unpredictable slot within the block (a shuffled bag, so long curious runs cannot happen; the longest possible run is six across a block boundary) (about yaw -18, pitch +8)
with a bright listening-blue pulse (#1A2CFF, 26,44,255) that decays
over about 0.9 s to a dim afterglow hold at 30% of the peak (8,13,77) while the wake is
armed and through Listening capture; when the wake ends or is
cancelled and the head eases back, the afterglow fades to dark over
about 0.7 s. The other three get the slower curious tilt
(yaw -25, pitch +10, easing in over about 0.7 s) with a peaceful
wave in the same #1A2CFF, which carries through Listening capture as the ack
afterglow does, so the two stay tellable apart once speech starts.
The ack slot for each block is drawn once from a mixed random draw
(never the RNG's low bits alone) and each wake is logged with its bag
slot, the block's ack slot and running ack/curious counts. A slot is
consumed only when a variant actually latches for an eligible wake:
quiet wakes consume one, suppressed low, unread or dark wakes and
wakes during a call do not. In quiet hours
the variant still latches, so its own curious wave or ack pulse
shows in listening blue at the dimmest step, with no head movement;
quiet starting mid-ack or mid-curious dims the afterglow or wave
the same way. When quiet ends, the ack hold resumes without re-pulsing and curious re-enters from the current pose. If USB goes and the
battery gauge is unread mid-wake or mid-Listening, the LEDs go black
and the head holds its pose with no servo goals; USB or a not-low
reading returning resumes the 30% hold, never the pulse, or the
curious wave. A wake armed
while the gauge is unread is suppressed and writes black. If quiet
hours instead dims the afterglow's fade once the wake is over, and
an unread gauge ends it, returning to idle or mid-fade, the LEDs go black at once, and
while unread the head holds its pose with no servo goals instead of
recentring. An error
ends the afterglow, so returning to idle stays dark with no fade.
Once speech starts the mode becomes Listening
(30% afterglow hold after an ack wake, the peaceful wave after a
curious wake, otherwise the Listening blue pulse; the same colours
very dim for a quiet wake or quiet push-to-talk, black on a low or
unread battery). Speak the request
after the wake word; trailing silence submits it and Muse replies as
for a voice note. This wake profile on its own does not add live calls:
a wake-started live call would stream the mic from the wake itself, so
a false trigger uploads until the call idle limit.

### 4b. Conversation mode (live call, explicit tap only)

Build the wake and calls profile (its own build directory,
`build-muse-m5stack-stackchan-wakeword-calls/`):

```bash
MUSE_WAKEWORD=1 MUSE_CALLS=1 ./tools/muse/board.sh build stackchan
```

Stack-Chan's calls overlay
(`devices/sdkconfig.muse-m5stack-stackchan-calls`) loads after the
shared realtime overlay and turns wake-started calls back off. The
main screen's top-right corner holds a bare Phosphor handset in place of the mic icon (32 px
at native size inside an invisible 56 px touch target, with 10 px more touch around it):
a tap starts a hands-free live call over the Wi-Fi voice session, the handset turns soft red while the call runs,
and a tap ends it. A short tap, under the 250 ms hold threshold, on the
lateral `PWR` talk button also starts a call and the next press hangs
up, and a double tap on the top touch panel toggles a call either way.
Holding `PWR` still sends a voice note, and "Hey Muse" still starts a voice note,
never a call. In the call the turns animate: your turn is Listening
(centred, blue pulse), Muse thinking is the purple sky-search arc, and
Muse speaking is the raised Speaking pose with its Purrito orange pulse.
The call is half-duplex on this board: the microphone
shuts while Muse is audible and for 300 ms after, so turns are taken
and a spoken interruption does not barge in. The Speaking lights follow
playback itself, not that 300 ms microphone settle tail, and the
caller's own speech takes the view back to blue Listening at once.
While a reply is awaited, including a silent tool fetch before any
words, the view is purple Thinking rather than falling back to
Listening. Every call-view change and every presentation-owner change
during a call or conversation state is logged with its reason, the
previous state's duration, the general mode and the call view, and a
rate-limited timing summary separates LVGL lock wait and hold, frame
render, flush submit and flush wait, motion period and work, top-touch,
LED and power polling. Hang-up ignores late call media (a server stop
goodbye still plays), half-closes media after 250 ms unanswered and waits up to 6 s for the end-call answer before keeping it for cleanup, and
Latest Reply holds the newest unowned chat row during the call instead
of churning on every streaming partial, storing it once after hang-up.
Streamed spoken replies queue a 1 s first segment, a 1 s second segment
and 2 s later segments, and flush a decoded partial segment early when
less than 1.5 s is buffered ahead and at least 0.5 s is decoded of the speaker. It ends on the next
press, when Muse ends it, after 45 s with nothing said or played, or
at the 15-minute length limit. Captions show the call state and the
words heard and spoken; there is no greeting by default. The Muse VM
must accept voice calls from the gadget's credentials, or the call
will not connect.

Voice replies off, or quiet hours without **Speak in quiet hours**,
refuse a call before the microphone opens and hang one up if either
starts during it, with the reason on screen once Muse is reachable. With the quiet speak
override on, a call may run in quiet hours, but the head stays still
and the LEDs stay dim. Speaker off or volume at zero still leaves a
caption-only call; the microphone is open while the call is live and
Muse is not audible, so press again to hang up when finished.

### 5. Muse control of the head and LEDs

The gadget registers four commands with Muse (`CONFIG_MUSE_STACKCHAN_COMMANDS`, on by default; not beside the
opt-in WebAssembly apps, which with them would pass link.register's 8 KB). The motion task plays them, so they keep
the servos' window, the pitch stall protection and the power guards, and the head goes back to its own patterns
afterwards.

| Command | Parameters (default) | What it does |
|---|---|---|
| `stackchan.look` | `yaw` -80 to 80, `pitch` -15 to 55, `hold_s` 0-60 (5), `move_ms` 200-3000 (700) | Eases the head to the pose, holds it, then blends back over 0.6 s |
| `stackchan.gesture` | `name` nod, shake or look_around; `count` 1-5 (2, look_around 1) | Nod about 12 degrees down, shake about 20 degrees each way, look around about 45 degrees each way |
| `stackchan.celebrate` | `count` 1-5 (3) | A celebration: the head sways and bounces while a smooth rainbow travels across the 12 LEDs, each its own colour, fading in and out; 1.2 s a repeat |
| `stackchan.lights` | `r`, `g`, `b` 0-255; `hold_s` 0-600 (10, 0 ends it); optional `led` -1 (both strips) or 0-11 with `hold_s` -1 (until cleared) or 0-3600 | The 12 LEDs in one colour, at most 168 of 255, then the status colours again. With `led`, only that LED takes the colour, over whatever the other eleven show: the job-approval light is red on LED 0 only, separate from the yellow and green colours on the rest. It waits under the celebration rainbow, dims in quiet hours, and clears on hold expiry, `hold_s` 0, or a top tap |

Numbers are whole. Degrees are from the resting pose: negative yaw turns to Stack-Chan's own left, positive pitch
looks up. A goal past the ranges above (yaw -180 to 180 and pitch -90 to 90 are taken) is clamped to them and the
reply says so (`clamped`); limits a pitch stall has set since can stop the head short of that. Moves queue, four
waiting behind the running one (a fifth answers `busy`); a move's reply gives `starts_in_ms` and `duration_ms` at once,
estimates that don't wait for the head. A look's hold lasts through the gestures queued after it, and a look queued
after it waits it out. A gesture plays around the pose it starts from, with room for its swing inside the window, and
ends there. Moves keep to the limits a pitch stall has set, too: after a stall the next move sets out from where the
limit stopped the head. With torque off a move starts from where the servos say the head is (a servo that hasn't
answered after five tries: from its last goal). A dim colour shows at least the LEDs' dimmest step.
`stackchan.look` takes `{}` for every default; without params it's refused. A celebration queues like a gesture
(the rainbow runs only while its dance does, never while it waits), and the rainbow takes priority over every
other light setting, overriding an explicit `stackchan.lights` colour, a wake's acknowledgement or curious
wave and the error pattern; an explicit colour still on comes back when the dance ends, and otherwise the
status colours (idle's dark) return. In quiet hours a celebration is refused, like every
head move: no dance, and no rainbow either, rather than a dim one.

A refused command answers `ok: false` with the reason as its error (for example "busy: four moves are waiting
already" or "Stack-Chan is listening"). A dark screen wakes for a move or a colour (not for a colour's `hold_s` 0),
and what was planned before it went dark ends first. The screen going dark (on battery the screen's own timeout,
5 minutes unless set otherwise, so a hold longer than that ends with it), a power-off (from its goodbye on), a low
battery (20 % or less, or a sustained voltage at or under its guard (3.5 V with no healthy percentage known, a critical 3.3 V once the gauge has read over 20 %), on battery) or a missing base ends or refuses them. Colours are refused
when the body's 5 V didn't come on at boot (see the LEDs, above), and both commands when the body's power couldn't
be confirmed. While it listens the head holds still where it is, from the talk press itself (the mic capturing,
before the screen shows listening) to its end, and on builds with calls while a call's microphone is open: head
commands are refused, a move under way or queued ends, and the head's own patterns wait too; the lights still
work.

### 5a. Top touch: tap to clear, double tap to call

The three-zone Si12T capacitive panel on top of the head is polled locally
by the motion task every 40 ms (I2C `0x68`, low sensitivity as M5Stack's
firmware sets it; only when the base answers, so a bare CoreS3 never
reprograms a Grove stranger at that address). A short firm tap, contact
seen in at least two polls, reaching strength 2 (weak strength-1 bursts
happen untouched and do not count), and released within 700 ms without
travelling across
all three zones (in a live call the head moves under the finger, so
that drift still counts as a tap there), clears Muse's explicit LED
colour: the yellow Feed
notification, the green build-ready light, or any manual colour, and
any named animation running over it. In a calls build the single tap
waits out the 800 ms double-tap gap first: a second tap beginning inside
it toggles conversation mode instead (start, or end a running call), and
the notification stays. A long
pet and a full swipe do not clear it. The tap moves nothing and makes no
sound, so it works in quiet hours, and no touch data leaves the device.
The Feed check may light the yellow again at its next run while its
acknowledgement is still pending on the VM; telling Muse about the tap is
a later step. The camera, proximity/light sensor, IMU, microSD, Grove
ports, infrared and NFC are present but unused so far, in that rough
order of safety; the camera will be explicit-capture only.

### 5b. Developer animations

Settings > Developer > Animations (Developer mode: five taps on About's
FW card) runs the named animations on the spot, so each can be
judged in the situation it is meant for. Default pose, the first
row, travels back to centre, and every animation finishes there.
Greet centres the head and
nods once in green, and also runs once when Stack-Chan first turns on
(outside quiet hours, on USB or a battery known not to be low). Nod is
two nods in Purrito orange, #FF7A1A. Shake is the no/error sign: two
shakes with two red pulses that settle briefly to a 30% red rest. Curious is the wake curious tilt with its peaceful wave, and
ack is the wake ack snap with its bright pulse decaying to the 30%
afterglow; both use the listening blue #1A2CFF. Listening, Thinking
and Speaking previews render the same pose and LED timelines as the
live states, then return to centre. Celebration is the rainbow
dance, which keeps priority over every other light setting.
The other animations likewise draw over an explicit colour, which
returns afterwards if it is still on. Quiet hours, listening, a low
battery and a power-off refuse or end them like other head moves.

### 6. Streaming spoken replies (`media.stream_file`)

A spoken reply doesn't have to wait for synthesis to finish. The VM-side tool
[`tools/muse/speak_stream.py`](../tools/muse/speak_stream.py) streams `tts` output into a growing MP3 in the
workspace, and the gadget's `media.stream_file` command Range-polls that file and starts playing the prefix
while the rest is still being synthesized. Long text is synthesized in pieces appended to the same MP3, with a
short first piece, so one long segment does not wait for the whole passage. Playback prebuffers adaptively: a
0.25-second first phrase when TTS arrival proves at least 1.25x realtime headroom, else 0.75 seconds, then
1-second segments queued ahead of the
speaker, growing back to 2 seconds after any underrun so boundaries don't chop. Serial logs timestamp
command received, first byte, first segment queued and audible start relative to the command. When a
stream segment queues while the voice task is still waiting for a native reply that has not started
speaking, the native wait ends and the stream takes the speaker at once; the native turn is cancelled
so its late audio cannot repeat the reply. Without this, a push-to-talk reply's streamed segment sat
queued and silent until native synthesis finished. If synthesis fails part-way, a piece that produced no
audio is retried with backoff on the VM; if it still fails, the gadget plays the partial MP3 that exists,
marked truncated, instead of cutting speech at the failure, and Latest Reply reveals the unspoken rest at
reading pace rather than jumping to the end. Latest Reply scrolls left only once audio is actually playing,
and its text is revealed in step with playback progress, so the words appear as they are spoken rather than
all at once up front.

The sequence on the VM side:

```bash
# 1. Start synthesis in the background (text on stdin, or --text "...").
printf '%s' "$reply" | esp32/tools/muse/speak_stream.py \
    --output ~/workspace/stackchan-reply.mp3 --text-stdin --force \
    > ~/workspace/stackchan-reply.log 2>&1 &
# 2. Wait for the {"event": "started", ...} JSON line in the log: the empty
#    MP3 and its sidecar exist from that moment.
# 3. Only then issue the gadget command, with the workspace-relative path:
#      media.stream_file {"path": "stackchan-reply.mp3", "text": "<reply>"}
```

**Muse usage rule for StackChan Voice replies:** every spoken reply in the
StackChan Voice chat must use this `speak_stream.py` + `media.stream_file`
flow. Split the reply into sentences (or short first phrase plus rest):
start `speak_stream.py` for the first sentence as soon as its text is known
and issue its `media.stream_file` immediately on the `started` line, then
start and queue each following sentence the same way with `"append": true`
and its own fresh output path. Up to eight stream segments queue behind the
running one without a `busy` refusal; append text joins the same Latest
Reply turn and is stored only when that sentence queues, so reveal stays
bound to the sentence being spoken. Do not wait for the full reply text or
full synthesis before starting sentence one: that wait is the largest
cuttable delay between Muse sending its text answer and first speech.
Do not use `sound.play` with a pre-generated MP3 for these replies:
`sound.play` carries no text, so Latest Reply depends on the native chat
text landing first and its reveal can run ahead of, or detach from, the
clip. One invocation per spoken segment, even within one chat turn.

`text` is the segment text to reveal. The optional `append` boolean joins it
to the previous segment's Latest Reply instead of replacing it. The optional
`kind` (`"page"` or `"caption"`) picks how that text is shown, as for other
replies; omit it for the default. Never issue
`media.stream_file` before the `started` line, or the gadget may poll a file that doesn't exist yet (or, with
`--force`, the previous reply).

Beside the MP3 the tool maintains a sidecar at `<path>.json` — here `stackchan-reply.mp3.json` — which the
gadget polls alongside its Range requests. The sidecar is a JSON object with exactly three keys:

| Key | Type | Meaning |
|---|---|---|
| `state` | string | `"streaming"` while synthesis runs, then exactly one of `"done"` or `"error"` |
| `bytes` | integer | MP3 bytes written and flushed so far; monotonic within a run, never more than the MP3's size when the sidecar was written |
| `final_size` | integer or null | `null` unless `state` is `"done"`, when it equals `bytes` and the finished MP3's size |

```json
{"state": "streaming", "bytes": 12345, "final_size": null}
{"state": "done", "bytes": 54321, "final_size": 54321}
{"state": "error", "bytes": 12345, "final_size": null}
```

On `"error"` the MP3 holds only a partial prefix of `bytes` bytes and must not be treated as a complete
reply. The sidecar is replaced atomically (temp file, fsync, rename) and the MP3 only ever grows by appends
within a run, so a poller never reads a torn sidecar and a Range offset it has already fetched never changes
under it. The first synthesized chunk is reflected in the sidecar immediately; later updates are throttled
(`--update-interval-ms`, 25 ms by default). A sidecar stuck at `"streaming"` means the tool died without
writing its final state — the caller should time out rather than poll forever.

The tool itself is background-friendly: stdout carries one JSON object per line (`started`, `first_byte` with
`first_byte_ms`, then `done` or `error`, plus `progress` lines with `--progress`) and nothing else. Exit codes are 0 for done, 1 for a
synthesis or I/O failure (sidecar left at `"error"`), 2 for a usage error or refused overwrite (nothing
written), and 130/143 when interrupted by SIGINT/SIGTERM (sidecar left at `"error"`). It refuses to overwrite
an existing MP3/sidecar pair without `--force`, and refuses to write through a symlink even with it. `--voice`,
`--language` and `--speed` (1–200) pass through to `tts speak --stream --format mp3`; the text reaches `tts`
on its stdin from an argv list, with no shell involved, so reply text is never interpreted.

---

## Building from Source

With ESP-IDF v6.0.3 active:

```bash
cd esp32
./tools/muse/board.sh build stackchan
```

Then flash that build:
```bash
./tools/muse/board.sh flash stackchan /dev/cu.usbmodem2101
```

### Entering Download Mode (If Needed)
If the board does not restart into the bootloader automatically:
1. Connect via USB-C (the base USB-C port is recommended so cable tension does not interfere with motor movement).
2. Press and hold the **RST** button (next to the microSD card slot) for **3 seconds**.
3. Release when the green indicator LED lights up. The device is now in ROM Download Mode.

---

## Provisioning Your SDK Token (Zero-Recompile)

You do **not** need to recompile the firmware to add your private SDK token. The token is stored in NVS over serial:

### Step 1: Obtain Token
Generate your token from [gadgets.muse.ai/settings/sdk-tokens](https://gadgets.muse.ai/settings/sdk-tokens) (begins with `mgst_`).

### Step 2: Send Token Over Serial
Using a serial terminal (115200 baud) or Python:

```python
import serial, time

s = serial.Serial("/dev/cu.usbmodem2101", 115200, timeout=1)
time.sleep(1)
s.write(b">sdk_token=mgst_YOUR_TOKEN_HERE\n")
time.sleep(1)
print(s.read_all().decode(errors="replace"))
s.close()
```

The device will respond with `@sdk_token ok` and restart to use the token; then pair it with Muse.

---

## Hardware Pinout Reference

| Function | Pin / Interface | Notes |
|---|---|---|
| **Servos TX** | `GPIO 6` | UART1 TX @ 1 Mbps |
| **Servos RX** | `GPIO 7` | UART1 RX @ 1 Mbps (Feetech SCS0009 bus) |
| **Base I2C SDA** | `GPIO 12` | CoreS3 internal I2C bus |
| **Base I2C SCL** | `GPIO 11` | CoreS3 internal I2C bus |
| **Base Expander** | I2C `0x6F` | PY32L020 coprocessor (Pin 0 `VM_EN` servo power, Pin 13 12x WS2812C) |
| **PMIC** | I2C `0x34` | AXP2101 Power Management |
| **IO Expander** | I2C `0x58` | AW9523B |
| **Display SPI** | `GPIO 35, 36, 37` | 320x240 ILI9342C |
| **Touch I2C** | `GPIO 12, 11` | FT6336U Capacitive Touch (`0x38`) |
| **Audio Codec** | `GPIO 12, 11, I2S` | ES7210 PDM ADC + AW88298 I2S DAC |

---

## Power & Battery Best Practices

1. **Physical Power Switch:** The Stack-Chan base includes a physical slide switch on the rear/bottom. Ensure it is switched to **ON** to enable battery power and charging.
2. **Connector Seating:** Firmly press the CoreS3 screen unit evenly down into the Stack-Chan base to ensure complete contact across the 30-pin M-Bus connector.
3. **Charging Port:** Connect a 5V/2A USB-C charger directly to the CoreS3 side port (or base port) to charge the 550 mAh battery. Battery percentage and charging indicator are accessible via **Settings → Battery**.

### Screen, low battery and volume

The power is read every 2 s, with the screen lit or dark.

- **USB keeps the screen on.** While the latest reading (the regular one, or a low-battery power-off's own recheck) shows USB (the AXP2101's VBUS), charging or charged, the screen stays on: a dark one lights within a moment, and Display > Sleep now is hidden (a click on it as USB comes does nothing: it's checked against the same reading as it goes to sleep). A bench nap (`>nap`, as if on battery) and a power read that failed (power unknown until the next good one) hold nothing. Display > Sleep when charged is hidden; Display > **Screen timeout on battery** (5 minutes until you pick another) counts on battery only, from the last touch or press, or from the reading that first shows the unplug, a pairing prompt on screen or not. The head stays still while idle (no idle glance). This board's 320×240 screen takes the compact layout, which has no passcode lock.
- **Low battery.** On battery, five good gauge readings in a row strictly below 5 % (about 10 s) power the robot off cleanly: the goodbye, then the AXP2101's power-off. A good reading needs the AXP2101's status, its fuel gauge reading back on and its percentage; the battery voltage is read when it can be and plays no part. Exactly 5 %, a gauge that's off or whose control can't be read, an unknown percentage, a failed read or USB starts the count again. The battery is read again before the goodbye and after it (these rechecks only call the shutdown off or let it go on; they aren't among the five), and at the cut the AXP2101's fuel gauge is checked on, then its percentage read (it cuts only below 6 %), then its status (VBUS) read last, just before the power-off command. Once the shutdown has begun, USB plugged in on the way, a gauge that's off, a percentage of 6 % or more (the cutoff plus 1 %: a gauge back at exactly 5 % doesn't call it off) or a failed read calls the power-off off, as does a motion task that hasn't acknowledged its stop request within 0.5 s. That acknowledgement is the motion task's own, between its servo and LED writes: it says nothing of where the head is or whether the servos have stopped. The power-off goes by the last VBUS sample, which is a sample, not an interlock: USB plugged in between it and the AXP2101 acting on the command isn't seen.
- **A low-battery power-off called off.** The robot stays on. Called off by a recheck, or by the cut's own check (USB, a gauge that's off or at 6 % or more), its caption goes; when the cut fails (a read or the power-off command fails, or the motion task didn't acknowledge its stop), "Couldn't power off" takes the place of its "Goodbye!" (in both cases only while no other caption has been set since, even the same text; one that has stays). A call the goodbye ended stays ended, the display and audio are only taken down by the cut itself, and the next shutdown needs five low readings again. The power key's edges the AXP2101 latched while the power-off held the input task up (the call's end, the goodbye, the motion wait, the half-second after a cut that didn't happen) count for no press (see the power key, below). So a press made during the goodbye can't confirm a prompt: let go and press again.
- **The power key.** A press counts only from a complete read of the AXP2101's key latch (read, then cleared, both without an I2C error), and goes out only if, with that read, its clear and the hold-off update all done, no more than 0.25 s has passed since the last complete read began (for a new press the AXP2101 latched together with the release before it, which goes out a read later, since the read before the one that latched it). After a read or clear that failed, a read later than that (the input task held up), the first read after boot, or a low-battery power-off called off, the latch is drained first: read and cleared, then read again to check it's empty, and no press counts until that succeeds, however long it takes. A release a read saw still ends a press, once, even when the clear after it failed; a failed read reports nothing. The AXP2101's 10 s hold-to-off follows the key (off while PWR is held, whatever the press does (a talk can outlast it), on again at its release, also when a click was latched with it); an update of it that fails is tried again after a short backoff until it's taken, so a timing-out PMU does not monopolise the shared I2C bus, and makes up no press or release.
- **Not checked on hardware.** This cut-off has been host-tested only: it hasn't been run down to 5 % on a bench. The gauge's value right after a battery-only cold start (its register resets to 0 %) has not been checked on hardware, and with USB connected the low-battery cutoff never runs.
- **Volume.** The speaker starts at 90 % until a volume is saved, in Settings or from the phone; a saved one always wins. The displayed 0–100 % maps linearly to an internal 0–120 % (displayed 50 is internal 60, displayed 100 is internal 120); above the codec's 100 the extra is bounded digital gain with a soft knee, so maximum is louder without hard-clipping speech peaks.
- **Split swipe.** On the face, a vertical drag from the left half of the screen adjusts the volume and from the
  right half the brightness: up increases, down decreases, with the Settings sliders' ranges and feel (volume
  0-100 %, brightness from its floor to 100 %, so it never blacks the screen out), a labelled overlay with the
  percentage and a bar over the half being dragged, a live preview, and the value saved when the finger lifts
  (a lost drag saves nothing). Horizontal drags still turn the page, taps still tap, and Settings, the Latest
  Reply page and the option picker keep their own touch: the split swipe is on the face alone.
- **Power off** in Settings works as before, on USB too. Asked for together with a low-battery shutdown, Power off goes first: the low-battery run is ended and its marker for the next boot erased (best effort; a failed erase never holds the power-off up).
