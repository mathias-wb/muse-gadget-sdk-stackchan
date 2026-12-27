# Stack-Chan animations

`registry.c` is the single declaration of every named animation. Each
descriptor carries its stable ID, Developer settings name and detail,
duration, preview LED timeline, and either queued head steps or a
canonical pose timeline for a live conversation state.

To add an animation:

1. Add any small pure LED, pose or step data it needs to `registry.c`.
2. Add one descriptor to `REGISTRY` with `developer_visible = true`.

It then appears in Settings > Developer > Animations automatically.
No settings list, board switch or name table needs editing. IDs must
be unique slugs, and name and detail are required.

A queued animation has at most four steps, fewer with
`return_to_default`, and `duration_ms` must cover the steps.

A pose-driven animation has no steps. It declares `live_pose`,
`live_rgb`, `entry_ms` and `pose_hold_ms`. The Developer preview and
the live state render the same pose and LED timelines: the preview
blends in over `entry_ms`, holds or repeats the timeline until
`pose_hold_ms`, then blends back to the default pose by
`duration_ms`, with only a fade-out added to its LEDs. A live state
blends in the same way, then holds or repeats until the next state.
Curious, ack, listening, thinking and speaking work this way, so
what the Developer menu shows is what the conversation does. A new
`live_rgb` or `live_pose` does not by itself create a live
conversation state; the board maps modes to descriptors.

Any firmware code can run a registered animation by stable ID:

```c
#include "boards/stackchan_commands.h"

const char *why = NULL;
esp_err_t err = stackchan_animation_run_id("thinking", &why);
```

Code that already has a descriptor can call
`stackchan_animation_run(descriptor, &why)` instead.

`presentation.h` is the one priority decision for the head and LEDs:
safety, celebration, Developer preview, speaking, thinking, wake
curious/ack, push-to-talk listening, explicit colour, then legacy
patterns. The board samples the inputs once per motion loop and
renders only the owner. An explicit notification colour waits
underneath an animation and returns afterwards. A live state that
begins after a Developer preview replaces that preview; a preview
tapped during a state owns the presentation until it ends, then the
state resumes.

Push-to-talk pulses the Listening lights only, with no generic
listening motion. A wake's curious or ack owns instead and finishes
its travel through capture. Thinking arcs up-left to up-right and
back, searching the sky. Speaking pulses Purrito orange.

Quiet hours refuse Developer animations and head moves. Normal
states write no servo goals and change no torque state there, apart
from one present-pose hold when quiet starts mid-travel so the head
does not carry on to its last goal. LEDs are capped to the dimmest
visible step, Hey Muse gets a very dim steady cyan, and
push-to-talk gets the very dim Listening pulse.
