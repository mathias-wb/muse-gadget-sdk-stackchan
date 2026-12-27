# Stack-Chan animations

`registry.c` is the single declaration of every named animation. Each
descriptor carries its stable ID, Developer settings name and detail,
duration, queued head steps, preview LED timeline, and, for a live
conversation state, its live colour and pose functions.

To add an animation:

1. Add any small pure LED, pose or step data it needs to `registry.c`.
2. Add one descriptor to `REGISTRY` with `developer_visible = true`.

It then appears in Settings > Developer > Animations automatically.
No settings list, board switch or name table needs editing. IDs must
be unique slugs, name and detail are required, at most four steps
queue (fewer with `return_to_default`), and `duration_ms` must cover
the steps. A new `live_rgb` or `live_pose` does not by itself create
a live conversation state; the board maps modes to descriptors.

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
curious/ack, explicit colour, then legacy patterns. The board samples
the inputs once per motion loop and renders only the owner. An
explicit notification colour waits underneath an animation and returns
afterwards. A live state that begins after a Developer preview
replaces that preview; a preview tapped during a state owns the
presentation until it ends, then the state resumes.

Listening is a Developer preview only. In the normal flow, curious and
ack are the listening presentation.
