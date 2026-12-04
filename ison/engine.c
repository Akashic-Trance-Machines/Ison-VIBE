/* SPDX-License-Identifier: MPL-2.0
 * Ison's drone engine for VIBE FM: the same C as the Mac app, the plugins and the FM-1 firmware (../core, copied from
 * github.com/Akashic-Trance-Machines/Ison by tools/sync-core.sh), built without libm, libc or malloc as the SDK wants. */
#define DRONE_NO_LIBM
#define DRONE_NO_MALLOC
#define DRONE_NO_LIBC
#define DRONE_INPUT      /* IN 1 / IN 2 through a reverb of their own */
#include "../core/dronedsp.c"
#include "../core/drone_presets.c"
