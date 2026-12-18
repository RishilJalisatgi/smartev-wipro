/* media.h - music control: starts on wake-up, mutes while a safety stop/brake
 * (battery fault or obstacle hold) is in force, restores when it ends. */
#ifndef MEDIA_H
#define MEDIA_H

#include <stdbool.h>
#include "vehicle.h"

/* OFF -> PLAYING. Returns true if the state changed. */
bool media_wake(media_state_t *m);
/* PLAYING -> MUTED while safety_hold, MUTED -> PLAYING when it ends.
 * OFF stays OFF. Returns true if the state changed. */
bool media_update(media_state_t *m, bool safety_hold);

#endif
