/* media.h - music control: starts on wake-up, mutes while the car is braking
 * (state BRAKE: obstacle or battery-fault stop), restores as soon as it is no
 * longer braking (e.g. once STOPPED). */
#ifndef MEDIA_H
#define MEDIA_H

#include <stdbool.h>
#include "vehicle.h"

/* OFF -> PLAYING. Returns true if the state changed. */
bool media_wake(media_state_t *m);
/* PLAYING -> MUTED while braking, MUTED -> PLAYING when braking ends.
 * OFF stays OFF. Returns true if the state changed. */
bool media_update(media_state_t *m, bool braking);

#endif
