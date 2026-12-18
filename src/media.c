#include "media.h"

bool media_wake(media_state_t *m)
{
    if (*m == MEDIA_OFF) {
        *m = MEDIA_PLAYING;
        return true;
    }
    return false;
}

bool media_update(media_state_t *m, bool safety_hold)
{
    if (safety_hold && *m == MEDIA_PLAYING) {
        *m = MEDIA_MUTED;
        return true;
    }
    if (!safety_hold && *m == MEDIA_MUTED) {
        *m = MEDIA_PLAYING;
        return true;
    }
    return false;
}
