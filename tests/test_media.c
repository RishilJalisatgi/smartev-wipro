#include "media.h"
#include "testlib.h"

int main(void)
{
    media_state_t m = MEDIA_OFF;
    CHECK(!media_update(&m, true) && m == MEDIA_OFF);   /* asleep: stays off */
    CHECK(!media_update(&m, false) && m == MEDIA_OFF);
    CHECK(media_wake(&m) && m == MEDIA_PLAYING);
    CHECK(!media_wake(&m) && m == MEDIA_PLAYING);       /* second wake is a no-op */
    CHECK(!media_update(&m, false) && m == MEDIA_PLAYING);
    CHECK(media_update(&m, true) && m == MEDIA_MUTED);  /* braking */
    CHECK(!media_update(&m, true) && m == MEDIA_MUTED);
    CHECK(media_update(&m, false) && m == MEDIA_PLAYING); /* restored */
    TEST_DONE("test_media");
}
