#include "can_dispatch.h"

void can_dispatch_init(can_dispatch_t *d)
{
    d->count = 0;
}

int can_dispatch_register(can_dispatch_t *d, uint16_t id, uint8_t expected_len,
                          can_handler_fn handler, void *ctx, const char *name)
{
    if (id > CAN_ID_MAX || expected_len > CAN_MAX_DATA || handler == NULL) {
        return -1;
    }
    if (d->count >= CAN_MAX_HANDLERS || can_dispatch_lookup(d, id) != NULL) {
        return -1;
    }
    can_handler_entry_t *e = &d->entries[d->count++];
    e->id           = id;
    e->expected_len = expected_len;
    e->handler      = handler;
    e->ctx          = ctx;
    e->name         = name ? name : "?";
    return 0;
}

const can_handler_entry_t *can_dispatch_lookup(const can_dispatch_t *d, uint16_t id)
{
    for (size_t i = 0; i < d->count; i++) {
        if (d->entries[i].id == id) {
            return &d->entries[i];
        }
    }
    return NULL;
}

int can_dispatch_frame(const can_dispatch_t *d, const can_frame_t *frame)
{
    const can_handler_entry_t *e = can_dispatch_lookup(d, frame->id);
    if (e == NULL) {
        return -1;
    }
    e->handler(frame, e->ctx);
    return 0;
}
