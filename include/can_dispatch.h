/* can_dispatch.h - function-pointer table of CAN frame handlers.
 *
 * One table is the single source of truth for "which IDs are known" and
 * "what length each ID must have", so security validation and dispatch
 * cannot disagree. Person B registers handlers for its own IDs at init.
 */
#ifndef CAN_DISPATCH_H
#define CAN_DISPATCH_H

#include <stddef.h>
#include <stdint.h>
#include "can_frame.h"

#define CAN_MAX_HANDLERS 32u

typedef void (*can_handler_fn)(const can_frame_t *frame, void *ctx);

typedef struct {
    uint16_t       id;
    uint8_t        expected_len;
    can_handler_fn handler;
    void          *ctx;
    const char    *name;
} can_handler_entry_t;

typedef struct {
    can_handler_entry_t entries[CAN_MAX_HANDLERS];
    size_t              count;
} can_dispatch_t;

void can_dispatch_init(can_dispatch_t *d);

/* Returns 0 on success; -1 if id > CAN_ID_MAX, expected_len > 8, handler is
 * NULL, the id is already registered, or the table is full. */
int can_dispatch_register(can_dispatch_t *d, uint16_t id, uint8_t expected_len,
                          can_handler_fn handler, void *ctx, const char *name);

const can_handler_entry_t *can_dispatch_lookup(const can_dispatch_t *d, uint16_t id);

/* Calls the handler for frame->id. Returns 0 if called, -1 if no handler.
 * Does NOT validate; run can_security_inspect() first. */
int can_dispatch_frame(const can_dispatch_t *d, const can_frame_t *frame);

#endif
