/* live_dashboard.h - optional live text dashboard (--live).
 *
 * Redraws one ANSI text panel every tick (speed, PWM, battery, state, media,
 * warnings and the most recent events). In live mode the normal event lines
 * are not printed to the terminal (they are kept for the panel); run without
 * --live for the full log.
 */
#ifndef LIVE_DASHBOARD_H
#define LIVE_DASHBOARD_H

#include <stddef.h>
#include <stdint.h>
#include "vehicle.h"

/* Formats the panel (no cursor codes) into buf. Returns the length written.
 * Pure function: unit-testable. */
size_t live_dashboard_format(const vehicle_t *v, double target_kmh, const char *source,
                             uint32_t last_tick, char *buf, size_t size);

/* Draws the panel on stdout (cursor home + overwrite). */
void live_dashboard_draw(const vehicle_t *v, double target_kmh, const char *source,
                         uint32_t last_tick);

#endif
