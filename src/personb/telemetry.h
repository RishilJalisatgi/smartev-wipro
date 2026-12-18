/* telemetry.h - JSON Lines telemetry for the browser dashboard.
 *
 * Optional (`--telemetry FILE`). One "start" record, one "tick" record at the
 * end of every tick (registered as the last scheduler task, after Person A's
 * dashboard), and one "end" record. Every value is read from the controller
 * and Person B state the vehicle actually used; nothing is recomputed here.
 * Every ev_log line of a tick is included in that tick's "events".
 * The terminal output is unchanged whether telemetry is on or off.
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "controller.h"

/* 0 ok, -1 cannot open the file or register the task. Call after controller_init. */
int  telemetry_start(controller_t *c, const char *path);
/* Writes the "end" record and closes the file. Call before controller_shutdown. */
void telemetry_finish(controller_t *c, int run_rc);

#endif
