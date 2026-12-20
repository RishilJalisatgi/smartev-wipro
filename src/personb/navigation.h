/* navigation.h - 8x8 grid map and A* route planner (Person B, Mission 4).
 *
 * - 4-directional moves (right, down, left, up), each costing 1
 * - Manhattan-distance heuristic (admissible and consistent on a 4-way grid)
 * - Deterministic tie-break: lowest f, then lowest h, then first inserted
 * - Road closures (CAN 0x160) mark a cell CLOSED; the route is then
 *   recalculated from the vehicle's current cell.
 */
#ifndef NAVIGATION_H
#define NAVIGATION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GRID_N          8
#define GRID_CELLS      (GRID_N * GRID_N)
#define NAV_MOVE_PERIOD 5u     /* the vehicle advances one cell every 5 s while moving */

#define CELL_FREE    0u
#define CELL_BLOCKED 1u        /* permanent obstacle on the map      */
#define CELL_CLOSED  2u        /* closed at runtime (road closure)   */

typedef struct {
    int8_t r;
    int8_t c;
} cell_t;

typedef struct {
    uint8_t  grid[GRID_N][GRID_N];
    cell_t   pos;
    cell_t   goal;
    cell_t   route[GRID_CELLS];  /* route[0] == position when planned */
    uint8_t  route_len;
    uint8_t  route_idx;          /* route[route_idx] == current position */
    bool     has_route;
    bool     arrived;
    uint8_t  cells_moved;
    uint8_t  replans;
    bool     reroute_pending;    /* set by the 0x160 handler, consumed by the replan task */
    cell_t   initial_route[GRID_CELLS];
    uint8_t  initial_route_len;
} nav_t;

void nav_init(nav_t *n);
/* A*: writes the path start..goal into out (inclusive) and its length.
 * Returns false (and leaves out untouched) if there is no path. */
bool nav_astar(const uint8_t grid[GRID_N][GRID_N], cell_t start, cell_t goal,
               cell_t *out, uint8_t *out_len);
bool nav_plan(nav_t *n);                 /* plan from n->pos to n->goal */
bool nav_close_cell(nav_t *n, int r, int c);
bool nav_route_contains(const nav_t *n, int r, int c);  /* remaining route only */
int  nav_steps_left(const nav_t *n);     /* -1 when there is no route */
/* Advances one cell along the route. Returns true if the vehicle moved. */
bool nav_advance(nav_t *n);
/* Writes "(r,c)->(r,c)..." for the remaining route into buf. */
void nav_route_string(const nav_t *n, char *buf, size_t cap);
/* Row r of the map as text: '#' blocked, 'X' closed, '*' route, 'V' vehicle, 'G' goal. */
void nav_map_row(const nav_t *n, int r, char *buf, size_t cap);

#endif
