/* navigation.c - A* path planning on the 8x8 assignment grid (Person B). */
#include "navigation.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *const k_map[GRID_N] = {
    "........",     /* row 0 */
    ".####...",     /* row 1 */
    "....#...",     /* row 2 */
    "..#.#.#.",     /* row 3 */
    "..#...#.",     /* row 4 */
    "..####..",     /* row 5 */
    "......#.",     /* row 6 */
    "...#....",     /* row 7 */
};

static const int k_dr[4] = { 0, 1, 0, -1 };   /* right, down, left, up */
static const int k_dc[4] = { 1, 0, -1, 0 };

static int idx_of(int r, int c) { return r * GRID_N + c; }

static int manhattan(int r1, int c1, int r2, int c2)
{
    return abs(r1 - r2) + abs(c1 - c2);
}

void nav_init(nav_t *n)
{
    memset(n, 0, sizeof *n);
    for (int r = 0; r < GRID_N; ++r) {
        for (int c = 0; c < GRID_N; ++c) {
            n->grid[r][c] = (k_map[r][c] == '#') ? CELL_BLOCKED : CELL_FREE;
        }
    }
    n->pos.r = 0;  n->pos.c = 0;
    n->goal.r = 7; n->goal.c = 7;
}

bool nav_astar(const uint8_t grid[GRID_N][GRID_N], cell_t start, cell_t goal,
               cell_t *out, uint8_t *out_len)
{
    int      g[GRID_CELLS];
    int      parent[GRID_CELLS];
    bool     open[GRID_CELLS];
    bool     closed[GRID_CELLS];
    uint32_t seq[GRID_CELLS];
    uint32_t counter = 0;

    if (start.r < 0 || start.r >= GRID_N || start.c < 0 || start.c >= GRID_N ||
        goal.r < 0 || goal.r >= GRID_N || goal.c < 0 || goal.c >= GRID_N) {
        return false;
    }
    if (grid[start.r][start.c] != CELL_FREE || grid[goal.r][goal.c] != CELL_FREE) {
        return false;
    }
    for (int i = 0; i < GRID_CELLS; ++i) {
        g[i] = INT_MAX;
        parent[i] = -1;
        open[i] = closed[i] = false;
        seq[i] = 0;
    }

    const int s = idx_of(start.r, start.c);
    const int goal_i = idx_of(goal.r, goal.c);
    g[s] = 0;
    open[s] = true;
    seq[s] = counter++;

    for (;;) {
        int best = -1, best_f = 0, best_h = 0;
        for (int i = 0; i < GRID_CELLS; ++i) {
            if (!open[i]) {
                continue;
            }
            int h = manhattan(i / GRID_N, i % GRID_N, goal.r, goal.c);
            int f = g[i] + h;
            if (best < 0 || f < best_f || (f == best_f && h < best_h) ||
                (f == best_f && h == best_h && seq[i] < seq[best])) {
                best = i; best_f = f; best_h = h;
            }
        }
        if (best < 0) {
            return false;                       /* open list empty: no path */
        }
        if (best == goal_i) {
            break;
        }
        open[best] = false;
        closed[best] = true;

        const int br = best / GRID_N, bc = best % GRID_N;
        for (int k = 0; k < 4; ++k) {
            int nr = br + k_dr[k], nc = bc + k_dc[k];
            if (nr < 0 || nr >= GRID_N || nc < 0 || nc >= GRID_N) {
                continue;
            }
            if (grid[nr][nc] != CELL_FREE) {
                continue;
            }
            int ni = idx_of(nr, nc);
            if (closed[ni]) {
                continue;
            }
            int ng = g[best] + 1;
            if (ng < g[ni]) {
                g[ni] = ng;
                parent[ni] = best;
                if (!open[ni]) {
                    open[ni] = true;
                    seq[ni] = counter++;
                }
            }
        }
    }

    int len = 0;
    for (int i = goal_i; i != -1; i = parent[i]) {
        ++len;
    }
    *out_len = (uint8_t)len;
    int k = len - 1;
    for (int i = goal_i; i != -1; i = parent[i], --k) {
        out[k].r = (int8_t)(i / GRID_N);
        out[k].c = (int8_t)(i % GRID_N);
    }
    return true;
}

bool nav_plan(nav_t *n)
{
    n->has_route = nav_astar((const uint8_t (*)[GRID_N])n->grid, n->pos, n->goal,
                             n->route, &n->route_len);
    n->route_idx = 0;
    if (!n->has_route) {
        n->route[0] = n->pos;
        n->route_len = 1;
    }
    return n->has_route;
}

bool nav_close_cell(nav_t *n, int r, int c)
{
    if (r < 0 || r >= GRID_N || c < 0 || c >= GRID_N) {
        return false;
    }
    n->grid[r][c] = CELL_CLOSED;
    return true;
}

bool nav_route_contains(const nav_t *n, int r, int c)
{
    if (!n->has_route) {
        return false;
    }
    for (unsigned i = n->route_idx; i < n->route_len; ++i) {
        if (n->route[i].r == r && n->route[i].c == c) {
            return true;
        }
    }
    return false;
}

int nav_steps_left(const nav_t *n)
{
    return n->has_route ? (int)n->route_len - 1 - (int)n->route_idx : -1;
}

bool nav_advance(nav_t *n)
{
    if (n->arrived || !n->has_route || (unsigned)n->route_idx + 1u >= n->route_len) {
        return false;
    }
    n->route_idx++;
    n->pos = n->route[n->route_idx];
    n->cells_moved++;
    if (n->pos.r == n->goal.r && n->pos.c == n->goal.c) {
        n->arrived = true;
    }
    return true;
}

void nav_route_string(const nav_t *n, char *buf, size_t cap)
{
    size_t len = 0;
    buf[0] = '\0';
    if (!n->has_route) {
        snprintf(buf, cap, "(none)");
        return;
    }
    for (unsigned i = n->route_idx; i < n->route_len && len + 12u < cap; ++i) {
        len += (size_t)snprintf(buf + len, cap - len, "%s(%d,%d)", i > n->route_idx ? "->" : "",
                                n->route[i].r, n->route[i].c);
    }
}

void nav_map_row(const nav_t *n, int r, char *buf, size_t cap)
{
    size_t len = 0;
    buf[0] = '\0';
    for (int c = 0; c < GRID_N && len + 3u < cap; ++c) {
        char ch = n->grid[r][c] == CELL_BLOCKED ? '#' : n->grid[r][c] == CELL_CLOSED ? 'X' : '.';
        if (nav_route_contains(n, r, c)) { ch = '*'; }
        if (n->goal.r == r && n->goal.c == c) { ch = 'G'; }
        if (n->pos.r == r && n->pos.c == c) { ch = 'V'; }
        len += (size_t)snprintf(buf + len, cap - len, "%c%s", ch, c + 1 < GRID_N ? " " : "");
    }
}
