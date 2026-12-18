/* Unit tests of Person B's A* planner on the 8x8 assignment grid. */
#include <stdlib.h>
#include <string.h>
#include "../src/personb/navigation.h"
#include "testlib.h"

/* Independent reference: breadth-first search distance (unit edge costs). */
static int bfs_steps(const uint8_t g[GRID_N][GRID_N], cell_t s, cell_t t)
{
    int dist[GRID_N][GRID_N];
    cell_t q[GRID_CELLS];
    int head = 0, tail = 0;
    for (int r = 0; r < GRID_N; r++) { for (int c = 0; c < GRID_N; c++) { dist[r][c] = -1; } }
    if (g[s.r][s.c] != CELL_FREE || g[t.r][t.c] != CELL_FREE) { return -1; }
    dist[s.r][s.c] = 0;
    q[tail++] = s;
    static const int dr[4] = { 0, 1, 0, -1 }, dc[4] = { 1, 0, -1, 0 };
    while (head < tail) {
        cell_t u = q[head++];
        for (int k = 0; k < 4; k++) {
            int nr = u.r + dr[k], nc = u.c + dc[k];
            if (nr < 0 || nr >= GRID_N || nc < 0 || nc >= GRID_N || g[nr][nc] != CELL_FREE || dist[nr][nc] >= 0) { continue; }
            dist[nr][nc] = dist[u.r][u.c] + 1;
            q[tail++] = (cell_t){ (int8_t)nr, (int8_t)nc };
        }
    }
    return dist[t.r][t.c];
}

static int path_valid(const uint8_t g[GRID_N][GRID_N], const cell_t *p, int len, cell_t s, cell_t t)
{
    if (len < 1 || p[0].r != s.r || p[0].c != s.c || p[len - 1].r != t.r || p[len - 1].c != t.c) { return 0; }
    for (int i = 0; i < len; i++) {
        if (g[p[i].r][p[i].c] != CELL_FREE) { return 0; }
        if (i > 0 && abs(p[i].r - p[i - 1].r) + abs(p[i].c - p[i - 1].c) != 1) { return 0; }   /* 4-way, one step */
    }
    return 1;
}

int main(void)
{
    nav_t n;
    nav_init(&n);
    CHECK(n.pos.r == 0 && n.pos.c == 0 && n.goal.r == 7 && n.goal.c == 7);
    CHECK(n.grid[1][1] == CELL_BLOCKED && n.grid[0][0] == CELL_FREE && n.grid[7][7] == CELL_FREE);

    /* Initial route: valid, 4-directional, and as short as BFS says. */
    CHECK(nav_plan(&n));
    CHECK(path_valid((const uint8_t (*)[GRID_N])n.grid, n.route, n.route_len, n.pos, n.goal));
    CHECK(nav_steps_left(&n) == 14);
    CHECK(nav_steps_left(&n) == bfs_steps((const uint8_t (*)[GRID_N])n.grid, n.pos, n.goal));
    CHECK(nav_route_contains(&n, 4, 7));

    /* A* equals BFS from every free start cell (optimality on this map). */
    int starts = 0, agree = 0;
    for (int r = 0; r < GRID_N; r++) {
        for (int c = 0; c < GRID_N; c++) {
            if (n.grid[r][c] != CELL_FREE) { continue; }
            cell_t s = { (int8_t)r, (int8_t)c }, p[GRID_CELLS];
            uint8_t len = 0;
            bool ok = nav_astar((const uint8_t (*)[GRID_N])n.grid, s, n.goal, p, &len);
            int ref = bfs_steps((const uint8_t (*)[GRID_N])n.grid, s, n.goal);
            starts++;
            if ((ok && ref == len - 1 && path_valid((const uint8_t (*)[GRID_N])n.grid, p, len, s, n.goal)) || (!ok && ref < 0)) { agree++; }
        }
    }
    CHECK(starts > 40 && agree == starts);

    /* Move 4 cells (t=5..20), then the 0x160 closure of (4,7) and a replan from (0,4). */
    for (int i = 0; i < 4; i++) { CHECK(nav_advance(&n)); }
    CHECK(n.pos.r == 0 && n.pos.c == 4 && n.cells_moved == 4 && nav_steps_left(&n) == 10);
    CHECK(nav_close_cell(&n, 4, 7));
    CHECK(n.grid[4][7] == CELL_CLOSED);
    CHECK(nav_plan(&n));
    CHECK(n.route[0].r == 0 && n.route[0].c == 4);                       /* from the current cell */
    CHECK(!nav_route_contains(&n, 4, 7));
    CHECK(path_valid((const uint8_t (*)[GRID_N])n.grid, n.route, n.route_len, n.pos, n.goal));
    CHECK(nav_steps_left(&n) == bfs_steps((const uint8_t (*)[GRID_N])n.grid, n.pos, n.goal));
    CHECK(nav_steps_left(&n) == 18);

    /* Out-of-grid closure rejected; unreachable goal reported. */
    CHECK(!nav_close_cell(&n, 8, 0) && !nav_close_cell(&n, -1, 3));
    nav_t m;
    nav_init(&m);
    nav_close_cell(&m, 6, 7);
    nav_close_cell(&m, 7, 6);
    CHECK(!nav_plan(&m) && nav_steps_left(&m) == -1 && !m.has_route);
    CHECK(!nav_advance(&m));

    /* Driving to the goal marks arrival and stops further moves. */
    nav_t a;
    nav_init(&a);
    nav_plan(&a);
    int moves = 0;
    while (nav_advance(&a)) { moves++; }
    CHECK(moves == 14 && a.arrived && a.pos.r == 7 && a.pos.c == 7);

    char buf[256];
    nav_map_row(&a, 7, buf, sizeof buf);
    CHECK(strcmp(buf, ". . . # . . . V") == 0);
    TEST_DONE("test_navigation");
}
