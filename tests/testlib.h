/* testlib.h - tiny assertion harness. */
#ifndef TESTLIB_H
#define TESTLIB_H
#include <stdio.h>
static int g_checks, g_fails;
#define CHECK(cond) do { g_checks++; if (!(cond)) { g_fails++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define TEST_DONE(name) do { printf("%s: %d checks, %d failed -> %s\n", name, g_checks, g_fails, \
    g_fails ? "FAIL" : "PASS"); return g_fails ? 1 : 0; } while (0)
#endif
