/* dtc.c - Diagnostic Trouble Code linked lists (Person B). */
#include "dtc.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void list_init(dtc_list_t *l)
{
    l->head = l->tail = NULL;
    l->count = 0;
}

static void list_append(dtc_list_t *l, dtc_node_t *n)
{
    n->next = NULL;
    if (l->tail != NULL) {
        l->tail->next = n;
    } else {
        l->head = n;
    }
    l->tail = n;
    l->count++;
}

void dtc_store_init(dtc_store_t *s)
{
    list_init(&s->stored);
    list_init(&s->cleared);
}

const dtc_node_t *dtc_find(const dtc_list_t *l, const char *code)
{
    for (const dtc_node_t *n = l->head; n != NULL; n = n->next) {
        if (strcmp(n->code, code) == 0) {
            return n;
        }
    }
    return NULL;
}

int dtc_report(dtc_store_t *s, const char *code, const char *desc, uint32_t tick)
{
    dtc_node_t *n = (dtc_node_t *)dtc_find(&s->stored, code);
    if (n != NULL) {
        n->count++;
        n->last_tick = tick;
        n->active = true;
        return 0;
    }
    n = malloc(sizeof *n);
    if (n == NULL) {
        return -1;
    }
    memset(n, 0, sizeof *n);
    snprintf(n->code, sizeof n->code, "%s", code);
    snprintf(n->desc, sizeof n->desc, "%s", desc);
    n->first_tick = n->last_tick = tick;
    n->count = 1;
    n->active = true;
    list_append(&s->stored, n);
    return 1;
}

bool dtc_set_inactive(dtc_store_t *s, const char *code, uint32_t tick)
{
    dtc_node_t *n = (dtc_node_t *)dtc_find(&s->stored, code);
    if (n == NULL) {
        return false;
    }
    if (n->active) {
        n->active = false;
        n->inactive_tick = tick;
    }
    return true;
}

size_t dtc_clear_all(dtc_store_t *s, uint32_t tick)
{
    size_t moved = 0;
    dtc_node_t *n = s->stored.head;
    while (n != NULL) {
        dtc_node_t *next = n->next;
        n->cleared_tick = tick;
        list_append(&s->cleared, n);
        moved++;
        n = next;
    }
    list_init(&s->stored);
    return moved;
}

static void status_text(const dtc_node_t *n, bool cleared, char *buf, size_t cap)
{
    if (cleared) {
        snprintf(buf, cap, "cleared by OBD Mode 04 at %us", (unsigned)n->cleared_tick);
    } else if (n->active) {
        snprintf(buf, cap, "active");
    } else {
        snprintf(buf, cap, "stored (inactive since %us)", (unsigned)n->inactive_tick);
    }
}

static void dump_list(FILE *fp, const dtc_list_t *l, bool cleared)
{
    fprintf(fp, "  %-6s %-42s %6s %6s %6s  %s\n", "CODE", "DESCRIPTION", "FIRST", "LAST", "COUNT", "STATUS");
    if (l->head == NULL) {
        fprintf(fp, "  (none)\n");
    }
    for (const dtc_node_t *n = l->head; n != NULL; n = n->next) {
        char st[48];
        status_text(n, cleared, st, sizeof st);
        fprintf(fp, "  %-6s %-42s %5us %5us %6u  %s\n", n->code, n->desc,
                (unsigned)n->first_tick, (unsigned)n->last_tick, (unsigned)n->count, st);
    }
}

int dtc_write_report(const dtc_store_t *s, const char *path, uint32_t end_tick)
{
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        return -1;
    }
    fprintf(fp, "SmartEV diagnostic trouble code report (end of drive, t=%us)\n\n", (unsigned)end_tick);
    fprintf(fp, "Stored DTCs (%zu) - reported by OBD-II Mode 03:\n", s->stored.count);
    dump_list(fp, &s->stored, false);
    fprintf(fp, "\nCleared DTCs (%zu) - erased by OBD-II Mode 04, kept here as history:\n", s->cleared.count);
    dump_list(fp, &s->cleared, true);
    return fclose(fp) == 0 ? 0 : -1;
}

static void list_free(dtc_list_t *l)
{
    dtc_node_t *n = l->head;
    while (n != NULL) {
        dtc_node_t *next = n->next;
        free(n);
        n = next;
    }
    list_init(l);
}

void dtc_store_free(dtc_store_t *s)
{
    list_free(&s->stored);
    list_free(&s->cleared);
}

bool dtc_encode(const char *code, uint8_t *hi, uint8_t *lo)
{
    static const char k_sys[4] = { 'P', 'C', 'B', 'U' };
    unsigned sys = 4u, d[4];
    if (strlen(code) != 5u) {
        return false;
    }
    for (unsigned i = 0; i < 4u; ++i) {
        if (code[0] == k_sys[i]) { sys = i; }
    }
    for (unsigned i = 0; i < 4u; ++i) {
        char ch = code[1 + i];
        if (ch >= '0' && ch <= '9')      { d[i] = (unsigned)(ch - '0'); }
        else if (ch >= 'A' && ch <= 'F') { d[i] = (unsigned)(ch - 'A' + 10); }
        else { return false; }
    }
    if (sys > 3u || d[0] > 3u) {
        return false;
    }
    *hi = (uint8_t)((sys << 6) | (d[0] << 4) | d[1]);
    *lo = (uint8_t)((d[2] << 4) | d[3]);
    return true;
}

void dtc_decode(uint8_t hi, uint8_t lo, char out[DTC_CODE_LEN])
{
    static const char k_sys[4] = { 'P', 'C', 'B', 'U' };
    snprintf(out, DTC_CODE_LEN, "%c%u%X%X%X", k_sys[hi >> 6], (unsigned)((hi >> 4) & 0x3u),
             (unsigned)(hi & 0xFu), (unsigned)(lo >> 4), (unsigned)(lo & 0xFu));
}
