/* dtc.h - Diagnostic Trouble Codes in singly linked lists (Person B, Mission 6).
 *
 * stored : codes currently held in memory (reported by OBD Mode 03), in the
 *          order they were first seen. A repeated code updates count/last time.
 * cleared: nodes erased by OBD Mode 04 are unlinked from `stored` and appended
 *          here, so the report still shows what was cleared and when.
 */
#ifndef DTC_H
#define DTC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DTC_CODE_LEN 6
#define DTC_DESC_LEN 64

/* Catalogue: code, description */
#define DTC_CAN_UNKNOWN_ID    "U1001", "CAN frame with unknown ID rejected"
#define DTC_CAN_BAD_LENGTH    "U1002", "CAN frame with invalid length rejected"
#define DTC_CAN_CHECKSUM      "U1003", "CAN frame checksum mismatch"
#define DTC_CAN_FLOOD         "U1004", "CAN bus flooding detected"
#define DTC_BATTERY_OVERTEMP  "P0A7E", "Battery pack over-temperature (>60 C)"
#define DTC_BATTERY_LOW       "P0A7D", "Battery state of charge low (<20%)"
#define DTC_OVERSPEED         "P1081", "Vehicle speed above 80 km/h"
#define DTC_OBSTACLE_BRAKE    "C1500", "Automatic emergency braking (TTC < 2 s)"
#define DTC_V2V_WARNING       "U2001", "V2V brake warning received"
#define DTC_ROUTE_CLOSURE     "B1601", "Road closure - route recalculated"
#define DTC_NO_ROUTE          "B1602", "No route to destination"

typedef struct dtc_node {
    char             code[DTC_CODE_LEN];
    char             desc[DTC_DESC_LEN];
    uint32_t         first_tick;
    uint32_t         last_tick;
    uint32_t         count;
    bool             active;          /* condition currently present     */
    uint32_t         inactive_tick;   /* when the condition went away    */
    uint32_t         cleared_tick;    /* when erased by OBD Mode 04      */
    struct dtc_node *next;
} dtc_node_t;

typedef struct {
    dtc_node_t *head;
    dtc_node_t *tail;
    size_t      count;
} dtc_list_t;

typedef struct {
    dtc_list_t stored;
    dtc_list_t cleared;
} dtc_store_t;

void dtc_store_init(dtc_store_t *s);
/* Adds or updates a code. Returns 1 if a new node was created, 0 if updated, -1 on OOM. */
int  dtc_report(dtc_store_t *s, const char *code, const char *desc, uint32_t tick);
/* Marks a stored code inactive (condition gone, kept in memory). Returns true if found. */
bool dtc_set_inactive(dtc_store_t *s, const char *code, uint32_t tick);
const dtc_node_t *dtc_find(const dtc_list_t *l, const char *code);
/* OBD Mode 04: moves every stored node to the cleared list. Returns how many. */
size_t dtc_clear_all(dtc_store_t *s, uint32_t tick);
int  dtc_write_report(const dtc_store_t *s, const char *path, uint32_t end_tick);
void dtc_store_free(dtc_store_t *s);

/* J1979 2-byte encoding: "P0A7E" <-> 0x0A 0x7E. */
bool dtc_encode(const char *code, uint8_t *hi, uint8_t *lo);
void dtc_decode(uint8_t hi, uint8_t lo, char out[DTC_CODE_LEN]);

#endif
