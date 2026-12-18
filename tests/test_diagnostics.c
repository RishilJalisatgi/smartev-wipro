/* Unit tests of Person B's GPS formula, DTC linked list, OBD-II service,
 * thermal thresholds and V2V message filter. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "can_ids.h"
#include "../src/personb/dtc.h"
#include "../src/personb/gps.h"
#include "../src/personb/obd.h"
#include "../src/personb/thermal.h"
#include "../src/personb/v2v.h"
#include "testlib.h"

static int near(double a, double b) { return fabs(a - b) < 1e-9; }

int main(void)
{
    /* ---- GPS ---- */
    double lat, lon;
    gps_from_cell(0, 0, &lat, &lon);
    CHECK(near(lat, 12.9340) && near(lon, 77.5340));
    gps_from_cell(4, 7, &lat, &lon);
    CHECK(near(lat, 12.9360) && near(lon, 77.5375));
    const char *path = "build/tests/gps_test.csv";
    FILE *fp = gps_open(path);
    CHECK(fp != NULL);
    if (fp) {
        CHECK(gps_write(fp, 5, 2, 3) == 0);
        fclose(fp);
        char text[200] = { 0 };
        FILE *in = fopen(path, "r");
        size_t got = in ? fread(text, 1, sizeof text - 1, in) : 0;
        if (in) { fclose(in); }
        CHECK(got > 0 && strcmp(text, "time,row,column,latitude,longitude\n5,2,3,12.9350,77.5355\n") == 0);
        remove(path);
    }

    /* ---- DTC linked list ---- */
    dtc_store_t s;
    dtc_store_init(&s);
    CHECK(s.stored.head == NULL && s.stored.count == 0);
    CHECK(dtc_report(&s, DTC_CAN_FLOOD, 16) == 1);
    CHECK(dtc_report(&s, DTC_BATTERY_OVERTEMP, 55) == 1);
    CHECK(dtc_report(&s, DTC_CAN_FLOOD, 20) == 0);                    /* repeat: update, no new node */
    CHECK(s.stored.count == 2 && strcmp(s.stored.head->code, "U1004") == 0);
    CHECK(s.stored.head->next == s.stored.tail && strcmp(s.stored.tail->code, "P0A7E") == 0);
    const dtc_node_t *f = dtc_find(&s.stored, "U1004");
    CHECK(f && f->count == 2 && f->first_tick == 16 && f->last_tick == 20);
    CHECK(dtc_find(&s.stored, "B9999") == NULL);
    CHECK(dtc_set_inactive(&s, "P0A7E", 65));
    f = dtc_find(&s.stored, "P0A7E");
    CHECK(f && !f->active && f->inactive_tick == 65);
    CHECK(!dtc_set_inactive(&s, "B9999", 65));
    CHECK(dtc_clear_all(&s, 66) == 2);
    CHECK(s.stored.head == NULL && s.stored.count == 0 && s.cleared.count == 2);
    CHECK(s.cleared.head->cleared_tick == 66 && strcmp(s.cleared.tail->code, "P0A7E") == 0);
    CHECK(dtc_report(&s, DTC_CAN_FLOOD, 67) == 1);                    /* reappears after clearing */
    CHECK(s.stored.count == 1);
    CHECK(dtc_write_report(&s, "build/tests/dtc_test.txt", 70) == 0);
    remove("build/tests/dtc_test.txt");
    dtc_store_free(&s);
    CHECK(s.stored.head == NULL && s.cleared.head == NULL);

    uint8_t hi, lo;
    char code[DTC_CODE_LEN];
    CHECK(dtc_encode("P0A7E", &hi, &lo) && hi == 0x0A && lo == 0x7E);
    CHECK(dtc_encode("U1004", &hi, &lo) && hi == 0xD0 && lo == 0x04);
    dtc_decode(hi, lo, code);
    CHECK(strcmp(code, "U1004") == 0);
    CHECK(!dtc_encode("X0000", &hi, &lo) && !dtc_encode("P4000", &hi, &lo) && !dtc_encode("P0A7", &hi, &lo));

    /* ---- OBD-II ---- */
    dtc_store_init(&s);
    dtc_report(&s, DTC_CAN_UNKNOWN_ID, 15);
    dtc_report(&s, DTC_BATTERY_OVERTEMP, 55);
    obd_inputs_t in = { .speed_kmh = 13.9, .coolant_c = 78.0, .battery_pct = 52.5, .clear_allowed = false };
    uint8_t r[OBD_MAX_PAYLOAD];
    char text[200];
    size_t n = obd_service(&in, &s.stored, OBD_MODE_CURRENT_DATA, OBD_PID_SPEED, r, sizeof r);
    CHECK(n == 3 && r[0] == 0x41 && r[1] == 0x0D && r[2] == 14);
    obd_decode(r, n, text, sizeof text);
    CHECK(strcmp(text, "speed = 14 km/h (A=14)") == 0);
    n = obd_service(&in, &s.stored, OBD_MODE_CURRENT_DATA, OBD_PID_COOLANT, r, sizeof r);
    CHECK(n == 3 && r[2] == 118);                                     /* 78 + 40 */
    obd_decode(r, n, text, sizeof text);
    CHECK(strstr(text, "coolant = 78 C") != NULL);
    n = obd_service(&in, &s.stored, OBD_MODE_CURRENT_DATA, OBD_PID_CHARGE, r, sizeof r);
    CHECK(n == 3 && r[2] == 134);                                     /* 52.5 * 255 / 100 = 133.9 */
    n = obd_service(&in, &s.stored, OBD_MODE_CURRENT_DATA, 0x0C, r, sizeof r);
    CHECK(n == 3 && r[0] == 0x7F && r[2] == OBD_NRC_PID_UNSUPPORTED);
    n = obd_service(&in, &s.stored, OBD_MODE_READ_DTC, 0, r, sizeof r);
    CHECK(n == 6 && r[0] == 0x43 && r[1] == 2 && r[2] == 0xD0 && r[3] == 0x01 && r[4] == 0x0A && r[5] == 0x7E);
    obd_decode(r, n, text, sizeof text);
    CHECK(strcmp(text, "2 stored DTC(s): U1001 P0A7E") == 0);
    n = obd_service(&in, &s.stored, OBD_MODE_CLEAR_DTC, 0, r, sizeof r);
    CHECK(n == 3 && r[0] == 0x7F && r[1] == 0x04 && r[2] == OBD_NRC_CONDITIONS_NOT_OK);
    in.clear_allowed = true;
    n = obd_service(&in, &s.stored, OBD_MODE_CLEAR_DTC, 0, r, sizeof r);
    CHECK(n == 1 && r[0] == 0x44);
    n = obd_service(&in, &s.stored, 0x09, 0, r, sizeof r);
    CHECK(n == 3 && r[0] == 0x7F && r[2] == OBD_NRC_SERVICE_UNSUPPORTED);

    can_frame_t frames[OBD_MAX_FRAMES];
    uint8_t sf[3] = { 0x41, 0x0D, 0x0E };
    CHECK(obd_frames(sf, 3, frames, OBD_MAX_FRAMES) == 1);
    CHECK(frames[0].id == CAN_ID_OBD_RESPONSE && frames[0].len == 8 && frames[0].data[0] == 3 &&
          frames[0].data[1] == 0x41 && frames[0].data[4] == 0x55 &&
          frames[0].checksum == can_frame_compute_checksum(&frames[0]));
    uint8_t big[20];
    for (int i = 0; i < 20; i++) { big[i] = (uint8_t)i; }
    CHECK(obd_frames(big, 20, frames, OBD_MAX_FRAMES) == 3);         /* FF(6) + CF(7) + CF(7) */
    CHECK(frames[0].data[0] == 0x10 && frames[0].data[1] == 20 && frames[0].data[2] == 0);
    CHECK(frames[1].data[0] == 0x21 && frames[1].data[1] == 6 && frames[2].data[0] == 0x22 && frames[2].data[7] == 19);
    dtc_store_free(&s);

    /* ---- thermal thresholds ---- */
    thermal_t t;
    thermal_init(&t);
    CHECK(thermal_update(&t) == 0 && !t.fan_on && !t.overtemp);       /* nothing received yet */
    thermal_set_coolant(&t, 899);
    CHECK(thermal_update(&t) == 0 && !t.fan_on);
    thermal_set_coolant(&t, 900);
    CHECK(thermal_update(&t) == THERM_EV_FAN_ON && t.fan_on);
    thermal_set_coolant(&t, 801);
    CHECK(thermal_update(&t) == 0 && t.fan_on);                       /* hysteresis */
    thermal_set_coolant(&t, 800);
    CHECK(thermal_update(&t) == THERM_EV_FAN_OFF && !t.fan_on);
    thermal_set_battery(&t, 600);
    CHECK(thermal_update(&t) == 0 && !t.overtemp);                    /* 60.0 C is not over */
    thermal_set_battery(&t, 601);
    CHECK(thermal_update(&t) == THERM_EV_OVERTEMP && t.overtemp);
    thermal_set_battery(&t, 650);
    CHECK(thermal_update(&t) == 0 && t.overtemp && t.overtemp_events == 1);
    thermal_set_battery(&t, 600);
    CHECK(thermal_update(&t) == THERM_EV_OVERTEMP_CLR && !t.overtemp); /* cleared at <= 60.0 C */

    /* ---- V2V filter and peer script ---- */
    char who[16];
    unsigned seq = 0;
    CHECK(v2v_parse_brake("SMARTEV-V2V|BRAKE|VEH-B|8", who, sizeof who, &seq) == 1 && strcmp(who, "VEH-B") == 0 && seq == 8);
    CHECK(v2v_parse_brake("SMARTEV-V2V|BRAKE|" V2V_SELF_ID "|1", who, sizeof who, &seq) == 0);  /* our own */
    CHECK(v2v_parse_brake("SMARTEV-V2V|HELLO|VEH-B|7", who, sizeof who, &seq) == 0);
    CHECK(v2v_parse_brake("WEATHER|RAIN|VEH-C", who, sizeof who, &seq) == 0);
    CHECK(v2v_parse_brake("OTHER-NET|BRAKE|VEH-B|8", who, sizeof who, &seq) == 0);
    CHECK(v2v_parse_brake("SMARTEV-V2V|BRAKE|VEH-B|8x", who, sizeof who, &seq) == 0);
    CHECK(v2v_parse_brake("", who, sizeof who, &seq) == 0);
    const char *msgs[4];
    int brake_ticks = 0, total = 0;
    for (uint32_t k = 0; k <= 70; k++) {
        size_t m = v2v_peer_script(k, msgs, 4);
        total += (int)m;
        for (size_t i = 0; i < m; i++) {
            if (v2v_parse_brake(msgs[i], NULL, 0, NULL)) { brake_ticks++; CHECK(k == 35); }
        }
    }
    CHECK(total == 3 && brake_ticks == 1);

    TEST_DONE("test_diagnostics");
}
