/* obd.c - OBD-II responses (Person B). The printed value is a real
 * encode -> bytes -> decode round trip, not a copy of a variable. */
#include "obd.h"

#include <stdio.h>
#include <string.h>
#include "can_ids.h"

static uint8_t clamp_u8(double x)
{
    if (x < 0.0)   { return 0u; }
    if (x > 255.0) { return 255u; }
    return (uint8_t)(x + 0.5);
}

const char *obd_request_name(uint8_t mode, uint8_t pid)
{
    if (mode == OBD_MODE_CURRENT_DATA) {
        switch (pid) {
        case OBD_PID_SPEED:   return "Mode 01 PID 0x0D vehicle speed";
        case OBD_PID_COOLANT: return "Mode 01 PID 0x05 coolant temperature";
        case OBD_PID_CHARGE:  return "Mode 01 PID 0x5B EV battery charge";
        default:              return "Mode 01 unsupported PID";
        }
    }
    if (mode == OBD_MODE_READ_DTC)  { return "Mode 03 read stored DTCs"; }
    if (mode == OBD_MODE_CLEAR_DTC) { return "Mode 04 clear DTCs"; }
    return "unsupported service";
}

static size_t negative(uint8_t mode, uint8_t nrc, uint8_t *r)
{
    r[0] = OBD_NEGATIVE_RESPONSE;
    r[1] = mode;
    r[2] = nrc;
    return 3;
}

size_t obd_service(const obd_inputs_t *in, const dtc_list_t *stored, uint8_t mode, uint8_t pid,
                   uint8_t *r, size_t cap)
{
    size_t n = 0;
    if (cap < 3) {
        return 0;
    }
    switch (mode) {
    case OBD_MODE_CURRENT_DATA:
        r[n++] = (uint8_t)(mode + 0x40u);
        r[n++] = pid;
        switch (pid) {
        case OBD_PID_SPEED:   r[n++] = clamp_u8(in->speed_kmh); return n;
        case OBD_PID_COOLANT: r[n++] = clamp_u8(in->coolant_c + 40.0); return n;
        case OBD_PID_CHARGE:  r[n++] = clamp_u8(in->battery_pct * 255.0 / 100.0); return n;
        default:              return negative(mode, OBD_NRC_PID_UNSUPPORTED, r);
        }
    case OBD_MODE_READ_DTC: {
        r[n++] = (uint8_t)(mode + 0x40u);
        size_t count_at = n++;
        uint8_t count = 0;
        for (const dtc_node_t *d = stored->head; d != NULL; d = d->next) {
            uint8_t hi, lo;
            if (n + 2u <= cap && dtc_encode(d->code, &hi, &lo)) {
                r[n++] = hi;
                r[n++] = lo;
                count++;
            }
        }
        r[count_at] = count;
        return n;
    }
    case OBD_MODE_CLEAR_DTC:
        if (!in->clear_allowed) {
            return negative(mode, OBD_NRC_CONDITIONS_NOT_OK, r);
        }
        r[n++] = (uint8_t)(mode + 0x40u);
        return n;
    default:
        return negative(mode, OBD_NRC_SERVICE_UNSUPPORTED, r);
    }
}

size_t obd_frames(const uint8_t *p, size_t len, can_frame_t *frames, size_t max)
{
    size_t nf = 0, off = 0;
    unsigned seq = 1;
    while (nf < max) {
        uint8_t d[CAN_MAX_DATA];
        memset(d, 0x55, sizeof d);
        size_t take;
        if (len <= 7u) {                        /* single frame */
            d[0] = (uint8_t)len;
            take = len;
            memcpy(&d[1], p, take);
        } else if (off == 0) {                  /* first frame */
            d[0] = (uint8_t)(0x10u | ((len >> 8) & 0x0Fu));
            d[1] = (uint8_t)(len & 0xFFu);
            take = 6u;
            memcpy(&d[2], p, take);
        } else {                                /* consecutive frame */
            d[0] = (uint8_t)(0x20u | (seq++ & 0x0Fu));
            take = (len - off < 7u) ? len - off : 7u;
            memcpy(&d[1], p + off, take);
        }
        off += take;
        can_frame_build(&frames[nf++], CAN_ID_OBD_RESPONSE, d, CAN_MAX_DATA);
        if (len <= 7u || off >= len) {
            break;
        }
    }
    return nf;
}

void obd_decode(const uint8_t *p, size_t len, char *out, size_t cap)
{
    if (len >= 3u && p[0] == OBD_NEGATIVE_RESPONSE) {
        const char *why = p[2] == OBD_NRC_CONDITIONS_NOT_OK ? "conditions not correct"
                        : p[2] == OBD_NRC_PID_UNSUPPORTED   ? "PID not supported"
                                                            : "service not supported";
        snprintf(out, cap, "negative response to mode 0x%02X: NRC 0x%02X (%s)",
                 (unsigned)p[1], (unsigned)p[2], why);
        return;
    }
    if (len >= 3u && p[0] == OBD_MODE_CURRENT_DATA + 0x40u) {
        unsigned a = p[2];
        switch (p[1]) {
        case OBD_PID_SPEED:
            snprintf(out, cap, "speed = %u km/h (A=%u)", a, a);
            return;
        case OBD_PID_COOLANT:
            snprintf(out, cap, "coolant = %d C (A=%u, A-40)", (int)a - 40, a);
            return;
        case OBD_PID_CHARGE:
            snprintf(out, cap, "battery charge = %.1f %% (A=%u, A*100/255)", a * 100.0 / 255.0, a);
            return;
        default:
            break;
        }
    }
    if (len >= 2u && p[0] == OBD_MODE_READ_DTC + 0x40u) {
        size_t n = (size_t)snprintf(out, cap, "%u stored DTC(s):", (unsigned)p[1]);
        for (size_t i = 2; i + 1u < len && n + 8u < cap; i += 2u) {
            char code[DTC_CODE_LEN];
            dtc_decode(p[i], p[i + 1u], code);
            n += (size_t)snprintf(out + n, cap - n, " %s", code);
        }
        if (p[1] == 0) {
            snprintf(out + n, cap - n, " none");
        }
        return;
    }
    if (len >= 1u && p[0] == OBD_MODE_CLEAR_DTC + 0x40u) {
        snprintf(out, cap, "DTCs cleared");
        return;
    }
    snprintf(out, cap, "unrecognised response");
}
