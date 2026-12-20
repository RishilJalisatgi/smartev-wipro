/* obd.h - OBD-II diagnostic service, SAE J1979 subset (Person B, Mission 6).
 *
 * Request  CAN 0x7DF (len 2): [mode, pid]            (format from can_ids.h)
 * Response CAN 0x7E8 (len 8): ISO-TP single frame [n, mode+0x40, pid, A, ...]
 *                             or first + consecutive frames when n > 7.
 *   Mode 01 PID 0x0D vehicle speed        A         = km/h
 *   Mode 01 PID 0x05 coolant temperature  A - 40    = degC
 *   Mode 01 PID 0x5B EV battery charge    A*100/255 = %
 *   Mode 03          stored DTCs          count, then 2 bytes per DTC
 *   Mode 04          clear DTCs           refused (NRC 0x22) while the
 *                                         battery over-temperature is active
 */
#ifndef OBD_H
#define OBD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "can_frame.h"
#include "dtc.h"

#define CAN_ID_OBD_RESPONSE        0x7E8u
#define OBD_NEGATIVE_RESPONSE      0x7Fu
#define OBD_NRC_SERVICE_UNSUPPORTED 0x11u
#define OBD_NRC_PID_UNSUPPORTED     0x12u
#define OBD_NRC_CONDITIONS_NOT_OK   0x22u
#define OBD_MAX_PAYLOAD            64u
#define OBD_MAX_FRAMES             10u

typedef struct {
    double speed_kmh;
    double coolant_c;
    double battery_pct;
    bool   clear_allowed;
} obd_inputs_t;

/* ECU side. Builds the response payload (without ISO-TP PCI). For Mode 04 the
 * caller performs the clear when the response is positive (0x44). */
size_t obd_service(const obd_inputs_t *in, const dtc_list_t *stored, uint8_t mode, uint8_t pid,
                   uint8_t *resp, size_t cap);
/* ISO-TP segmentation into 8-byte 0x7E8 frames (padding 0x55). Returns the frame count. */
size_t obd_frames(const uint8_t *payload, size_t len, can_frame_t *frames, size_t max);
/* Tester side: decodes only the response bytes into text. */
void   obd_decode(const uint8_t *payload, size_t len, char *out, size_t cap);
const char *obd_request_name(uint8_t mode, uint8_t pid);

#endif
