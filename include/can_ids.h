/* can_ids.h - CAN identifiers and payload layouts (shared Person A / Person B).
 *
 * The assignment fixes only 0x160 (road closed) and the attack ID 0x666.
 * All other IDs are project conventions defined here - Person B should use
 * these constants rather than hard-coding values.
 *
 * Payloads are big-endian.
 */
#ifndef CAN_IDS_H
#define CAN_IDS_H

#include <stdint.h>

/* ---- Owned by Person A ------------------------------------------------- */
#define CAN_ID_SPEED          0x100u /* len 2: u16 wheel speed, 0.1 km/h        */
#define CAN_ID_DRIVER_REQ     0x110u /* len 2: u16 requested speed, km/h        */
#define CAN_ID_LIDAR          0x120u /* len 4: u16 distance cm, u16 closing cm/s */
#define CAN_ID_CAMERA         0x121u /* len 2: u16 distance cm                  */
#define CAN_ID_OBSTACLE_CLEAR 0x122u /* len 1: 1 = obstacle cleared             */

/* ---- Frames sourced by the sensor simulator, HANDLED by Person B -------- */
#define CAN_ID_COOLANT_TEMP   0x140u /* len 2: i16 coolant temp, 0.1 degC       */
#define CAN_ID_BATTERY_TEMP   0x150u /* len 2: i16 battery temp, 0.1 degC       */
#define CAN_ID_ROAD_CLOSED    0x160u /* len 2: u8 row, u8 column (assignment)   */
#define CAN_ID_OBD_REQUEST    0x7DFu /* len 2: u8 mode, u8 pid (see below)      */

/* OBD request modes/PIDs (assignment: speed 0x0D, coolant 0x05, charge 0x5B). */
#define OBD_MODE_CURRENT_DATA 0x01u
#define OBD_MODE_READ_DTC     0x03u
#define OBD_MODE_CLEAR_DTC    0x04u
#define OBD_PID_COOLANT       0x05u
#define OBD_PID_SPEED         0x0Du
#define OBD_PID_CHARGE        0x5Bu

/* ---- Transport control frames (never enter the handler table) ----------- */
#define CAN_ID_SYNC           0x7F0u /* controller -> sensor: u16 tick, u16 actual speed 0.1 km/h */
#define CAN_ID_TICK_END       0x7FFu /* sensor -> controller: u16 tick (end-of-tick marker)       */

/* ---- Attack scenario (Mission 7) ---------------------------------------- */
#define CAN_ID_ATTACK_UNKNOWN 0x666u

#endif
