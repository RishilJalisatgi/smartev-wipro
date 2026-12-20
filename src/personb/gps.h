/* gps.h - GPS position logging to gps.csv every 5 s (Person B, Mission 4).
 *
 *   latitude  = 12.9340 + 0.0005 * row
 *   longitude = 77.5340 + 0.0005 * column
 * CSV: time,row,column,latitude,longitude   (4 decimals)
 */
#ifndef GPS_H
#define GPS_H

#include <stdint.h>
#include <stdio.h>

#define GPS_LAT0       12.9340
#define GPS_LON0       77.5340
#define GPS_STEP_DEG   0.0005
#define GPS_LOG_PERIOD 5u
#define GPS_CSV_HEADER "time,row,column,latitude,longitude"

void  gps_from_cell(int row, int col, double *lat, double *lon);
FILE *gps_open(const char *path);          /* writes the header */
int   gps_write(FILE *fp, uint32_t tick, int row, int col);   /* 0 ok */

#endif
