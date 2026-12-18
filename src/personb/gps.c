/* gps.c - GPS logging (Person B). */
#include "gps.h"

void gps_from_cell(int row, int col, double *lat, double *lon)
{
    *lat = GPS_LAT0 + GPS_STEP_DEG * row;
    *lon = GPS_LON0 + GPS_STEP_DEG * col;
}

FILE *gps_open(const char *path)
{
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        return NULL;
    }
    fprintf(fp, "%s\n", GPS_CSV_HEADER);
    fflush(fp);
    return fp;
}

int gps_write(FILE *fp, uint32_t tick, int row, int col)
{
    double lat, lon;
    gps_from_cell(row, col, &lat, &lon);
    if (fprintf(fp, "%u,%d,%d,%.4f,%.4f\n", (unsigned)tick, row, col, lat, lon) < 0) {
        return -1;
    }
    return fflush(fp) == 0 ? 0 : -1;
}
