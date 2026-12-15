#include <stdio.h>
#include <string.h>
#include "gps_filter.h"
#include "GeofenceAllert.h"

static GeofenceConfig geo; static FilterState flt; static AlertState alert;

/* Satu detik: buat data GPS dari posisi (x,y) meter, lalu jalankan filter + geofence */
static void step(float x, float y, uint8_t fix, int t)
{
    GpsRawData raw; LocalPoint p;
    memset(&raw, 0, sizeof(raw));
    p.x_m = x; p.y_m = y;
    gps_filter_project_to_geo(&p, &geo, &raw.raw_pos);
    raw.fix_status = fix;
    filter_update(&flt, &geo, &raw);
    geofence_evaluate(&geo, &flt, fix, &alert);
    printf("t=%3d raw=(%6.1f,%6.1f) filt=(%6.1f,%6.1f) jump=%d geo=%d streak=%d W=%d E=%d\n",
           t, x, y, flt.filtered_xy.x_m, flt.filtered_xy.y_m, flt.jump_rejected,
           alert.geofence_status, alert.outside_streak, alert.warning_active, alert.emergency_trigger);
}
static void reset_all(void){ geofence_init(&geo,&alert); gps_filter_init(&flt); }

int main(void)
{
    int t; float x;
    printf("cos_lat0 milikmu = %.5f\n", geo.cos_lat0);

    printf("\n--- A: jalan 4 m/s ke timur keluar batas x=300 ---\n");
    reset_all();
    printf("cos_lat0 = %.5f\n", geo.cos_lat0);
    for (t = 70; t <= 85; t++) { x = 4.0f * (float)t; step(x, 0.0f, FIX_VALID, t); }

    printf("\n--- B: titik awal GPS salah (loncat 100 m), lalu posisi benar ---\n");
    reset_all();
    step(0.0f, 0.0f, FIX_VALID, 0);
    for (t = 1; t <= 6; t++) step(100.0f, 0.0f, FIX_VALID, t);

    printf("\n--- C: GPS hilang 12 detik lalu kembali ---\n");
    reset_all();
    step(0.0f, 0.0f, FIX_VALID, 0);
    for (t = 1; t <= 12; t++) step(0.0f, 0.0f, FIX_NONE, t);
    step(0.0f, 0.0f, FIX_VALID, 13);
    return 0;
}