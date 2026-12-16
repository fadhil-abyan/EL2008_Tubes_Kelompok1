
#include "GeofenceAllert.h"

// Poligon SEMENTARA (meter dari titik acuan ITB). Ganti dengan titik asli. 
#define NUM_DEFAULT_VERTICES 12U // inisialisasi poligon persegi dengan 4 titik sudut (unsigned)
static const float default_x[NUM_DEFAULT_VERTICES] = { -232.1f, -22.1f, 198.9f, 232.1f, 243.1f, 210.0f, 121.6f, -44.2f, -221.0f, -265.2f, -276.3f, -254.2f }; // daftar koordinat X
static const float default_y[NUM_DEFAULT_VERTICES] = { -199.0f, -210.1f, -199.0f, -33.2f, 143.7f, 320.7f, 420.2f, 431.2f, 398.1f, 221.1f, 33.2f, -99.5f }; // daftar koordinat Y
// - FUNGSI INISIALISASI AWAL GEOFENCE - 
void geofence_init(GeofenceConfig *geo, AlertState *alert)
{
    uint8_t i;

    // titik koordinat lokasi di ITB sebagai acuan lokasi didalam ITB
    geo->origin.lat_e7 = -68915000L;   // -6.8915 derajat (garis lintang)
    geo->origin.lon_e7 = 1076107000L;  // 107.6107 derajat (garis bujur)
    geo->cos_lat0 = 0.99278f;          // cos(6.8915 derajat) = 0.992775 

    geo->num_vertices = NUM_DEFAULT_VERTICES;

    for (i = 0; i < NUM_DEFAULT_VERTICES; i++) { // looping untuk memetakan sudut 
        geo->vertices[i].x_m = default_x[i];
        geo->vertices[i].y_m = default_y[i];
    }

    // - lapisan luar poligon : berbentuk persegi  - 
    geo->min_x = geo->max_x = geo->vertices[0].x_m; // deklarasi max = min = -300
    geo->min_y = geo->max_y = geo->vertices[0].y_m; // deklarasi max = min = -250

    for (i = 1; i < geo->num_vertices; i++) {
        if (geo->vertices[i].x_m < geo->min_x) geo->min_x = geo->vertices[i].x_m;
        if (geo->vertices[i].x_m > geo->max_x) geo->max_x = geo->vertices[i].x_m;
        if (geo->vertices[i].y_m < geo->min_y) geo->min_y = geo->vertices[i].y_m;
        if (geo->vertices[i].y_m > geo->max_y) geo->max_y = geo->vertices[i].y_m;
    }

    alert->geofence_status    = GEO_UNKNOWN; // status jika belum ada pembacaan di GPS
    alert->outside_streak     = 0;
    alert->warning_threshold  = WARNING_K;  
    alert->emergency_threshold = EMERGENCY_M;
    alert->warning_active     = 0; // warning mati
    alert->emergency_trigger  = 0; // emergency mati
}

void geofence_point_in_polygon(const GeofenceConfig *geo,
                               float x, float y, uint8_t *inside)
{
    uint8_t i;
    uint8_t j;
    float xi, yi, xj, yj, x_cross;

    *inside = 0;
    j = geo->num_vertices - 1;

    for (i = 0; i < geo->num_vertices; i++) {
        xi = geo->vertices[i].x_m;  yi = geo->vertices[i].y_m;
        xj = geo->vertices[j].x_m;  yj = geo->vertices[j].y_m;

        // Apakah sisi (j -> i) melintasi garis horizontal setinggi y? 
        if ((yi > y) != (yj > y)) {
            // Titik x tempat sisi memotong garis horizontal 
            x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi;
            if (x < x_cross) {
                *inside = !(*inside);   // satu perpotongan lagi: balik status 
            }
        }
        j = i;
    }
}

void geofence_evaluate(const GeofenceConfig *geo, const FilterState *flt,
                       uint8_t fix_status, AlertState *alert)
{
    uint8_t inside;

    // KASUS 1: data tidak bisa dipakai 
    if (fix_status != FIX_VALID || flt->initialized == 0) {
        if (flt->nofix_streak >= NOFIX_RESET_LIMIT) {
            alert->geofence_status = GEO_UNKNOWN;
        }
        return;   // dropout singkat: status lama dipertahankan 
    }

    // KASUS 2: bounding box (cek cepat) 
    if (flt->filtered_xy.x_m < geo->min_x || flt->filtered_xy.x_m > geo->max_x ||
        flt->filtered_xy.y_m < geo->min_y || flt->filtered_xy.y_m > geo->max_y) {
        inside = 0;
    } else {
        // KASUS 3: Ray Casting 
        geofence_point_in_polygon(geo, flt->filtered_xy.x_m,
                                  flt->filtered_xy.y_m, &inside);
    }

    // Hitungan berturut-turut (FSM hysteresis) 
    if (inside == 1) {
        alert->geofence_status   = GEO_INSIDE;
        alert->outside_streak    = 0;
        alert->warning_active    = 0;
        alert->emergency_trigger = 0;
    } else {
        alert->geofence_status = GEO_OUTSIDE;
        if (alert->outside_streak < 255) {
            alert->outside_streak++;
        }
        if (alert->outside_streak >= alert->warning_threshold) {
            alert->warning_active = 1;
        }
        if (alert->outside_streak >= alert->emergency_threshold) {
            alert->emergency_trigger = 1;
        }
    }
}

void geofence_get_outputs(const AlertState *alert,
                          uint8_t *led_mode, uint8_t *pin8_level)
{
    if (alert->emergency_trigger == 1) {
        *led_mode = LED_SOLID;  *pin8_level = 1;
    } else if (alert->warning_active == 1) {
        *led_mode = LED_BLINK;  *pin8_level = 0;
    } else {
        *led_mode = LED_OFF;    *pin8_level = 0;
    }
}
