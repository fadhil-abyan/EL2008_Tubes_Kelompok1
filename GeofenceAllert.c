#include "GeofenceAllert.h"
#include "gps_filter.h" // memanggil fungsi filter punya aisyah 

#define ORIGIN_LAT_E7 (-68902800L)
#define ORIGIN_LON_E7 (1076104550L)
#define NUM_DEFAULT_VERTICES 16U // inisialisasi poligon untuk batasan kampus ganesha (16 batasan titik sudut)

static const GeoPoint default_verts[NUM_DEFAULT_VERTICES] = { // konstanta 16 titik sudut dalam derajat 
    { -68926200L, 1076082500L },  
    { -68927500L, 1076086800L },  
    { -68927200L, 1076104200L },  
    { -68926700L, 1076117200L },  
    { -68919500L, 1076123000L },  
    { -68910000L, 1076122300L }, 
    { -68899500L, 1076125400L },  
    { -68888000L, 1076126600L },  
    { -68884200L, 1076127800L },  
    { -68881800L, 1076127200L }, 
    { -68878100L, 1076115500L },  
    { -68878200L, 1076103500L },  
    { -68878700L, 1076093400L },  
    { -68879200L, 1076083700L },  
    { -68884500L, 1076082000L },  
    { -68911000L, 1076081300L }   
};

// - FUNGSI INISIALISASI AWAL GEOFENCE - 
void geofence_init(GeofenceConfig *geo, AlertState *alert){

    uint8_t i;

    geo->origin.lat_e7 = ORIGIN_LAT_E7;
    geo->origin.lon_e7 = ORIGIN_LON_E7;
    gps_filter_prepare_projection(geo); //memanggil fungsi untuk mengubah koordinat ke meter 

    // // titik koordinat lokasi di ITB sebagai acuan lokasi didalam ITB
    // geo->origin.lat_e7 = -68915000L;   // -6.8915 derajat (garis lintang)
    // geo->origin.lon_e7 = 1076107000L;  // 107.6107 derajat (garis bujur)
    // geo->cos_lat0 = 0.99278f;          // cos(6.8915 derajat) = 0.992775 

    geo->num_vertices = NUM_DEFAULT_VERTICES;

    for (i = 0U; i < NUM_DEFAULT_VERTICES; i++) {
        gps_filter_project_to_local(&default_verts[i], geo, &geo->vertices[i]);
    }

    // - lapisan luar poligon : berbentuk persegi  - 
    geo->min_x = geo->max_x = geo->vertices[0].x_m; // deklarasi max = min 
    geo->min_y = geo->max_y = geo->vertices[0].y_m; // deklarasi max = min 

    for (i = 1U; i < geo->num_vertices; i++) {
        if (geo->vertices[i].x_m < geo->min_x) geo->min_x = geo->vertices[i].x_m;
        if (geo->vertices[i].x_m > geo->max_x) geo->max_x = geo->vertices[i].x_m;
        if (geo->vertices[i].y_m < geo->min_y) geo->min_y = geo->vertices[i].y_m;
        if (geo->vertices[i].y_m > geo->max_y) geo->max_y = geo->vertices[i].y_m;
    }

    alert->geofence_status    = GEO_UNKNOWN; // status jika belum ada pembacaan di GPS
    alert->outside_streak     = 0U; // menghitung lama waktu sepedah diluar 
    alert->warning_threshold  = WARNING_K;  // menyala jika outside streak sudah K detik 
    alert->emergency_threshold = EMERGENCY_M; // menyala jika warning sudah K detik 
    alert->warning_active     = 0U; 
    alert->emergency_trigger  = 0U;
}

// - FUNGSI UNTUK PEMETAAN POLIGON : RAY CASTING - 
void geofence_point_in_polygon(const GeofenceConfig *geo,float x, float y, uint8_t *inside) {
    uint8_t i;
    uint8_t j;

    float xi, yi, xj, yj, x_cross; // inisialisasi 2 kombinasi titik sudut dan titik potong 

    *inside = 0U; // inisialisasi awal posisi sepedah ada di luar poligon

    if (geo->num_vertices < 3U) { //cek sisi poligon, kalo tidak membentuk bangun ruang, out 
        return;
    }

    j = (uint8_t)(geo->num_vertices - 1U);

    for (i = 0U; i < geo->num_vertices; i++) { // cek apakah ada sisi yang dilewati 
        xi = geo->vertices[i].x_m;  yi = geo->vertices[i].y_m; // koordinat sudut i dalam meter 
        xj = geo->vertices[j].x_m;  yj = geo->vertices[j].y_m; // koordinat sudut j dalam meter

        
        if ((yi > y) != (yj > y)) { // cek apakah posisi sepedah menembus satu sisi dinding, di cek dengan nilai y pada koordinat 
            // titik x tempat sisi memotong garis horizontal 
            x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi;
            if (x < x_cross) {
                *inside = (uint8_t)(!(*inside));   // jika x < titik potong (x cross), maka inside = 1, maka dia ada di dalam 
            }
        }
        j = i; // geser ke sisi atau dinding lain nya 
    }
}
// - FUNGSI PENGECEKAN STATUS LOKASI TIAP KOORDINAT REAL TIME - 
void geofence_evaluate(const GeofenceConfig *geo, const FilterState *flt,uint8_t fix_status, AlertState *alert){

    uint8_t inside;

    // case 1: data tidak bisa dipakai --> blm ada pembacaan data
    if (fix_status != FIX_VALID || flt->initialized == 0U) {
        if (flt->nofix_streak >= NOFIX_RESET_LIMIT) {
            alert->geofence_status   = GEO_UNKNOWN; // status jika belum ada pembacaan di GPS
            alert->outside_streak    = 0U; 
            alert->warning_active    = 0U;
            alert->emergency_trigger = 0U;
        }
        return; 
    }

    // case 2: cek titik apakah ada di lapisan luar apa engga 
    if (flt->filtered_xy.x_m < geo->min_x || flt->filtered_xy.x_m > geo->max_x ||
        flt->filtered_xy.y_m < geo->min_y || flt->filtered_xy.y_m > geo->max_y) {
        inside = 0U;
    } else {
        // case 3: cek dengan ray casting 
        geofence_point_in_polygon(geo, flt->filtered_xy.x_m, flt->filtered_xy.y_m, &inside);
    }

    // untuk memetakan status masing-masing alert  
    if (inside == 1U) {
        alert->geofence_status   = GEO_INSIDE; // indikasi bahwa sepedah didalam kampus 
        alert->outside_streak    = 0U; 
        alert->warning_active    = 0U;
        alert->emergency_trigger = 0U;
    } else {
        alert->geofence_status = GEO_OUTSIDE; // indikasi bahwa sepedah diluar kampus
        if (alert->outside_streak < 255U) { // jika hitungan outside streak belum mencapai 255, terus hitung 
            alert->outside_streak++; 
        }
        if (alert->outside_streak >= alert->warning_threshold) { // jika hitungan otside streak mencapai batas , warning nyala 
            alert->warning_active = 1U; // warning nyala 
        }
        if (alert->outside_streak >= alert->emergency_threshold) { // jika hitungan otside streak mencapai batas , emergency nyala 
            alert->warning_active = 1U; 
            alert->emergency_trigger = 1U; // emergency nyala
        }
    }
}

void geofence_get_outputs(const AlertState *alert,uint8_t *led_mode, uint8_t *pin8_level){
    if (alert->emergency_trigger == 1U) { // jika emergency nyala 
        *led_mode = LED_SOLID;  *pin8_level = 1U; // LED nyala terus (solid) 
    } 
    else if (alert->warning_active == 1U) { // jika warning nyala 
        *led_mode = LED_BLINK;  *pin8_level = 0U; // LED berkedip
    } 
    else {
        *led_mode = LED_OFF;    *pin8_level = 0U; // jika didalam kampus, LED mati 
    }
}
