
#include <stdio.h>
#include <string.h>
#include "GeofenceAllert.h"

static int total = 0;
static int passed = 0;

/* Helper: membandingkan nilai sebenarnya dengan yang diharapkan */
static void check(const char *name, int actual, int expected)
{
    total++;
    if (actual == expected) { passed++; printf("[LULUS] %s\n", name); }
    else printf("[GAGAL] %s (didapat %d, seharusnya %d)\n", name, actual, expected);
}

/* Helper: mengatur filter palsu seolah-olah teman sudah mengisinya */
static void set_flt(FilterState *f, float x, float y, uint16_t nofix)
{
    f->initialized = 1;
    f->filtered_xy.x_m = x;
    f->filtered_xy.y_m = y;
    f->nofix_streak = nofix;
}

int main(void)
{
    GeofenceConfig geo;
    AlertState alert;
    FilterState flt;
    uint8_t inside, led, pin8;
    int i;

    memset(&flt, 0, sizeof(flt));
    geofence_init(&geo, &alert);

    printf("=== TES 1: Titik dalam/luar poligon ===\n");
    geofence_point_in_polygon(&geo, 0.0f, 0.0f, &inside);
    check("Titik tengah (0,0) di dalam", inside, 1);
    geofence_point_in_polygon(&geo, 299.0f, 249.0f, &inside);
    check("Dekat pojok dalam (299,249) di dalam", inside, 1);
    geofence_point_in_polygon(&geo, 301.0f, 0.0f, &inside);
    check("Di kanan batas (301,0) di luar", inside, 0);
    geofence_point_in_polygon(&geo, 0.0f, -251.0f, &inside);
    check("Di bawah batas (0,-251) di luar", inside, 0);
    geofence_point_in_polygon(&geo, 1000.0f, 1000.0f, &inside);
    check("Sangat jauh (1000,1000) di luar", inside, 0);

    printf("\n=== TES 2: Titik di tepi (informasi, tidak dinilai) ===\n");
    geofence_point_in_polygon(&geo, 300.0f, 0.0f, &inside);
    printf("Tepat di tepi kanan (300,0) -> inside = %d\n", inside);
    geofence_point_in_polygon(&geo, -300.0f, 0.0f, &inside);
    printf("Tepat di tepi kiri (-300,0) -> inside = %d\n", inside);

    printf("\n=== TES 3: Bounding box ===\n");
    check("min_x = -300", (int)geo.min_x, -300);
    check("max_x = 300", (int)geo.max_x, 300);
    check("min_y = -250", (int)geo.min_y, -250);
    check("max_y = 250", (int)geo.max_y, 250);

    printf("\n=== TES 4: Keluar kampus (warning K=3, emergency M=5) ===\n");
    geofence_init(&geo, &alert);
    set_flt(&flt, 0.0f, 0.0f, 0);
    geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    check("Di dalam: status INSIDE", alert.geofence_status, GEO_INSIDE);

    set_flt(&flt, 400.0f, 0.0f, 0);
    for (i = 1; i <= 5; i++) {
        geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
        printf("  detik ke-%d di luar: streak=%d warning=%d emergency=%d\n",
               i, alert.outside_streak, alert.warning_active, alert.emergency_trigger);
        if (i == 2) { check("Detik 2: belum warning", alert.warning_active, 0); }
        if (i == 3) { check("Detik 3: warning ON", alert.warning_active, 1);
                      check("Detik 3: emergency masih OFF", alert.emergency_trigger, 0); }
        if (i == 5) { check("Detik 5: emergency ON", alert.emergency_trigger, 1); }
    }
    geofence_get_outputs(&alert, &led, &pin8);
    check("Emergency: LED menyala terus", led, LED_SOLID);
    check("Emergency: Pin 8 HIGH", pin8, 1);

    printf("\n=== TES 5: Kembali ke dalam kampus ===\n");
    set_flt(&flt, 0.0f, 0.0f, 0);
    geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    check("Kembali: status INSIDE", alert.geofence_status, GEO_INSIDE);
    check("Kembali: streak 0", alert.outside_streak, 0);
    check("Kembali: warning OFF", alert.warning_active, 0);
    check("Kembali: emergency OFF", alert.emergency_trigger, 0);
    geofence_get_outputs(&alert, &led, &pin8);
    check("Kembali: LED mati", led, LED_OFF);
    check("Kembali: Pin 8 LOW", pin8, 0);

    printf("\n=== TES 6: Keluar 2 detik lalu masuk (tidak boleh warning) ===\n");
    geofence_init(&geo, &alert);
    set_flt(&flt, 400.0f, 0.0f, 0);
    geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    set_flt(&flt, 0.0f, 0.0f, 0);
    geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    check("Tidak ada warning (false warning dicegah)", alert.warning_active, 0);

    printf("\n=== TES 7: Kehilangan sinyal GPS ===\n");
    geofence_init(&geo, &alert);
    set_flt(&flt, 0.0f, 0.0f, 0);
    geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    set_flt(&flt, 0.0f, 0.0f, 2);
    geofence_evaluate(&geo, &flt, FIX_NONE, &alert);
    check("Hilang 2 detik: status tetap INSIDE", alert.geofence_status, GEO_INSIDE);
    set_flt(&flt, 0.0f, 0.0f, 10);
    geofence_evaluate(&geo, &flt, FIX_NONE, &alert);
    check("Hilang 10 detik: status UNKNOWN", alert.geofence_status, GEO_UNKNOWN);
    check("Hilang 10 detik: tidak ada warning baru", alert.warning_active, 0);

    printf("\n=== TES 8: Filter belum terinisialisasi ===\n");
    geofence_init(&geo, &alert);
    memset(&flt, 0, sizeof(flt));
    geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    check("Belum init: status tetap UNKNOWN", alert.geofence_status, GEO_UNKNOWN);

    printf("\n=== TES 9: Mode LED saat WARNING ===\n");
    geofence_init(&geo, &alert);
    set_flt(&flt, 400.0f, 0.0f, 0);
    for (i = 0; i < 3; i++) geofence_evaluate(&geo, &flt, FIX_VALID, &alert);
    geofence_get_outputs(&alert, &led, &pin8);
    check("Warning: LED berkedip", led, LED_BLINK);
    check("Warning: Pin 8 LOW", pin8, 0);

    printf("\n=== RINGKASAN: %d dari %d tes lulus ===\n", passed, total);
    printf("Ukuran GeofenceConfig = %d byte, AlertState = %d byte\n",
           (int)sizeof(GeofenceConfig), (int)sizeof(AlertState));
    return (passed == total) ? 0 : 1;
}
