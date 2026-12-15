
#ifndef GeofenceAllert_H
#define GeofenceAllert_H

#include "tracker_types.h"

/* Nilai ambang (lihat justifikasi di laporan) */
#define WARNING_K    3U   /* sampel berturut-turut di luar -> WARNING   */
#define EMERGENCY_M  5U   /* sampel berturut-turut di luar -> EMERGENCY */

/* Kode mode LED untuk Pin 13 */
#define LED_OFF    0U
#define LED_BLINK  1U
#define LED_SOLID  2U

/* Mengisi poligon, menghitung bounding box, mengosongkan AlertState */
void geofence_init(GeofenceConfig *geo, AlertState *alert);

/* Ray Casting: hasil inside = 1 (di dalam) atau 0 (di luar) */
void geofence_point_in_polygon(const GeofenceConfig *geo,
                               float x, float y, uint8_t *inside);

/* Fungsi utama: menentukan status geofence + warning + emergency */
void geofence_evaluate(const GeofenceConfig *geo, const FilterState *flt,
                       uint8_t fix_status, AlertState *alert);

/* Menerjemahkan AlertState menjadi perintah LED dan level Pin 8 */
void geofence_get_outputs(const AlertState *alert,
                          uint8_t *led_mode, uint8_t *pin8_level);

#endif
