
#ifndef GPS_FILTER_H
#define GPS_FILTER_H

#include "tracker_types.h"

// Batas kecepatan sepeda yang dipakai oleh velocity gate
#define GPS_FILTER_SPEED_LIMIT_MPS 15.0f

// Konversi pendekatan derajat ke meter untuk wilayah kecil sekitar ITB
#define GPS_FILTER_METERS_PER_DEG_LAT 110574.0f
#define GPS_FILTER_METERS_PER_DEG_LON 111319.49f

// Fungsi menyiapkan nilai cos(latitude origin)setelah geo->origin diisi.
void gps_filter_prepare_projection(GeofenceConfig *geo);

// Fungsi Proyeksi koordinat fixed-point (derajat x 10^7) ke meter lokal
void gps_filter_project_to_local(const GeoPoint *geo_point,
                                 const GeofenceConfig *geo,
                                 LocalPoint *local_point);

// Fungsi Proyeksi koordinat meter lokal kembali ke koordinat fixed-point
void gps_filter_project_to_geo(const LocalPoint *local_point,
                               const GeofenceConfig *geo,
                               GeoPoint *geo_point);

// Fungsi untuk menyetel seluruh state filter ke kondisi awal
void gps_filter_init(FilterState *state);

// Fungsi memperbarui velocity gate dan Moving Average dgn asumsi tiap 1 detik
void filter_update(FilterState *state,
                   const GeofenceConfig *geo,
                   const GpsRawData *raw);

#endif // GPS_FILTER_H
