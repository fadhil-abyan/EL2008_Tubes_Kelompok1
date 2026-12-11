#ifndef TRACKER_TYPES_H
#define TRACKER_TYPES_H

#include <stdint.h>

/* Parameter ukuran buffer dan batas kerja sistem */
#define NMEA_MAX_LEN         96U  /* maks NMEA-0183 82 karakter + cadangan */
#define FILTER_WINDOW_SIZE   5U   /* ukuran jendela moving average (1 Hz) */
#define MAX_POLYGON_VERTICES 20U  /* maks titik sudut poligon kampus */
#define NOFIX_RESET_LIMIT    10U  /* reset filter jika no-fix >= 10 detik */

typedef enum {
    FIX_NONE    = 0,  /* format valid, status GPS 'V' (belum fix) */
    FIX_VALID   = 1,  /* format valid, status GPS 'A' (fix) */
    FIX_CORRUPT = 2   /* checksum salah atau kalimat rusak/terpotong */
} FixStatus;

typedef enum {
    GEO_UNKNOWN = 0,  /* status belum bisa dipastikan */
    GEO_INSIDE  = 1,  /* di dalam poligon kampus */
    GEO_OUTSIDE = 2   /* di luar poligon kampus */
} GeofenceStatus;

/* Koordinat geografis skala 1e7 (mis. -6.8915 -> -68915000) */
typedef struct {
    int32_t lat_e7;
    int32_t lon_e7;
} GeoPoint;

/* Koordinat lokal bidang datar (meter) relatif terhadap titik acuan */
typedef struct {
    float x_m;  /* timur (+), barat (-) */
    float y_m;  /* utara (+), selatan (-) */
} LocalPoint;

/* Buffer penerimaan karakter NMEA */
typedef struct {
    char    buffer[NMEA_MAX_LEN];
    uint8_t idx;
    uint8_t overflow_flag;
} NmeaBuffer;

/* Hasil parsing satu kalimat $GPRMC */
typedef struct {
    GeoPoint raw_pos;
    uint8_t  hour;        /* waktu UTC */
    uint8_t  minute;
    uint8_t  second;
    uint8_t  fix_status;  /* FixStatus */
} GpsRawData;

/* State untuk velocity gate dan moving average */
typedef struct {
    LocalPoint window[FILTER_WINDOW_SIZE];
    LocalPoint last_valid_xy;
    LocalPoint filtered_xy;
    GeoPoint   filtered_pos;
    float      max_speed_mps;   /* batas kecepatan maksimal (m/s) */
    uint16_t   nofix_streak;
    uint8_t    head;
    uint8_t    count;
    uint8_t    initialized;
    uint8_t    jump_rejected;   /* 1 jika sampel terakhir ditolak */
} FilterState;

/* Konfigurasi poligon geofence dan bounding box */
typedef struct {
    GeoPoint   origin;
    float      cos_lat0;        /* cos(origin.lat), dihitung saat init */
    LocalPoint vertices[MAX_POLYGON_VERTICES];
    float      min_x;
    float      max_x;
    float      min_y;
    float      max_y;
    uint8_t    num_vertices;
} GeofenceConfig;

/* State FSM warning dan trigger emergency */
typedef struct {
    uint8_t geofence_status;     /* GeofenceStatus */
    uint8_t outside_streak;
    uint8_t warning_threshold;
    uint8_t emergency_threshold;
    uint8_t warning_active;      /* 0: off, 1: on */
    uint8_t emergency_trigger;   /* 0: off, 1: on */
} AlertState;

/* Satu baris data log telemetri */
typedef struct {
    uint32_t seq_id;
    GeoPoint raw_pos;
    GeoPoint filtered_pos;
    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
    uint8_t  fix_status;
    uint8_t  jump_rejected;
    uint8_t  geofence_status;
    uint8_t  warning_active;
    uint8_t  emergency_trigger;
} LogRecord;

#endif /* TRACKER_TYPES_H */
