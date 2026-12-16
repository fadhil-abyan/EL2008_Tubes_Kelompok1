#ifndef TRACKER_TYPES_H
#define TRACKER_TYPES_H

#include <stdint.h>

#define NMEA_MAX_LEN         96U
#define FILTER_WINDOW_SIZE   5U
#define MAX_POLYGON_VERTICES 20U
#define NOFIX_RESET_LIMIT    10U

typedef enum {
    FIX_NONE    = 0,  /* status GPS 'V' */
    FIX_VALID   = 1,  /* status GPS 'A' */
    FIX_CORRUPT = 2   /* checksum salah atau kalimat rusak */
} FixStatus;

typedef enum {
    GEO_UNKNOWN = 0,
    GEO_INSIDE  = 1,
    GEO_OUTSIDE = 2
} GeofenceStatus;

/* Koordinat geografis skala 1e7 */
typedef struct {
    int32_t lat_e7;
    int32_t lon_e7;
} GeoPoint;

/* Koordinat lokal meter relatif ke origin */
typedef struct {
    float x_m;  /* timur +, barat - */
    float y_m;  /* utara +, selatan - */
} LocalPoint;

typedef struct {
    char    buffer[NMEA_MAX_LEN];
    uint8_t idx;
    uint8_t overflow_flag;
} NmeaBuffer;

typedef struct {
    GeoPoint raw_pos;
    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
    uint8_t  fix_status;
} GpsRawData;

typedef struct {
    LocalPoint window[FILTER_WINDOW_SIZE];
    LocalPoint last_valid_xy;
    LocalPoint filtered_xy;
    GeoPoint   filtered_pos;
    float      max_speed_mps;
    uint16_t   nofix_streak;
    uint8_t    head;
    uint8_t    count;
    uint8_t    initialized;
    uint8_t    jump_rejected;
} FilterState;

typedef struct {
    GeoPoint   origin;
    float      cos_lat0;
    LocalPoint vertices[MAX_POLYGON_VERTICES];
    float      min_x;
    float      max_x;
    float      min_y;
    float      max_y;
    uint8_t    num_vertices;
} GeofenceConfig;

typedef struct {
    uint8_t geofence_status;
    uint8_t outside_streak;
    uint8_t warning_threshold;
    uint8_t emergency_threshold;
    uint8_t warning_active;
    uint8_t emergency_trigger;
} AlertState;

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
