
#include "gps_filter.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define GPS_FILTER_PI 3.14159265358979323846f
#define GPS_FILTER_DEG_TO_RAD (GPS_FILTER_PI / 180.0f)
#define GPS_FILTER_E7_TO_DEG 0.0000001f
#define GPS_FILTER_DEG_TO_E7 10000000.0f

static void get_cos_latitude(const GeofenceConfig *geo, float *cos_latitude)
{
    float latitude;

    if (cos_latitude == NULL){
        return;
    }

    *cos_latitude = 1.0f;

    if (geo == NULL){
        return;
    }

    *cos_latitude = geo->cos_lat0;

    if (*cos_latitude == 0.0f){
        latitude = (float)geo->origin.lat_e7 * GPS_FILTER_E7_TO_DEG;
        latitude = latitude * GPS_FILTER_DEG_TO_RAD;
        *cos_latitude = cosf(latitude);
    }
}

// Mengosongkan jendela moving average setelah no-fix terlalu lama
static void reset_window(FilterState *state)
{
    uint8_t i;

    if (state == NULL){
        return;
    }

    for (i = 0U; i < FILTER_WINDOW_SIZE; i++) {
        state->window[i].x_m = 0.0f;
        state->window[i].y_m = 0.0f;
    }

    state->head = 0U;
    state->count = 0U;
    state->initialized = 0U;
}

// Memasukkan satu sampel ke circular buffer berukuran 5
static void add_sample(FilterState *state, const LocalPoint *sample)
{
    if ((state == NULL)||(sample == NULL)){
        return;
    }

    state->window[state->head] = *sample;
    state->head++;

    if (state->head >= FILTER_WINDOW_SIZE){
        state->head = 0U;
    }

    if (state->count < FILTER_WINDOW_SIZE){
        state->count++;
    }
}

// Menghitung rata-rata sampel yang tersimpan
static void calculate_average(const FilterState *state, LocalPoint *average)
{
    uint8_t i;
    float sum_x = 0.0f;
    float sum_y = 0.0f;

    if (average == NULL){
        return;
    }

    average->x_m = 0.0f;
    average->y_m = 0.0f;

    if ((state == NULL)||(state->count == 0U)){
        return;
    }

    for (i = 0U; i < state->count; i++){
        sum_x += state->window[i].x_m;
        sum_y += state->window[i].y_m;
    }

    average->x_m = sum_x / (float)state->count;
    average->y_m = sum_y / (float)state->count;
}

// Pembulatan int32_t
static void round_to_i32(float value, int32_t *result)
{
    float rounded;

    if (result == NULL){
        return;
    }

    if (value >= 2147483520.0f){
        *result = INT32_MAX;
        return;
    }

    if (value <= -2147483648.0f){
        *result = INT32_MIN;
        return;
    }

    if (value >= 0.0f){
        rounded = value + 0.5f;
    } else{
        rounded = value - 0.5f;
    }

    *result = (int32_t)rounded;
}

// Menambahkan offset ke koordinat asal sambil menjaga batas int32_t
static void add_i32_safely(int32_t origin, int32_t offset, int32_t *result)
{
    int64_t sum;

    if (result == NULL){
        return;
    }

    sum = (int64_t)origin + (int64_t)offset;

    if (sum > (int64_t)INT32_MAX){
        *result = INT32_MAX;
    } else if (sum < (int64_t)INT32_MIN){
        *result = INT32_MIN;
    } else{
        *result = (int32_t)sum;
    }
}

void gps_filter_prepare_projection(GeofenceConfig *geo)
{
    float latitude;

    if (geo == NULL){
        return;
    }

    latitude = (float)geo->origin.lat_e7 * GPS_FILTER_E7_TO_DEG;
    latitude = latitude * GPS_FILTER_DEG_TO_RAD;
    geo->cos_lat0 = cosf(latitude);
}

void gps_filter_project_to_local(const GeoPoint *geo_point,
                                 const GeofenceConfig *geo,
                                 LocalPoint *local_point)
{
    int64_t latitude_difference;
    int64_t longitude_difference;
    float latitude_degrees;
    float longitude_degrees;
    float cos_latitude;

    if (local_point == NULL){
        return;
    }

    local_point->x_m = 0.0f;
    local_point->y_m = 0.0f;

    if ((geo_point == NULL)||(geo == NULL)){
        return;
    }

    get_cos_latitude(geo, &cos_latitude);

    // Pengurangan dalam int64_t agar tidak terjadi overflow
    latitude_difference = (int64_t)geo_point->lat_e7 -
                          (int64_t)geo->origin.lat_e7;
    longitude_difference = (int64_t)geo_point->lon_e7 -
                           (int64_t)geo->origin.lon_e7;

    latitude_degrees = (float)latitude_difference * GPS_FILTER_E7_TO_DEG;
    longitude_degrees = (float)longitude_difference * GPS_FILTER_E7_TO_DEG;

    local_point->y_m = latitude_degrees * GPS_FILTER_METERS_PER_DEG_LAT;
    local_point->x_m = longitude_degrees * GPS_FILTER_METERS_PER_DEG_LON *
                       cos_latitude;
}

void gps_filter_project_to_geo(const LocalPoint *local_point,
                               const GeofenceConfig *geo,
                               GeoPoint *geo_point)
{
    float cos_latitude;
    float latitude_offset;
    float longitude_offset;
    int32_t latitude_e7;
    int32_t longitude_e7;

    if (geo_point == NULL){
        return;
    }

    geo_point->lat_e7 = 0;
    geo_point->lon_e7 = 0;

    if ((local_point == NULL)||(geo == NULL)){
        return;
    }

    get_cos_latitude(geo, &cos_latitude);

    if (fabsf(cos_latitude) < 0.01f){
        *geo_point = geo->origin;
        return;
    }

    latitude_offset = (local_point->y_m / GPS_FILTER_METERS_PER_DEG_LAT) *
                      GPS_FILTER_DEG_TO_E7;
    longitude_offset = (local_point->x_m /
                        (GPS_FILTER_METERS_PER_DEG_LON * cos_latitude)) *
                       GPS_FILTER_DEG_TO_E7;

    round_to_i32(latitude_offset, &latitude_e7);
    round_to_i32(longitude_offset, &longitude_e7);

    // Origin tetap integer; hanya selisih koordinat yang dikonversi ke float
    add_i32_safely(geo->origin.lat_e7, latitude_e7, &geo_point->lat_e7);
    add_i32_safely(geo->origin.lon_e7, longitude_e7, &geo_point->lon_e7);
}

void gps_filter_init(FilterState *state)
{
    if (state == NULL){
        return;
    }

    reset_window(state);

    state->last_valid_xy.x_m = 0.0f;
    state->last_valid_xy.y_m = 0.0f;
    state->filtered_xy.x_m = 0.0f;
    state->filtered_xy.y_m = 0.0f;
    state->filtered_pos.lat_e7 = 0;
    state->filtered_pos.lon_e7 = 0;
    state->max_speed_mps = GPS_FILTER_SPEED_LIMIT_MPS;
    state->nofix_streak = 0U;
    state->jump_rejected = 0U;
}

void filter_update(FilterState *state,
                   const GeofenceConfig *geo,
                   const GpsRawData *raw)
{
    LocalPoint current_position;
    LocalPoint average_position;
    float difference_x;
    float difference_y;
    float maximum_distance;
    float distance_squared;
    float speed_limit;
    uint32_t elapsed_seconds;

    if ((state == NULL)||(geo == NULL)||(raw == NULL)){
        return;
    }

    // Status jump hanya berlaku untuk sampel yang sedang diproses
    state->jump_rejected = 0U;

    // FIX_NONE dan FIX_CORRUPT sama-sama berarti tidak ada posisi valid
    if (raw->fix_status != (uint8_t)FIX_VALID){
        if (state->nofix_streak < UINT16_MAX){
            state->nofix_streak++;
        }

        if (state->nofix_streak >= NOFIX_RESET_LIMIT){
            reset_window(state);
        }

        return;
    }

    // GPS bekerja pada 1 Hz: gap = jumlah no-fix + sampel valid sekarang
    elapsed_seconds = (uint32_t)state->nofix_streak + 1U;
    state->nofix_streak = 0U;

    gps_filter_project_to_local(&raw->raw_pos, geo, &current_position);

    // Sampel valid pertama menjadi titik awal filter
    if (state->initialized == 0U){
        reset_window(state);
        add_sample(state, &current_position);

        state->initialized = 1U;
        state->last_valid_xy = current_position;
        state->filtered_xy = current_position;

        gps_filter_project_to_geo(&state->filtered_xy, geo,
                                  &state->filtered_pos);
        return;
    }

    difference_x = current_position.x_m - state->last_valid_xy.x_m;
    difference_y = current_position.y_m - state->last_valid_xy.y_m;

    // Batas kecepatan diambil dari state filter
    speed_limit = state->max_speed_mps;

    if (!(speed_limit > 0.0f)){
        speed_limit = GPS_FILTER_SPEED_LIMIT_MPS;
    }

    maximum_distance = speed_limit * (float)elapsed_seconds;
    distance_squared = (difference_x * difference_x) +
                       (difference_y * difference_y);

    // Menolak sampel jika kecepatannya melebihi batas yang ditentukan
    if (distance_squared > (maximum_distance * maximum_distance)){
        state->jump_rejected = 1U;
        return;
    }

    // Sampel yang lolos velocity gate masuk ke jendela Moving Average
    state->last_valid_xy = current_position;
    add_sample(state, &current_position);
    calculate_average(state, &average_position);

    state->filtered_xy = average_position;

    gps_filter_project_to_geo(&state->filtered_xy, geo,
                              &state->filtered_pos);
}
