#include "GeofenceAllert.h"
#include "gps_filter.h"

/* 16 vertex batas Kampus Ganesha ITB skala 1e7 */
#define NUM_DEFAULT_VERTICES 16U

#define ORIGIN_LAT_E7 (-68902800L)
#define ORIGIN_LON_E7 (1076104550L)

static const GeoPoint default_verts[NUM_DEFAULT_VERTICES] = {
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

void geofence_init(GeofenceConfig *geo, AlertState *alert)
{
    uint8_t i;

    geo->origin.lat_e7 = ORIGIN_LAT_E7;
    geo->origin.lon_e7 = ORIGIN_LON_E7;
    gps_filter_prepare_projection(geo);

    geo->num_vertices = NUM_DEFAULT_VERTICES;
    for (i = 0U; i < NUM_DEFAULT_VERTICES; i++) {
        gps_filter_project_to_local(&default_verts[i], geo, &geo->vertices[i]);
    }

    /* Bounding box */
    geo->min_x = geo->max_x = geo->vertices[0].x_m;
    geo->min_y = geo->max_y = geo->vertices[0].y_m;
    for (i = 1U; i < geo->num_vertices; i++) {
        if (geo->vertices[i].x_m < geo->min_x) geo->min_x = geo->vertices[i].x_m;
        if (geo->vertices[i].x_m > geo->max_x) geo->max_x = geo->vertices[i].x_m;
        if (geo->vertices[i].y_m < geo->min_y) geo->min_y = geo->vertices[i].y_m;
        if (geo->vertices[i].y_m > geo->max_y) geo->max_y = geo->vertices[i].y_m;
    }

    alert->geofence_status     = GEO_UNKNOWN;
    alert->outside_streak      = 0U;
    alert->warning_threshold   = WARNING_K;
    alert->emergency_threshold = EMERGENCY_M;
    alert->warning_active      = 0U;
    alert->emergency_trigger   = 0U;
}

void geofence_point_in_polygon(const GeofenceConfig *geo,
                               float x, float y, uint8_t *inside)
{
    uint8_t i;
    uint8_t j;
    float xi, yi, xj, yj, x_cross;

    *inside = 0U;
    if (geo->num_vertices < 3U) {
        return;
    }

    j = (uint8_t)(geo->num_vertices - 1U);
    for (i = 0U; i < geo->num_vertices; i++) {
        xi = geo->vertices[i].x_m;  yi = geo->vertices[i].y_m;
        xj = geo->vertices[j].x_m;  yj = geo->vertices[j].y_m;

        if ((yi > y) != (yj > y)) {
            x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi;
            if (x < x_cross) {
                *inside = (uint8_t)(!(*inside));
            }
        }
        j = i;
    }
}

void geofence_evaluate(const GeofenceConfig *geo, const FilterState *flt,
                       uint8_t fix_status, AlertState *alert)
{
    uint8_t inside;

    if (fix_status != FIX_VALID || flt->initialized == 0U) {
        if (flt->nofix_streak >= NOFIX_RESET_LIMIT) {
            alert->geofence_status   = GEO_UNKNOWN;
            alert->outside_streak    = 0U;
            alert->warning_active    = 0U;
            alert->emergency_trigger = 0U;
        }
        return;
    }

    /* Bounding box pre-check lalu ray casting */
    if (flt->filtered_xy.x_m < geo->min_x || flt->filtered_xy.x_m > geo->max_x ||
        flt->filtered_xy.y_m < geo->min_y || flt->filtered_xy.y_m > geo->max_y) {
        inside = 0U;
    } else {
        geofence_point_in_polygon(geo, flt->filtered_xy.x_m,
                                  flt->filtered_xy.y_m, &inside);
    }

    /* FSM hysteresis */
    if (inside == 1U) {
        alert->geofence_status   = GEO_INSIDE;
        alert->outside_streak    = 0U;
        alert->warning_active    = 0U;
        alert->emergency_trigger = 0U;
    } else {
        alert->geofence_status = GEO_OUTSIDE;
        if (alert->outside_streak < 255U) {
            alert->outside_streak++;
        }
        if (alert->outside_streak >= alert->warning_threshold) {
            alert->warning_active = 1U;
        }
        if (alert->outside_streak >= alert->emergency_threshold) {
            alert->emergency_trigger = 1U;
        }
    }
}

void geofence_get_outputs(const AlertState *alert,
                          uint8_t *led_mode, uint8_t *pin8_level)
{
    if (alert->emergency_trigger == 1U) {
        *led_mode = LED_SOLID;  *pin8_level = 1U;
    } else if (alert->warning_active == 1U) {
        *led_mode = LED_BLINK;  *pin8_level = 0U;
    } else {
        *led_mode = LED_OFF;    *pin8_level = 0U;
    }
}