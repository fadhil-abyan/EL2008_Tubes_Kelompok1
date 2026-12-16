
#ifndef GeofenceAllert_H
#define GeofenceAllert_H

#include "tracker_types.h"

#define WARNING_K    3U
#define EMERGENCY_M  5U

#define LED_OFF    0U
#define LED_BLINK  1U
#define LED_SOLID  2U

void geofence_init(GeofenceConfig *geo, AlertState *alert);

void geofence_point_in_polygon(const GeofenceConfig *geo,
                               float x, float y, uint8_t *inside);

void geofence_evaluate(const GeofenceConfig *geo, const FilterState *flt,
                       uint8_t fix_status, AlertState *alert);

void geofence_get_outputs(const AlertState *alert,
                          uint8_t *led_mode, uint8_t *pin8_level);

#endif
