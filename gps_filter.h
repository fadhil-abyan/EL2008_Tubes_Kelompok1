#ifndef GPS_FILTER_H
#define GPS_FILTER_H

#include "tracker_types.h"

#define GPS_FILTER_SPEED_LIMIT_MPS    15.0f
#define GPS_FILTER_METERS_PER_DEG_LAT 110574.0f
#define GPS_FILTER_METERS_PER_DEG_LON 111319.49f

void gps_filter_prepare_projection(GeofenceConfig *geo);

void gps_filter_project_to_local(const GeoPoint *geo_point,
                                 const GeofenceConfig *geo,
                                 LocalPoint *local_point);

void gps_filter_project_to_geo(const LocalPoint *local_point,
                               const GeofenceConfig *geo,
                               GeoPoint *geo_point);

void gps_filter_init(FilterState *state);

void filter_update(FilterState *state,
                   const GeofenceConfig *geo,
                   const GpsRawData *raw);

#endif /* GPS_FILTER_H */