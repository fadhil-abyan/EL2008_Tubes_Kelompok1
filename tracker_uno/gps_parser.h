#ifndef GPS_PARSER_H
#define GPS_PARSER_H

#include <stdint.h>
#include "tracker_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void gps_buffer_init(NmeaBuffer *buf);
void gps_feed_char(NmeaBuffer *buf, char ch, uint8_t *sentence_ready);
void gps_parse_rmc(const char *sentence, GpsRawData *out_raw);

#ifdef __cplusplus
}
#endif

#endif /* GPS_PARSER_H */
