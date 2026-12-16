#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "tracker_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TELEMETRY_CSV_BUF_LEN 128U
#define TELEMETRY_COORD_SCALE 10000000U

void telemetry_build_log(uint32_t seq_id, const GpsRawData *raw,
                         const FilterState *flt, const AlertState *alert,
                         LogRecord *out_rec);

void telemetry_format_csv_header(char *out_buf, uint16_t buf_size, uint16_t *out_len);

void telemetry_format_csv_line(const LogRecord *rec, char *out_buf,
                               uint16_t buf_size, uint16_t *out_len);

void telemetry_parse_csv_line(const char *line, LogRecord *out_rec, uint8_t *out_ok);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
