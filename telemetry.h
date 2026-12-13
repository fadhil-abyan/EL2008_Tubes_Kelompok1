#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "tracker_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Subsistem 4.0 (Telemetri CSV - Anggota 4).
 * Ukuran buffer 128 byte cukup untuk header (113 B) maupun baris data (~82 B)
 * dengan margin aman di SRAM Arduino Uno (2 KB).
 */
#define TELEMETRY_CSV_BUF_LEN 128U
#define TELEMETRY_COORD_SCALE 10000000U /* Skala fixed-point 10^7 (~1,1 cm) */

/* Menggabungkan hasil Subsistem 1-3 ke satu struct LogRecord. */
void telemetry_build_log(uint32_t seq_id, const GpsRawData *raw,
                         const FilterState *flt, const AlertState *alert,
                         LogRecord *out_rec);

/* Menulis header CSV 11 kolom ke out_buf (tanpa newline). */
void telemetry_format_csv_header(char *out_buf, uint16_t buf_size, uint16_t *out_len);

/* Memformat LogRecord ke baris CSV via aritmetika integer murni (tanpa %f). */
void telemetry_format_csv_line(const LogRecord *rec, char *out_buf,
                               uint16_t buf_size, uint16_t *out_len);

/* Mem-parsing 1 baris CSV ke LogRecord; *out_ok = 1 jika seluruh 11 kolom valid. */
void telemetry_parse_csv_line(const char *line, LogRecord *out_rec, uint8_t *out_ok);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
