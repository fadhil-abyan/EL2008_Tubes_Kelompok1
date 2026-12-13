/* gps_parser.h - Subsistem 1: Akuisisi & Validasi NMEA (Anggota 1)
 *
 * Tanda [ASUMSI n] = keputusan yang belum pasti di panduan dan perlu
 * disepakati dengan tim.
 *
 * [ASUMSI 1] tracker_types.h dipakai apa adanya, file yang sama untuk
 *            semua anggota.
 */
#ifndef GPS_PARSER_H
#define GPS_PARSER_H

#include <stdint.h>
#include "tracker_types.h"

/* File .ino dikompilasi sebagai C++, sedangkan modul ini C murni.
 * Blok extern "C" mencegah error "undefined reference" saat linking. */
#ifdef __cplusplus
extern "C" {
#endif

/* [ASUMSI 2] Fungsi tambahan di luar kontrak panduan.
 * Panggil sekali di setup() sebelum gps_feed_char. */
void gps_buffer_init(NmeaBuffer *buf);

/* Masukkan satu karakter dari GPS.
 * *sentence_ready = 1 hanya jika satu baris $GPRMC sudah lengkap.
 * Isi buf->buffer harus langsung dipakai, sebelum karakter berikutnya.
 * Pemanggil tidak perlu me-reset buffer. */
void gps_feed_char(NmeaBuffer *buf, char ch, uint8_t *sentence_ready);

/* Validasi checksum dan ubah kalimat $GPRMC menjadi GpsRawData. */
void gps_parse_rmc(const char *sentence, GpsRawData *out_raw);

#ifdef __cplusplus
}
#endif

#endif /* GPS_PARSER_H */
