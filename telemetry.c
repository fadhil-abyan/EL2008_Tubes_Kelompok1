#include "telemetry.h"

#include <stddef.h>
#include <stdio.h>

static const char CSV_HEADER[] =
    "seq_id,utc_time,raw_lat,raw_lon,filt_lat,filt_lon,"
    "fix_status,jump_rejected,geofence_status,warning_active,emergency_trigger";

/* Menambah satu karakter ke buffer dengan proteksi anti-overflow. */
static void put_ch(char *buf, uint16_t cap, uint16_t *pos, char ch) {
    if ((*pos + 1U) < cap) {
        buf[*pos] = ch;
        *pos = (uint16_t)(*pos + 1U);
        buf[*pos] = '\0';
    }
}

/* Memformat uint32_t ke desimal ASCII tanpa stdio agar ringan di AVR. */
static void put_u32(char *buf, uint16_t cap, uint16_t *pos, uint32_t val) {
    char    tmp[10];
    uint8_t n = 0U;

    if (val == 0U) {
        put_ch(buf, cap, pos, '0');
        return;
    }
    while ((val > 0U) && (n < 10U)) {
        tmp[n++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (n > 0U) {
        put_ch(buf, cap, pos, tmp[--n]);
    }
}

/* Memformat bilangan 2 digit zero-padded (00-99) untuk jam/menit/detik. */
static void put_2d(char *buf, uint16_t cap, uint16_t *pos, uint8_t val) {
    uint8_t v = (val > 99U) ? 99U : val;
    put_ch(buf, cap, pos, (char)('0' + (v / 10U)));
    put_ch(buf, cap, pos, (char)('0' + (v % 10U)));
}

/*
 * Memformat int32_t (derajat x 10^7) ke desimal 7 digit (mis. -68915000 -> -6.8915000)
 * memakai aritmetika integer murni karena printf %f dinonaktifkan di avr-gcc.
 */
static void put_coord_e7(char *buf, uint16_t cap, uint16_t *pos, int32_t e7) {
    uint32_t mag;
    uint32_t frac;
    uint32_t div_pow = 1000000U;
    uint8_t  i;

    if (e7 < 0) {
        put_ch(buf, cap, pos, '-');
        mag = (uint32_t)(-(e7 + 1)) + 1U;
    } else {
        mag = (uint32_t)e7;
    }

    put_u32(buf, cap, pos, mag / TELEMETRY_COORD_SCALE);
    put_ch(buf, cap, pos, '.');

    frac = mag % TELEMETRY_COORD_SCALE;
    for (i = 0U; i < 7U; ++i) {
        put_ch(buf, cap, pos, (char)('0' + (frac / div_pow)));
        frac %= div_pow;
        div_pow /= 10U;
    }
}

/* Membulatkan derajat double ke int32_t (x 10^7) untuk parser sisi PC. */
static void deg_to_e7(double deg, int32_t *out_e7) {
    double s = deg * (double)TELEMETRY_COORD_SCALE;
    *out_e7 = (s >= 0.0) ? (int32_t)(s + 0.5) : (int32_t)(s - 0.5);
}

void telemetry_build_log(uint32_t seq_id, const GpsRawData *raw,
                         const FilterState *flt, const AlertState *alert,
                         LogRecord *out_rec) {
    if ((raw == NULL) || (flt == NULL) || (alert == NULL) || (out_rec == NULL)) {
        return;
    }
    out_rec->seq_id            = seq_id;
    out_rec->raw_pos           = raw->raw_pos;
    out_rec->filtered_pos      = flt->filtered_pos;
    out_rec->hour              = raw->hour;
    out_rec->minute            = raw->minute;
    out_rec->second            = raw->second;
    out_rec->fix_status        = raw->fix_status;
    out_rec->jump_rejected     = flt->jump_rejected;
    out_rec->geofence_status   = alert->geofence_status;
    out_rec->warning_active    = alert->warning_active;
    out_rec->emergency_trigger = alert->emergency_trigger;
}

void telemetry_format_csv_header(char *out_buf, uint16_t buf_size, uint16_t *out_len) {
    uint16_t pos = 0U;
    uint16_t i;

    if ((out_buf == NULL) || (buf_size == 0U)) {
        if (out_len != NULL) { *out_len = 0U; }
        return;
    }
    out_buf[0] = '\0';
    for (i = 0U; CSV_HEADER[i] != '\0'; ++i) {
        put_ch(out_buf, buf_size, &pos, CSV_HEADER[i]);
    }
    if (out_len != NULL) { *out_len = pos; }
}

void telemetry_format_csv_line(const LogRecord *rec, char *out_buf,
                               uint16_t buf_size, uint16_t *out_len) {
    uint16_t pos = 0U;

    if ((rec == NULL) || (out_buf == NULL) || (buf_size == 0U)) {
        if (out_len != NULL) { *out_len = 0U; }
        return;
    }
    out_buf[0] = '\0';

    put_u32(out_buf, buf_size, &pos, rec->seq_id);
    put_ch(out_buf, buf_size, &pos, ',');
    put_2d(out_buf, buf_size, &pos, rec->hour);
    put_ch(out_buf, buf_size, &pos, ':');
    put_2d(out_buf, buf_size, &pos, rec->minute);
    put_ch(out_buf, buf_size, &pos, ':');
    put_2d(out_buf, buf_size, &pos, rec->second);
    put_ch(out_buf, buf_size, &pos, ',');

    put_coord_e7(out_buf, buf_size, &pos, rec->raw_pos.lat_e7);
    put_ch(out_buf, buf_size, &pos, ',');
    put_coord_e7(out_buf, buf_size, &pos, rec->raw_pos.lon_e7);
    put_ch(out_buf, buf_size, &pos, ',');
    put_coord_e7(out_buf, buf_size, &pos, rec->filtered_pos.lat_e7);
    put_ch(out_buf, buf_size, &pos, ',');
    put_coord_e7(out_buf, buf_size, &pos, rec->filtered_pos.lon_e7);
    put_ch(out_buf, buf_size, &pos, ',');

    put_u32(out_buf, buf_size, &pos, (uint32_t)rec->fix_status);
    put_ch(out_buf, buf_size, &pos, ',');
    put_u32(out_buf, buf_size, &pos, (uint32_t)rec->jump_rejected);
    put_ch(out_buf, buf_size, &pos, ',');
    put_u32(out_buf, buf_size, &pos, (uint32_t)rec->geofence_status);
    put_ch(out_buf, buf_size, &pos, ',');
    put_u32(out_buf, buf_size, &pos, (uint32_t)rec->warning_active);
    put_ch(out_buf, buf_size, &pos, ',');
    put_u32(out_buf, buf_size, &pos, (uint32_t)rec->emergency_trigger);

    if (out_len != NULL) { *out_len = pos; }
}

void telemetry_parse_csv_line(const char *line, LogRecord *out_rec, uint8_t *out_ok) {
    unsigned long seq = 0UL;
    unsigned int  hh = 0U, mm = 0U, ss = 0U;
    unsigned int  fix = 0U, jmp = 0U, geo = 0U, wrn = 0U, emg = 0U;
    double        rlat = 0.0, rlon = 0.0, flat = 0.0, flon = 0.0;
    char          extra = '\0';
    int           matched;

    if (out_ok != NULL) { *out_ok = 0U; }
    if ((line == NULL) || (out_rec == NULL) || (out_ok == NULL)) {
        return;
    }

    matched = sscanf(line,
                     " %lu , %u : %u : %u , %lf , %lf , %lf , %lf , %u , %u , %u , %u , %u %c",
                     &seq, &hh, &mm, &ss, &rlat, &rlon, &flat, &flon,
                     &fix, &jmp, &geo, &wrn, &emg, &extra);

    /* Tepat 13 nilai harus terbaca (tanpa karakter sampah 'extra' di belakang) */
    if (matched != 13) {
        return;
    }
    if ((hh > 23U) || (mm > 59U) || (ss > 59U) ||
        (rlat < -90.0) || (rlat > 90.0) || (rlon < -180.0) || (rlon > 180.0) ||
        (flat < -90.0) || (flat > 90.0) || (flon < -180.0) || (flon > 180.0) ||
        (fix > (unsigned int)FIX_CORRUPT) || (jmp > 1U) ||
        (geo > (unsigned int)GEO_OUTSIDE) || (wrn > 1U) || (emg > 1U)) {
        return;
    }

    out_rec->seq_id            = (uint32_t)seq;
    out_rec->hour              = (uint8_t)hh;
    out_rec->minute            = (uint8_t)mm;
    out_rec->second            = (uint8_t)ss;
    deg_to_e7(rlat, &out_rec->raw_pos.lat_e7);
    deg_to_e7(rlon, &out_rec->raw_pos.lon_e7);
    deg_to_e7(flat, &out_rec->filtered_pos.lat_e7);
    deg_to_e7(flon, &out_rec->filtered_pos.lon_e7);
    out_rec->fix_status        = (uint8_t)fix;
    out_rec->jump_rejected     = (uint8_t)jmp;
    out_rec->geofence_status   = (uint8_t)geo;
    out_rec->warning_active    = (uint8_t)wrn;
    out_rec->emergency_trigger = (uint8_t)emg;
    *out_ok = 1U;
}
