#include "telemetry.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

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

/* Menambah string konstan ke buffer secara aman anti-overflow. */
static void put_str(char *buf, uint16_t cap, uint16_t *pos, const char *s) {
    uint16_t i;
    for (i = 0U; s[i] != '\0'; ++i) {
        put_ch(buf, cap, pos, s[i]);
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

/* Menerjemahkan label teks (atau kode angka lama 0/1/2) kembali ke nilai enum. */
static void decode_fix(const char *s, uint8_t *val, uint8_t *ok) {
    *ok = 1U;
    if ((strcmp(s, "NO_FIX") == 0) || (strcmp(s, "0") == 0))       { *val = (uint8_t)FIX_NONE; }
    else if ((strcmp(s, "VALID") == 0) || (strcmp(s, "1") == 0))   { *val = (uint8_t)FIX_VALID; }
    else if ((strcmp(s, "CORRUPT") == 0) || (strcmp(s, "2") == 0)) { *val = (uint8_t)FIX_CORRUPT; }
    else { *ok = 0U; }
}

static void decode_geo(const char *s, uint8_t *val, uint8_t *ok) {
    *ok = 1U;
    if ((strcmp(s, "UNKNOWN") == 0) || (strcmp(s, "0") == 0))      { *val = (uint8_t)GEO_UNKNOWN; }
    else if ((strcmp(s, "INSIDE") == 0) || (strcmp(s, "1") == 0))  { *val = (uint8_t)GEO_INSIDE; }
    else if ((strcmp(s, "OUTSIDE") == 0) || (strcmp(s, "2") == 0)) { *val = (uint8_t)GEO_OUTSIDE; }
    else { *ok = 0U; }
}

static void decode_flag(const char *s, const char *off_lbl, const char *on_lbl,
                        uint8_t *val, uint8_t *ok) {
    *ok = 1U;
    if ((strcmp(s, off_lbl) == 0) || (strcmp(s, "0") == 0))     { *val = 0U; }
    else if ((strcmp(s, on_lbl) == 0) || (strcmp(s, "1") == 0)) { *val = 1U; }
    else { *ok = 0U; }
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

    if ((out_buf == NULL) || (buf_size == 0U)) {
        if (out_len != NULL) { *out_len = 0U; }
        return;
    }
    out_buf[0] = '\0';
    put_str(out_buf, buf_size, &pos, CSV_HEADER);
    if (out_len != NULL) { *out_len = pos; }
}

void telemetry_format_csv_line(const LogRecord *rec, char *out_buf,
                               uint16_t buf_size, uint16_t *out_len) {
    uint16_t    pos = 0U;
    const char *fix_str;
    const char *geo_str;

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

    /* 5 kolom status dalam format teks yang langsung mudah dibaca */
    if (rec->fix_status == (uint8_t)FIX_VALID)        { fix_str = "VALID"; }
    else if (rec->fix_status == (uint8_t)FIX_CORRUPT) { fix_str = "CORRUPT"; }
    else                                              { fix_str = "NO_FIX"; }

    if (rec->geofence_status == (uint8_t)GEO_INSIDE)       { geo_str = "INSIDE"; }
    else if (rec->geofence_status == (uint8_t)GEO_OUTSIDE) { geo_str = "OUTSIDE"; }
    else                                                   { geo_str = "UNKNOWN"; }

    put_str(out_buf, buf_size, &pos, fix_str);
    put_ch(out_buf, buf_size, &pos, ',');
    put_str(out_buf, buf_size, &pos, (rec->jump_rejected != 0U) ? "JUMP" : "OK");
    put_ch(out_buf, buf_size, &pos, ',');
    put_str(out_buf, buf_size, &pos, geo_str);
    put_ch(out_buf, buf_size, &pos, ',');
    put_str(out_buf, buf_size, &pos, (rec->warning_active != 0U) ? "WARNING" : "OFF");
    put_ch(out_buf, buf_size, &pos, ',');
    put_str(out_buf, buf_size, &pos, (rec->emergency_trigger != 0U) ? "EMERGENCY" : "OFF");

    if (out_len != NULL) { *out_len = pos; }
}

void telemetry_parse_csv_line(const char *line, LogRecord *out_rec, uint8_t *out_ok) {
    unsigned long seq = 0UL;
    unsigned int  hh = 0U, mm = 0U, ss = 0U;
    double        rlat = 0.0, rlon = 0.0, flat = 0.0, flon = 0.0;
    char          s_fix[16], s_jmp[16], s_geo[16], s_wrn[16], s_emg[16];
    char          extra = '\0';
    uint8_t       fix = 0U, jmp = 0U, geo = 0U, wrn = 0U, emg = 0U;
    uint8_t       ok1 = 0U, ok2 = 0U, ok3 = 0U, ok4 = 0U, ok5 = 0U;
    int           matched;

    if (out_ok != NULL) { *out_ok = 0U; }
    if ((line == NULL) || (out_rec == NULL) || (out_ok == NULL)) {
        return;
    }

    matched = sscanf(line,
                     " %lu , %u : %u : %u , %lf , %lf , %lf , %lf , "
                     "%15[^,] , %15[^,] , %15[^,] , %15[^,] , %15s %c",
                     &seq, &hh, &mm, &ss, &rlat, &rlon, &flat, &flon,
                     s_fix, s_jmp, s_geo, s_wrn, s_emg, &extra);

    /* Tepat 13 nilai harus terbaca (tanpa karakter sampah 'extra' di belakang) */
    if (matched != 13) {
        return;
    }
    if ((hh > 23U) || (mm > 59U) || (ss > 59U) ||
        (rlat < -90.0) || (rlat > 90.0) || (rlon < -180.0) || (rlon > 180.0) ||
        (flat < -90.0) || (flat > 90.0) || (flon < -180.0) || (flon > 180.0)) {
        return;
    }

    decode_fix(s_fix, &fix, &ok1);
    decode_flag(s_jmp, "OK", "JUMP", &jmp, &ok2);
    decode_geo(s_geo, &geo, &ok3);
    decode_flag(s_wrn, "OFF", "WARNING", &wrn, &ok4);
    decode_flag(s_emg, "OFF", "EMERGENCY", &emg, &ok5);
    if ((ok1 == 0U) || (ok2 == 0U) || (ok3 == 0U) || (ok4 == 0U) || (ok5 == 0U)) {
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
    out_rec->fix_status        = fix;
    out_rec->jump_rejected     = jmp;
    out_rec->geofence_status   = geo;
    out_rec->warning_active    = wrn;
    out_rec->emergency_trigger = emg;
    *out_ok = 1U;
}
