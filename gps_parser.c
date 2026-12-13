/* gps_parser.c - Subsistem 1: Akuisisi & Validasi NMEA (Anggota 1)
 * C murni, tanpa malloc, tanpa float, semua fungsi bertipe void. */
#include <string.h>
#include "gps_parser.h"

/* [ASUMSI 3] Penyaringan header dilakukan di sini (bukan di loop utama
 * seperti gambaran flowchart 7.1), dan hanya $GPRMC yang diterima.
 * Jika modul ternyata mengirim $GNRMC, bagian ini harus diubah. */
#define RMC_HEADER     "$GPRMC,"
#define RMC_HEADER_LEN 7U       /* jumlah karakter "$GPRMC," */

/* 5 digit desimal menit: sesuai keluaran u-blox (ddmm.mmmmm),
 * resolusinya sekitar 1,9 cm. */
#define MIN_FRAC_DIGITS 5U
#define MIN_SCALE       ((uint32_t)100000)   /* 10^5 */
#define DEG_SCALE       ((uint32_t)10000000) /* 10^7, format GeoPoint */

/* ---------------- Penerimaan karakter ---------------- */

void gps_buffer_init(NmeaBuffer *buf)
{
    buf->buffer[0] = '\0';
    buf->idx = 0U;
    buf->overflow_flag = 0U;
}

void gps_feed_char(NmeaBuffer *buf, char ch, uint8_t *sentence_ready)
{
    *sentence_ready = 0U;

    if (ch == '$') {
        /* '$' selalu memulai kalimat baru.
         * [ASUMSI 4] Kalimat sebelumnya yang belum selesai dibuang
         * diam-diam (tidak dilaporkan sebagai FIX_CORRUPT). */
        buf->buffer[0] = ch;
        buf->idx = 1U;
        buf->overflow_flag = 0U;
    } else if (buf->idx == 0U) {
        /* belum ada '$', abaikan */
    } else if (ch == '\r' || ch == '\n') {
        buf->buffer[buf->idx] = '\0';
        /* [ASUMSI 5] Baris yang overflow dan baris non-RMC dibuang. */
        if (buf->overflow_flag == 0U &&
            strncmp(buf->buffer, RMC_HEADER, RMC_HEADER_LEN) == 0) {
            *sentence_ready = 1U;
        }
        buf->idx = 0U;
    } else if (buf->idx < NMEA_MAX_LEN - 1U) {
        buf->buffer[buf->idx] = ch;   /* sisakan 1 byte untuk '\0' */
        buf->idx++;
    } else {
        buf->overflow_flag = 1U;
    }
}

/* ---------------- Fungsi bantu ---------------- */

static void hex_value(char c, uint8_t *value, uint8_t *ok)
{
    *ok = 1U;
    if (c >= '0' && c <= '9') {
        *value = (uint8_t)(c - '0');
    } else if (c >= 'A' && c <= 'F') {
        *value = (uint8_t)(c - 'A' + 10);
    } else if (c >= 'a' && c <= 'f') {
        *value = (uint8_t)(c - 'a' + 10);
    } else {
        *value = 0U;
        *ok = 0U;
    }
}

/* Checksum NMEA: XOR semua karakter di antara '$' dan '*'. */
static void verify_checksum(const char *s, uint8_t *ok)
{
    uint8_t sum = 0U;
    uint8_t high = 0U;
    uint8_t low = 0U;
    uint8_t high_ok = 0U;
    uint8_t low_ok = 0U;
    uint8_t i = 1U;

    *ok = 0U;
    if (s[0] != '$') {
        return;
    }
    while (i < NMEA_MAX_LEN && s[i] != '\0' && s[i] != '*') {
        sum ^= (uint8_t)s[i];
        i++;
    }
    if (i >= NMEA_MAX_LEN - 2U || s[i] != '*') {
        return;
    }
    hex_value(s[i + 1U], &high, &high_ok);
    if (high_ok == 0U) {
        return;   /* jangan baca lewat akhir string */
    }
    hex_value(s[i + 2U], &low, &low_ok);
    if (low_ok == 0U || s[i + 3U] != '\0') {
        return;
    }
    if (sum == (uint8_t)((high << 4) | low)) {
        *ok = 1U;
    }
}

/* Ambil field ke-n (dipisah koma, field 0 = "$GPRMC").
 * *start = NULL jika field tidak ada. */
static void get_field(const char *s, uint8_t n,
                      const char **start, uint8_t *len)
{
    uint8_t commas = 0U;
    uint8_t length = 0U;

    *start = NULL;
    *len = 0U;
    while (commas < n) {
        if (*s == '\0' || *s == '*') {
            return;
        }
        if (*s == ',') {
            commas++;
        }
        s++;
    }
    while (s[length] != '\0' && s[length] != ',' && s[length] != '*') {
        length++;
    }
    *start = s;
    *len = length;
}

/* Ubah tepat n digit menjadi bilangan bulat. */
static void parse_digits(const char *s, uint8_t n,
                         uint32_t *value, uint8_t *ok)
{
    uint8_t i;

    *value = 0UL;
    *ok = 0U;
    for (i = 0U; i < n; i++) {
        if (s[i] < '0' || s[i] > '9') {
            return;
        }
        *value = (*value * (uint32_t)10) + (uint32_t)(s[i] - '0');
    }
    *ok = 1U;
}

/* Waktu UTC format hhmmss atau hhmmss.ss (pecahan detik diabaikan,
 * karena data 1 Hz). */
static void parse_time(const char *f, uint8_t len,
                       GpsRawData *out, uint8_t *ok)
{
    uint32_t h = 0UL;
    uint32_t m = 0UL;
    uint32_t s = 0UL;
    uint8_t ok_h = 0U;
    uint8_t ok_m = 0U;
    uint8_t ok_s = 0U;

    *ok = 0U;
    if (len < 6U || (len > 6U && f[6] != '.')) {
        return;
    }
    parse_digits(f, 2U, &h, &ok_h);
    parse_digits(f + 2, 2U, &m, &ok_m);
    parse_digits(f + 4, 2U, &s, &ok_s);
    if (ok_h == 0U || ok_m == 0U || ok_s == 0U ||
        h > 23UL || m > 59UL || s > 59UL) {
        return;
    }
    out->hour = (uint8_t)h;
    out->minute = (uint8_t)m;
    out->second = (uint8_t)s;
    *ok = 1U;
}

/* Ubah (d)ddmm.mmmmm + arah menjadi derajat x 10^7 (bilangan bulat).
 * deg_digits: 2 untuk lintang, 3 untuk bujur. */
static void parse_coord(const char *f, uint8_t len,
                        const char *hemi, uint8_t hemi_len,
                        uint8_t deg_digits, char pos, char neg,
                        uint32_t max_deg, int32_t *out_e7, uint8_t *ok)
{
    uint32_t deg = 0UL;
    uint32_t min_int = 0UL;
    uint32_t min_frac = 0UL;
    uint32_t min_e5;
    uint32_t result;
    uint8_t ok_deg = 0U;
    uint8_t ok_min = 0U;
    uint8_t dot = (uint8_t)(deg_digits + 2U);
    uint8_t used = 0U;
    uint8_t i;

    *ok = 0U;
    if (hemi_len != 1U || (hemi[0] != pos && hemi[0] != neg)) {
        return;
    }
    if (len < dot + 2U || f[dot] != '.') {
        return;
    }
    parse_digits(f, deg_digits, &deg, &ok_deg);
    parse_digits(f + deg_digits, 2U, &min_int, &ok_min);
    if (ok_deg == 0U || ok_min == 0U) {
        return;
    }
    for (i = (uint8_t)(dot + 1U); i < len; i++) {
        if (f[i] < '0' || f[i] > '9') {
            return;
        }
        if (used < MIN_FRAC_DIGITS) {
            min_frac = (min_frac * (uint32_t)10) + (uint32_t)(f[i] - '0');
            used++;
        }
    }
    while (used < MIN_FRAC_DIGITS) {   /* mis. 4 desimal -> 5 desimal */
        min_frac *= 10UL;
        used++;
    }
    min_e5 = (min_int * MIN_SCALE) + min_frac;
    if (min_int > 59UL || deg > max_deg || (deg == max_deg && min_e5 != 0UL)) {
        return;
    }
    /* derajat_e7 = deg*10^7 + min_e5*100/60, +30 untuk pembulatan.
     * Nilai maksimum muat di 32-bit. */
    result = (deg * DEG_SCALE) + ((min_e5 * (uint32_t)100 + (uint32_t)30) / (uint32_t)60);
    *out_e7 = (hemi[0] == neg) ? -(int32_t)result : (int32_t)result;
    *ok = 1U;
}

/* ---------------- Parsing $GPRMC ---------------- */

static void clear_raw(GpsRawData *out)
{
    out->raw_pos.lat_e7 = 0;
    out->raw_pos.lon_e7 = 0;
    out->hour = 0U;
    out->minute = 0U;
    out->second = 0U;
    out->fix_status = (uint8_t)FIX_CORRUPT;
}

void gps_parse_rmc(const char *sentence, GpsRawData *out_raw)
{
    GpsRawData tmp;
    const char *f_time;
    const char *f_status;
    const char *f_lat;
    const char *f_ns;
    const char *f_lon;
    const char *f_ew;
    uint8_t n_time, n_status, n_lat, n_ns, n_lon, n_ew;
    uint8_t ok = 0U;
    uint8_t ok_lon = 0U;

    /* [ASUMSI 6] Jika data tidak valid (no-fix atau korup), lat/lon = 0.
     * Subsistem lain WAJIB cek fix_status sebelum memakai posisi. */
    clear_raw(out_raw);
    clear_raw(&tmp);

    verify_checksum(sentence, &ok);
    if (ok == 0U || strncmp(sentence, RMC_HEADER, RMC_HEADER_LEN) != 0) {
        return;
    }

    get_field(sentence, 1U, &f_time, &n_time);
    get_field(sentence, 2U, &f_status, &n_status);
    get_field(sentence, 3U, &f_lat, &n_lat);
    get_field(sentence, 4U, &f_ns, &n_ns);
    get_field(sentence, 5U, &f_lon, &n_lon);
    get_field(sentence, 6U, &f_ew, &n_ew);
    if (f_ew == NULL || n_status != 1U) {
        return;   /* field kurang */
    }

    /* [ASUMSI 7] Saat no-fix, waktu boleh kosong (diisi 0). */
    if (n_time != 0U) {
        parse_time(f_time, n_time, &tmp, &ok);
        if (ok == 0U) {
            return;
        }
    }

    if (f_status[0] == 'V') {
        tmp.fix_status = (uint8_t)FIX_NONE;
    } else if (f_status[0] == 'A' && n_time != 0U) {
        parse_coord(f_lat, n_lat, f_ns, n_ns, 2U, 'N', 'S', 90UL,
                    &tmp.raw_pos.lat_e7, &ok);
        parse_coord(f_lon, n_lon, f_ew, n_ew, 3U, 'E', 'W', 180UL,
                    &tmp.raw_pos.lon_e7, &ok_lon);
        if (ok == 0U || ok_lon == 0U) {
            return;
        }
        tmp.fix_status = (uint8_t)FIX_VALID;
    } else {
        return;
    }

    *out_raw = tmp;   /* salin hanya jika seluruh pemeriksaan lolos */
}
