#include "tracker_types.h"
#include "GeofenceAllert.h"
#include "gps_filter.h"
#include "gps_parser.h"
#include "svg_plot.h"
#include "telemetry.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * Subsistem 4.0 (Program Komputer Pendukung & Test Harness - Anggota 4).
 * Standar C99 murni, seluruh fungsi selain main() bertipe void, tanpa malloc.
 *
 * Cara pakai:
 *   ./pc_app live   <input_csv>  <output_csv> <output_svg> [config_polygon.txt]
 *   ./pc_app verify <input_nmea> <output_csv> <output_svg> [config_polygon.txt]
 */

#define PC_LINE_LEN          256U
#define AVR_TOTAL_SRAM_BYTES 2048U /* Total SRAM ATmega328P (Arduino Uno R3) */

typedef struct {
    float   max_speed_mps;
    uint8_t warning_threshold;
    uint8_t emergency_threshold;
} AppParams;

static void deg_to_e7(double deg, int32_t *out_e7) {
    double s = deg * (double)TELEMETRY_COORD_SCALE;
    *out_e7 = (s >= 0.0) ? (int32_t)(s + 0.5) : (int32_t)(s - 0.5);
}

/* Menghitung bounding box (min_x..max_y) dari daftar titik sudut poligon. */
static void compute_bounds(GeofenceConfig *geo) {
    uint8_t i;
    if (geo->num_vertices == 0U) { return; }

    geo->min_x = geo->max_x = geo->vertices[0].x_m;
    geo->min_y = geo->max_y = geo->vertices[0].y_m;
    for (i = 1U; i < geo->num_vertices; ++i) {
        if (geo->vertices[i].x_m < geo->min_x) { geo->min_x = geo->vertices[i].x_m; }
        if (geo->vertices[i].x_m > geo->max_x) { geo->max_x = geo->vertices[i].x_m; }
        if (geo->vertices[i].y_m < geo->min_y) { geo->min_y = geo->vertices[i].y_m; }
        if (geo->vertices[i].y_m > geo->max_y) { geo->max_y = geo->vertices[i].y_m; }
    }
}

/* Memuat poligon Kampus Ganesha & parameter opsional dari config_polygon.txt. */
static void load_config(const char *path, GeofenceConfig *geo, AppParams *prm) {
    FILE      *fp;
    char       line[PC_LINE_LEN];
    GeoPoint   verts[MAX_POLYGON_VERTICES];
    AlertState tmp_alert;
    uint8_t    count = 0U, has_origin = 0U, i;

    prm->max_speed_mps       = GPS_FILTER_SPEED_LIMIT_MPS;
    prm->warning_threshold   = (uint8_t)WARNING_K;
    prm->emergency_threshold = (uint8_t)EMERGENCY_M;

    fp = fopen(path, "r");
    if (fp == NULL) {
        printf("[INFO] '%s' tidak ditemukan, memakai poligon bawaan geofence_init().\n", path);
        geofence_init(geo, &tmp_alert);
        return;
    }

    while (fgets(line, (int)sizeof(line), fp) != NULL) {
        double       lat = 0.0, lon = 0.0, fval = 0.0;
        unsigned int uval = 0U;

        if ((line[0] == '#') || (line[0] == '\n') || (line[0] == '\r')) { continue; }
        if (sscanf(line, " ORIGIN %lf , %lf", &lat, &lon) == 2) {
            deg_to_e7(lat, &geo->origin.lat_e7);
            deg_to_e7(lon, &geo->origin.lon_e7);
            has_origin = 1U;
        } else if ((sscanf(line, " VERTEX %lf , %lf", &lat, &lon) == 2) &&
                   (count < MAX_POLYGON_VERTICES)) {
            deg_to_e7(lat, &verts[count].lat_e7);
            deg_to_e7(lon, &verts[count].lon_e7);
            count++;
        } else if (sscanf(line, " MAX_SPEED_MPS %lf", &fval) == 1) {
            prm->max_speed_mps = (float)fval;
        } else if (sscanf(line, " WARNING_THRESHOLD %u", &uval) == 1) {
            prm->warning_threshold = (uint8_t)uval;
        } else if (sscanf(line, " EMERGENCY_THRESHOLD %u", &uval) == 1) {
            prm->emergency_threshold = (uint8_t)uval;
        }
    }
    fclose(fp);

    if (count < 3U) {
        geofence_init(geo, &tmp_alert);
        return;
    }
    if (has_origin == 0U) {
        geo->origin = verts[0];
    }

    gps_filter_prepare_projection(geo);
    geo->num_vertices = count;
    for (i = 0U; i < count; ++i) {
        gps_filter_project_to_local(&verts[i], geo, &geo->vertices[i]);
    }
    compute_bounds(geo);
}

/* Mode 1 (live): Impor & sanitasi file CSV rekaman Arduino (Serial Monitor / Android OTG). */
static void run_mode_live(const char *in_csv, const char *out_csv, uint32_t *out_skipped) {
    FILE     *fin = fopen(in_csv, "r");
    FILE     *fout;
    char      line[PC_LINE_LEN];
    char      buf[TELEMETRY_CSV_BUF_LEN];
    uint16_t  len = 0U;
    LogRecord rec;
    uint8_t   ok = 0U;

    *out_skipped = 0U;
    if (fin == NULL) {
        fprintf(stderr, "[ERROR] Gagal membuka file CSV '%s'.\n", in_csv);
        return;
    }
    fout = fopen(out_csv, "w");
    if (fout == NULL) {
        fprintf(stderr, "[ERROR] Gagal menulis file '%s'.\n", out_csv);
        fclose(fin);
        return;
    }

    telemetry_format_csv_header(buf, (uint16_t)sizeof(buf), &len);
    fprintf(fout, "%s\n", buf);

    while (fgets(line, (int)sizeof(line), fin) != NULL) {
        if ((line[0] == '\n') || (line[0] == '\r') || (line[0] == '#') ||
            (strncmp(line, "seq_id,", 7U) == 0)) {
            continue;
        }
        telemetry_parse_csv_line(line, &rec, &ok);
        if (ok != 0U) {
            telemetry_format_csv_line(&rec, buf, (uint16_t)sizeof(buf), &len);
            fprintf(fout, "%s\n", buf);
        } else {
            *out_skipped = *out_skipped + 1U;
        }
    }
    fclose(fin);
    fclose(fout);
}

/* Mode 2 (verify): Test harness menjalankan modul 1-4 pada file NMEA rekaman/sintetis. */
static void run_mode_verify(const char *in_nmea, const char *out_csv,
                            const GeofenceConfig *geo, const AppParams *prm) {
    FILE          *fin = fopen(in_nmea, "r");
    FILE          *fout;
    char           line[PC_LINE_LEN];
    char           csv_buf[TELEMETRY_CSV_BUF_LEN];
    uint16_t       csv_len = 0U;
    NmeaBuffer     nmea_buf;
    GpsRawData     raw;
    FilterState    flt;
    GeofenceConfig dummy_geo;
    AlertState     alert;
    LogRecord      rec;
    uint32_t       seq_id = 0U;

    if (fin == NULL) {
        fprintf(stderr, "[ERROR] Gagal membuka file NMEA '%s'.\n", in_nmea);
        return;
    }
    fout = fopen(out_csv, "w");
    if (fout == NULL) {
        fprintf(stderr, "[ERROR] Gagal menulis file '%s'.\n", out_csv);
        fclose(fin);
        return;
    }

    gps_buffer_init(&nmea_buf);
    gps_filter_init(&flt);
    flt.max_speed_mps = prm->max_speed_mps;
    geofence_init(&dummy_geo, &alert);
    alert.warning_threshold   = prm->warning_threshold;
    alert.emergency_threshold = prm->emergency_threshold;

    telemetry_format_csv_header(csv_buf, (uint16_t)sizeof(csv_buf), &csv_len);
    fprintf(fout, "%s\n", csv_buf);

    while (fgets(line, (int)sizeof(line), fin) != NULL) {
        size_t i;
        if ((line[0] == '#') || (line[0] == '\n') || (line[0] == '\r')) { continue; }

        for (i = 0U; line[i] != '\0'; ++i) {
            uint8_t ready = 0U;
            gps_feed_char(&nmea_buf, line[i], &ready);
            if (ready != 0U) {
                gps_parse_rmc(nmea_buf.buffer, &raw);
                filter_update(&flt, geo, &raw);
                geofence_evaluate(geo, &flt, raw.fix_status, &alert);
                seq_id++;
                telemetry_build_log(seq_id, &raw, &flt, &alert, &rec);
                telemetry_format_csv_line(&rec, csv_buf, (uint16_t)sizeof(csv_buf), &csv_len);
                fprintf(fout, "%s\n", csv_buf);
            }
        }
    }
    fclose(fin);
    fclose(fout);
}

/* Evaluasi metrik kinerja 2-pass dari CSV + cetak tabel ukuran memori struct. */
static void print_evaluation(const char *csv_path, const GeofenceConfig *geo, uint32_t skipped) {
    FILE     *fp = fopen(csv_path, "r");
    char      line[PC_LINE_LEN];
    LogRecord rec;
    uint8_t   ok = 0U;
    uint32_t  total = 0U, valid = 0U, nofix = 0U, corrupt = 0U, jumps = 0U;
    uint32_t  n_in = 0U, n_out = 0U, n_unk = 0U, n_warn = 0U, n_emerg = 0U;
    uint8_t   has_out = 0U, has_wdel = 0U, has_edel = 0U;
    uint32_t  first_out = 0U, warn_del = 0U, emerg_del = 0U;
    double    srx = 0.0, sry = 0.0, sfx = 0.0, sfy = 0.0;
    double    vrx = 0.0, vry = 0.0, vfx = 0.0, vfy = 0.0;
    double    raw_rms = 0.0, filt_rms = 0.0, red_pct = 0.0;

    if (fp == NULL) { return; }

    /* Pass 1: Hitung status, delay deteksi, dan jumlah koordinat untuk rata-rata */
    while (fgets(line, (int)sizeof(line), fp) != NULL) {
        telemetry_parse_csv_line(line, &rec, &ok);
        if (ok == 0U) { continue; }

        total++;
        if (rec.fix_status == (uint8_t)FIX_VALID) {
            LocalPoint rxy, fxy;
            valid++;
            gps_filter_project_to_local(&rec.raw_pos, geo, &rxy);
            gps_filter_project_to_local(&rec.filtered_pos, geo, &fxy);
            srx += rxy.x_m; sry += rxy.y_m;
            sfx += fxy.x_m; sfy += fxy.y_m;
        } else if (rec.fix_status == (uint8_t)FIX_NONE) {
            nofix++;
        } else {
            corrupt++;
        }

        if (rec.jump_rejected != 0U) { jumps++; }
        if (rec.geofence_status == (uint8_t)GEO_INSIDE) { n_in++; }
        else if (rec.geofence_status == (uint8_t)GEO_OUTSIDE) {
            n_out++;
            if (has_out == 0U) { has_out = 1U; first_out = rec.seq_id; }
        } else { n_unk++; }

        if (rec.warning_active != 0U) {
            n_warn++;
            if ((has_out != 0U) && (has_wdel == 0U)) {
                has_wdel = 1U; warn_del = rec.seq_id - first_out;
            }
        }
        if (rec.emergency_trigger != 0U) {
            n_emerg++;
            if ((has_out != 0U) && (has_edel == 0U)) {
                has_edel = 1U; emerg_del = rec.seq_id - first_out;
            }
        }
    }

    /* Pass 2: Hitung varians dan radius RMS mentah vs terfilter (meter) */
    if (valid > 1U) {
        double mrx = srx / (double)valid, mry = sry / (double)valid;
        double mfx = sfx / (double)valid, mfy = sfy / (double)valid;
        rewind(fp);
        while (fgets(line, (int)sizeof(line), fp) != NULL) {
            telemetry_parse_csv_line(line, &rec, &ok);
            if ((ok != 0U) && (rec.fix_status == (uint8_t)FIX_VALID)) {
                LocalPoint rxy, fxy;
                gps_filter_project_to_local(&rec.raw_pos, geo, &rxy);
                gps_filter_project_to_local(&rec.filtered_pos, geo, &fxy);
                vrx += (rxy.x_m - mrx) * (rxy.x_m - mrx);
                vry += (rxy.y_m - mry) * (rxy.y_m - mry);
                vfx += (fxy.x_m - mfx) * (fxy.x_m - mfx);
                vfy += (fxy.y_m - mfy) * (fxy.y_m - mfy);
            }
        }
        raw_rms  = sqrt((vrx + vry) / (double)valid);
        filt_rms = sqrt((vfx + vfy) / (double)valid);
        if (raw_rms > 1.0e-5) { red_pct = (1.0 - (filt_rms / raw_rms)) * 100.0; }
    }
    fclose(fp);

    printf("\n=== RINGKASAN EVALUASI (%s) ===\n", csv_path);
    printf("Total=%lu | VALID=%lu | NO-FIX=%lu | CORRUPT=%lu | Jump=%lu | SkipCSV=%lu\n",
           (unsigned long)total, (unsigned long)valid, (unsigned long)nofix,
           (unsigned long)corrupt, (unsigned long)jumps, (unsigned long)skipped);
    printf("Sebaran RMS : Raw = %.3f m | Terfilter = %.3f m | Reduksi = %.1f%%\n",
           raw_rms, filt_rms, red_pct);
    printf("Geofence    : INSIDE=%lu | OUTSIDE=%lu | UNKNOWN=%lu\n",
           (unsigned long)n_in, (unsigned long)n_out, (unsigned long)n_unk);
    printf("Alert       : WARNING=%lu sampel | EMERGENCY=%lu sampel\n",
           (unsigned long)n_warn, (unsigned long)n_emerg);
    if (has_wdel != 0U) {
        printf("Delay Deteksi (dari GEO_OUTSIDE #1): WARNING = %lu dtk", (unsigned long)warn_del);
        if (has_edel != 0U) { printf(" | EMERGENCY = %lu dtk", (unsigned long)emerg_del); }
        printf("\n");
    }

    /* Evaluasi memori: sizeof host PC vs kalkulasi AVR 8-bit tanpa padding (407 B inti) */
    {
        size_t pc_core = sizeof(NmeaBuffer) + sizeof(GpsRawData) + sizeof(FilterState) +
                         sizeof(GeofenceConfig) + sizeof(AlertState) + sizeof(LogRecord);
        uint32_t avr_core = (NMEA_MAX_LEN + 2U) + 12U + (FILTER_WINDOW_SIZE * 8U + 34U) +
                            (MAX_POLYGON_VERTICES * 8U + 29U) + 6U + 28U;
        printf("Memori Inti : Host PC = %lu B | AVR 8-bit = %u B (%.1f%% dari %u B SRAM Uno)\n",
               (unsigned long)pc_core, (unsigned int)avr_core,
               ((double)avr_core * 100.0) / (double)AVR_TOTAL_SRAM_BYTES,
               (unsigned int)AVR_TOTAL_SRAM_BYTES);
    }
}

int main(int argc, char *argv[]) {
    GeofenceConfig geo;
    AppParams      prm;
    const char    *cfg_path = (argc >= 6) ? argv[5] : "config_polygon.txt";
    uint32_t       skipped = 0U;
    uint8_t        svg_ok = 0U;

    if (argc < 5) {
        printf("Penggunaan: %s <live|verify> <input> <output.csv> <plot.svg> [config_polygon.txt]\n",
               argv[0]);
        return 1;
    }

    load_config(cfg_path, &geo, &prm);

    if (strcmp(argv[1], "live") == 0) {
        run_mode_live(argv[2], argv[3], &skipped);
    } else if (strcmp(argv[1], "verify") == 0) {
        run_mode_verify(argv[2], argv[3], &geo, &prm);
    } else {
        fprintf(stderr, "[ERROR] Mode tidak dikenal '%s' (gunakan 'live' atau 'verify').\n", argv[1]);
        return 1;
    }

    print_evaluation(argv[3], &geo, skipped);
    svg_generate_plot_from_csv(argv[3], argv[4], &geo, argv[2], &svg_ok);
    printf("Plot SVG    : %s (%s)\n", argv[4], (svg_ok != 0U) ? "OK" : "GAGAL");

    return (svg_ok != 0U) ? 0 : 1;
}
