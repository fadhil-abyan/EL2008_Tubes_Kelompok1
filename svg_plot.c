#include "svg_plot.h"

#include "gps_filter.h"
#include "telemetry.h"

#include <stdio.h>

/*
 * Dimensi kanvas SVG (900 x 680 px): pas untuk laporan A4 dan slide presentasi,
 * dengan margin 12% agar poligon dan lintasan tidak menempel bingkai.
 */
#define SVG_CANVAS_W    900.0f
#define SVG_CANVAS_H    680.0f
#define SVG_AREA_X      50.0f
#define SVG_AREA_Y      55.0f
#define SVG_AREA_W      800.0f
#define SVG_AREA_H      545.0f
#define SVG_MARGIN_FRAC 0.12f
#define SVG_LINE_LEN    256U

typedef struct {
    float min_x, max_x;
    float min_y, max_y;
    float scale;    /* piksel per meter (sama untuk X dan Y -> skala 1:1) */
    float offset_x; /* posisi piksel X untuk min_x */
    float offset_y; /* posisi piksel Y untuk min_y (sumbu Y SVG ke bawah) */
} SvgView;

/* Mengubah koordinat meter lokal (x_m, y_m) ke koordinat piksel SVG (sx, sy). */
static void to_svg(const SvgView *v, float x_m, float y_m, float *sx, float *sy) {
    *sx = v->offset_x + ((x_m - v->min_x) * v->scale);
    *sy = v->offset_y - ((y_m - v->min_y) * v->scale);
}

/* Memperluas batas viewport dengan satu titik meter lokal. */
static void expand_bounds(SvgView *v, float x_m, float y_m, uint8_t *has_bounds) {
    if (*has_bounds == 0U) {
        v->min_x = v->max_x = x_m;
        v->min_y = v->max_y = y_m;
        *has_bounds = 1U;
    } else {
        if (x_m < v->min_x) { v->min_x = x_m; }
        if (x_m > v->max_x) { v->max_x = x_m; }
        if (y_m < v->min_y) { v->min_y = y_m; }
        if (y_m > v->max_y) { v->max_y = y_m; }
    }
}

/* Pass 1: Hitung skala 1:1 dari poligon + titik valid non-jump (tanpa malloc). */
static void compute_view(FILE *fp, const GeofenceConfig *geo, SvgView *v) {
    char      line[SVG_LINE_LEN];
    LogRecord rec;
    uint8_t   ok = 0U, has_b = 0U, i;
    float     span_x, span_y, sx, sy;

    v->min_x = -100.0f; v->max_x = 100.0f;
    v->min_y = -100.0f; v->max_y = 100.0f;

    for (i = 0U; i < geo->num_vertices; ++i) {
        expand_bounds(v, geo->vertices[i].x_m, geo->vertices[i].y_m, &has_b);
    }

    rewind(fp);
    while (fgets(line, (int)sizeof(line), fp) != NULL) {
        telemetry_parse_csv_line(line, &rec, &ok);
        if ((ok != 0U) && (rec.fix_status == (uint8_t)FIX_VALID)) {
            LocalPoint xy;
            gps_filter_project_to_local(&rec.filtered_pos, geo, &xy);
            expand_bounds(v, xy.x_m, xy.y_m, &has_b);
            /* Abaikan titik jump saat auto-zoom agar lompatan jauh tidak mengecilkan peta */
            if (rec.jump_rejected == 0U) {
                gps_filter_project_to_local(&rec.raw_pos, geo, &xy);
                expand_bounds(v, xy.x_m, xy.y_m, &has_b);
            }
        }
    }

    span_x = ((v->max_x - v->min_x) < 20.0f) ? 20.0f : (v->max_x - v->min_x);
    span_y = ((v->max_y - v->min_y) < 20.0f) ? 20.0f : (v->max_y - v->min_y);
    v->min_x -= span_x * SVG_MARGIN_FRAC;
    v->max_x += span_x * SVG_MARGIN_FRAC;
    v->min_y -= span_y * SVG_MARGIN_FRAC;
    v->max_y += span_y * SVG_MARGIN_FRAC;

    span_x = v->max_x - v->min_x;
    span_y = v->max_y - v->min_y;
    sx = SVG_AREA_W / span_x;
    sy = SVG_AREA_H / span_y;
    v->scale    = (sx < sy) ? sx : sy;
    v->offset_x = SVG_AREA_X + (0.5f * (SVG_AREA_W - (span_x * v->scale)));
    v->offset_y = SVG_AREA_Y + SVG_AREA_H - (0.5f * (SVG_AREA_H - (span_y * v->scale)));
}

/* Menggambar bounding box (putus-putus) dan poligon batas Kampus Ganesha. */
static void draw_geofence(FILE *out, const SvgView *v, const GeofenceConfig *geo) {
    float   x1, y1, x2, y2, sx, sy;
    uint8_t i;

    if (geo->num_vertices < 3U) {
        return;
    }
    to_svg(v, geo->min_x, geo->max_y, &x1, &y1);
    to_svg(v, geo->max_x, geo->min_y, &x2, &y2);
    fprintf(out, "  <rect x=\"%.1f\" y=\"%.1f\" width=\"%.1f\" height=\"%.1f\" "
                 "fill=\"none\" stroke=\"#94a3b8\" stroke-dasharray=\"6,4\"/>\n",
            x1, y1, x2 - x1, y2 - y1);

    fprintf(out, "  <polygon points=\"");
    for (i = 0U; i < geo->num_vertices; ++i) {
        to_svg(v, geo->vertices[i].x_m, geo->vertices[i].y_m, &sx, &sy);
        fprintf(out, "%.1f,%.1f ", sx, sy);
    }
    fprintf(out, "\" fill=\"#10b981\" fill-opacity=\"0.14\" stroke=\"#059669\" stroke-width=\"2\"/>\n");
}

/* Pass 2 & 3: Gambar titik mentah, lintasan terfilter, dan penanda jump/warning/emergency. */
static void draw_tracks(FILE *csv, FILE *out, const SvgView *v, const GeofenceConfig *geo) {
    char      line[SVG_LINE_LEN];
    LogRecord rec;
    uint8_t   ok = 0U, in_seg = 0U;

    /* Titik GPS mentah (abu-abu) & jump ditolak (silang ungu) */
    fprintf(out, "  <g clip-path=\"url(#clip)\">\n");
    rewind(csv);
    while (fgets(line, (int)sizeof(line), csv) != NULL) {
        telemetry_parse_csv_line(line, &rec, &ok);
        if ((ok != 0U) && (rec.fix_status == (uint8_t)FIX_VALID)) {
            LocalPoint xy;
            float      sx, sy;
            gps_filter_project_to_local(&rec.raw_pos, geo, &xy);
            to_svg(v, xy.x_m, xy.y_m, &sx, &sy);
            if (rec.jump_rejected == 0U) {
                fprintf(out, "    <circle cx=\"%.1f\" cy=\"%.1f\" r=\"2.6\" fill=\"#64748b\" fill-opacity=\"0.55\"/>\n", sx, sy);
            } else {
                fprintf(out, "    <path d=\"M%.1f,%.1f L%.1f,%.1f M%.1f,%.1f L%.1f,%.1f\" stroke=\"#9333ea\" stroke-width=\"2\"/>\n",
                        sx - 4.0f, sy - 4.0f, sx + 4.0f, sy + 4.0f, sx - 4.0f, sy + 4.0f, sx + 4.0f, sy - 4.0f);
            }
        }
    }

    /* Polyline lintasan terfilter (biru) */
    rewind(csv);
    while (fgets(line, (int)sizeof(line), csv) != NULL) {
        telemetry_parse_csv_line(line, &rec, &ok);
        if (ok == 0U) { continue; }
        if (rec.geofence_status == (uint8_t)GEO_UNKNOWN) {
            if (in_seg != 0U) { fprintf(out, "\"/>\n"); in_seg = 0U; }
            continue;
        }
        if (rec.fix_status == (uint8_t)FIX_VALID) {
            LocalPoint xy;
            float      sx, sy;
            gps_filter_project_to_local(&rec.filtered_pos, geo, &xy);
            to_svg(v, xy.x_m, xy.y_m, &sx, &sy);
            if (in_seg == 0U) {
                fprintf(out, "    <polyline fill=\"none\" stroke=\"#2563eb\" stroke-width=\"2.2\" points=\"");
                in_seg = 1U;
            }
            fprintf(out, "%.1f,%.1f ", sx, sy);
        }
    }
    if (in_seg != 0U) { fprintf(out, "\"/>\n"); }

    /* Penanda titik WARNING (oranye) & EMERGENCY (merah) */
    rewind(csv);
    while (fgets(line, (int)sizeof(line), csv) != NULL) {
        telemetry_parse_csv_line(line, &rec, &ok);
        if ((ok != 0U) && (rec.fix_status == (uint8_t)FIX_VALID) &&
            ((rec.warning_active != 0U) || (rec.emergency_trigger != 0U))) {
            LocalPoint xy;
            float      sx, sy;
            gps_filter_project_to_local(&rec.filtered_pos, geo, &xy);
            to_svg(v, xy.x_m, xy.y_m, &sx, &sy);
            if (rec.emergency_trigger != 0U) {
                fprintf(out, "    <circle cx=\"%.1f\" cy=\"%.1f\" r=\"4.8\" fill=\"#dc2626\"/>\n", sx, sy);
            } else {
                fprintf(out, "    <circle cx=\"%.1f\" cy=\"%.1f\" r=\"4.2\" fill=\"#f59e0b\"/>\n", sx, sy);
            }
        }
    }
    fprintf(out, "  </g>\n");
}

/* Menggambar baris legenda ringkas di bawah area plot. */
static void draw_legend(FILE *out) {
    float y = SVG_AREA_Y + SVG_AREA_H + 34.0f;
    fprintf(out, "  <g font-family=\"sans-serif\" font-size=\"12\" fill=\"#1e293b\">\n");
    fprintf(out, "    <rect x=\"50\" y=\"%.1f\" width=\"14\" height=\"10\" fill=\"#10b981\" fill-opacity=\"0.2\" stroke=\"#059669\"/>\n", y - 9.0f);
    fprintf(out, "    <text x=\"70\" y=\"%.1f\">Poligon ITB</text>\n", y);
    fprintf(out, "    <circle cx=\"170\" cy=\"%.1f\" r=\"3.5\" fill=\"#64748b\"/>\n", y - 4.0f);
    fprintf(out, "    <text x=\"180\" y=\"%.1f\">Raw GPS</text>\n", y);
    fprintf(out, "    <line x1=\"260\" y1=\"%.1f\" x2=\"280\" y2=\"%.1f\" stroke=\"#2563eb\" stroke-width=\"2.5\"/>\n", y - 4.0f, y - 4.0f);
    fprintf(out, "    <text x=\"286\" y=\"%.1f\">Terfilter</text>\n", y);
    fprintf(out, "    <path d=\"M365,%.1f L373,%.1f M365,%.1f L373,%.1f\" stroke=\"#9333ea\" stroke-width=\"2\"/>\n",
            y - 8.0f, y, y, y - 8.0f);
    fprintf(out, "    <text x=\"380\" y=\"%.1f\">Jump Ditolak</text>\n", y);
    fprintf(out, "    <circle cx=\"490\" cy=\"%.1f\" r=\"4.5\" fill=\"#f59e0b\"/>\n", y - 4.0f);
    fprintf(out, "    <text x=\"500\" y=\"%.1f\">WARNING</text>\n", y);
    fprintf(out, "    <circle cx=\"590\" cy=\"%.1f\" r=\"5.0\" fill=\"#dc2626\"/>\n", y - 4.0f);
    fprintf(out, "    <text x=\"600\" y=\"%.1f\">EMERGENCY</text>\n", y);
    fprintf(out, "    <text x=\"715\" y=\"%.1f\" fill=\"#64748b\">Skala 1:1 (meter)</text>\n", y);
    fprintf(out, "  </g>\n");
}

void svg_generate_plot_from_csv(const char *csv_path, const char *svg_path,
                                const GeofenceConfig *geo, const char *title,
                                uint8_t *out_ok) {
    FILE   *csv = NULL;
    FILE   *out = NULL;
    SvgView v;

    if (out_ok != NULL) { *out_ok = 0U; }
    if ((csv_path == NULL) || (svg_path == NULL) || (geo == NULL)) {
        return;
    }
    csv = fopen(csv_path, "r");
    if (csv == NULL) { return; }
    out = fopen(svg_path, "w");
    if (out == NULL) { fclose(csv); return; }

    compute_view(csv, geo, &v);

    fprintf(out, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    fprintf(out, "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.0f\" height=\"%.0f\">\n",
            SVG_CANVAS_W, SVG_CANVAS_H);
    fprintf(out, "  <defs><clipPath id=\"clip\"><rect x=\"%.1f\" y=\"%.1f\" width=\"%.1f\" height=\"%.1f\"/></clipPath></defs>\n",
            SVG_AREA_X, SVG_AREA_Y, SVG_AREA_W, SVG_AREA_H);
    fprintf(out, "  <rect width=\"100%%\" height=\"100%%\" fill=\"#f8fafc\"/>\n");
    fprintf(out, "  <text x=\"%.1f\" y=\"34\" font-family=\"sans-serif\" font-size=\"18\" font-weight=\"bold\" fill=\"#0f172a\">%s</text>\n",
            SVG_AREA_X, (title != NULL) ? title : "Plot Spasial Position Tracker ITB");
    fprintf(out, "  <rect x=\"%.1f\" y=\"%.1f\" width=\"%.1f\" height=\"%.1f\" fill=\"#ffffff\" stroke=\"#94a3b8\"/>\n",
            SVG_AREA_X, SVG_AREA_Y, SVG_AREA_W, SVG_AREA_H);

    draw_geofence(out, &v, geo);
    draw_tracks(csv, out, &v, geo);
    draw_legend(out);

    fprintf(out, "</svg>\n");
    fclose(out);
    fclose(csv);

    if (out_ok != NULL) { *out_ok = 1U; }
}
