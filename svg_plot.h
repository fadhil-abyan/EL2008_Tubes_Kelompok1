#ifndef SVG_PLOT_H
#define SVG_PLOT_H

#include "tracker_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Subsistem 4.0 (Generator Plot Spasial SVG - Anggota 4).
 * Menulis grafik vektor .svg skala 1:1 (meter) langsung dari file CSV
 * menggunakan pembacaan streaming tanpa alokasi dinamis (malloc).
 */
void svg_generate_plot_from_csv(const char *csv_path, const char *svg_path,
                                const GeofenceConfig *geo, const char *title,
                                uint8_t *out_ok);

#ifdef __cplusplus
}
#endif

#endif /* SVG_PLOT_H */
