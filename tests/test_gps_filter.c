#include "gps_filter.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned int passed = 0U;
static unsigned int failed = 0U;

static void check_result(int condition, const char *description)
{
    if (condition != 0) {
        passed++;
        (void)printf("[PASS] %s\n", description);
    } else {
        failed++;
        (void)printf("[FAIL] %s\n", description);
    }
}

static void setup_geo(GeofenceConfig *geo)
{
    (void)memset(geo, 0, sizeof(*geo));

    /* Titik acuan contoh di sekitar Kampus Ganesha ITB. */
    geo->origin.lat_e7 = -68915000;
    geo->origin.lon_e7 = 1076107000;
    gps_filter_prepare_projection(geo);
}

static void make_valid_sample(const GeofenceConfig *geo,
                              float x_m,
                              float y_m,
                              GpsRawData *raw)
{
    LocalPoint local_position;

    local_position.x_m = x_m;
    local_position.y_m = y_m;
    gps_filter_project_to_geo(&local_position, geo, &raw->raw_pos);
    raw->fix_status = (uint8_t)FIX_VALID;
    raw->hour = 0U;
    raw->minute = 0U;
    raw->second = 0U;
}

static void test_projection_at_origin(void)
{
    GeofenceConfig geo;
    LocalPoint local_position;
    GeoPoint point;

    setup_geo(&geo);
    point = geo.origin;
    gps_filter_project_to_local(&point, &geo, &local_position);

    check_result((fabsf(local_position.x_m) < 0.001f) &&
                 (fabsf(local_position.y_m) < 0.001f),
                 "Titik origin diproyeksikan menjadi (0, 0) meter");
}

static void test_projection_scale(void)
{
    GeofenceConfig geo;
    GeoPoint point;
    LocalPoint local_position;

    setup_geo(&geo);
    point = geo.origin;
    point.lat_e7 += 10000;
    point.lon_e7 += 10000;
    gps_filter_project_to_local(&point, &geo, &local_position);

    check_result((fabsf(local_position.y_m - 110.574f) < 0.05f) &&
                 (local_position.x_m > 110.0f) &&
                 (local_position.x_m < 111.0f),
                 "Perubahan 0,001 derajat menghasilkan jarak lokal yang sesuai");
}

static void test_projection_round_trip(void)
{
    GeofenceConfig geo;
    GeoPoint original;
    GeoPoint result;
    LocalPoint local_position;

    setup_geo(&geo);
    original = geo.origin;
    original.lat_e7 += 12345;
    original.lon_e7 += 23456;

    gps_filter_project_to_local(&original, &geo, &local_position);
    gps_filter_project_to_geo(&local_position, &geo, &result);

    check_result((abs((int)(result.lat_e7 - original.lat_e7)) <= 1) &&
                 (abs((int)(result.lon_e7 - original.lon_e7)) <= 1),
                 "Proyeksi lokal ke geografis mengembalikan koordinat dengan selisih <= 1 E7");
}

static void test_filter_initialization(void)
{
    FilterState state;

    (void)memset(&state, 0x5A, sizeof(state));
    gps_filter_init(&state);

    check_result((state.initialized == 0U) &&
                 (state.count == 0U) &&
                 (state.head == 0U) &&
                 (state.nofix_streak == 0U) &&
                 (state.jump_rejected == 0U) &&
                 (fabsf(state.max_speed_mps - 15.0f) < 0.001f),
                 "Inisialisasi mengosongkan state dan menetapkan batas 15 m/s");
}

static void test_first_sample(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);
    make_valid_sample(&geo, 12.0f, -4.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.initialized == 1U) &&
                 (state.count == 1U) &&
                 (state.jump_rejected == 0U) &&
                 (fabsf(state.filtered_xy.x_m - 12.0f) < 0.03f) &&
                 (fabsf(state.filtered_xy.y_m + 4.0f) < 0.03f),
                 "Sampel valid pertama menjadi seed tanpa ditolak");
}

static void test_moving_average(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);

    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);
    make_valid_sample(&geo, 1.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);
    make_valid_sample(&geo, 2.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.count == 3U) &&
                 (fabsf(state.filtered_xy.x_m - 1.0f) < 0.03f),
                 "Moving Average menghitung rata-rata tiga sampel awal");
}

static void test_circular_buffer_rollover(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;
    unsigned int i;

    setup_geo(&geo);
    gps_filter_init(&state);

    for (i = 0U; i <= 5U; i++) {
        make_valid_sample(&geo, (float)i, 0.0f, &raw);
        filter_update(&state, &geo, &raw);
    }

    check_result((state.count == FILTER_WINDOW_SIZE) &&
                 (state.head == 1U) &&
                 (fabsf(state.filtered_xy.x_m - 3.0f) < 0.03f),
                 "Circular buffer menyimpan lima sampel terbaru setelah rollover");
}

static void test_jump_below_limit_is_accepted(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);

    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);
    make_valid_sample(&geo, 14.9f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.jump_rejected == 0U) && (state.count == 2U),
                 "Perpindahan di bawah 15 meter per detik diterima");
}

static void test_jump_above_limit_is_rejected(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;
    float previous_x;

    setup_geo(&geo);
    gps_filter_init(&state);

    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);
    previous_x = state.last_valid_xy.x_m;

    make_valid_sample(&geo, 20.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.jump_rejected == 1U) &&
                 (state.count == 1U) &&
                 (fabsf(state.last_valid_xy.x_m - previous_x) < 0.001f),
                 "Perpindahan di atas 15 meter per detik ditolak");
}

static void test_filter_continues_after_rejected_jump(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);

    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);
    make_valid_sample(&geo, 20.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);
    make_valid_sample(&geo, 1.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.jump_rejected == 0U) &&
                 (state.count == 2U) &&
                 (fabsf(state.filtered_xy.x_m - 0.5f) < 0.03f),
                 "Sampel normal berikutnya tetap diproses setelah jump ditolak");
}

static void test_nofix_preserves_filter(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;
    float previous_x;

    setup_geo(&geo);
    gps_filter_init(&state);
    make_valid_sample(&geo, 3.0f, 2.0f, &raw);
    filter_update(&state, &geo, &raw);
    previous_x = state.filtered_xy.x_m;

    raw.fix_status = (uint8_t)FIX_NONE;
    filter_update(&state, &geo, &raw);

    check_result((state.nofix_streak == 1U) &&
                 (state.initialized == 1U) &&
                 (state.count == 1U) &&
                 (fabsf(state.filtered_xy.x_m - previous_x) < 0.001f),
                 "FIX_NONE menahan posisi dan hanya menambah nofix_streak");
}

static void test_corrupt_data_counts_as_nofix(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);
    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    raw.fix_status = (uint8_t)FIX_CORRUPT;
    filter_update(&state, &geo, &raw);

    check_result((state.nofix_streak == 1U) &&
                 (state.jump_rejected == 0U) &&
                 (state.initialized == 1U),
                 "FIX_CORRUPT diperlakukan sebagai satu sampel tanpa fix");
}

static void test_nofix_reset_at_ten_seconds(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;
    unsigned int i;

    setup_geo(&geo);
    gps_filter_init(&state);
    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    raw.fix_status = (uint8_t)FIX_NONE;
    for (i = 0U; i < 9U; i++) {
        filter_update(&state, &geo, &raw);
    }

    check_result((state.initialized == 1U) && (state.count == 1U),
                 "Filter belum di-reset sebelum no-fix mencapai 10 detik");

    filter_update(&state, &geo, &raw);
    check_result((state.initialized == 0U) &&
                 (state.count == 0U) &&
                 (state.head == 0U) &&
                 (state.nofix_streak == NOFIX_RESET_LIMIT),
                 "Filter di-reset saat no-fix mencapai 10 detik");
}

static void test_first_fix_after_reset(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;
    unsigned int i;

    setup_geo(&geo);
    gps_filter_init(&state);
    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    raw.fix_status = (uint8_t)FIX_NONE;
    for (i = 0U; i < NOFIX_RESET_LIMIT; i++) {
        filter_update(&state, &geo, &raw);
    }

    make_valid_sample(&geo, 100.0f, 50.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.initialized == 1U) &&
                 (state.count == 1U) &&
                 (state.jump_rejected == 0U) &&
                 (fabsf(state.filtered_xy.x_m - 100.0f) < 0.03f),
                 "Fix pertama setelah reset menjadi seed baru");
}

static void test_velocity_uses_dropout_time(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);
    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    raw.fix_status = (uint8_t)FIX_NONE;
    filter_update(&state, &geo, &raw);

    make_valid_sample(&geo, 20.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.jump_rejected == 0U) &&
                 (state.count == 2U) &&
                 (state.nofix_streak == 0U),
                 "Velocity gate memakai dt=2 detik setelah satu detik dropout");
}

static void test_velocity_rejects_jump_after_dropout(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);
    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    raw.fix_status = (uint8_t)FIX_NONE;
    filter_update(&state, &geo, &raw);

    make_valid_sample(&geo, 40.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.jump_rejected == 1U) && (state.count == 1U),
                 "Velocity gate menolak 40 meter dalam dua detik");
}

static void test_zero_speed_setting_uses_default(void)
{
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;

    setup_geo(&geo);
    gps_filter_init(&state);
    state.max_speed_mps = 0.0f;

    make_valid_sample(&geo, 0.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);
    make_valid_sample(&geo, 20.0f, 0.0f, &raw);
    filter_update(&state, &geo, &raw);

    check_result((state.jump_rejected == 1U) && (state.count == 1U),
                 "Nilai batas kecepatan nol kembali memakai default 15 m/s");
}

static void test_stationary_noise_reduction(void)
{
    static const float noise[] = {
        0.0f, 1.0f, -1.0f, 2.0f, -2.0f,
        1.0f, -1.0f, 0.0f, 2.0f, -2.0f,
        1.0f, 0.0f, -1.0f, 2.0f, -2.0f,
        0.0f, 1.0f, -1.0f, 2.0f, -2.0f
    };
    GeofenceConfig geo;
    FilterState state;
    GpsRawData raw;
    float raw_sum = 0.0f;
    float raw_square_sum = 0.0f;
    float filtered_sum = 0.0f;
    float filtered_square_sum = 0.0f;
    float raw_variance;
    float filtered_variance;
    unsigned int samples = 0U;
    unsigned int i;

    setup_geo(&geo);
    gps_filter_init(&state);

    for (i = 0U; i < (unsigned int)(sizeof(noise) / sizeof(noise[0])); i++) {
        make_valid_sample(&geo, noise[i], 0.0f, &raw);
        filter_update(&state, &geo, &raw);

        /* Abaikan empat sampel awal saat jendela belum terisi penuh. */
        if (i >= 4U) {
            raw_sum += noise[i];
            raw_square_sum += noise[i] * noise[i];
            filtered_sum += state.filtered_xy.x_m;
            filtered_square_sum += state.filtered_xy.x_m *
                                   state.filtered_xy.x_m;
            samples++;
        }
    }

    raw_variance = (raw_square_sum / (float)samples) -
                   ((raw_sum / (float)samples) * (raw_sum / (float)samples));
    filtered_variance = (filtered_square_sum / (float)samples) -
                        ((filtered_sum / (float)samples) *
                         (filtered_sum / (float)samples));

    (void)printf("       Varians raw       : %.5f m^2\n", raw_variance);
    (void)printf("       Varians terfilter : %.5f m^2\n", filtered_variance);

    check_result((raw_variance > 0.0f) &&
                 (filtered_variance < raw_variance),
                 "Moving Average mengurangi variasi koordinat saat posisi diam");
}

int main(void)
{
    (void)printf("Pengujian Subsistem 2 - gps_filter.c\n");
    (void)printf("=====================================\n");

    test_projection_at_origin();
    test_projection_scale();
    test_projection_round_trip();
    test_filter_initialization();
    test_first_sample();
    test_moving_average();
    test_circular_buffer_rollover();
    test_jump_below_limit_is_accepted();
    test_jump_above_limit_is_rejected();
    test_filter_continues_after_rejected_jump();
    test_nofix_preserves_filter();
    test_corrupt_data_counts_as_nofix();
    test_nofix_reset_at_ten_seconds();
    test_first_fix_after_reset();
    test_velocity_uses_dropout_time();
    test_velocity_rejects_jump_after_dropout();
    test_zero_speed_setting_uses_default();
    test_stationary_noise_reduction();

    (void)printf("\nUkuran FilterState pada compiler host: %lu byte\n",
                 (unsigned long)sizeof(FilterState));
    (void)printf("Hasil akhir: %u PASS, %u FAIL\n", passed, failed);

    return (failed == 0U) ? EXIT_SUCCESS : EXIT_FAILURE;
}
