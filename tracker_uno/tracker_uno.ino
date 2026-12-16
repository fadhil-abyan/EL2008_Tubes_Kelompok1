#include <SoftwareSerial.h>

extern "C" {
#include "tracker_types.h"
#include "gps_parser.h"
#include "gps_filter.h"
#include "GeofenceAllert.h"
#include "telemetry.h"
}

#define GPS_RX_PIN            4U
#define GPS_TX_PIN            3U
#define STATUS_LED_PIN        13U
#define EMERGENCY_TRIGGER_PIN 8U

#define GPS_UART_BAUD         9600UL
#define PC_SERIAL_BAUD        115200UL
#define WARNING_BLINK_MS      500UL

static SoftwareSerial g_gps_serial(GPS_RX_PIN, GPS_TX_PIN);

static NmeaBuffer     g_nmea_buf;
static GpsRawData     g_raw;
static FilterState    g_filter;
static GeofenceConfig g_geofence;
static AlertState     g_alert;
static LogRecord      g_log_rec;
static char           g_csv_line[TELEMETRY_CSV_BUF_LEN];
static uint32_t       g_seq_id = 0UL;
static uint32_t       g_last_blink_ms = 0UL;
static uint8_t        g_led_state = 0U;

static void update_hardware_outputs(void) {
    uint8_t  led_mode = LED_OFF;
    uint8_t  pin8_level = 0U;
    uint32_t now_ms = millis();

    geofence_get_outputs(&g_alert, &led_mode, &pin8_level);
    digitalWrite(EMERGENCY_TRIGGER_PIN, (pin8_level != 0U) ? HIGH : LOW);

    if (led_mode == LED_SOLID) {
        g_led_state = 1U;
        digitalWrite(STATUS_LED_PIN, HIGH);
    } else if (led_mode == LED_BLINK) {
        if ((now_ms - g_last_blink_ms) >= WARNING_BLINK_MS) {
            g_last_blink_ms = now_ms;
            g_led_state = (uint8_t)(g_led_state ^ 1U);
            digitalWrite(STATUS_LED_PIN, (g_led_state != 0U) ? HIGH : LOW);
        }
    } else {
        g_led_state = 0U;
        digitalWrite(STATUS_LED_PIN, LOW);
    }
}

void setup(void) {
    uint16_t hdr_len = 0U;

    pinMode(STATUS_LED_PIN, OUTPUT);
    pinMode(EMERGENCY_TRIGGER_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);
    digitalWrite(EMERGENCY_TRIGGER_PIN, LOW);

    Serial.begin(PC_SERIAL_BAUD);
    g_gps_serial.begin(GPS_UART_BAUD);

    gps_buffer_init(&g_nmea_buf);
    geofence_init(&g_geofence, &g_alert);
    gps_filter_prepare_projection(&g_geofence);
    gps_filter_init(&g_filter);
    g_seq_id = 0UL;

    telemetry_format_csv_header(g_csv_line, (uint16_t)sizeof(g_csv_line), &hdr_len);
    Serial.println(g_csv_line);
}

void loop(void) {
    while (g_gps_serial.available() > 0) {
        char    ch = (char)g_gps_serial.read();
        uint8_t ready = 0U;

        gps_feed_char(&g_nmea_buf, ch, &ready);
        if (ready != 0U) {
            uint16_t csv_len = 0U;

            gps_parse_rmc(g_nmea_buf.buffer, &g_raw);
            filter_update(&g_filter, &g_geofence, &g_raw);
            geofence_evaluate(&g_geofence, &g_filter, g_raw.fix_status, &g_alert);

            g_seq_id++;
            telemetry_build_log(g_seq_id, &g_raw, &g_filter, &g_alert, &g_log_rec);
            telemetry_format_csv_line(&g_log_rec, g_csv_line,
                                      (uint16_t)sizeof(g_csv_line), &csv_len);
            Serial.println(g_csv_line);
        }
    }

    update_hardware_outputs();
}
