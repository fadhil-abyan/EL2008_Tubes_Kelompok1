CC      := gcc
CFLAGS  := -std=c99 -Wall -Wextra -Werror -O2
LDFLAGS := -lm

CORE_123_SRCS := gps_parser.c gps_filter.c GeofenceAllert.c

DATA_DIR := data
OUT_DIR  := hasil

.PHONY: all clean demo lapangan

all: pc_app

pc_app: pc_app.c svg_plot.c telemetry.c $(CORE_123_SRCS) tracker_types.h
	$(CC) $(CFLAGS) -o $@ pc_app.c svg_plot.c telemetry.c $(CORE_123_SRCS) $(LDFLAGS)

demo: all
	@mkdir -p $(OUT_DIR)
	./pc_app verify $(DATA_DIR)/tes_stasioner.nmea       $(OUT_DIR)/hasil_stasioner.csv       $(OUT_DIR)/plot_stasioner.svg       config_polygon.txt
	./pc_app verify $(DATA_DIR)/tes_dekat_batas.nmea     $(OUT_DIR)/hasil_dekat_batas.csv     $(OUT_DIR)/plot_dekat_batas.svg     config_polygon.txt
	./pc_app verify $(DATA_DIR)/tes_melintasi_batas.nmea $(OUT_DIR)/hasil_melintasi_batas.csv $(OUT_DIR)/plot_melintasi_batas.svg config_polygon.txt
	./pc_app verify $(DATA_DIR)/tes_data_rusak.nmea      $(OUT_DIR)/hasil_data_rusak.csv      $(OUT_DIR)/plot_data_rusak.svg      config_polygon.txt

lapangan: all
	@mkdir -p $(OUT_DIR)
	./pc_app plot $(DATA_DIR)/uji_lapangan_stasioner.csv    $(OUT_DIR)/hasil_lapangan_stasioner.csv $(OUT_DIR)/plot_lapangan_stasioner.svg config_polygon.txt
	./pc_app plot $(DATA_DIR)/uji_lapangan_keluar_batas.csv $(OUT_DIR)/hasil_lapangan_keluar.csv    $(OUT_DIR)/plot_lapangan_keluar.svg    config_polygon.txt

clean:
	rm -f pc_app *.o $(OUT_DIR)/*.csv $(OUT_DIR)/*.svg
