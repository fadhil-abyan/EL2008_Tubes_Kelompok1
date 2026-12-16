# EL2008_Tubes_Kelompok1

# Position Tracker Sepeda Kampus ITB (EL2008 — Kelompok 1)

Prototipe pelacak posisi sepeda berbasis **Arduino Uno R3** dan modul GPS **GY-GPSU3-NEO (u-blox NEO-7M)** dengan geofencing poligonal area Kampus Ganesha ITB, dilengkapi program komputer pendukung untuk evaluasi metrik dan visualisasi peta vektor (`.svg`).

---

## 1. Penggunaan pada Arduino Uno R3

### Wiring Perangkat Keras
| Modul GPS GY-GPSU3-NEO | Arduino Uno R3 | Keterangan |
| :--- | :--- | :--- |
| `VCC` | `5V` | Catu daya modul GPS |
| `GND` | `GND` | Ground bersama |
| `TX` | `Pin D4` | SoftwareSerial RX `9600 bps` |
| `RX` | *Tidak disambung* | Komunikasi satu arah |

### Indikator Output Fisik
- **Pin 13 (LED Built-in)**: `OFF` saat `INSIDE`, **berkedip** saat `WARNING` (`>= 3` sampel berturut-turut di luar batas), **menyala terus** saat `EMERGENCY` (`>= 5` sampel berturut-turut di luar batas).
- **Pin 8 (`EMERGENCY_TRIGGER`)**: `LOW` saat normal/warning, `HIGH` saat `EMERGENCY`.

### Langkah Upload
1. Buka file `tracker_uno/tracker_uno.ino` menggunakan **Arduino IDE**.
2. Pilih board **Arduino Uno** dan port serial yang sesuai.
3. Klik **Upload**.
4. Buka **Serial Monitor** dengan baud rate **`115200`** untuk melihat aliran log CSV 11 kolom secara *real time*.

---

## 2. Penggunaan Program Komputer (`pc_app`)

### Prasyarat
- Compiler C (`gcc`) dan `make` (Linux/WSL/MSYS2).

### Kompilasi & Perintah `make`
Jalankan perintah berikut dari direktori utama repositori:

```bash
# Kompilasi pc_app (gcc -std=c99 -Wall -Wextra -Werror -O2 -lm)
make

# Jalankan seluruh 4 skenario uji sintetis NMEA (data/tes_*.nmea -> hasil/)
make demo

# Olah & plot seluruh rekaman lapangan Arduino (data/uji_lapangan_*.csv -> hasil/)
make lapangan

# Bersihkan binary hasil kompilasi dan file output di folder hasil/
make clean
```

### Menjalankan `pc_app` Secara Manual
Program mendukung dua mode eksekusi:

1. **Mode `plot`** — Memvalidasi rekaman `.csv` dari Serial Monitor Arduino, menampilkan metrik evaluasi di terminal, dan membuat plot `.svg`:
   ```bash
   ./pc_app plot data/uji_lapangan_keluar_batas.csv hasil/hasil_lapangan_keluar.csv hasil/plot_lapangan_keluar.svg config_polygon.txt
   ```

2. **Mode `verify`** — Memproses dataset `.nmea` byte-per-byte melalui modul inti 1–4 yang sama dengan Arduino, menyimpan output `.csv`, menampilkan metrik evaluasi, dan membuat plot `.svg`:
   ```bash
   ./pc_app verify data/tes_data_rusak.nmea hasil/hasil_data_rusak.csv hasil/plot_data_rusak.svg config_polygon.txt
   ```

---

## 3. Format Output CSV & Visualisasi
Setiap baris log terdiri atas 11 kolom:
```text
seq_id,utc_time,raw_lat,raw_lon,filt_lat,filt_lon,fix_status,jump_rejected,geofence_status,warning_active,emergency_trigger
```
- `fix_status`: `VALID`, `NO_FIX`, `CORRUPT`
- `jump_rejected`: `OK`, `JUMP`
- `geofence_status`: `INSIDE`, `OUTSIDE`, `UNKNOWN`
- `warning_active`: `OFF`, `WARNING`
- `emergency_trigger`: `OFF`, `EMERGENCY`

File `.svg` di folder `hasil/` dapat dibuka langsung di browser (Chrome/Firefox/Edge) untuk melihat poligon batas ITB, titik raw GPS, lintasan terfilter, titik jump ditolak, serta penanda `WARNING` dan `EMERGENCY` dalam skala 1:1 meter.