/*
Nama : Eva Maharani
NIM : 24080960019
PROJECT-2 UAS ROBOTIKA: PROGRAM SIMULASI ROBOT LINE FOLLOWER NON PID
*/

/* 1. DEKLARASI LIBRARY */

#include <math.h>
#include <stdio.h>
#include <webots/distance_sensor.h>
#include <webots/motor.h>
#include <webots/robot.h>


/* 2. KONFIGURASI PARAMETER ROBOT */

static int langkah_waktu = 32;        /* Waktu sampling sensor (ms) */
static double kec_dasar = 3.0;         /* BASE_SPEED: kecepatan dasar robot (rad/s) */
static double selisih_koreksi = 0.6;   /* Selisih kecepatan roda saat koreksi (satu sensor sisi); kecil agar tidak berosilasi */
static double selisih_belok = 1.4;     /* Selisih kecepatan roda saat belok terkendali (sisi + tengah) */
static double kec_lurus_pelan = 2.0;  /* Kecepatan saat kiri dan kanan sama-sama melihat garis */
static double kec_putar = 2.0;        /* Kecepatan putar saat mencari garis */

static int batas_cari = 120;          /* Lama mencari garis sebelum berhenti aman (langkah) */
static int langkah_kalibrasi = 20;    /* Jumlah langkah kalibrasi saat robot diam */
static double batas_garis_awal = 650.0; /* Ambang cadangan jika kalibrasi gagal */
static double maks_ubah = 1.5;         /* Batas perubahan kecepatan per langkah */


/* 3. FUNGSI PEMBATAS KECEPATAN */

static double menuju(double sekarang, double target, double maks) {
  if (target > sekarang + maks)
    return sekarang + maks;

  if (target < sekarang - maks)
    return sekarang - maks;

  return target;
}

static double batasi(double nilai, double maks) {
  if (nilai > maks)
    return maks;

  if (nilai < -maks)
    return -maks;

  return nilai;
}


/* 4. INISIALISASI ROBOT DAN PERANGKAT */

int main(void) {
  wb_robot_init();

  /* Mengambil perangkat motor kiri dan kanan */
  WbDeviceTag kiri_motor = wb_robot_get_device("left wheel motor");
  WbDeviceTag kanan_motor = wb_robot_get_device("right wheel motor");

  /* Mengatur motor ke mode kecepatan */
  wb_motor_set_position(kiri_motor, INFINITY);
  wb_motor_set_position(kanan_motor, INFINITY);

  /* Kecepatan maksimum motor e-puck */
  double kec_maks = wb_motor_get_max_velocity(kiri_motor);

  /* Menghentikan motor saat awal program */
  wb_motor_set_velocity(kiri_motor, 0.0);
  wb_motor_set_velocity(kanan_motor, 0.0);


  /* 5. INISIALISASI SENSOR GARIS (KIRI, TENGAH, KANAN) */

  WbDeviceTag sen_kiri = wb_robot_get_device("sen_kiri");
  WbDeviceTag sen_tengah = wb_robot_get_device("sen_tengah");
  WbDeviceTag sen_kanan = wb_robot_get_device("sen_kanan");

  /* Mengaktifkan sensor dengan interval sampling */
  wb_distance_sensor_enable(sen_kiri, langkah_waktu);
  wb_distance_sensor_enable(sen_tengah, langkah_waktu);
  wb_distance_sensor_enable(sen_kanan, langkah_waktu);


  /* 6. DEKLARASI VARIABEL KONTROL ROBOT */

  /* Menyimpan kecepatan motor saat ini */
  double kec_kiri_sekarang = 0.0;
  double kec_kanan_sekarang = 0.0;

  /* Hasil kalibrasi: ambang garis dan arah nilai (garis tinggi / rendah) */
  double batas_garis = batas_garis_awal;
  int garis_tinggi = 1;

  /* Variabel untuk kalibrasi */
  int langkah = 0;
  double jumlah_garis = 0.0;
  double jumlah_lantai = 0.0;
  int jumlah_data = 0;

  /* Menyimpan sisi garis terakhir yang terdeteksi (1 = kiri, -1 = kanan) */
  int arah_terakhir = 0;

  /* Menghitung durasi garis tidak terdeteksi */
  int hitung_hilang = 0;

  /* Variabel untuk mengatur tampilan data sensor */
  int cacah = 0;


  /* 7. PROSES PEMBACAAN SENSOR DAN KONTROL ROBOT */

  while (wb_robot_step(langkah_waktu) != -1) {

    /* Membaca nilai sensor kiri, tengah, dan kanan */
    double nilai_kiri = wb_distance_sensor_get_value(sen_kiri);
    double nilai_tengah = wb_distance_sensor_get_value(sen_tengah);
    double nilai_kanan = wb_distance_sensor_get_value(sen_kanan);


    /* 8. KALIBRASI SENSOR (robot diam, sensor tengah harus tepat di atas garis) */

    if (langkah < langkah_kalibrasi) {

      /* Separuh awal dibuang agar nilai sensor sudah stabil */
      if (langkah >= langkah_kalibrasi / 2) {
        jumlah_garis += nilai_tengah;
        jumlah_lantai += (nilai_kiri + nilai_kanan) / 2.0;
        jumlah_data++;
      }

      langkah++;

      if (langkah == langkah_kalibrasi) {
        double rata_garis = jumlah_garis / jumlah_data;
        double rata_lantai = jumlah_lantai / jumlah_data;

        if (fabs(rata_garis - rata_lantai) > 30.0) {

          /* Ambang di tengah antara nilai garis dan nilai lantai */
          batas_garis = (rata_garis + rata_lantai) / 2.0;
          garis_tinggi = rata_garis > rata_lantai;

          printf("Kalibrasi: garis = %.0f, lantai = %.0f, ambang = %.0f (garis %s)\n",
                 rata_garis, rata_lantai, batas_garis, garis_tinggi ? "tinggi" : "rendah");
        } else {
          printf("PERINGATAN: kalibrasi gagal (garis = %.0f, lantai = %.0f), "
                 "memakai ambang %.0f. Letakkan robot tepat di atas garis.\n",
                 rata_garis, rata_lantai, batas_garis_awal);
        }
      }

      continue;
    }


    /* 9. MENENTUKAN APAKAH MASING-MASING SENSOR MENDETEKSI GARIS */

    int kiri_di_garis = garis_tinggi ? (nilai_kiri > batas_garis) : (nilai_kiri < batas_garis);
    int tengah_di_garis = garis_tinggi ? (nilai_tengah > batas_garis) : (nilai_tengah < batas_garis);
    int kanan_di_garis = garis_tinggi ? (nilai_kanan > batas_garis) : (nilai_kanan < batas_garis);

    /* Kecepatan awal kedua roda */
    double kec_kiri = kec_dasar;
    double kec_kanan = kec_dasar;


    /* 10. LOGIKA PERGERAKAN BERDASARKAN SENSOR (sesuai tabel soal) */

    /* Kondisi 1: Hanya sensor tengah mendeteksi garis -> bergerak lurus */
    if (tengah_di_garis && !kiri_di_garis && !kanan_di_garis) {

      hitung_hilang = 0;
    }


    /* Kondisi 2: Hanya sensor kiri mendeteksi garis -> koreksi arah ke kiri */
    else if (kiri_di_garis && !tengah_di_garis && !kanan_di_garis) {

      hitung_hilang = 0;
      arah_terakhir = 1;

      kec_kiri = kec_dasar - selisih_koreksi;
      kec_kanan = kec_dasar + selisih_koreksi;
    }


    /* Kondisi 3: Hanya sensor kanan mendeteksi garis -> koreksi arah ke kanan */
    else if (kanan_di_garis && !tengah_di_garis && !kiri_di_garis) {

      hitung_hilang = 0;
      arah_terakhir = -1;

      kec_kiri = kec_dasar + selisih_koreksi;
      kec_kanan = kec_dasar - selisih_koreksi;
    }


    /* Kondisi 4: Sensor kiri dan tengah mendeteksi garis -> belok kiri terkendali */
    else if (kiri_di_garis && tengah_di_garis && !kanan_di_garis) {

      hitung_hilang = 0;
      arah_terakhir = 1;

      kec_kiri = kec_dasar - selisih_belok;
      kec_kanan = kec_dasar + selisih_belok;
    }


    /* Kondisi 5: Sensor kanan dan tengah mendeteksi garis -> belok kanan terkendali */
    else if (kanan_di_garis && tengah_di_garis && !kiri_di_garis) {

      hitung_hilang = 0;
      arah_terakhir = -1;

      kec_kiri = kec_dasar + selisih_belok;
      kec_kanan = kec_dasar - selisih_belok;
    }


    /* Kondisi 6: Sensor kiri dan kanan mendeteksi garis (persimpangan / garis lebar) -> lurus pelan */
    else if (kiri_di_garis && kanan_di_garis) {

      hitung_hilang = 0;

      kec_kiri = kec_lurus_pelan;
      kec_kanan = kec_lurus_pelan;
    }


    /* Kondisi 7: Semua sensor tidak mendeteksi garis */
    else {

      hitung_hilang++;

      /* Pencarian garis terlalu lama -> berhenti dengan aman */
      if (hitung_hilang > batas_cari) {

        kec_kiri = 0.0;
        kec_kanan = 0.0;
      }

      /* Garis terakhir terdeteksi di sisi kanan -> putar kanan */
      else if (arah_terakhir == -1) {

        kec_kiri = kec_putar;
        kec_kanan = -kec_putar;
      }

      /* Garis terakhir di sisi kiri (atau belum pernah terlihat) -> putar kiri */
      else {

        kec_kiri = -kec_putar;
        kec_kanan = kec_putar;
      }
    }


    /* 11. PEMBATASAN DAN PENGHALUSAN KECEPATAN MOTOR */

    kec_kiri = batasi(kec_kiri, kec_maks);
    kec_kanan = batasi(kec_kanan, kec_maks);

    kec_kiri_sekarang = menuju(
      kec_kiri_sekarang, kec_kiri, maks_ubah
    );

    kec_kanan_sekarang = menuju(
      kec_kanan_sekarang, kec_kanan, maks_ubah
    );


    /* 12. PENGIRIMAN PERINTAH KE MOTOR */

    wb_motor_set_velocity(kiri_motor, kec_kiri_sekarang);
    wb_motor_set_velocity(kanan_motor, kec_kanan_sekarang);


    /* 13. MONITORING NILAI SENSOR DAN KECEPATAN MOTOR */

    if (++cacah % 4 == 0)
      printf("kiri: %.0f tengah: %.0f kanan: %.0f | LCR: %d%d%d | roda kiri: %.1f kanan: %.1f\n",
             nilai_kiri, nilai_tengah, nilai_kanan,
             kiri_di_garis, tengah_di_garis, kanan_di_garis,
             kec_kiri_sekarang, kec_kanan_sekarang);
  }


  /* 14. TERMINASI PROGRAM */

  wb_robot_cleanup();

  return 0;
}