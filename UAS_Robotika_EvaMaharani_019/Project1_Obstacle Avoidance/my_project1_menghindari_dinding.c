/*
 * Nama : Eva Maharani
 * NIM  : 24080960019
 * PROJECT-1: OBSTACLE AVOIDANCE
 */

#include <math.h>
#include <stdio.h>
#include <webots/distance_sensor.h>
#include <webots/motor.h>
#include <webots/robot.h>

/* 1. Konfigurasi Parameter Robot */

static int langkah_waktu = 32;       /* Waktu sampling sensor (ms) */
static double kec_maks = 6.28;       /* Batas kecepatan motor e-puck (rad/s) */
static double kec_dasar = 5.0;       /* Kecepatan maju robot (rad/s) */
static double kec_pelan = 2.0;       /* Kecepatan terendah saat mendekati rintangan */
static double kec_putar = 3.5;       /* Kecepatan putar robot (rad/s) */
static double kec_mundur = 3.0;      /* Kecepatan mundur robot (rad/s) */

static double selisih_pelan = 40.0;  /* Mulai memperlambat robot */
static double selisih_belok = 100.0; /* Mulai menghindar (berbelok) */
static double selisih_dekat = 250.0; /* Terlalu dekat -> berhenti sementara */
static double selisih_seimbang = 10.0; /* Selisih kiri-kanan yang dianggap sama */

static int langkah_dasar = 5;        /* Langkah untuk mengukur nilai dasar sensor */
static double dasar_maks = 150.0;    /* Nilai dasar di atas ini dianggap tidak wajar */
static double nilai_maks_sensor = 4095.0; /* Batas atas nilai sensor yang valid */

static int langkah_henti = 8;        /* Lama berhenti sementara (8 x 32 ms) */
static int langkah_mundur = 10;      /* Lama mundur */
static int langkah_lepas = 6;        /* Putaran tambahan setelah depan kosong */
static int langkah_maks_belok = 70;  /* Batas lama berputar sebelum mencoba cara lain */
static int jendela_macet = 40;       /* Menghindar lagi dalam waktu ini dianggap berulang */
static int batas_macet = 3;          /* Jumlah penghindaran berulang sebelum mode keluar */


/* 2. Fungsi Bantu */

static double terbesar(double a, double b) {
  return a > b ? a : b;
}

static double terkecil(double a, double b) {
  return a < b ? a : b;
}

static double batasi(double x, double bawah, double atas) {
  return terkecil(atas, terbesar(bawah, x));
}

/* Nilai sensor valid jika bukan NaN/tak hingga dan berada pada rentang wajar */
static int sensor_valid(double v) {
  return isfinite(v) && v >= 0.0 && v <= nilai_maks_sensor;
}

/* Arah belok: 1 = putar kanan, -1 = putar kiri. */

static int pilih_arah(double skor_kiri, double skor_kanan, int arah_terakhir) {
  if (skor_kiri > skor_kanan + selisih_seimbang)
    return 1;
  if (skor_kanan > skor_kiri + selisih_seimbang)
    return -1;
  return -arah_terakhir;
}

typedef enum { MAJU, BERHENTI, MUNDUR, BELOK } Status;


/* 3. Program Utama */

int main(void) {
  wb_robot_init();

  /* Mengambil perangkat motor kiri dan kanan */
  WbDeviceTag kiri_motor = wb_robot_get_device("left wheel motor");
  WbDeviceTag kanan_motor = wb_robot_get_device("right wheel motor");

  /* Mengatur motor ke mode kecepatan */
  wb_motor_set_position(kiri_motor, INFINITY);
  wb_motor_set_position(kanan_motor, INFINITY);

  /* Menghentikan motor saat awal program */
  wb_motor_set_velocity(kiri_motor, 0.0);
  wb_motor_set_velocity(kanan_motor, 0.0);


  /* 4. Inisialisasi Sensor Jarak */

  WbDeviceTag ps[8];

  for (int i = 0; i < 8; i++) {
    char nama[4];


    sprintf(nama, "ps%d", i);

    ps[i] = wb_robot_get_device(nama);

    /* Mengaktifkan sensor dengan interval sampling */
    wb_distance_sensor_enable(ps[i], langkah_waktu);
  }


  /* 5. Deklarasi Variabel Sensor dan Kontrol */

  double dasar[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  int jumlah_dasar = 0;   /* Menghitung proses pengambilan nilai dasar */

  Status status = MAJU;
  int timer = 0;          /* Sisa langkah berhenti / mundur */
  int sisa_belok = 0;     /* Sisa langkah putar tambahan setelah depan kosong */
  int lama_belok = 0;     /* Lama robot sudah berputar */
  int lepas_target = langkah_lepas;
  int arah_belok = 1;     /* 1 = putar kanan, -1 = putar kiri */
  int arah_terakhir = -1; /* Arah belokan sebelumnya */
  int paksa_arah = 0;     /* Arah belok paksa saat mode keluar dari macet */
  int sejak_hindar = 100000; /* Langkah sejak penghindaran terakhir */
  int ulangan = 0;        /* Jumlah penghindaran berulang */
  int cacah = 0;


  /* 6. Proses Pembacaan Sensor */

  while (wb_robot_step(langkah_waktu) != -1) {

    double nilai[8];
    int valid = 1;

    /* Membaca nilai sensor ps0 hingga ps7 */
    for (int i = 0; i < 8; i++) {
      nilai[i] = wb_distance_sensor_get_value(ps[i]);
      if (!sensor_valid(nilai[i]))
        valid = 0;
    }


    /* 7. Kalibrasi: Pengukuran Nilai Dasar Sensor (robot diam di awal) */

    if (jumlah_dasar < langkah_dasar) {

      /* Hanya nilai valid yang dipakai (sensor bisa NaN pada langkah pertama) */
      if (valid) {
        for (int i = 0; i < 8; i++)
          dasar[i] = terbesar(dasar[i], nilai[i]);
        jumlah_dasar++;

        /* Nilai dasar tidak wajar (robot mulai terlalu dekat benda) dibatasi */
        if (jumlah_dasar == langkah_dasar)
          for (int i = 0; i < 8; i++)
            dasar[i] = terkecil(dasar[i], dasar_maks);
      }
      continue;
    }


    /* 8. Penanganan Sensor Tidak Valid: berhenti dengan aman */

    if (!valid) {
      wb_motor_set_velocity(kiri_motor, 0.0);
      wb_motor_set_velocity(kanan_motor, 0.0);
      if (++cacah % 4 == 0)
        printf("Sensor tidak valid, robot berhenti\n");
      continue;
    }


    /* 9. Selisih Terhadap Nilai Dasar (nilai besar = rintangan dekat) */

    double d[8];
    for (int i = 0; i < 8; i++)
      d[i] = terbesar(0.0, nilai[i] - dasar[i]);

    double depan = terbesar(d[0], d[7]);   /* sensor depan */
    double depan_kanan = d[1];             /* sensor depan-kanan */
    double depan_kiri = d[6];              /* sensor depan-kiri */
    double terdekat = terbesar(depan, terbesar(depan_kanan, depan_kiri));

    /* Seberapa terhalang sisi kiri dan kanan (sensor samping bobotnya setengah) */
    double skor_kiri = d[7] + d[6] + 0.5 * d[5];
    double skor_kanan = d[0] + d[1] + 0.5 * d[2];

    double kec_kiri = 0.0;
    double kec_kanan = 0.0;

    if (sejak_hindar < 100000)
      sejak_hindar++;


    /* 10. Penentuan Perilaku Robot */

    switch (status) {

      case MAJU:
        if (terdekat > selisih_belok) {
          /* Rintangan di depan: hitung apakah penghindaran terjadi berulang */
          if (sejak_hindar < jendela_macet)
            ulangan++;
          else
            ulangan = 0;
          sejak_hindar = 0;

          if (terdekat > selisih_dekat || ulangan >= batas_macet) {
            /* Terlalu dekat atau berulang -> berhenti sementara */
            status = BERHENTI;
            timer = langkah_henti;
          } else {
            /* Menghindar: belok menjauhi sisi yang lebih terhalang */
            arah_belok = pilih_arah(skor_kiri, skor_kanan, arah_terakhir);
            arah_terakhir = arah_belok;
            lepas_target = langkah_lepas;
            sisa_belok = lepas_target;
            lama_belok = 0;
            status = BELOK;
            kec_kiri = kec_putar * arah_belok;
            kec_kanan = -kec_putar * arah_belok;
          }
        } else if (terdekat > selisih_pelan) {
          /* Rintangan mulai dekat: kurangi kecepatan bertahap dan
           * sedikit menjauhi sisi yang lebih terhalang */
          double rasio = (terdekat - selisih_pelan) / (selisih_belok - selisih_pelan);
          double kec = kec_dasar - rasio * (kec_dasar - kec_pelan);
          double bias = batasi((skor_kiri - skor_kanan) * 0.02, -1.0, 1.0);
          kec_kiri = kec + bias;
          kec_kanan = kec - bias;
        } else {
          /* Tidak ada rintangan: maju */
          kec_kiri = kec_dasar;
          kec_kanan = kec_dasar;
        }
        break;

      case BERHENTI:
        if (--timer <= 0) {
          if (terdekat > selisih_dekat || ulangan >= batas_macet) {
          
            status = MUNDUR;
            timer = langkah_mundur;
            paksa_arah = 0;
            lepas_target = langkah_lepas;
            if (ulangan >= batas_macet) {
            
              timer = langkah_mundur * 2;
              paksa_arah = -arah_terakhir;
              lepas_target = langkah_lepas * 3;
              ulangan = 0;
            }
          } else {
            arah_belok = pilih_arah(skor_kiri, skor_kanan, arah_terakhir);
            arah_terakhir = arah_belok;
            lepas_target = langkah_lepas;
            sisa_belok = lepas_target;
            lama_belok = 0;
            status = BELOK;
            kec_kiri = kec_putar * arah_belok;
            kec_kanan = -kec_putar * arah_belok;
          }
        }
        break;

      case MUNDUR:
        kec_kiri = -kec_mundur;
        kec_kanan = -kec_mundur;

        if (terbesar(d[3], d[4]) > selisih_belok)
          timer = 0;

        if (--timer <= 0) {
          arah_belok = paksa_arah != 0
                         ? paksa_arah
                         : pilih_arah(skor_kiri, skor_kanan, arah_terakhir);
          paksa_arah = 0;
          arah_terakhir = arah_belok;
          sisa_belok = lepas_target;
          lama_belok = 0;
          status = BELOK;
        }
        break;

      case BELOK:
      
        kec_kiri = kec_putar * arah_belok;
        kec_kanan = -kec_putar * arah_belok;
        lama_belok++;


        if (terdekat < selisih_pelan)
          sisa_belok--;

        if (sisa_belok <= 0) {
        
          status = MAJU;
        } else if (lama_belok > langkah_maks_belok) {
        
          status = MUNDUR;
          timer = langkah_mundur;
          paksa_arah = -arah_belok;
          lepas_target = langkah_lepas;
        }
        break;
    }


    /* 11. Pengiriman Perintah ke Motor */

    kec_kiri = batasi(kec_kiri, -kec_maks, kec_maks);
    kec_kanan = batasi(kec_kanan, -kec_maks, kec_maks);

    wb_motor_set_velocity(kiri_motor, kec_kiri);
    wb_motor_set_velocity(kanan_motor, kec_kanan);


    /* 12. Monitoring Nilai Sensor dan Kecepatan Motor (tiap 4 langkah) */

    if (++cacah % 4 == 0)
      printf("depan: %.0f kiri: %.0f kanan: %.0f | roda kiri: %.1f kanan: %.1f\n",
             depan, depan_kiri, depan_kanan, kec_kiri, kec_kanan);
  }


  /* 13. Terminasi Program */

  wb_robot_cleanup();

  return 0;
}