/*
Nama : Eva Maharani
NIM : 24080960019
PROJECT-3 UAS ROBOTIKA: PROGRAM SIMULASI ROBOT LINE FOLLOWER WITH PID

Skenario A : bergerak lurus
Skenario B : mengikuti belokan kiri
Skenario C : mengikuti belokan kanan
Skenario D : melewati persimpangan (perintah: lurus)
Skenario E : kehilangan garis dan recovery (termasuk garis putus-putus)
Skenario F : mundur menuju titik aman

Persamaan PID : u = Kp.e + Ki.integral(e dt) + Kd.de/dt
*/

/* 1. DEKLARASI LIBRARY */

#include <math.h>                       /* fabs, INFINITY */
#include <stdio.h>                      /* printf untuk output console */
#include <webots/distance_sensor.h>     /* sensor garis (inframerah) */
#include <webots/motor.h>               /* motor roda kiri dan kanan */
#include <webots/position_sensor.h>     /* encoder roda untuk jarak tempuh */
#include <webots/robot.h>               /* fungsi dasar robot dan waktu */

/* 2. KONFIGURASI PARAMETER ROBOT */

#define N_SENSOR 5                      /* jumlah sensor garis */

static int langkah_waktu = 32;          /* waktu sampling simulasi (ms) */

static double radius_roda = 0.0205;     /* jari-jari roda e-puck (m) */

static double kec_dasar = 3.0;          /* kecepatan dasar roda (rad/s) */
static double kec_min = 2.0;            /* kecepatan terendah saat berbelok */
static double kec_mundur = 2.0;         /* kecepatan mundur (rad/s) */
static double kec_putar = 1.2;          /* kecepatan putar saat mencari garis */
static double maks_ubah = 0.5;          /* batas perubahan kecepatan per langkah */

static double kp = 1.3;                 /* konstanta proportional */
static double ki = 0.1;                 /* konstanta integral */
static double kd = 0.5;                 /* konstanta derivative */

static double celah_maks = 0.09;        /* panjang celah garis putus yang masih ditoleransi (m) */
static double jarak_min_finish = 8.5;   /* jarak minimal sebelum finish dianggap sah (m) */

static double nilai_garis = 485.0;      /* nilai sensor di atas garis hitam */
static double nilai_lantai = 830.0;     /* nilai sensor di atas lantai putih */

static double bobot[N_SENSOR] = {-2.0, -1.0, 0.0, 1.0, 2.0};   /* bobot posisi: kiri negatif, kanan positif */

/* 3. FUNGSI PEMBATAS NILAI */

static double batasi(double nilai, double batas_bawah, double batas_atas) {
  if (nilai > batas_atas)               /* nilai melebihi batas atas */
    return batas_atas;                  /* dipotong ke batas atas */

  if (nilai < batas_bawah)              /* nilai kurang dari batas bawah */
    return batas_bawah;                 /* dinaikkan ke batas bawah */

  return nilai;                         /* nilai sudah dalam batas */
}

/* 4. FUNGSI DETEKSI GARIS */

/* Mencari kelompok sensor aktif yang paling dekat dengan posisi garis terakhir,
   sehingga tanda hitam di samping lintasan tidak mengganggu. */
static int cari_garis(int aktif[N_SENSOR], double terakhir, double *posisi) {
  int ditemukan = 0;                    /* 1 jika ada kelompok sensor aktif */
  double selisih_terbaik = 1000.0;      /* selisih terkecil terhadap posisi terakhir */

  int awal = 0;                         /* indeks awal kelompok */

  while (awal < N_SENSOR) {             /* periksa semua sensor dari kiri ke kanan */

    if (!aktif[awal]) {                 /* sensor tidak melihat garis */
      awal++;                           /* lanjut ke sensor berikutnya */
      continue;
    }

    int akhir = awal;                   /* indeks akhir kelompok */

    while (akhir + 1 < N_SENSOR && aktif[akhir + 1])
      akhir++;                          /* perluas kelompok sampai sensor aktif terakhir */

    double jumlah_bobot = 0.0;          /* total bobot kelompok */
    double jumlah_sensor = 0.0;         /* banyak sensor dalam kelompok */

    for (int i = awal; i <= akhir; i++) {
      jumlah_bobot += bobot[i];         /* tambahkan bobot sensor */
      jumlah_sensor += 1.0;             /* hitung jumlah sensor */
    }

    double kandidat = jumlah_bobot / jumlah_sensor;   /* posisi garis = rata-rata bobot */
    double selisih = fabs(kandidat - terakhir);       /* jarak ke posisi terakhir */

    if (!ditemukan || selisih < selisih_terbaik) {    /* pilih kelompok terdekat */
      *posisi = kandidat;               /* simpan posisi garis */
      selisih_terbaik = selisih;
      ditemukan = 1;
    }

    awal = akhir + 1;                   /* lanjut setelah kelompok ini */
  }

  return ditemukan;                     /* 1 = garis terlihat, 0 = tidak */
}

/* 5. INISIALISASI ROBOT DAN MOTOR */

int main(void) {

  wb_robot_init();                      /* mulai komunikasi dengan Webots */

  WbDeviceTag kiri_motor = wb_robot_get_device("left wheel motor");     /* motor roda kiri */
  WbDeviceTag kanan_motor = wb_robot_get_device("right wheel motor");   /* motor roda kanan */

  wb_motor_set_position(kiri_motor, INFINITY);    /* mode kecepatan (bukan posisi) */
  wb_motor_set_position(kanan_motor, INFINITY);

  wb_motor_set_velocity(kiri_motor, 0.0);         /* motor diam saat awal */
  wb_motor_set_velocity(kanan_motor, 0.0);

  double kec_maks_motor = wb_motor_get_max_velocity(kiri_motor);   /* batas kecepatan motor */

  /* 6. INISIALISASI SENSOR GARIS */

  WbDeviceTag sensor[N_SENSOR];                   /* lima sensor garis */

  sensor[0] = wb_robot_get_device("sen_kiri_luar");
  sensor[1] = wb_robot_get_device("sen_kiri");
  sensor[2] = wb_robot_get_device("sen_tengah");
  sensor[3] = wb_robot_get_device("sen_kanan");
  sensor[4] = wb_robot_get_device("sen_kanan_luar");

  for (int i = 0; i < N_SENSOR; i++)
    wb_distance_sensor_enable(sensor[i], langkah_waktu);   /* aktifkan sensor */

  /* 7. INISIALISASI ENCODER RODA */

  WbDeviceTag encoder_kiri = wb_robot_get_device("left wheel sensor");    /* encoder kiri */
  WbDeviceTag encoder_kanan = wb_robot_get_device("right wheel sensor");  /* encoder kanan */

  wb_position_sensor_enable(encoder_kiri, langkah_waktu);
  wb_position_sensor_enable(encoder_kanan, langkah_waktu);

  /* 8. DEKLARASI VARIABEL KONTROL ROBOT */

  enum {
    MODE_IKUTI,                         /* mengikuti garis dengan PID */
    MODE_CELAH,                         /* garis hilang, tetap maju */
    MODE_MUNDUR,                        /* mundur ke titik terakhir garis terlihat */
    MODE_CARI,                          /* berputar mencari garis */
    MODE_SELESAI                        /* robot berhenti */
  };

  const char *nama_mode[] = {"IKUTI", "CELAH", "MUNDUR", "CARI", "SELESAI"};   /* nama mode untuk console */

  int mode = MODE_IKUTI;                /* mode saat ini */
  int mode_lalu = MODE_IKUTI;           /* mode pada langkah sebelumnya */

  double posisi = 0.0;                  /* error posisi garis e(t) */
  double galat_lalu = 0.0;              /* error sebelumnya (untuk suku D) */
  double integral = 0.0;                /* akumulasi error (untuk suku I) */

  double suku_p = 0.0;                  /* nilai suku P = Kp.e */
  double suku_i = 0.0;                  /* nilai suku I = Ki.integral */
  double suku_d = 0.0;                  /* nilai suku D = Kd.de/dt */
  double koreksi_pid = 0.0;             /* hasil akhir PID u(t) */

  double kec_kiri_sekarang = 0.0;       /* kecepatan motor kiri yang dikirim */
  double kec_kanan_sekarang = 0.0;      /* kecepatan motor kanan yang dikirim */

  double jarak = 0.0;                   /* jarak manuver (celah dan mundur) */
  double jarak_terlihat = 0.0;          /* panjang celah yang sudah dilewati */
  double total_terlihat = 0.0;          /* total jarak tempuh di atas garis */

  double encoder_kiri_lalu = 0.0;       /* pembacaan encoder sebelumnya */
  double encoder_kanan_lalu = 0.0;

  int encoder_siap = 0;                 /* 1 setelah encoder dibaca sekali */
  int hitung_cari = 0;                  /* lama mencari garis (langkah) */

  int finish = 0;                       /* 1 jika berhenti karena finish saat mundur */
  int cacah = 0;                        /* penghitung langkah untuk jeda cetak */

  int jumlah_simpang = 0;               /* jumlah persimpangan yang dilewati */
  int di_simpang = 0;                   /* 1 selama robot berada di persimpangan */

  double galat_maks = 0.0;              /* error terbesar (nilai mutlak) */
  double galat_jumlah = 0.0;            /* jumlah |error| untuk rata-rata */
  long galat_cacah = 0;                 /* banyak sampel error */
  int tanda_lalu = 0;                   /* tanda error terakhir yang tidak nol */
  int ganti_tanda = 0;                  /* jumlah perubahan tanda error (ukuran osilasi) */

  double dt = langkah_waktu / 1000.0;   /* langkah waktu dalam detik */

  /* Judul dan parameter PID untuk laporan */
  printf("=== LINE FOLLOWER PID - Eva Maharani (24080960019) ===\n");
  printf("Parameter PID: Kp = %.2f | Ki = %.2f | Kd = %.2f\n", kp, ki, kd);
  printf("Keterangan: e = error posisi garis, P = Kp.e, I = Ki.integral, "
         "D = Kd.de/dt, u = koreksi PID\n");

  /* 9. PROSES PEMBACAAN SENSOR DAN ENCODER */

  while (wb_robot_step(langkah_waktu) != -1) {

    double mentah[N_SENSOR];            /* nilai asli sensor */
    double normal[N_SENSOR];            /* nilai sensor 0 (putih) sampai 1 (hitam) */
    int aktif[N_SENSOR];                /* 1 jika sensor melihat garis */

    int jumlah_aktif = 0;               /* banyak sensor yang melihat garis */

    suku_p = 0.0;                       /* reset suku PID tiap langkah */
    suku_i = 0.0;
    suku_d = 0.0;
    koreksi_pid = 0.0;

    for (int i = 0; i < N_SENSOR; i++)
      mentah[i] = wb_distance_sensor_get_value(sensor[i]);   /* baca sensor */

    double nilai_encoder_kiri =
      wb_position_sensor_get_value(encoder_kiri);            /* sudut roda kiri (rad) */

    double nilai_encoder_kanan =
      wb_position_sensor_get_value(encoder_kanan);           /* sudut roda kanan (rad) */

    double delta_kiri = 0.0;            /* jarak roda kiri pada langkah ini (m) */
    double delta_kanan = 0.0;           /* jarak roda kanan pada langkah ini (m) */

    if (encoder_siap) {
      delta_kiri =
        (nilai_encoder_kiri - encoder_kiri_lalu) * radius_roda;      /* sudut x jari-jari */

      delta_kanan =
        (nilai_encoder_kanan - encoder_kanan_lalu) * radius_roda;
    }

    encoder_kiri_lalu = nilai_encoder_kiri;     /* simpan untuk langkah berikutnya */
    encoder_kanan_lalu = nilai_encoder_kanan;
    encoder_siap = 1;

    double delta_jarak = (delta_kiri + delta_kanan) / 2.0;   /* jarak robot (rata-rata dua roda) */

    /* 10. NORMALISASI NILAI SENSOR DAN PENENTUAN POSISI GARIS */

    for (int i = 0; i < N_SENSOR; i++) {

      normal[i] = (mentah[i] - nilai_lantai) /
                  (nilai_garis - nilai_lantai);     /* putih = 0, hitam = 1 */

      normal[i] = batasi(normal[i], 0.0, 1.0);      /* jaga dalam rentang 0 sampai 1 */

      aktif[i] = normal[i] > 0.5;                   /* ambang deteksi garis */

      if (aktif[i])
        jumlah_aktif++;                             /* hitung sensor aktif */
    }

    double posisi_baru = posisi;                    /* posisi garis pada langkah ini */

    int garis_terlihat =
      cari_garis(aktif, posisi, &posisi_baru);      /* hitung posisi dari sensor aktif */

    /* 11. PROSES KENDALI PID DAN LOGIKA PERGERAKAN */

    double kec_kiri = kec_dasar;                    /* kecepatan target kiri */
    double kec_kanan = kec_dasar;                   /* kecepatan target kanan */

    /* Mengikuti garis menggunakan kendali PID */

    if (mode == MODE_IKUTI) {

      if (total_terlihat > jarak_min_finish &&
          jumlah_aktif == N_SENSOR) {               /* finish: jauh dan semua sensor hitam */

        mode = MODE_SELESAI;

      } else if (garis_terlihat) {

        posisi = posisi_baru;                       /* error = posisi garis terhadap tengah */

        integral += posisi * dt;                    /* suku I: akumulasi error */
        integral = batasi(integral, -3.0, 3.0);     /* anti-windup */

        double turunan = (posisi - galat_lalu) / dt;   /* suku D: laju perubahan error */

        suku_p = kp * posisi;                       /* P = Kp x e */
        suku_i = ki * integral;                     /* I = Ki x integral */
        suku_d = kd * turunan;                      /* D = Kd x de/dt */

        double koreksi = suku_p + suku_i + suku_d;  /* u = P + I + D */

        koreksi = batasi(koreksi, -3.0, 3.0);       /* batasi koreksi */
        koreksi_pid = koreksi;                      /* simpan untuk console */

        double kecepatan =
          kec_dasar - 0.5 * fabs(posisi);           /* melambat saat error besar */

        kecepatan =
          batasi(kecepatan, kec_min, kec_dasar);

        kec_kiri = kecepatan + koreksi;             /* garis di kanan: kiri lebih cepat */
        kec_kanan = kecepatan - koreksi;            /* sehingga robot berbelok ke kanan */

        galat_lalu = posisi;                        /* simpan error untuk suku D */

        if (delta_jarak > 0.0)
          total_terlihat += delta_jarak;            /* tambah jarak tempuh */

        /* Statistik error untuk analisis tuning */
        if (fabs(posisi) > galat_maks)
          galat_maks = fabs(posisi);                /* error terbesar */
        galat_jumlah += fabs(posisi);
        galat_cacah++;

        int tanda = (posisi > 0.0) - (posisi < 0.0);   /* +1, 0, atau -1 */
        if (tanda != 0) {
          if (tanda_lalu != 0 && tanda != tanda_lalu)
            ganti_tanda++;                          /* error berganti sisi = osilasi */
          tanda_lalu = tanda;
        }

      } else {

        mode = MODE_CELAH;                          /* garis tidak terlihat */
        jarak = 0.0;
        integral = 0.0;                             /* reset integral */
      }
    }

    /* Melewati garis putus-putus dan mendeteksi kehilangan garis */

    if (mode == MODE_CELAH) {

      jarak += delta_jarak;                         /* hitung jarak celah */

      kec_kiri = kec_dasar;                         /* tetap lurus, tidak berputar */
      kec_kanan = kec_dasar;

      if (aktif[1] || aktif[2] || aktif[3]) {       /* garis ditemukan kembali */

        mode = MODE_IKUTI;
        jarak = 0.0;

      } else if (jarak > celah_maks) {              /* celah lebih panjang dari 9 cm */

        jarak_terlihat = jarak;                     /* ingat jarak untuk mundur */
        finish = 0;

        mode = MODE_MUNDUR;
        jarak = jarak_terlihat;
      }
    }

    /* Mundur menuju titik aman */

    if (mode == MODE_MUNDUR) {

      jarak += delta_jarak;                         /* jarak berkurang saat mundur */

      kec_kiri = -kec_mundur;                       /* kedua roda berputar mundur */
      kec_kanan = -kec_mundur;

      if (jarak <= 0.0) {                           /* sudah kembali ke titik awal celah */

        jarak = 0.0;

        kec_kiri = 0.0;
        kec_kanan = 0.0;

        if (finish) {

          mode = MODE_SELESAI;                      /* berhenti di finish */

        } else {

          mode = MODE_CARI;                         /* lanjut mencari garis */
          hitung_cari = 0;
        }
      }
    }

    /* Mencari garis kembali setelah mundur */

    if (mode == MODE_CARI) {

      hitung_cari++;                                /* hitung lama pencarian */

      if (aktif[2]) {                               /* sensor tengah menemukan garis */

        mode = MODE_IKUTI;

        posisi = 0.0;                               /* reset PID */
        galat_lalu = 0.0;
        integral = 0.0;

      } else if (hitung_cari > 120) {               /* pencarian terlalu lama */

        mode = MODE_SELESAI;

      } else if (hitung_cari <= 60) {               /* 60 langkah pertama: putar kiri */

        kec_kiri = -kec_putar;
        kec_kanan = kec_putar;

      } else {                                      /* 60 langkah berikutnya: putar kanan */

        kec_kiri = kec_putar;
        kec_kanan = -kec_putar;
      }
    }

    /* Kondisi robot telah selesai */

    if (mode == MODE_SELESAI) {
      kec_kiri = 0.0;                               /* robot berhenti */
      kec_kanan = 0.0;
    }

    /* 12. PEMBATASAN DAN PENGHALUSAN KECEPATAN MOTOR */

    kec_kiri =
      batasi(kec_kiri, -kec_maks_motor, kec_maks_motor);    /* batas motor kiri */

    kec_kanan =
      batasi(kec_kanan, -kec_maks_motor, kec_maks_motor);   /* batas motor kanan */

    kec_kiri_sekarang = batasi(
      kec_kiri,
      kec_kiri_sekarang - maks_ubah,                /* perubahan kecepatan dibatasi */
      kec_kiri_sekarang + maks_ubah                 /* agar gerak halus */
    );

    kec_kanan_sekarang = batasi(
      kec_kanan,
      kec_kanan_sekarang - maks_ubah,
      kec_kanan_sekarang + maks_ubah
    );

    wb_motor_set_velocity(kiri_motor, kec_kiri_sekarang);    /* kirim ke motor kiri */
    wb_motor_set_velocity(kanan_motor, kec_kanan_sekarang);  /* kirim ke motor kanan */

    /* 13. MONITORING: KEJADIAN PENTING (PERUBAHAN MODE, PERSIMPANGAN) */

    double waktu = wb_robot_get_time();             /* waktu simulasi (detik) */

    /* Skenario D: persimpangan terdeteksi saat minimal 4 sensor melihat garis */
    if (mode == MODE_IKUTI && jumlah_aktif >= 4) {
      if (!di_simpang) {
        di_simpang = 1;
        jumlah_simpang++;
        printf("[%6.1f s | %5.2f m] Skenario D | Persimpangan ke-%d: LURUS\n",
               waktu, total_terlihat, jumlah_simpang);
      }
    } else {
      di_simpang = 0;                               /* keluar dari persimpangan */
    }

    /* Perubahan mode (Skenario E, F, dan finish) */
    if (mode != mode_lalu) {

      if (mode == MODE_CELAH)
        printf("[%6.1f s | %5.2f m] Skenario E | Garis hilang, tetap maju (maks %.0f cm)\n",
               waktu, total_terlihat, celah_maks * 100.0);

      else if (mode == MODE_MUNDUR)
        printf("[%6.1f s | %5.2f m] Skenario F | Garis tidak ditemukan, mundur ke titik aman\n",
               waktu, total_terlihat);

      else if (mode == MODE_CARI)
        printf("[%6.1f s | %5.2f m] Skenario E | Mencari garis (sapu kiri lalu kanan)\n",
               waktu, total_terlihat);

      else if (mode == MODE_IKUTI)
        printf("[%6.1f s | %5.2f m] Garis ditemukan kembali, lanjut PID\n",
               waktu, total_terlihat);

      else if (mode == MODE_SELESAI) {
        if (mode_lalu == MODE_CARI)
          printf("[%6.1f s | %5.2f m] Recovery gagal, robot berhenti\n",
                 waktu, total_terlihat);
        else
          printf("[%6.1f s | %5.2f m] FINISH, robot berhenti\n",
                 waktu, total_terlihat);

        /* Ringkasan hasil untuk tabel tuning dan analisis */
        printf("=== RINGKASAN ===\n");
        printf("Kp = %.2f | Ki = %.2f | Kd = %.2f\n", kp, ki, kd);
        printf("Waktu tempuh      : %.1f detik\n", waktu);
        printf("Jarak tempuh      : %.2f m\n", total_terlihat);
        printf("Error maksimum    : %.2f\n", galat_maks);
        printf("Error rata-rata   : %.3f (nilai mutlak)\n",
               galat_cacah > 0 ? galat_jumlah / galat_cacah : 0.0);
        printf("Pergantian tanda  : %d kali (osilasi)\n", ganti_tanda);
        printf("Persimpangan      : %d\n", jumlah_simpang);
      }

      mode_lalu = mode;                             /* simpan mode saat ini */
    }

    /* 14. MONITORING: DATA PID TIAP 16 LANGKAH (sekitar 0,5 detik) */

    if (++cacah % 16 == 0 && mode != MODE_SELESAI) {

      const char *skenario = "-";                   /* skenario sesuai error */

      if (mode == MODE_IKUTI) {
        if (fabs(posisi) < 0.25)
          skenario = "A lurus";
        else if (posisi < 0.0)
          skenario = "B kiri";
        else
          skenario = "C kanan";
      }

      printf("S: KRL %3.0f KR %3.0f KT %3.0f KN %3.0f KNL %3.0f | "
             "e=%5.2f | P=%5.2f I=%5.2f D=%5.2f | u=%5.2f | motor: %5.2f / %5.2f\n",
             mentah[0], mentah[1], mentah[2], mentah[3], mentah[4],
             posisi, suku_p, suku_i, suku_d, koreksi_pid,
             kec_kiri_sekarang, kec_kanan_sekarang);
    }
  }

  /* 15. TERMINASI PROGRAM */

  wb_robot_cleanup();                               /* bersihkan sebelum keluar */

  return 0;
}