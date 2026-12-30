Uji simulasi (Python biasa, tanpa ROS). Butuh `parameter.py` dari SBC; path di skrip menunjuk folder kerja saat dibuat
(25 Des), sesuaikan bila dijalankan ulang. Ini catatan uji pengembangan, bukan test suite: beberapa skrip masih
memakai folder kerja sementara di `/tmp` (`/tmp/uj`, `/tmp/ujs`) dan `parameter.py` dari SBC.
- uji_identik.py: versi baru dengan opsi mati vs versi-uji-kering-25des -> 3200 langkah identik bit per bit.
- uji_tanda.py: gangguan +8 N, tahap 1: galat 74 cm (mati), 7,6 cm (kompensasi benar), 417 cm (tanda dibalik).
- uji_node.py: default tidak subscribe; tanpa est_skala ditolak; status tag_hilang / data basi -> mati sementara.
- uji_skala.py: hitung_skala.py pada data sintetis: benar -> skala 0,339/0,240/0,240 LOLOS; tanda T3-T6 salah -> GAGAL;
  F_d meniru gaya thruster -> GAGAL.
- sim_kopling.py: loop tertutup tahap 1-2, tag geser sampai 20 cm samping/atas/bawah. C lama: jarak akhir 1,7-4,3 m;
  C sumbu nonaktif 0,001 + rho 0 (jalankan_smc_rov.sh sekarang): 1,49-1,52 m, gaya sumbu nonaktif 0.
