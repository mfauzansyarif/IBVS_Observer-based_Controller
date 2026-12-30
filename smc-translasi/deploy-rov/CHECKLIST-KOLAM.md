# Checklist hari kolam: SMC IBVS ROV SUPRI

Tanggal: ________  Lokasi: ________  Baterai awal: ______ V (25 Des di darat 13,93 V; kalau baterainya 4S, penuh ≈ 16,8 V, jadi 13,9 V berarti hampir habis: **isi dulu**)

**Peran:** A = QGC, jari di **Disarm**, pantau pesan · B = terminal SBC (controller, estimator, rekaman) · C = tether dan keselamatan di tepi kolam
**Dilarang:** menekan **Start Mission**, **Takeoff**, atau **Auto-Detect Directions** (Motors) di QGC; mengubah parameter Pixhawk; mengubah `~/DU_WS`.
**Stop darurat:** A tekan **Disarm** dulu, baru B Ctrl+C `ibvs_smc`.

## Sebelum hari kolam (di darat, disarm)
- [ ] Paket terbaru disalin ke `~/deploy-rov`; versi baru terpasang: `bash ~/deploy-rov/buat_ws_smc.sh ~/deploy-rov ~/DU_WS`
- [ ] Uji rekaman + pembacaan (±3 menit, 5 terminal, ROV disarm, tag di depan kamera):
      T1 `ros2 launch rov_bringup rov.launch.xml` · T2 `ros2 launch rov_vision uw_rs_apriltag_triangulation.launch.xml`
      T3 `bash ~/deploy-rov/jalankan_estimator.sh` · T4 `bash ~/deploy-rov/cek_siap.sh`, lalu `bash ~/deploy-rov/rekam_uji.sh uji_darat`
      T5 `bash ~/deploy-rov/jalankan_smc_rov.sh 1`, geser tag 30 s, Ctrl+C T5 lalu T4, kemudian:
      `ros2 bag info ~/rosbag_smc_*_uji_darat` (ada /mavros/rc/out, /mavros/rc/override, /estimator/gaya_gangguan) dan
      `python3 ~/deploy-rov/hitung_skala.py ~/rosbag_smc_*_uji_darat --uji-darat` → baris `pesan terbaca:` semua > 0.
      Angka skala di uji darat tidak berarti (motor diam).

## Sebelum masuk air
- [ ] Baterai penuh, seal dan penetrator dicek, uji vakum/bocor sesuai kebiasaan tim
- [ ] T1 MAVROS, T2 perception, T3 `jalankan_estimator.sh`, lalu **`bash ~/deploy-rov/cek_siap.sh` → `SIAP: semua LOLOS`**
      (memasang RAW_IMU/ATTITUDE/SERVO_OUTPUT_RAW, cek FCU, disarm, laju topik, tag, rc/override kosong, baterai ≥ 15,2 V, disk, versi ibvs_smc)
- [ ] **Mulai setiap tahap dengan tag di tengah gambar** (tidak menempel tepi), ROV menghadap tag
- [ ] Tag (sisi 0,2065 m) terpasang kaku, ±1,5 m dari posisi awal ROV · mode **STABILIZE** · A memantau "Leak Detected"

## Di air, berurutan (catat hasil)
| # | Langkah | Lolos kalau | Hasil |
|---|---|---|---|
| 1 | Tes motor (QGC → Motors, `ibvs_smc` mati, tunggu "Lost manual control"): tiap thruster 10-15 %, 1-2 s, C pegang tether | semua berputar, dorongan sesuai arah | |
| 2 | Uji arah kering **disarm**: `jalankan_smc_rov.sh 3` + `ros2 topic echo /mavros/rc/override --field channels`. Dorong/geser ROV pelan menjauh dari tag, lalu di atas tag | jauh dari tag: [4] > 1500 (maju) · ROV di atas tag: [2] < 1520 (turun) · tag kiri/kanan: [5] < / > 1500 · tutup tag: semua 1500 | |
| 3 | Tanpa IBVS: arm, ROV diam ±30 s | tidak naik/turun sendiri (kalau iya: atur `heave_bias`, argumen ke-3) | |
| | **SESI A: estimator jalan, kompensasi MATI** | | |
| 4 | Tahap 1, surge: `rekam_uji.sh sesiA_tahap1` lalu `jalankan_smc_rov.sh 1`, arm ≥ 2 menit | maju/mundur ke ±1,5 m dari tag, tanpa osilasi membesar | |
| 5 | Tahap 2, + sway: `rekam_uji.sh sesiA_tahap2`, `jalankan_smc_rov.sh 2` | ROV ke tengah tag | |
| 6 | Tahap 3, + heave: `rekam_uji.sh sesiA_tahap3`, `jalankan_smc_rov.sh 3` | kedalaman ke tengah tag (kalau menjauh: disarm, ulang `jalankan_smc_rov.sh 3 1`) | |
| 7 | Tahap 4, rho 6: `jalankan_smc_rov.sh 4` | lebih cepat, tetap tenang | |
| 8 | Disarm, lalu `python3 ~/deploy-rov/hitung_skala.py ~/rosbag_smc_<...>_sesiA_tahapN -1 20` (tahap terakhir yang lolos) | skrip mencetak **SESI B BOLEH** untuk sumbu itu (status ok ≥ 80 %, R² ≥ 0,7, est_skala positif ±30 % prediksi, korelasi F̂_d-F_B < 0,5, F̂_d wajar) | |
| | **SESI B: kompensasi MENYALA** (hanya kalau langkah 8 BOLEH) | | |
| 9 | `rekam_uji.sh sesiB_tahapN`, tempel perintah dari langkah 8 (`... -p est_komp:=true -p est_skala:=... -p est_batas:=2.0`), tahap sama dengan sesi A | galat tunak ≤ sesi A, tidak ada osilasi baru. Kalau ROV terdorong menjauh: disarm, kembali sesi A | |

Tahap 5 (rotasi) **tidak** dijalankan. STSMC: lihat bagian opsional di bawah.

## Uji gangguan (setelah tahap 4 lolos, SMC tahap 4, ROV diam di target ±1,5 m)
Satu rekaman: `rekam_uji.sh gangguan_smc`, lalu `jalankan_smc_rov.sh 4`. Setiap kejadian ditandai oleh B di terminal lain:
`bash ~/deploy-rov/tandai.sh pasang_<nama>` saat beban dipasang/tali mulai ditarik, `tandai.sh lepas_<nama>` saat dilepas,
`tandai.sh dorong_<nama>` saat dorongan sesaat. Jeda ≥ 20 s antar kejadian. Beban dipasang/dilepas oleh C, ROV tetap armed.

| # | Skenario | Besar (dalam air) | Perkiraan simulasi* | Catatan |
|---|---|---|---|---|
| G1 | Tanpa gangguan, 60 s (`pasang_acuan` … `lepas_acuan`) | – | galat ≈ 0, surge bisa diam di mana saja dalam ±12 cm (deadband 5 px) | acuan |
| G2 | Beban digantung di bawah tengah ROV (heave) | **4 N** (timah/besi ±0,45 kg), lalu **8 N** (±0,9 kg) | 4 N: turun 8 cm, pulih 2 s · 8 N: turun 19 cm, pulih 3 s | jangan > 10 N (15 N: 62 cm) |
| G3 | Tarik ke belakang lewat tali + timbangan gantung, tali mendatar (surge) | **8 N** (timbangan ±0,8 kg) | mundur 28 cm, pulih 4 s | 4 N tidak terlihat (masih di deadband ±12 cm); jangan > 10 N (15 N: 1,2 m) |
| G4 | Tarik ke samping (sway) | **4 N**, lalu **8 N** | 8 / 19 cm, pulih 2-3 s | tali tegak lurus badan ROV |
| G5 | Dorongan sesaat dengan tangan lalu lepas, maju dan ke samping | pelan (±0,3 m/s) | 15 cm surge / 8 cm sway, kembali 4 s (surge berhenti di deadband) | |

\* Perkiraan dari simulasi dengan gain tahap 4, batas 10 N, dan **skala 1 N perintah = 2,9 N nyata (surge) / 4,2 N (sway, heave)**.
Skala ini **masih perkiraan** (mixer ArduSub + model thruster 39,2 N); angka asli muncul dari `hitung_skala.py`.
Batas aman teoretis: gangguan harus < rho × skala = **17 N surge, 25 N sway/heave**, di atas itu ROV terdorong terus.
Berhenti kalau tag keluar gambar atau galat > 40 cm: C lepas beban dulu, A disarm bila perlu.

Setelah Ctrl+C rekaman: `python3 ~/deploy-rov/hitung_gangguan.py ~/rosbag_smc_<...>_gangguan_smc` → per kejadian: galat maks,
galat tunak, waktu pulih, dan perubahan F̂_d estimator Zia (beban 4 N di bawah ROV seharusnya terbaca F̂_d z ≈ +4 N).
Galat diambil dari ε controller (galat yang dilihat kamera); bila sempat, catat juga pergeseran yang terlihat dengan mata/meteran.
Kalau sesi B jalan: ulangi G2 4 N dengan kompensasi menyala, bandingkan galat tunaknya dengan sesi A.

## Opsional: STSMC (k2 = 0), hanya setelah semua di atas selesai
Uji arah disarm dulu (`jalankan_smc_rov.sh stsmc`, cek tanda seperti langkah 2), lalu G1 dan G5 saja.
**Jangan beri beban (G2-G4) ke STSMC dengan k1 = 1**: simulasi beban 4 N → turun 63 cm (SMC tahap 4: 8 cm), tag bisa keluar gambar.
Untuk perbandingan beban yang adil k1 perlu ±3 (simulasi 10 cm), tetapi k1 = 3 belum pernah diuji di ROV, jadi bukan untuk hari ini.

## Berhenti (Disarm) kalau
- osilasi membesar, atau bolak-balik tidak reda dalam 10 s
- tag hilang berulang ("AprilTag LOST" di log), atau ROV < 0,7 m dari tag/dinding
- thruster bergetar keras terus, pesan merah di QGC (Leak, baterai), atau ROV naik sendiri (cek baterai: failsafe SURFACE)

Tuning: lambat tapi tenang → rho ×1,5 · bergetar → `smc_phi` 0,2 → 0,4 dulu (edit `PHI` di skrip)

| Sesi/Tahap | Gain | e_ss (cm) | Riak / getar | Tag hilang? | Catatan |
|---|---|---|---|---|---|
| | | | | | |
| | | | | | |
