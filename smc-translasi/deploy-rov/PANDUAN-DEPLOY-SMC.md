# Deploy SMC IBVS ke ROV SUPRI (25 Des 2026)

Target hari ini: SMC translasi (surge, sway, heave) menggerakkan ROV ke pose target di depan AprilTag, dijalankan dari laptop.
Kompensasi gaya gangguan dari estimator Zia **belum dipakai**. Estimator hanya dijalankan berdampingan untuk direkam.

**Kode di SBC tidak diubah sama sekali.** Controller SMC dipasang sebagai paket ROS terpisah `ibvs_smc` di workspace
sendiri `~/smc_ws`, dengan node `ibvs_smc`. Paket `ibvs` lama tetap utuh dan bisa dijalankan seperti biasa.
Hanya **satu** controller boleh jalan karena keduanya menulis ke `/mavros/rc/override`: skrip menolak jalan, dan
node berhenti sendiri, kalau ada penerbit lain di topik itu. Untuk membuang semuanya cukup `rm -rf ~/smc_ws`.

## Pembagian laptop dan SBC

| Di mana | Yang jalan |
|---|---|
| Laptop (192.168.2.1, ethernet) | QGC (arm/disarm, mode, stream rate, **tombol stop**), terminal SSH ke SBC, `scp` file. ORB-SLAM biasanya di sini |
| SBC di ROV | MAVROS, RealSense ROS, stream GCS, lens correction, AprilTag + triangulasi, `ibvs_smc` (pengganti `ibvs2` saat uji), rosbag, estimator Zia |

Konek ke SBC cukup `ssh ubuntu@192.168.2.2` dari laptop. **ORB-SLAM tidak dipakai SMC** (node hanya meneruskan
kecepatan SLAM ke topik lain), jadi sebaiknya dimatikan hari ini supaya ethernet dan CPU SBC lebih longgar.

## Yang perlu diketahui tentang SBC dan GitHub (dicek 25 Des)

- **Workspace di SBC: `~/DU_WS`** (dicek 25 Des). Paket IBVS: `~/DU_WS/src/rov_control/IBVS_Observer-based_Controller/ibvs`, perception: `~/DU_WS/src/rov_perception`, plus `~/DU_WS/src/rov_bringup`. Build `ibvs` terakhir 24 Nov.
- **Versi di SBC (dicek 25 Des):** IBVS di branch FIFISH_V2 commit 25a4d7e (6 Nov) dengan perubahan lokal belum di-commit
  pada `control.py`, `parameter.py`, `mav_cam.launch.py`. Perception commit 5ba1cf9 (11 Nov): topik **lama**
  (`/apriltag/corners`, `/detection1`), tetapi AprilTag sudah membaca gambar terkoreksi `/corrected/left/image_raw` dengan
  `/rov/left/camera_info`. MAVROS: `ros2 launch rov_bringup rov.launch.xml`; perception:
  `ros2 launch rov_vision uw_rs_apriltag_triangulation.launch.xml`. `jalankan_smc_rov.sh` membandingkan FX di salinan
  `parameter.py` dengan `camera_info` yang sedang jalan dan memperingatkan kalau beda.
- **Versi yang dipakai: yang terpasang sekarang di SBC** (perception 11 Nov, topik lama, FX 422.639). Perubahan GitHub
  24 Des di DU_Perception (kalibrasi dan ganti nama topik ke `/rov_perception/...`) **tidak dipakai** untuk ROV ini
  (keputusan Fauzan 25 Des). SBC tidak perlu diubah. Remap otomatis di `jalankan_smc_rov.sh` tetap ada, tapi tidak akan aktif.
- **AprilTag menyala lewat** `ros2 launch rov_vision uw_rs_apriltag_triangulation.launch.xml` (kamera + lens correction + AprilTag).
  Di `rov_vision.launch.xml`, `use_apriltag` default-nya `false`, jadi jangan pakai launch itu tanpa `use_apriltag:=true`.
- **Controller classic yang terakhir dipakai di ROV** (`control.py` lokal di SBC): Kp = [5, 1, −3, 5, −5, 25],
  Kd dan Ki juga negatif di heave dan pitch. Jadi heave **dan pitch** dibalik di ROV. `parameter.py` lokal hanya beda
  `QGC_IP`; FX = 422.639 dan TAG_SIZE = 0.2065.
- **Intrinsik:** `left_camera.yaml` perception 11 Nov juga FX = 422.639, jadi `ibvs_smc` dan AprilTag konsisten dan
  pengecekan skrip akan `[OK]`.
- **Tanda heave = −1.** Kode yang jalan di ROV sudah membalik heave: Kp heave negatif di FIFISH_V2, dan
  `rc.axis_sign` heave = −1 di branch refactor. Maka default `heave_sign` di skrip sekarang **−1**. Tetap dicek di uji kering.
- **Pitch belum pasti.** FIFISH_V2 juga membalik pitch (Kp pitch negatif), tetapi branch refactor memakai `axis_sign` pitch = +1.
  Rotasi dimatikan di tahap 1-4, jadi ini tidak memengaruhi hari ini. Jangan jalankan tahap 5 sebelum dicek.
- Branch `FIFISH_dev-smc` (15 Des) berisi SMC versi lain buatan pemilik kode IBVS. Paket ini **tidak** memakainya.

## Perbaikan 25 Des sore: Z rata-rata (uji kering sway gagal)

Uji kering di ROV: tag digeser ±34 cm ke kiri/kanan, tetapi sway tetap 1503/1502. Penyebabnya Z stereo per pojok berselisih
4-10 cm (koreksi lensa model air dipakai di udara, peta kanan dan intrinsik belum versi 24 Des). DLS 6 DOF membaca selisih
itu sebagai yaw/pitch, dan galat samping ikut "dibuang" ke yaw yang tidak dikendalikan. Perbaikan, hanya di `ibvs_smc`:

1. `z_rata` (parameter ROS, default `true`): Z keempat pojok diganti rata-ratanya di fitur dan galat.
2. DOF yang dimatikan (C = 0 dan gain = 0) tidak ikut diselesaikan di DLS.

Simulasi 1500 posisi acak (jarak 1,0-2,2 m, geser ±35 cm, yaw ±5°, derau piksel 0,3 px), tahap 3, persentase tanda salah
[surge, sway, heave] untuk offset > 10 cm:

| Derau Z per pojok | Versi lama | Versi baru |
|---|---|---|
| 0 cm | 0 / 3,9 / 3,3 % | 0 / 0 / 0 % |
| 5 cm | 1,5 / 25,3 / 29,1 % | 0 / 0 / 0 % |
| 10 cm | 2,2 / 33,6 / 37,8 % | 0 / 0 / 0 % |

Angka uji kering ROV dimasukkan ke versi baru: sway 1494 (tag kiri) dan 1511 (tag kanan), arahnya benar.

Tahap 5 (rotasi aktif) dengan versi baru: tanda translasi salah turun dari 28-33 % ke 3-4 % pada derau 5-10 cm, dan tanda
torsi yaw benar. Tetapi untuk yaw murni 15°, versi baru juga memberi sway ±1,8 N (kopling sway-yaw kuat karena Z rata
membuat yaw dan geser-samping sulit dibedakan). Tahap 5 tetap bukan untuk kolam pertama.

**Aturan kolam:** tahap 2 ke atas (sway) hanya boleh setelah uji kering sway dengan versi baru lolos di ROV.

## Isi folder

| File | Fungsi |
|---|---|
| `ibvs_smc/` | Paket ROS 2 baru: `ibvs_smc_node.py` (salinan `ibvs2.py` + pilihan SMC/STSMC, nama node `IBVS_SMC_Controller`, penjaga RC override, opsi estimator Zia `est_*` yang mati secara default), `control.py`, `estimator_pos.py` (versi yang diuji di Gazebo) |
| `buat_ws_smc.sh` | Buat `~/smc_ws`, salin paket, salin `parameter.py` dari paket `ibvs` di SBC (hanya dibaca), `colcon build` |
| `jalankan_smc_rov.sh` | Jalankan `ibvs_smc` bertahap (1-5, stsmc), remap topik otomatis, cek intrinsik, tolak jalan kalau ada controller lain |
| `rekam_uji.sh` | `ros2 bag record` topik IBVS + MAVROS + estimator (nama lama dan baru) |
| `jalankan_estimator.sh` | Jalankan estimator Zia dari `~/estimator_v7/estimator` dengan config thruster UDIN (tanpa mengubah folder Zia) |
| `cek_siap.sh` | Cek pra-kolam: pasang laju pesan MAVLink, LOLOS/GAGAL untuk FCU, disarm, topik, tag, rc/override, baterai, disk, versi |
| `tandai.sh`, `hitung_gangguan.py` | Uji gangguan: penanda kejadian di rekaman, lalu galat maks/tunak, waktu pulih, perubahan F̂_d |
| `hitung_skala.py` | Dari rekaman sesi A: `est_skala` per sumbu + syarat lolos sesi B |
| `estimator-config/` | Config thruster ROV asli untuk estimator (frame UDIN Ardusupri) |
| `uji-estimator/` | Uji simulasi: opsi mati identik, tanda kompensasi, logika node, `hitung_skala.py` |

## Langkah 1: salin dan buat workspace terpisah (±10 menit)

Di laptop: `scp -r deploy-rov ubuntu@192.168.2.2:~/` lalu `ssh ubuntu@192.168.2.2`. Di SBC:

```bash
bash ~/deploy-rov/buat_ws_smc.sh ~/deploy-rov ~/DU_WS
```

Skrip mencetak workspace lama yang ditemukan dan nilai kamera dari `parameter.py`-nya, lalu harus keluar
`ibvs_smc ibvs_smc` di akhir. Tidak ada file di workspace lama yang ditulis. Kalau perception sudah versi baru tapi
`parameter.py` masih FX = 422.639, `jalankan_smc_rov.sh` memberi peringatan: ganti 4 baris FX/FY/CX/CY di
**salinan** `~/smc_ws/src/ibvs_smc/ibvs_smc/parameter.py` ke nilai terkoreksi di atas (paket lama tetap tidak disentuh).

## Langkah 2: nyalakan sensor dan MAVROS

Pakai urutan yang biasa dipakai teman yang mengurus ROV (MAVROS, RealSense, lens correction, AprilTag, stream GCS). **Jangan** jalankan `ibvs2` lama.
Laptop: QGC → MAVLink Inspector: RAW_IMU 100 Hz, ATTITUDE 50 Hz, SERVO_OUTPUT_RAW 50 Hz (untuk estimator).

Cek di SBC:

```bash
ros2 topic list | grep -E "apriltag/corners|detection1|camera/imu|mavros/imu"
ros2 topic hz /mavros/imu/data_raw                      # ~100 Hz
ros2 topic hz /apriltag/corners          # saat tag terlihat
```

## Langkah 3: estimator Zia (berdampingan, tidak mengubah ~/estimator_v7)

Estimator Zia sudah ada di SBC: `~/estimator_v7/estimator` (identik dengan folder `Estimator` di laptop, md5 sama, dicek 25 Des).
Jalankan di terminal sendiri:

```bash
bash ~/deploy-rov/jalankan_estimator.sh
```

Skrip ini memakai config Zia lalu menimpa tiga parameter thruster dengan `estimator-config/rov_supri_kolam_udin.yaml`
(arah dan tanda dari frame UDIN Ardusupri + MOT_1/4/5 reverse, channel SERVO1-6). Estimator hanya menerbitkan
`/estimator/*`, **tidak** menulis `/mavros/rc/override`. Cek: `ros2 topic echo /estimator/status` = `ok` saat tag
terlihat, dan `top` tidak penuh. Butuh SERVO_OUTPUT_RAW dan ATTITUDE 50 Hz.

## Langkah 4: uji kering di darat (sudah, 25 Des)

Lolos di ROV dengan versi `z_rata`: tag kanan 1513, kiri 1495, surge mundur 1478-1480, heave naik 1527-1529, RC_CHANNELS
Pixhawk sama dengan keluaran controller, watchdog tag hilang jalan, Publisher count 0 setelah node dimatikan.
**Belum teruji** karena ruang sempit: arah **maju** dan **turun**, dan tes motor. Keduanya jadi langkah pertama di kolam.

## Langkah 5: di air, berurutan

Ikuti `CHECKLIST-KOLAM.md` (satu halaman, bisa dicetak). Ringkasnya, mode **STABILIZE**, tiga orang (QGC/Disarm, terminal, tether):

1. **Tes motor** lewat QGC → Motors, dengan `ibvs_smc` mati dan pesan "Lost manual control" sudah muncul. Tiap thruster
   10-15 %, 1-2 s. Jangan tekan Auto-Detect Directions.
2. **Uji arah disarm di air**: `jalankan_smc_rov.sh 3`, dorong ROV menjauh dari tag ([4] > 1500 = maju) dan posisikan di
   atas tag ([2] < 1520 = turun). Kalau maju terbalik: berhenti. Kalau turun terbalik: pakai `heave_sign` 1.
3. Tanpa IBVS: arm, cek `heave_bias` (ROV tidak naik/turun sendiri).
4. Tahap 1 (surge) → 2 (+ sway) → 3 (+ heave) → 4 (rho 6), masing-masing dengan `rekam_uji.sh` dan 1-2 menit armed.
5. Tahap 5 (rotasi) dan `stsmc` bukan untuk hari ini.

**Berhenti (disarm) kalau:** osilasi membesar, tag hilang berulang, ROV mendekati dinding/tag kurang dari 0,7 m,
atau thruster terdengar bergetar keras terus. Urutan stop: **Disarm di QGC dulu**, baru Ctrl+C `ibvs_smc`
(RC override terakhir masih dipakai ArduSub sampai RC_OVERRIDE_TIME, default 3 s).

Kalau ROV mantap tapi lambat: naikkan rho ×1,5. Kalau bergetar: naikkan `smc_phi` 0,2 → 0,4 dulu (edit `PHI` di skrip)
sebelum menurunkan rho. Catat tiap percobaan: tahap, gain, galat tunak, riak, tag hilang atau tidak.

## Controller + estimator Zia bersamaan: satu kunjungan kolam, dua sesi

**Versi terpasang.** `~/deploy-rov/ibvs_smc` sekarang versi dengan penghubung estimator Zia. Semua opsinya mati secara
default, dan dengan opsi mati keluarannya terbukti identik bit per bit dengan versi uji kering (`uji-estimator/`).
Pasang versi ini:

```bash
bash ~/deploy-rov/buat_ws_smc.sh ~/deploy-rov ~/DU_WS                        # pasang versi baru (sebelum kolam)
```

Setelah pasang ulang, ulangi uji kering singkat (tag kiri/kanan, surge, heave) dan pastikan log node berisi
`estimator Zia: komp=False, kecepatan=False, model=False`.

**Sesi A (kompensasi mati).** Estimator jalan (`jalankan_estimator.sh`), `rekam_uji.sh sesiA_tahapN`, lalu tahap 1
(dan tahap 2/3 bila lolos) seperti biasa, masing-masing minimal 2 menit armed dengan ROV bergerak maju-mundur ke target.
Setelah Ctrl+C rekaman:

```bash
python3 ~/deploy-rov/hitung_skala.py ~/rosbag_smc_<tanggal>_sesiA_tahap1 -1 20
```

Skrip mencetak `est_skala` per sumbu dan syarat lolos, lalu perintah sesi B yang siap ditempel. Syaratnya:
1. status estimator `ok` ≥ 80 % selama armed;
2. sumbu cukup tereksitasi (≥ 200 sampel |τ| > 0,7 N) dan R² ≥ 0,7;
3. `est_skala` positif dan ±30 % dari prediksi mixer ArduSub (x 0,340; y 0,240; z 0,240). Negatif = config thruster salah;
4. F̂_d tidak meniru gaya thruster: |korelasi(F̂_d, F_B)| < 0,5;
5. F̂_d wajar: |rata-rata| < 15 N, simpangan < 8 N.

**Sesi B (kompensasi menyala)** hanya untuk sumbu yang lolos, pada tahap yang sama dengan sesi A, `est_batas` 2 N,
direkam juga (`rekam_uji.sh sesiB_tahapN`). Bandingkan galat tunak dengan sesi A. Kalau ROV terdorong menjauh atau
berosilasi lebih besar dari sesi A: disarm, kembali ke sesi A.

Catatan jujur soal `est_skala`: angka ini sebagian besar bisa diprediksi dari mixer ArduSub, jadi syarat 3 terutama
membuktikan arah/tanda/channel di config benar. Gaya thruster sebenarnya (39,2 N linear di config Zia) tidak bisa
diukur di kolam tanpa neraca; kalau model itu meleset, F̂_d ikut meniru perintah thruster dan syarat 4 yang menangkapnya.

## Yang belum hari ini

- `est_kecepatan` dan `est_model` (ada di kode, belum diuji di air; nyalakan setelah sesi B berhasil).
- Kurva thruster asli (uji neraca) untuk config estimator.
- Rotasi (tanda pitch) dan STSMC dengan integral (k2 > 0).
