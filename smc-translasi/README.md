# Kendali translasi SMC/STSMC berbasis IBVS untuk ROV SUPRI

Bagian dari proyek **DEEP-UNDER ROV** (ROV untuk dokumentasi arkeologi bawah air). Folder ini berisi kode,
simulasi, dan LaTeX paper untuk controller translasi *Sliding Mode Control* (SMC) dan *Super-Twisting SMC* (STSMC)
yang menggantikan PD bawaan pada jalur *image-based visual servoing* (IBVS) terhadap AprilTag.

- **Yang dikendalikan:** surge, sway, heave. Roll, pitch, dan yaw ditahan oleh mode STABILIZE ArduSub.
- **Galat:** galat fitur piksel 4 pojok AprilTag diubah menjadi galat pose translasi dengan *damped least squares*
  pada kolom translasi matriks interaksi, `ε = (L_tᵀ L_t + μ² I)⁻¹ L_tᵀ e`.
- **Permukaan luncur:** `σ = ν + C ε`, dengan `ν` kecepatan badan dari UKF.
- **Keluaran:** gaya translasi → PWM → `/mavros/rc/override` (ch3, ch5, ch6).
- Firmware Pixhawk tidak diubah. Paket `ibvs` lama juga tidak diubah: paket ini berdiri sendiri di workspace terpisah.

Penurunan lengkap ada di paper (`paper/laporan_akhir.tex`).

## Isi folder

| Folder | Isi | Dipakai di paper |
|---|---|---|
| `deploy-rov/ibvs_smc/` | Paket ROS 2 (ament_python) `ibvs_smc`: node, hukum kendali `classic`/`smc`/`stsmc`, UKF | Uji kolam |
| `deploy-rov/*.sh`, `*.py` | Skrip pasang, jalankan bertahap, rekam, cek pra-kolam, kendali keyboard darurat | Uji kolam |
| `deploy-rov/uji-estimator/` | Uji tanpa ROS: logika node, tanda kompensasi, opsi mati identik | |
| `deploy-rov/PANDUAN-DEPLOY-SMC.md` | Panduan deploy lengkap di SBC ROV, `CHECKLIST-KOLAM.md` untuk hari uji | |
| `simulasi/matlab-3dof/` | Model translasi 3-DOF (port model Simulink Rofi ke skrip), 400 Hz, 7 skenario | Simulasi MATLAB 3-DOF |
| `simulasi/matlab-ibvs6dof/` | Simulasi 6-DOF IBVS: port baris per baris `control.py`, kamera 30 Hz, model STABILIZE | Simulasi MATLAB IBVS 6-DOF |
| `simulasi/gazebo/` | Paket ROS 2 `ibvs_sim` (kamera virtual, world AprilTag) untuk Gazebo + ArduSub SITL | Simulasi Gazebo |
| `analisis/` | Skrip grafik dan RMS dari data uji kolam | Gambar uji kolam |
| `paper/` | LaTeX paper (IEEE dua kolom), diagram TikZ, gambar | |

Folder ini memuat file `COLCON_IGNORE` supaya `colcon build` di workspace ROV tidak ikut membangun paket di sini
ketika repo IBVS di-checkout di `~/DU_WS/src`. Paket dipasang lewat `buat_ws_smc.sh` (lihat di bawah).

## Kebutuhan

| Bagian | Kebutuhan |
|---|---|
| ROV | SBC Ubuntu 24.04 + ROS 2 Jazzy, MAVROS, `apriltag_msgs`, `cv_bridge`, NumPy, SciPy; workspace ROV yang berisi paket `ibvs` asli (sumber `parameter.py`) dan perception AprilTag; Pixhawk ArduSub (Ardusupri) |
| Estimator gangguan (opsional) | Estimator UKF tim state estimation di `~/estimator_v7/estimator` (tidak termasuk di sini) |
| MATLAB | MATLAB R2021+ atau GNU Octave 8+, tanpa Simulink dan tanpa toolbox |
| Gazebo | Gazebo Harmonic, ROS 2 Jazzy, `DEEP-UNDER-ROV/supri_gz`, `DEEP-UNDER-ROV/Ardusupri` (SITL) |
| Analisis | Python 3, NumPy, Matplotlib |

## Instalasi di ROV

Dari laptop yang terhubung ke ROV (alamat bawaan BlueROV, `192.168.2.2`):

```bash
scp -r smc-translasi/deploy-rov ubuntu@192.168.2.2:~/
ssh ubuntu@192.168.2.2
bash ~/deploy-rov/buat_ws_smc.sh ~/deploy-rov ~/DU_WS
```

`buat_ws_smc.sh` membuat workspace terpisah `~/smc_ws`, menyalin paket `ibvs_smc`, menyalin `parameter.py`
(intrinsik kamera, `T_CF`, model) dari paket `ibvs` di `~/DU_WS`, lalu `colcon build`. Workspace ROV lama hanya dibaca.
Bila `parameter.py` tidak ketemu, beri path workspace lama sebagai argumen kedua.

## Cara pakai di ROV

1. Nyalakan MAVROS, kamera, dan perception AprilTag seperti biasa. **Jangan** jalankan `ibvs2` lama
   (node berhenti sendiri kalau ada penerbit lain di `/mavros/rc/override`).
2. Opsional, di terminal sendiri: `bash ~/deploy-rov/jalankan_estimator.sh`.
3. Cek pra-uji: `bash ~/deploy-rov/cek_siap.sh`.
4. Set mode STABILIZE di QGC, arm, lalu jalankan bertahap:

```bash
bash ~/deploy-rov/jalankan_smc_rov.sh 1        # SMC surge saja, rho = 3
bash ~/deploy-rov/jalankan_smc_rov.sh 2        # + sway
bash ~/deploy-rov/jalankan_smc_rov.sh 3        # + heave
bash ~/deploy-rov/jalankan_smc_rov.sh 4        # translasi penuh, rho = 6
bash ~/deploy-rov/jalankan_smc_rov.sh stsmc    # STSMC translasi, k1 = 1, tanpa integral (k2 = 0)
```

Argumen kedua dan ketiga adalah `heave_sign` (bawaan −1) dan `heave_bias` (bawaan 20 µs). Argumen berikutnya
diteruskan ke node, misalnya `-p smc_rho:="[8.0,8.0,8.0,0.0,0.0,0.0]"`.

5. Rekam: `bash ~/deploy-rov/rekam_uji.sh <nama>`.

**Berhenti darurat:** DISARM di QGC dulu, baru Ctrl+C. Ctrl+C saja tidak cukup karena ArduSub tetap memakai RC override
terakhir sampai `RC_OVERRIDE_TIME` habis.

### Parameter utama node

| Parameter | Bawaan | Arti |
|---|---|---|
| `controller` | `classic` | `classic` (PD asli), `smc`, atau `stsmc` |
| `smc_C`, `smc_rho`, `smc_phi` | `control.py` | Gain SMC: kemiringan permukaan, gain switching [N], lapisan batas (6 angka: x y z roll pitch yaw) |
| `st_C`, `st_k1`, `st_k2`, `st_k3`, `st_zmax` | `control.py` | Gain STSMC dan batas anti-windup integral |
| `heave_sign`, `heave_bias` | 1, 20 | Tanda dan bias ch3 |
| `pwm_per_N` | 15 | µs PWM per N perintah |
| `skala_translasi` | [1, 1, 1] | Pengali gaya surge, sway, heave |
| `qos_terbaru`, `ukf_gabung_dt` | mati | Mengurangi antrean basi saat node jenuh oleh UKF |

Topik log: `/ibvs/smc/*` (galat, σ, gaya, PWM). Daftar lengkap ada di `deploy-rov/PANDUAN-DEPLOY-SMC.md`.

## Simulasi

**MATLAB 3-DOF** (`simulasi/matlab-3dof/`):

```matlab
supri_params_2
analisis_supri_2_tanpa_simulink   % 7 skenario x (SMC, STSMC): tabel + CSV + grafik
```

**MATLAB IBVS 6-DOF** (`simulasi/matlab-ibvs6dof/`):

```matlab
ibvs_params; P.MODE = 'STABILIZE'; OUTDIR = 'hasil/stabilize'; ibvs_analisis
run_ts            % deret waktu S1-S4 untuk gambar paper
```

`cek_vs_python.m` dan `cek_vs_python.py` membuktikan gaya dari `ibvs_kendali.m` sama dengan `control.py` (selisih < 1e-9).

**Gazebo + ArduSub SITL** (`simulasi/gazebo/`): ikuti `Panduan-Simulasi-IBVS-Gazebo.md`. Ringkasnya, salin
`ibvs_sim/` dan `jalankan_sim_ibvs.sh` ke `~/ibvs_ws/src/` bersama paket IBVS (file di `patch/` menggantikan file
asalnya), `colcon build` di `~/ibvs_ws`, lalu `bash ~/ibvs_ws/src/jalankan_sim_ibvs.sh headless` di terminal yang
tidak di-source ROS.

## Analisis data kolam

Dataset uji kolam disimpan di Teams DEEP-UNDER ROV, bukan di repo ini. Unduh CSV-nya ke `analisis/data/` lalu:

```bash
cd analisis
python3 mk_kolam.py       # galat terhadap waktu dan RMS per controller -> hasil/
python3 mk_sway.py        # sway vs saturasi thruster -> hasil/
```

Folder data lain bisa diberikan sebagai argumen pertama, folder keluaran lewat variabel `OUT`.

## Paper

```bash
cd paper
pdflatex laporan_akhir.tex && pdflatex laporan_akhir.tex
```

Butuh kelas `IEEEtran` dan paket TikZ (tersedia di TeX Live dan Overleaf).

## Catatan

- Folder ini dibuat dari `control.py`, `estimator_pos.py`, dan `ibvs2.py` milik paket `IBVS_Observer-based_Controller`
  (branch `FIFISH_V2`). Bagian SMC/STSMC, opsi node, dan skrip deploy adalah tambahan.
- `uji-estimator/uji_identik.py` membandingkan dengan versi uji kering 25 Des yang tidak disertakan di sini.
- Kontributor: Fauzan (controller SMC/STSMC, simulasi IBVS 6-DOF dan Gazebo, deploy), Rofi (model dan simulasi 3-DOF).
  Sebagian kode, penurunan, dan dokumentasi dibuat dengan bantuan Claude (Anthropic); rinciannya ada di bagian
  Acknowledgment paper.
