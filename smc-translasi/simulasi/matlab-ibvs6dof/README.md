# Simulasi IBVS SUPRI di MATLAB / Octave: classic vs SMC vs STSMC

Simulasi cepat untuk membandingkan dan men-tuning tiga hukum kendali di `control.py`
(IBVS_Observer-based_Controller, branch FIFISH) sebelum dipasang di Gazebo.
Semua skrip jalan di MATLAB dan GNU Octave, tanpa Simulink.

## Isi folder

| File | Fungsi |
|---|---|
| `ibvs_params.m` | Semua parameter: kamera & `T_CF_left` dari `parameter.py`, model kontroler (`parameter.py`), plant dari `model.sdf`, thruster + mixer ArduSub MANUAL, jalur PWM `ibvs2.py`, derau, gain, skenario. |
| `ibvs_sim.m` | Simulasi 6-DOF satu kendali pada satu skenario. |
| `ibvs_kendali.m` | Port baris-per-baris hukum kendali `control.py` (classic, SMC, STSMC). |
| `ibvs_metrik.m` | Metrik dari pose sebenarnya. |
| `ibvs_analisis.m` | 4 varian × 4 skenario: tabel, `hasil/hasil_ibvs.csv`, `hasil/grafik_S*.png`. |
| `ardusub_stabilize.m` | Model mode STABILIZE ArduSub: ch1/ch2 jadi target sudut, ch4 jadi laju yaw + tahan heading, lalu SMC rate controller Ardusupri (ATC_RAT_*). Dipakai kalau `P.MODE = 'STABILIZE'`. |
| `ibvs_tuning.m` | Grid search gain translasi SMC/STSMC dengan aturan yang sama. |
| `cek_vs_python.m` + `cek_vs_python.py` | Bukti bahwa τ dari `ibvs_kendali.m` = τ dari `control.py` (selisih < 1e-9). |

## Cara pakai

```matlab
ibvs_params
ibvs_analisis          % ±10 menit di Octave, lebih cepat di MATLAB
```

Mode STABILIZE:

```matlab
ibvs_params; P.MODE = 'STABILIZE'; OUTDIR = 'hasil/stabilize'; ibvs_analisis
```

Tuning ulang (opsional):

```matlab
ibvs_params; RIAK_CAP = 8; TUNE_KONTROLER = 3; ibvs_tuning   % 2 = SMC, 3 = STSMC
```

## Model yang disimulasikan

Rantainya sama dengan di ROV dan di Gazebo:

**plant 6-DOF** (`model.sdf`: m 18,485 kg, added mass 8/8/12 dan 0,16/0,3/0,3, redaman kuadratik 69,8/66,3/133, kP 0,8, pusat apung = pusat massa, arus sebagai kecepatan air)
→ **kamera stereo** 30 Hz, delay 50 ms, derau pojok 0,3 px, Z dari disparitas seperti `stereo_triangulator`, batas gambar 848×480
→ **kendali** `control.py` 100 Hz
→ `force_to_pwm` (1500 + 15·F)
→ **RC override** 25 Hz + watchdog tag hilang 0,5 s
→ **mixer ArduSub MANUAL** (SUB_FRAME_CUSTOM, MOT_3..6_DIRECTION −1)
→ **thruster** ±50 N dengan lag 50 ms.

UKF tidak disimulasikan. Sebagai gantinya, kontroler menerima fitur kamera yang dihaluskan orde-1 (0,15 s) dan ν sebenarnya + derau. Di Gazebo nanti, UKF asli yang dipakai.

## Hukum kendali

Galat pose dari kamera: `ε = (L_bᵀL_b + μ²I)⁻¹ L_bᵀ e_px` dengan `L_b = L·T_bc` (≈ galat pose m/rad).
Permukaan luncur: `σ = ν̂_B + C·ε`. Kompensasi model: `u_eq = γ(ν) − M·C·ν` (model `parameter.py`).

- **classic**: `compute_control_tau_classic`, tidak diubah (`Kp` 0,6/20, `Kd` 0,06/2).
- **SMC**: `τ = u_eq − ρ·σ/(|σ| + φ)`.
- **STSMC**: `τ = u_eq − k1(|σ|^½ sgn σ + k3 σ) + z`, `ż = −k2(sgn σ + 3k3|σ|^½ sgn σ + 2k3²σ)`, dengan anti-windup. Bentuknya sama dengan MATLAB v4.

Deadband 5 px dan pembatas norma gaya/momen 10 N / 10 N·m berlaku sama untuk ketiganya.

## Gain hasil tuning (sudah dipasang di `control.py`)

Kriteria tuning: `J = max(e_max S1, S2) + rata-rata e_rms`, dengan riak gaya translasi ≤ 8 N.

| | Translasi | Rotasi |
|---|---|---|
| SMC | ρ 10, φ 0,2, C 0,5 | ρ 1,5, φ 0,2, C 1 |
| STSMC | k1 3, k2 2, k3 0, C 1 | k1 0,6, k2 0,2, k3 4, C 1 |

Gain MATLAB v4 (k1 15, k2 5, k3 4) di sini riaknya sekitar 20 N, karena 1 N perintah berubah jadi 3,8–5,3 N gaya nyata (15 µs/N) dan umpan baliknya dari kamera 30 Hz.

## Hasil (Octave 8.4)

Simpangan posisi maks / tunak [m] dan riak gaya translasi aktual [N]. Untuk S1, simpangan maks dihitung setelah 15 s.

| Skenario | classic sekarang | classic Kd = 2√Kp | SMC | STSMC |
|---|---|---|---|---|
| S1 konvergen dari offset | gagal, tag hilang | 0,19 / 0,10 · 18,7 N | **0,08** / 0,05 · 7,1 N | 0,10 / **0,04** · **3,4 N** |
| S2 arus 0,5 m/s samping | gagal | 0,29 / 0,22 · 13,9 N | 0,27 / 0,24 · 4,4 N | **0,15 / 0,06** · 7,3 N |
| S3 arus 0,5 m/s ke tag | gagal | 0,32 / 0,32 · 6,1 N | 0,51 / 0,50 · 4,1 N | **0,19 / 0,07** · 7,5 N |
| S4 arus 0,3 m/s vertikal | gagal | 0,42 / 0,37 · 10,4 N | 0,62 / 0,60 · 4,7 N | **0,15 / 0,05** · 4,9 N |

Tabel lengkap ada di `hasil/hasil_ibvs.csv`, dan grafiknya di `hasil/grafik_S1..S4.png`.

## Temuan

1. **classic dengan gain sekarang tidak stabil di model ini.** Yaw lewat dari +10° ke −87° dalam 1 detik, lalu tag keluar dari gambar. Ada dua penyebab:
   Awalnya diduga karena redaman rotasi kecil (`Kd` = 10 % `Kp`) dan suku `tau_G`. Setelah dicek, **membuang `tau_G` tidak menolong**: classic tetap gagal, bahkan kalau ROV mulai tepat di target tanpa arus, di MANUAL maupun STABILIZE. Jadi penyebab utamanya penguatan efektif yang terlalu besar untuk model ini (1 N perintah ≈ 3,8–5,3 N nyata di translasi).

   Karena classic sudah terbukti jalan di ROV asli, kemungkinan besar model (parameter `model.sdf`, sama dengan Gazebo) beda dari ROV asli: skala gaya & deadband thruster, redaman, momen pemulih (CoB = CoG di `model.sdf`), atau tanda heave.

   Dengan `Kd = 2√Kp` saja, classic sudah stabil di MANUAL (di STABILIZE masih gagal kecuali S4). Varian ini dimasukkan sebagai pembanding tambahan.
2. **STSMC paling konsisten.** Integral `z` menolak gaya arus, jadi galat tunak 4–7 cm di semua skenario. SMC lapisan batas tidak punya integral, sehingga di bawah arus galat tunaknya 0,24–0,60 m.
3. **Batas bawah galat ±5–10 cm datang dari sensor, bukan dari kendali.** Tag kecil (0,2 m di jarak 1,5 m) membuat geser-samping ↔ yaw dan naik-turun ↔ pitch sulit dibedakan. Derau 0,3 px saja sudah menghasilkan galat ε ±7 cm (1σ) di arah itu.
4. **Tanda heave.** `control.py` bekerja di body NED (τz + = ke bawah), sedangkan `compute_force_pwm` mengirim τz langsung ke ch3 (ArduSub: > 1500 = naik). Di simulasi dipakai `heave_sign = −1`. Di ROV asli, ini perlu dicek.

## Hasil mode STABILIZE

Galat maks / tunak [m] (`hasil/stabilize/`).

| Skenario | classic sekarang | classic Kd = 2√Kp | SMC | STSMC |
|---|---|---|---|---|
| S1 | gagal | gagal | 0,19 / 0,17 | **0,09 / 0,04** |
| S2 | gagal | gagal | 0,22 / 0,21 | **0,12 / 0,05** |
| S3 | gagal | gagal | 0,50 / 0,50 | **0,22 / 0,09** |
| S4 | gagal | 0,80 / 0,67 | 0,54 / 0,53 | **0,15 / 0,04** |

Di S1, yaw SMC tertahan ±10° karena torsi yaw-nya lebih kecil dari dead zone ch4 STABILIZE (±20 µs). Gain ATC default Ardusupri tidak berosilasi di model ini, tapi menurut catatan Zia bisa berosilasi di Gazebo.

## Yang masih asumsi

Derau dan delay kamera, penghalusan UKF (orde-1 0,15 s), derau ν, lag thruster, dan penguatan throttle ArduSub MANUAL (0,4×, diambil dari pengamatan "rc 3 1600 → motor 1540"). Penguatan throttle ini dicek ulang di Gazebo (`uji_ibvs arah`).
