# Simulasi IBVS di Gazebo: classic (sekarang) vs SMC vs STSMC

Tujuannya menjalankan rantai IBVS yang sama dengan di ROV (node `ibvs2`, UKF, `control.py`, RC override lewat MAVROS) di Gazebo + ArduSub SITL, lalu membandingkan tiga hukum kendali di skenario yang sama dengan simulasi MATLAB (`short-report/matlab-ibvs`).

Semua langkah tinggal **copy-paste**, berurutan. Panduan ini melanjutkan `Setup-Ulang-SUPRI-Ubuntu-Native.md`, jadi `ireng_sim` harus sudah jalan normal (FRAME_CONFIG 7, MOT_3..6_DIRECTION −1).

---

## Apa yang ditambahkan (dan yang tidak diubah)

| Bagian | Isi |
|---|---|
| `control.py` | Ditambah `compute_control_tau_smc`, `compute_control_tau_stsmc`, dan pemilih `compute_control`. `compute_control_tau_classic` **tidak diubah**. |
| `ibvs2.py` | Ditambah parameter `controller` (`classic`/`smc`/`stsmc`), `heave_bias`, `heave_sign`. Default-nya sama dengan perilaku lama (`classic`, 20, 1). |
| `ibvs_sim` (paket ROS 2 baru) | `kamera_virtual` (pengganti RealSense + apriltag_ros + stereo_triangulator), `imu_kamera` (pengganti IMU RealSense), launch, world dengan papan AprilTag, dan skrip uji `uji_ibvs`. |
| **Tidak diubah** | `model.sdf`, `bluerov2_underwater.world`, firmware Ardusupri, parameter ArduSub. |

**Kamera virtual.** Kamera tidak di-render di Gazebo. Posisi pojok tag dihitung dari pose ROV (ground truth Gazebo), intrinsik kamera kiri, baseline stereo, dan `T_CF_left` dari `parameter.py`. Setelah itu ditambah derau 0,3 px, delay 50 ms, laju 30 Hz, dan pemotongan di batas gambar 848×480. Z dihitung dari disparitas, sama seperti `stereo_triangulator`. Alasannya, render dua kamera bikin RAM laptop berat dan butuh GUI, padahal yang diuji di sini hukum kendalinya. Hasilnya, Gazebo bisa jalan tanpa GUI (`headless`).

**IMU kamera.** Diambil dari IMU SITL (`/mavros/imu/data_raw`), diputar ke frame IMU kamera (kebalikan dari `ibvs2.cb_camera_imu`), lalu ditambah derau dan bias.

**Papan AprilTag** ditaruh supaya pose awal ROV (0, 0, −2) = pose tujuan IBVS (tag 1,5 m di depan kamera). Jadi skenario "tahan" mulai dari pose tujuan, dan skenario "konvergen" mulai dari offset.

**Mode ArduSub: MANUAL.** `control.py` mengeluarkan τ 6-DOF (termasuk roll/pitch/yaw), jadi semua kanal diteruskan ke mixer apa adanya. Mode STABILIZE tidak dipakai di uji ini supaya SMC attitude firmware tidak ikut campur di perbandingan.

**MAVROS langsung ke SITL (tcp 5762)**, tidak lewat MAVProxy, supaya tidak ada delay. MAVProxy tetap jalan di 5760 untuk melihat log, tapi **jangan ketik apa-apa di konsol MAVProxy selama uji**.

---

## Langkah 0: Ambil file

Download `ibvs_gazebo.zip` dari chat (atau dari folder project `gazebo/ibvs-stsmc/`) ke `~/Downloads`, lalu:

```bash
mkdir -p ~/ibvs_ws/src && cd ~/ibvs_ws/src && unzip -o ~/Downloads/ibvs_gazebo.zip && ls
```

Harus ada `IBVS`, `ibvs_sim`, dan `jalankan_sim_ibvs.sh`.

## Langkah 1: ROS 2 Jazzy + paket (sekali saja)

Cek dulu apakah ROS 2 sudah ada:

```bash
ls /opt/ros
```

Kalau keluar `jazzy`, lewati kotak berikut. Kalau `No such file`, install ROS 2 Jazzy:

```bash
sudo apt install -y software-properties-common curl && sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb && sudo apt update
```

Lalu paket yang dipakai (jalankan walaupun ROS sudah ada):

```bash
sudo apt install -y ros-jazzy-ros-base ros-jazzy-mavros ros-jazzy-ros-gz-bridge ros-jazzy-apriltag-msgs ros-jazzy-cv-bridge python3-colcon-common-extensions python3-matplotlib
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
```

(Yang kedua wajib; tanpa itu MAVROS langsung mati.)

## Langkah 2: Build workspace

```bash
cd ~/ibvs_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash && ros2 pkg executables ibvs_sim && ros2 pkg executables ibvs
```

Harus keluar `ibvs_sim imu_kamera`, `ibvs_sim kamera_virtual`, `ibvs_sim uji_ibvs`, dan `ibvs ibvs2`.

## Langkah 3: Terminal 1, jalankan Gazebo + SITL

Terminal 1 **jangan di-source ROS** (venv Python 3.11 SITL bisa bentrok dengan Python ROS). Buka terminal baru:

```bash
bash ~/ibvs_ws/src/jalankan_sim_ibvs.sh headless
```

Pakai `gui` sebagai ganti `headless` kalau mau lihat Gazebo (sesi pendek saja). Tunggu sampai muncul prompt MAVProxy (`MANUAL>` atau `STABILIZE>`). Setelah itu jangan ketik apa-apa di terminal ini.

## Langkah 4: Terminal 2, jembatan ROS

```bash
source /opt/ros/jazzy/setup.bash && source ~/ibvs_ws/install/setup.bash && ros2 launch ibvs_sim sim_ibvs.launch.py
```

Biarkan jalan. Di log harus ada `Tag di world: xyz=[ 1.6904  0.1097 -2.1388]` dan MAVROS `CON: Got HEARTBEAT`.

## Langkah 5: Terminal 3, cek

```bash
source /opt/ros/jazzy/setup.bash && source ~/ibvs_ws/install/setup.bash && ros2 run ibvs_sim uji_ibvs cek
```

Harus ada empat baris `[OK]`, dan `tag terlihat = True`. Pose ROV terhadap pose tujuan harus kecil (beberapa cm). Kalau ada `[GAGAL]`, lihat tabel di bawah.

## Langkah 6: Cek arah kanal (±1 menit, sekali saja)

```bash
ros2 run ibvs_sim uji_ibvs arah
```

Skrip ini mengatur MANUAL, arm, memberi 1600 di tiap kanal selama 2 detik, mengukur arah gerak dari ground truth, lalu disarm. Yang diharapkan:

- ch5 surge, ch6 sway, ch4 yaw, ch2 roll, ch1 pitch: **sesuai**
- ch3 heave: **TERBALIK**. Ini memang yang diduga (lihat catatan heave di bawah), dan sudah ditangani `heave_sign -1` di skrip uji.

**Kirim ke aku** output langkah ini kalau ada kanal lain yang TERBALIK.

## Langkah 7: Uji satu kendali dulu (±1 menit)

```bash
ros2 run ibvs_sim uji_ibvs uji --kendali stsmc --skenario S1
```

Alurnya: arus 0 → MANUAL → teleport ROV ke pose awal → jalankan `ibvs2` dengan `controller:=stsmc` → arm → rekam 40 s → disarm → matikan `ibvs2`. Di akhir keluar baris `HASIL ...`, dan file CSV + PNG di `~/hasil_uji_ibvs/`.

## Langkah 8: Semua (±12–15 menit)

```bash
ros2 run ibvs_sim uji_ibvs semua
```

Isinya 3 kendali × 4 skenario. Ringkasannya ada di `~/hasil_uji_ibvs/ringkasan.csv`.

### Mode STABILIZE

Semua perintah `uji` dan `semua` bisa ditambah `--mode STABILIZE` (default MANUAL). Saran: cek classic di STABILIZE dulu, karena di simulasi MATLAB classic gagal di kedua mode padahal di ROV asli jalan.

```bash
ros2 run ibvs_sim uji_ibvs uji --kendali classic --skenario S1 --mode STABILIZE
ros2 run ibvs_sim uji_ibvs semua --mode STABILIZE
```

Nama file hasil ikut memuat mode, jadi hasil MANUAL tidak tertimpa. Catatan Zia: gain ATC default bisa berosilasi di Gazebo. Kalau ROV goyang terus di STABILIZE bahkan tanpa IBVS, itu dari attitude controller, bukan dari `control.py`.

**Kirim ke aku:** `ringkasan.csv`, semua PNG di `~/hasil_uji_ibvs/`, dan kalau ada yang aneh, file `ibvs2_<kendali>_<skenario>.log`.

## Selesai

Ctrl+C di terminal 2 dan 1, lalu:

```bash
killall -9 ardusub sim_vehicle.py mavproxy.py gz ruby xterm 2>/dev/null; echo selesai
```

---

## Skenario (sama dengan MATLAB)

| | Isi |
|---|---|
| S1 | Mulai dari offset: 0,4 m lebih jauh dari tag, 0,25 m ke kanan, 0,15 m lebih dalam, yaw 10°. Tanpa arus, 40 s. |
| S2 | Tahan di pose tujuan, arus 0,5 m/s ke samping (kanan ROV), naik dalam 3 s mulai t = 5 s, 50 s. |
| S3 | Sama, arus 0,5 m/s ke arah tag. |
| S4 | Sama, arus 0,3 m/s ke bawah. |

Metrik (dari ground truth Gazebo): `e_max`, `e_rms` (S1: setelah 15 s; S2–S4: sejak arus menyala), `e_ss` (rata-rata 10 s terakhir), `a_max` (sudut maks), `t_set` (waktu masuk 5 cm dan 3°), `px` (galat piksel RMS), `riak_tau` (riak perintah gaya), `tag_terlihat`.

## Catatan penting

1. **Tanda heave.** `control.py` bekerja di body NED (τz positif = ke bawah), tapi `compute_force_pwm` langsung memetakan τz ke ch3, padahal di ArduSub ch3 > 1500 = naik. Di Gazebo ini membuat heave lari. Di simulasi dipakai `heave_sign -1`. Di ROV asli, ini perlu dicek bareng yang pegang kode IBVS: bisa jadi arah motor di Pixhawk asli memang dibalik, bisa juga belum ketahuan.
2. **`heave_bias`** di kode asli +20 µs, untuk mengimbangi daya apung ROV asli. Model Gazebo hampir netral, jadi di simulasi dipakai 0.
3. **Skala gaya.** `force_to_pwm` memakai 15 µs/N. Di Gazebo, 1 N perintah jadi kira-kira 3,8 N di surge, 5,3 N di sway, dan sekitar 1 N·m di rotasi. Ketiga kendali kena skala yang sama.
4. **Tanpa momen pemulih.** Di model Gazebo, pusat apung = pusat massa, jadi roll/pitch hanya ditahan oleh kendali IBVS.
5. UKF yang dipakai adalah UKF asli (`estimator_pos.py`), bukan versi sederhana seperti di MATLAB.

## Kalau ada error

| Pesan | Coba |
|---|---|
| `Belum ada pose dari /gz/dynamic_pose` | Cek `gz topic -l \| grep dynamic_pose`. Kalau nama world beda, tambahkan `world:=<nama>` di launch dan `--world <nama>` di uji. |
| `MAVROS belum terhubung` | SITL belum sampai prompt MAVProxy, atau port 5762 dipakai program lain (tutup QGC/skrip lain). |
| `Tidak bisa arm` | Lihat pesan `PreArm:` di terminal 1, kirim ke aku. |
| `Tidak bisa masuk mode MANUAL` | Sama seperti di atas. |
| RC override tidak berefek (ROV diam waktu `arah`) | Di MAVProxy (terminal 1): `param show SYSID_MYGCS` harus 255. |
| `Waktu simulasi tidak maju` | Bridge `/clock` belum jalan. Cek `ros2 topic hz /clock`. |
| Tag hilang di awal S1 | Kirim PNG-nya. Offset bisa dikecilkan di `SKENARIO` dalam `uji_ibvs.py`. |
