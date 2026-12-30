#!/bin/bash
# Jalankan node ibvs_smc (paket terpisah di ~/smc_ws) dengan SMC secara bertahap di ROV fisik (mode STABILIZE disarankan).
# Rotasi (roll, pitch, yaw) DIMATIKAN di tahap 1-4: C = 0 dan rho = 0, jadi ch1/ch2/ch4 tetap ~1500
# dan STABILIZE yang menahan sikap dan heading. Yang dikendalikan SMC hanya surge, sway, heave.
#
# Pakai:  bash jalankan_smc_rov.sh <tahap> [heave_sign] [heave_bias]
#   tahap 1 : surge saja           rho = [3, 0, 0]
#   tahap 2 : surge + sway         rho = [3, 3, 0]
#   tahap 3 : + heave              rho = [3, 3, 3]
#   tahap 4 : translasi penuh      rho = [6, 6, 6]   (gain Gazebo _t2)
#   tahap 5 : + rotasi kecil       (opsional; tanda pitch belum pasti, lihat panduan)
#   stsmc   : STSMC translasi tanpa integral (k2 = 0), k1 = [1, 1, 1], rotasi mati
#   heave_sign default -1: tau_z NED (+ ke bawah) dibalik ke ch3 (> 1500 = naik).
#     Sama dengan rc.axis_sign heave = -1 di config/ibvs.yaml (branch refactor) dan Kp heave negatif di FIFISH_V2.
#     Pastikan lagi di uji kering (panduan langkah 4).
#   heave_bias default 20 (nilai kode asli).
#
# Argumen ke-4 dst diteruskan apa adanya ke node, mis. opsi estimator Zia (semua MATI bila tidak ditulis):
#   bash jalankan_smc_rov.sh 1 -1 20 -p est_komp:=true -p est_skala:=0.25
#
# Topik: kalau perception di SBC sudah memakai /rov_perception/..., topik di-remap otomatis.
#
# BERHENTI DARURAT: DISARM di QGC dulu, baru Ctrl+C di sini.
# Node juga berhenti sendiri kalau ada penerbit lain di /mavros/rc/override.
# (Ctrl+C saja tidak cukup: ArduSub masih memakai RC override terakhir sampai RC_OVERRIDE_TIME habis, default 3 s.)
TAHAP=${1:?tahap: 1 2 3 4 5 stsmc}
HS=${2:--1}
HB=${3:-20}
EXTRA=("${@:4}")
PHI="[0.2,0.2,0.2,0.2,0.2,0.2]"
case $TAHAP in
  # tahap 1-2: sumbu translasi yang belum dikendalikan diberi C = 0,001 dan rho = 0. Kolomnya ikut DLS sehingga tag
  # yang tidak di tengah tidak terbaca sebagai galat surge (simulasi 25 Des: tag geser 20 cm, jarak akhir 1,50 m,
  # bukan 2,9-4,3 m), tapi gaya di sumbu itu tetap 0 (rho = 0) dan kompensasi estimator tidak masuk ke sumbu itu.
  1) MODE=smc; C="[0.5,0.001,0.001,0.0,0.0,0.0]"; RHO="[3.0,0.0,0.0,0.0,0.0,0.0]";;
  2) MODE=smc; C="[0.5,0.5,0.001,0.0,0.0,0.0]"; RHO="[3.0,3.0,0.0,0.0,0.0,0.0]";;
  3) MODE=smc; C="[0.5,0.5,0.5,0.0,0.0,0.0]"; RHO="[3.0,3.0,3.0,0.0,0.0,0.0]";;
  4) MODE=smc; C="[0.5,0.5,0.5,0.0,0.0,0.0]"; RHO="[6.0,6.0,6.0,0.0,0.0,0.0]";;
  5) MODE=smc; C="[0.5,0.5,0.5,1.0,1.0,1.0]"; RHO="[6.0,6.0,6.0,1.2,1.2,1.2]";;
  stsmc) MODE=stsmc;;
  *) echo "tahap tidak dikenal: $TAHAP"; exit 1;;
esac

source /opt/ros/jazzy/setup.bash
SMC_WS=$HOME/smc_ws
WS=$(cat $SMC_WS/.ws_lama 2>/dev/null)          # workspace ROV lama, hanya di-source (tidak diubah)
[ -n "$WS" ] && [ -f "$WS/install/setup.bash" ] && source $WS/install/setup.bash
[ -f $SMC_WS/install/setup.bash ] || { echo "[ERROR] ~/smc_ws belum dibuat. Jalankan buat_ws_smc.sh dulu."; exit 1; }
source $SMC_WS/install/setup.bash

# --- topik: lama (/apriltag/corners) atau baru (/rov_perception/apriltag/corners) ---
REMAP=()
TOPIK=$(ros2 topic list 2>/dev/null)
if echo "$TOPIK" | grep -qx "/rov_perception/apriltag/corners"; then
  echo "[INFO] Perception memakai /rov_perception/... -> remap topik masukan ibvs2"
  REMAP=(-r /apriltag/corners:=/rov_perception/apriltag/corners
         -r /detection1:=/rov_perception/detection1
         -r /camera/imu:=/rov_perception/camera/imu)
elif echo "$TOPIK" | grep -qx "/apriltag/corners"; then
  echo "[INFO] Perception memakai topik lama /apriltag/corners"
else
  echo "[PERINGATAN] /apriltag/corners maupun /rov_perception/apriltag/corners belum terlihat."
  echo "             Nyalakan perception dulu dan arahkan kamera ke tag. Lanjut 5 s lagi, Ctrl+C untuk batal."
  sleep 5
fi
# --- intrinsik: parameter.py (salinan di smc_ws) harus sama dengan camera_info yang dipakai AprilTag ---
PAR=$SMC_WS/src/ibvs_smc/ibvs_smc/parameter.py
for CI in /rov/left/camera_info /rov_perception/left/camera_info; do
  if echo "$TOPIK" | grep -qx "$CI"; then
    K_RAW=$(timeout 5 ros2 topic echo "$CI" --once --field k 2>/dev/null)
    if [ -n "$K_RAW" ] && [ -f "$PAR" ]; then
      # K bisa tercetak "[422.639 0. 426.33 ...]" (spasi), "[422.639, 0.0, ...]" (koma) atau daftar YAML "- 422.639"
      if K_RAW="$K_RAW" python3 - "$PAR" "$CI" <<'PYEOF'
import os, re, sys
k = [float(x) for x in re.findall(r'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?', os.environ['K_RAW'])]
par = {}
for baris in open(sys.argv[1]):
    m = re.match(r'^(FX|FY|CX|CY)\s*=\s*([-+0-9.eE]+)', baris)
    if m and m.group(1) not in par:
        par[m.group(1)] = float(m.group(2))
if len(k) < 9 or len(par) < 4:
    print(f"[PERINGATAN] tidak bisa membaca K dari {sys.argv[2]} atau FX/FY/CX/CY dari parameter.py (dilewati)")
    sys.exit(0)
ci = dict(FX=k[0], FY=k[4], CX=k[2], CY=k[5])
beda = [n for n in ('FX', 'FY', 'CX', 'CY') if abs(ci[n] - par[n]) > 0.005 * abs(ci[n]) + 1e-9]
teks = ", ".join(f"{n} {par[n]:g}/{ci[n]:g}" for n in ('FX', 'FY', 'CX', 'CY'))
if beda:
    print(f"[PERINGATAN] intrinsik parameter.py/camera_info berbeda di {', '.join(beda)}: {teks}")
    sys.exit(1)
print(f"[OK] intrinsik parameter.py = {sys.argv[2]} ({teks})")
PYEOF
      then :; else
        echo "             Samakan FX/FY/CX/CY di salinan $PAR dengan nilai K di $CI (paket ibvs lama tidak perlu diubah)."
        echo "             Lanjut 5 s lagi, Ctrl+C untuk batal."; sleep 5
      fi
    fi
    break
  fi
done
for t in /mavros/imu/data /mavros/imu/data_raw; do
  echo "$TOPIK" | grep -qx "$t" || echo "[PERINGATAN] $t belum ada (MAVROS jalan? stream rate di QGC?)"
done

# --- hanya satu controller boleh menulis RC override ---
NPUB=$(ros2 topic info /mavros/rc/override 2>/dev/null | awk '/Publisher count/ {print $3}')
if [ -n "$NPUB" ] && [ "$NPUB" -gt 0 ]; then
  echo "[STOP] Sudah ada $NPUB penerbit di /mavros/rc/override (ibvs2 lama atau node lain masih jalan)."
  echo "       Matikan dulu, baru jalankan skrip ini lagi."
  exit 1
fi

echo "=== ibvs_smc controller=$MODE tahap=$TAHAP heave_sign=$HS heave_bias=$HB ==="
[ ${#EXTRA[@]} -gt 0 ] && echo "parameter tambahan: ${EXTRA[*]}"
if [ "$MODE" = "smc" ]; then
  echo "smc_C=$C  smc_rho=$RHO  smc_phi=$PHI"
  exec ros2 run ibvs_smc ibvs_smc --ros-args "${REMAP[@]}" -p controller:=smc -p heave_sign:=$HS -p heave_bias:=$HB \
       -p smc_C:="$C" -p smc_rho:="$RHO" -p smc_phi:="$PHI" -p qos_terbaru:=true -p pwm_per_N:=25.0 -p skala_translasi:="[1.8,1.8,1.8]" "${EXTRA[@]}"
else
  ST_C="[1.0,1.0,1.0,0.0,0.0,0.0]"; K1="[1.0,1.0,1.0,0.0,0.0,0.0]"; K2="[0.0,0.0,0.0,0.0,0.0,0.0]"; K3="[0.0,0.0,0.0,0.0,0.0,0.0]"
  echo "st_C=$ST_C  st_k1=$K1  st_k2=$K2  st_k3=$K3"
  exec ros2 run ibvs_smc ibvs_smc --ros-args "${REMAP[@]}" -p controller:=stsmc -p heave_sign:=$HS -p heave_bias:=$HB \
       -p st_C:="$ST_C" -p st_k1:="$K1" -p st_k2:="$K2" -p st_k3:="$K3" -p qos_terbaru:=true -p pwm_per_N:=25.0 -p skala_translasi:="[1.8,1.8,1.8]" "${EXTRA[@]}"
fi
