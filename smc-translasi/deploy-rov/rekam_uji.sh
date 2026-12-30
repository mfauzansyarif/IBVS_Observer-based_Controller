#!/bin/bash
# Rekam semua yang dibutuhkan untuk analisis SMC + estimator Zia (open-loop) setelah uji.
# Topik lama dan baru (/rov_perception/...) sama-sama dicantumkan; yang tidak ada akan diabaikan ros2 bag.
# Pakai: bash rekam_uji.sh <nama_uji>   mis. bash rekam_uji.sh tahap1_surge
NAMA=${1:-uji}
source /opt/ros/jazzy/setup.bash
OUT=$HOME/rosbag_smc_$(date +%Y%m%d_%H%M%S)_$NAMA
exec ros2 bag record -s mcap -o "$OUT" --max-cache-size 100000000 \
  /apriltag/corners /detection1 /camera/imu \
  /rov_perception/apriltag/corners /rov_perception/detection1 /rov_perception/camera/imu \
  /mavros/imu/data /mavros/imu/data_raw /mavros/rc/override /mavros/rc/out /mavros/state \
  /ibvs/torque /ibvs/nu_B_hat /ibvs/pos_hat /ibvs/error/px /ibvs/error/img /ibvs/smc/sigma_eps_z /ibvs/smc/est_zia \
  /estimator/gaya_gangguan /estimator/kecepatan /estimator/posisi /estimator/parameter /estimator/status \
  /uji/penanda /ibvs/smc/pos /mavros/battery /rosout
