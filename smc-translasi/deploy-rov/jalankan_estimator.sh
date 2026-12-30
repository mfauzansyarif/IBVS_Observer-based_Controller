#!/bin/bash
# Jalankan estimator Zia (~/estimator_v7/estimator, TIDAK diubah) dengan config thruster ROV asli (frame UDIN).
# Estimator hanya berlangganan /mavros/imu/data, /mavros/rc/out, /apriltag/corners dan hanya menerbitkan /estimator/*.
# Ia TIDAK menulis /mavros/rc/override.
# Butuh: SERVO_OUTPUT_RAW (id 36) 50 Hz dan ATTITUDE (id 30) 50 Hz diset di MAVROS/QGC (lihat panduan darat langkah 2).
EST=${EST:-$HOME/estimator_v7/estimator}
DEP=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
[ -f "$EST/ukf_gangguan_node.py" ] || { echo "[ERROR] $EST/ukf_gangguan_node.py tidak ada"; exit 1; }
python3 -c "import scipy" 2>/dev/null || { echo "[ERROR] scipy belum terpasang di SBC (sudo apt install python3-scipy)"; exit 1; }
for t in /mavros/rc/out /mavros/imu/data; do
  ros2 topic list | grep -qx $t || echo "[PERINGATAN] $t belum ada (MAVROS jalan? stream SERVO_OUTPUT_RAW/ATTITUDE sudah diset?)"
done
cd "$EST" && exec python3 ukf_gangguan_node.py --ros-args \
  --params-file config/rov_supri_kolam.yaml \
  --params-file "$DEP/estimator-config/rov_supri_kolam_udin.yaml"
