#!/bin/bash
# Gazebo (world IBVS dengan papan AprilTag) + ArduSub SITL.
# Pakai di terminal yang TIDAK di-source ROS:
#   bash ~/ibvs_ws/src/jalankan_sim_ibvs.sh headless   (tanpa GUI, hemat RAM)
#   bash ~/ibvs_ws/src/jalankan_sim_ibvs.sh gui
MODE=${1:-headless}
SHARE=$HOME/ibvs_ws/install/ibvs_sim/share/ibvs_sim
WORLD=$SHARE/worlds/bluerov2_ibvs.world
[ -f "$WORLD" ] || { echo "[ERROR] $WORLD tidak ada. Sudah colcon build di ~/ibvs_ws?"; exit 1; }

# sama dengan .bashrc (Setup Ulang langkah 6) + model papan AprilTag
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH}
export GZ_SIM_RESOURCE_PATH=$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:$HOME/supri_gz/models:$HOME/supri_gz/worlds:$SHARE/models:${GZ_SIM_RESOURCE_PATH}
unset PYTHONPATH AMENT_PREFIX_PATH   # jangan campur Python ROS dengan venv SITL

killall -9 ardusub sim_vehicle.py mavproxy.py gz ruby 2>/dev/null; sleep 1
cd ~/supri_gz/worlds || exit 1
if [ "$MODE" = "gui" ]; then
    gz sim -v2 -r "$WORLD" &
else
    gz sim -v2 -s -r "$WORLD" &
fi
GZ_PID=$!
echo "[SYSTEM] Gazebo ($MODE) jalan, tunggu 8 s..."
sleep 8
kill -0 $GZ_PID 2>/dev/null || { echo "[ERROR] Gazebo crash."; exit 1; }

echo "[SYSTEM] ArduSub SITL (folder ArduSub, eeprom sama dengan ireng_sim)..."
cd ~/Ardusupri/ArduSub || exit 1
source ~/Ardusupri/sitl_venv/bin/activate
python ~/Ardusupri/Tools/autotest/sim_vehicle.py -v ArduSub -f JSON -L RATBeach --out=udp:127.0.0.1:14550
kill $GZ_PID 2>/dev/null
