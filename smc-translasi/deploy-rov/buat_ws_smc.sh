#!/bin/bash
# Buat workspace TERPISAH ~/smc_ws berisi paket ibvs_smc (controller SMC/STSMC).
# Paket ibvs lama dan workspace ROV TIDAK diubah sama sekali: skrip ini hanya MEMBACA parameter.py dari sana
# lalu menyalinnya ke paket baru, supaya nilai kamera dan ROV sama dengan yang terpasang.
#
# Pakai:  bash buat_ws_smc.sh [folder_deploy] [workspace_lama]
#   folder_deploy  = default ~/deploy-rov
#   workspace_lama = kosongkan untuk dicari otomatis (~/DU_WS, ~/rov_ws, ~/your_ws, ~/*_ws); hanya dibaca
set -e
DEP=${1:-$HOME/deploy-rov}
OLD=$2
SMC_WS=$HOME/smc_ws
[ -f "$DEP/ibvs_smc/setup.py" ] || { echo "[ERROR] $DEP/ibvs_smc tidak ada"; exit 1; }

if [ -z "$OLD" ]; then
  for w in $HOME/DU_WS $HOME/rov_ws $HOME/your_ws $HOME/*_ws $HOME/*_WS; do
    [ "$w" = "$SMC_WS" ] && continue
    if [ -d "$w/src" ] && find "$w/src" -maxdepth 4 -name parameter.py -path "*/ibvs/parameter.py" | grep -q .; then OLD=$w; break; fi
  done
fi
PAR=""
[ -n "$OLD" ] && PAR=$(find "$OLD/src" -maxdepth 4 -name parameter.py -path "*/ibvs/parameter.py" | head -1)
[ -n "$PAR" ] || { echo "[ERROR] parameter.py paket ibvs lama tidak ketemu. Beri path workspace lama sebagai argumen ke-2."; exit 1; }
echo "[INFO] workspace lama (hanya dibaca) = $OLD"
echo "[INFO] parameter.py disalin dari     = $PAR"
grep -nE "^(FX|FY|CX|CY|MAX_FORCE|MAX_MOMEN|dead_band|Z_DES) " "$PAR" || true

mkdir -p $SMC_WS/src
rm -rf $SMC_WS/src/ibvs_smc
cp -r "$DEP/ibvs_smc" $SMC_WS/src/
cp "$PAR" $SMC_WS/src/ibvs_smc/ibvs_smc/parameter.py

source /opt/ros/jazzy/setup.bash
[ -f "$OLD/install/setup.bash" ] && source "$OLD/install/setup.bash"   # untuk apriltag_msgs dll. bila dipasang di sana
cd $SMC_WS
colcon build --symlink-install
source install/setup.bash
ros2 pkg executables ibvs_smc
echo "$OLD" > $SMC_WS/.ws_lama
echo "[OK] Selesai. Paket ibvs lama tidak disentuh. Hapus semua ini cukup dengan: rm -rf $SMC_WS"
