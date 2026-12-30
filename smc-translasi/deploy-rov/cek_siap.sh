#!/bin/bash
# Cek pra-kolam. Jalankan di SBC SETELAH MAVROS dan perception (AprilTag) jalan, ROV DISARM, tag di depan kamera.
#   bash ~/deploy-rov/cek_siap.sh
# Yang dilakukan: memasang laju pesan MAVLink lewat layanan MAVROS (RAW_IMU 100 Hz, ATTITUDE 50 Hz,
# SERVO_OUTPUT_RAW 50 Hz; hilang lagi setiap Pixhawk dinyalakan ulang), lalu mencetak LOLOS/GAGAL.
# Skrip ini TIDAK arm, TIDAK mengubah parameter Pixhawk, TIDAK menulis ~/DU_WS atau ~/estimator_v7.
DEP=$(cd "$(dirname "$0")" && pwd)
SMC_WS=${SMC_WS:-$HOME/smc_ws}
source /opt/ros/jazzy/setup.bash
[ -f $HOME/DU_WS/install/setup.bash ] && source $HOME/DU_WS/install/setup.bash
[ -f $SMC_WS/install/setup.bash ] && source $SMC_WS/install/setup.bash
GAGAL=0
lolos() { echo "[LOLOS] $*"; }
gagal() { echo "[GAGAL] $*"; GAGAL=$((GAGAL+1)); }

echo "=== 1. laju pesan MAVLink (layanan MAVROS) ==="
for p in "27 100.0 RAW_IMU" "30 50.0 ATTITUDE" "36 50.0 SERVO_OUTPUT_RAW"; do
  set -- $p
  OUT=$(timeout 10 ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval \
        "{message_id: $1, message_rate: $2}" 2>&1)
  if echo "$OUT" | grep -qi "success=True\|success: true"; then lolos "$3 diset $2 Hz"; else gagal "$3 tidak bisa diset (MAVROS jalan?)"; fi
done
sleep 2

echo "=== 2. FCU, topik, tag, baterai (tunggu sambungan 3 s, lalu diukur 8 s) ==="
python3 - <<'PYEOF'
import time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=100)
from mavros_msgs.msg import State, RCOut
from sensor_msgs.msg import Imu, BatteryState
from geometry_msgs.msg import PolygonStamped
from std_msgs.msg import String
rclpy.init(); n = Node('cek_siap')
ts = {}; last = {}; ukur = [False]
def sub(tipe, topik):
    ts[topik] = []
    def cb(m, t=topik):
        last[t] = m
        if ukur[0]:
            ts[t].append(time.monotonic())
    n.create_subscription(tipe, topik, cb, QOS)
for tipe, t in [(State, '/mavros/state'), (Imu, '/mavros/imu/data'), (Imu, '/mavros/imu/data_raw'), (RCOut, '/mavros/rc/out'),
                (Imu, '/camera/imu'), (PolygonStamped, '/apriltag/corners'), (BatteryState, '/mavros/battery'),
                (String, '/estimator/status')]:
    sub(tipe, t)
from rclpy.executors import SingleThreadedExecutor
ex = SingleThreadedExecutor(); ex.add_node(n)
def jalan(detik):
    t_end = time.monotonic() + detik
    while time.monotonic() < t_end:
        ex.spin_once(timeout_sec=0.01)
jalan(3.0)          # discovery: sambungan ke penerbit belum tentu langsung jadi, jangan ikut dihitung
ukur[0] = True
jalan(8.0)
def laju(t):
    x = ts[t]
    return (len(x) - 1) / (x[-1] - x[0]) if len(x) >= 3 and x[-1] > x[0] else 0.0
hz = {t: laju(t) for t in ts}
hasil = []
def cek(ok, teks, wajib=True):
    hasil.append((ok or not wajib, ('[LOLOS] ' if ok else ('[GAGAL] ' if wajib else '[INFO]  ')) + teks))
s = last.get('/mavros/state')
cek(s is not None and s.connected, f"FCU terhubung ({'mode ' + s.mode if s else 'tidak ada /mavros/state'})")
cek(s is not None and not s.armed, "ROV DISARM" if (s is None or not s.armed) else "ROV SEDANG ARMED: disarm dulu")
cek(s is not None and s.mode == 'STABILIZE', f"mode STABILIZE (sekarang {s.mode if s else '?'})", wajib=False)
for t, mn in [('/mavros/imu/data', 40), ('/mavros/imu/data_raw', 80), ('/mavros/rc/out', 40), ('/camera/imu', 50)]:
    cek(hz[t] >= mn, f"{t} {hz[t]:.0f} Hz (min {mn})")
cek(hz['/apriltag/corners'] >= 10, f"tag terdeteksi: /apriltag/corners {hz['/apriltag/corners']:.0f} Hz (min 10, tag harus di depan kamera)")
if '/apriltag/corners' in last:
    z = sum(p.z for p in last['/apriltag/corners'].polygon.points) / 4
    cek(0.3 < z < 5.0, f"jarak tag {z:.2f} m")
b = last.get('/mavros/battery')
if b is None:
    cek(False, "baterai: /mavros/battery tidak ada")
else:
    v = b.voltage
    cek(v >= 15.2, f"baterai {v:.2f} V (4S: penuh 16,8 V; di bawah 15,2 V isi dulu)")
npub = n.count_publishers('/mavros/rc/override')
cek(npub == 0, f"penerbit /mavros/rc/override = {npub} (harus 0 sebelum jalankan_smc_rov.sh; ibvs2 lama atau joystick?)")
st = last.get('/estimator/status')
cek(st is not None, f"estimator Zia: {'status ' + repr(st.data) if st else 'tidak jalan (jalankan_estimator.sh, perlu untuk sesi A/B)'}", wajib=False)
for ok, teks in hasil:
    print(teks)
n.destroy_node(); rclpy.shutdown()
raise SystemExit(sum(1 for ok, _ in hasil if not ok))
PYEOF
GAGAL=$((GAGAL+$?))

echo "=== 3. disk, versi ibvs_smc, folder yang tidak boleh berubah ==="
FREE=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc '0-9')
[ "${FREE:-0}" -ge 3 ] && lolos "disk kosong ${FREE} GB" || gagal "disk kosong ${FREE} GB (min 3 GB untuk rosbag)"
SRC=$SMC_WS/src/ibvs_smc/ibvs_smc
if ros2 pkg executables ibvs_smc 2>/dev/null | grep -q ibvs_smc; then
  BEDA=""
  for f in control.py ibvs_smc_node.py estimator_pos.py; do
    cmp -s "$SRC/$f" "$DEP/ibvs_smc/ibvs_smc/$f" || BEDA="$BEDA $f"
  done
  # file yang benar-benar diimpor Python (ikut symlink-install atau salinan biasa), tanpa menjalankan node
  INST_DIR=$(python3 -c "import importlib.util as u, os; s=u.find_spec('ibvs_smc'); print(os.path.realpath(list(s.submodule_search_locations)[0]))" 2>/dev/null)
  BEDA_I=""
  if [ -n "$INST_DIR" ]; then
    for f in control.py ibvs_smc_node.py estimator_pos.py; do cmp -s "$INST_DIR/$f" "$DEP/ibvs_smc/ibvs_smc/$f" || BEDA_I="$BEDA_I $f"; done
  else
    BEDA_I="(modul ibvs_smc tidak bisa diimpor)"
  fi
  echo "[INFO]  modul ibvs_smc diimpor dari: ${INST_DIR:-?}"
  if [ -z "$BEDA" ] && [ -z "$BEDA_I" ]; then
    if grep -q setup_estimator_zia "$SRC/ibvs_smc_node.py"; then lolos "ibvs_smc terpasang = versi baru (estimator Zia, opsi mati default)"
    else lolos "ibvs_smc terpasang = versi uji kering 25 Des (tanpa estimator Zia)"; fi
  else
    gagal "ibvs_smc beda dengan ~/deploy-rov/ibvs_smc (src:${BEDA:- sama}; terpasang:${BEDA_I:- sama}) -> bash $DEP/buat_ws_smc.sh $DEP ~/DU_WS"
  fi
else
  gagal "paket ibvs_smc belum terpasang -> bash $DEP/buat_ws_smc.sh $DEP ~/DU_WS"
fi
CL=$(git -C $HOME/DU_WS/src/rov_control/IBVS_Observer-based_Controller status -s 2>/dev/null | wc -l)
echo "[INFO]  DU_WS IBVS: $CL file berubah menurut git (25 Des: 6, semuanya dari sebelum paket ini)"
echo "[INFO]  jam SBC: $(date '+%Y-%m-%d %H:%M') (tertinggal ±1 hari itu wajar)"
echo
if [ $GAGAL -eq 0 ]; then echo "=== SIAP: semua LOLOS ==="; else echo "=== BELUM SIAP: $GAGAL GAGAL (lihat di atas) ==="; fi
