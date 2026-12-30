#!/usr/bin/env python3 -> with Camera IMU
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy)
import numpy as np

from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PolygonStamped, TwistStamped, WrenchStamped, PointStamped
from std_msgs.msg import Float32MultiArray, Int16MultiArray, String
from geometry_msgs.msg import Vector3Stamped
from mavros_msgs.msg import OverrideRCIn
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Imu
from cv_bridge import CvBridge

from .parameter import *

from .control import IBVS_Controller
from .estimator_pos import UKF_Estimator

class IBVSRCController(Node):
    def __init__(self):
        super().__init__("IBVS_SMC_Controller")

        self.bridge = CvBridge()
        imu_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=25)
        # --- tambahan 28 Des: node satu thread jenuh oleh UKF (rc/override ~8 Hz). Default MATI = perilaku lama ---
        # qos_terbaru: antrean 1 pesan (selalu data terbaru, bukan antrean basi 125-250 ms)
        # ukf_gabung_dt: lewati predict UKF bila jarak waktu < nilai ini [s]; waktu tidak hilang (predict berikut menutup seluruh dt)
        self.qos_terbaru = bool(self.declare_parameter('qos_terbaru', False).value)
        self.ukf_gabung_dt = float(self.declare_parameter('ukf_gabung_dt', 0.0).value)
        sensor_qos = qos_profile_sensor_data
        if self.qos_terbaru:
            imu_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)
            sensor_qos = imu_qos
        self.get_logger().warn(f'qos_terbaru = {self.qos_terbaru}, ukf_gabung_dt = {self.ukf_gabung_dt}')
        
        # ---------------- Subscribers ----------------
        self.sub_corners    = self.create_subscription(PolygonStamped, "/apriltag/corners", self.cb_corners, sensor_qos)
        self.sub_detection  = self.create_subscription(AprilTagDetectionArray, "/detection1", self.cb_detection_left, sensor_qos)
        self.fcu_att_sub    = self.create_subscription(Imu, '/mavros/imu/data', self.cb_fcu_att, sensor_qos)
        self.camera_imu_sub = self.create_subscription(Imu, '/camera/imu', self.cb_camera_imu, imu_qos)
        self.fcu_imu_sub    = self.create_subscription(Imu, '/mavros/imu/data_raw', self.cb_fcu_imu, imu_qos)
        self.slam_vel_sub   = self.create_subscription(TwistStamped, "/orb_slam3/velocity", self.cb_slam_vel, qos_profile_sensor_data)

        # ---------------- Publishers ----------------
        self.rc_override_pub = self.create_publisher(OverrideRCIn, "/mavros/rc/override", 10)

        self.slam_vel_pub = self.create_publisher(TwistStamped, "/slam/velocity", 30)
        self.nu_B_hat_pub = self.create_publisher(TwistStamped, "/ibvs/nu_B_hat", 30)
        self.pos_hat_pub  = self.create_publisher(PointStamped, "/ibvs/pos_hat", 30)
        self.torque_pub   = self.create_publisher(WrenchStamped, "/ibvs/torque", 30)

        self.ukf_data_pub = self.create_publisher(Float32MultiArray, "/ibvs/ukf/data", 30)
        self.err_px_pub   = self.create_publisher(Float32MultiArray, "/ibvs/error/px", 30)
        self.err_no_pub   = self.create_publisher(Float32MultiArray, "/ibvs/error/no", 30)
        self.err_img_pub  = self.create_publisher(Float32MultiArray, "/ibvs/error/img", 30)
        self.sigma_pub    = self.create_publisher(Float32MultiArray, "/ibvs/smc/sigma_eps_z", 30)   # tambahan

        self.declare_state()
        self.current_pwm = [1500] * 18


        # ---------- Desired Tag Configuration ----------
        self.desired_pts, R = self.desired_corners(Z_DES=Z_DES, pitch_deg=PITCH_DES_DEG, yaw_deg=YAW_DES_DEG, roll_deg=ROLL_DES_DEG)
        self.desired_normal = R @ np.array([0.0, 0.0, 1.0])

        p0, p1 = self.desired_pts[3], self.desired_pts[2]
        self.desired_roll = np.arctan2(p1[1] - p0[1], p1[0] - p0[0])
        self.desired_pitch = np.arctan2(-self.desired_normal[1], self.desired_normal[2])
        self.desired_yaw = np.arctan2(self.desired_normal[0], self.desired_normal[2])


        # ---------- UKF Parameter ----------
        self.N = 4 
        self.n_dim = 3 * self.N if self.matrix_3d else 2 * self.N
        self.n_cam = self.n_dim

        self.ukf_state = self.n_cam + 31

        self.pN_hat   = np.zeros((3,1))
        self.nu_B_hat = np.zeros((6,1))
        self.nu_C_hat = np.zeros((6,1))
        self.tau_ukf  = np.zeros((6,1))
        self.b_a_hat  = np.zeros((3,1))
        self.b_g_hat  = np.zeros((3,1))

        self.shared = Shared_State()
        self.geometry = IBVS_Geometry(N=self.N, matrix_3d=self.matrix_3d,)           

        self.estimator = UKF_Estimator(
            shared=self.shared,
            nx=self.ukf_state,
            feature_dim=self.n_dim,
            N=self.N,
            matrix_3d=self.matrix_3d,
            matrix_delta=self.matrix_delta,
            stereo_cam=self.stereo_cam,
            use_fossen=self.ukf_fossen,
            logger=self.get_logger(),)

        self.controller = IBVS_Controller(
            shared=self.shared, 
            N=self.N,
            matrix_3d=self.matrix_3d,
            use_dls=self.control_dls, 
            matrix_delta=self.matrix_delta,)
        self.controller.z_rata = bool(self.get_parameter('z_rata').value)
        self.get_logger().warn(f'z_rata = {self.controller.z_rata}')
        for g, v in getattr(self, '_gain_override', {}).items():
            setattr(self.controller, g, v)
            self.get_logger().warn(f'gain {g} = {v.tolist()}')
        self.setup_estimator_zia()

    def stamp_to_sec(self, stamp):
        return (float(stamp.sec) + float(stamp.nanosec) * 1e-9)

    def get_node_time_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def declare_state(self):
        # ---------------------- System Flags ----------------------
        self.declare_parameter('matrix_3d', True)
        self.declare_parameter('matrix_delta', False)
        self.declare_parameter('control_dls', True)
        self.declare_parameter('stereo_cam', False)
        self.declare_parameter('ukf_fossen', False)
        # --- tambahan: pilih hukum kendali dan jalur PWM (default = perilaku lama) ---
        self.declare_parameter('controller', 'classic')   # classic | smc | stsmc
        self.declare_parameter('heave_bias', 20)          # control.py: +20 us di ch3
        self.declare_parameter('heave_sign', 1)
        self.declare_parameter('z_rata', True)           # Z 4 pojok dirata-rata di SMC/STSMC (perbaikan ROV 25 Des)
        self.declare_parameter('yaw_dz', 0)              # kompensasi dead zone ch4 STABILIZE [us], 0 = mati
        # --- 28 Des kolam: skala PWM (dulu diubah lewat sed: F*25 dan tau[0:3]*1.8) dan yaw dari posisi tag di gambar ---
        self.declare_parameter('pwm_per_N', 15.0)                 # us per N perintah (kode asli 15)
        self.declare_parameter('skala_translasi', [1.0, 1.0, 1.0])  # pengali tau surge, sway, heave sebelum PWM
        self.declare_parameter('yaw_tag', False)                  # ch4 dari sudut horizontal pusat tag (STABILIZE = perintah laju yaw)
        self.declare_parameter('yaw_tanda', 1)                    # +1: tag di kanan gambar -> ch4 > 1500 (putar kanan). -1 membalik
        self.declare_parameter('yaw_kp', 1.0)                     # us per derajat sudut tag (di luar dead zone)
        self.declare_parameter('yaw_db_deg', 2.0)                 # |sudut| < ini -> ch4 1500
        self.declare_parameter('yaw_maks', 40)                    # batas |ch4 - 1500| sebelum tambahan yaw_dz [us]
        # 29 Des: yaw_mode 'bidang' = sejajarkan ROV dengan bidang tag (selisih Z sisi kanan - kiri), sway yang menengahkan
        self.declare_parameter('yaw_mode', 'sudut')               # 'sudut' (lama: hadapkan ke pusat tag) | 'bidang'
        self.declare_parameter('yaw_kp_bidang', 1.0)              # us per derajat kemiringan bidang tag
        self.declare_parameter('yaw_db_bidang', 3.0)              # |kemiringan tersaring| < ini -> 0
        self.declare_parameter('yaw_maks_bidang', 30)             # batas |ch4 - 1500| dari kemiringan [us]
        self.declare_parameter('yaw_tau_bidang', 1.0)             # konstanta waktu saringan kemiringan [s]
        self.declare_parameter('yaw_batas_tag', 20.0)             # pengaman: |sudut tag| > ini -> ikut putar ke arah tag
        self.declare_parameter('yaw_kb', 2.0)                     # us per derajat di atas yaw_batas_tag
        # Override gain SMC/STSMC tanpa ubah kode (6 angka: x y z roll pitch yaw). Kosong = default control.py.
        self._gain_names = ['smc_C', 'smc_rho', 'smc_phi', 'st_C', 'st_k1', 'st_k2', 'st_k3', 'st_zmax']
        for g in self._gain_names:
            self.declare_parameter(g, [0.0])           # 1 = seperti kode asli; -1 = tau_z NED (+bawah) dibalik ke ch3 (+naik)

        self.matrix_3d    = self.get_parameter('matrix_3d').value
        self.matrix_delta = self.get_parameter('matrix_delta').value
        self.control_dls  = self.get_parameter('control_dls').value
        self.stereo_cam   = self.get_parameter('stereo_cam').value
        self.ukf_fossen   = self.get_parameter('ukf_fossen').value
        self.controller_mode = str(self.get_parameter('controller').value).lower()
        self.heave_bias   = int(self.get_parameter('heave_bias').value)
        self.heave_sign   = int(self.get_parameter('heave_sign').value)
        self.yaw_dz       = int(self.get_parameter('yaw_dz').value)
        gp = lambda k: self.get_parameter(k).value
        self.pwm_per_N = float(gp('pwm_per_N'))
        self.skala_translasi = np.array(list(gp('skala_translasi')), float).reshape(-1)[:3]
        self.yaw_tag, self.yaw_tanda = bool(gp('yaw_tag')), (1 if int(gp('yaw_tanda')) >= 0 else -1)
        self.yaw_kp, self.yaw_db_deg, self.yaw_maks = float(gp('yaw_kp')), float(gp('yaw_db_deg')), int(gp('yaw_maks'))
        self.yaw_mode = str(gp('yaw_mode')).lower()
        self.yaw_kp_b, self.yaw_db_b = float(gp('yaw_kp_bidang')), float(gp('yaw_db_bidang'))
        self.yaw_maks_b, self.yaw_tau_b = int(gp('yaw_maks_bidang')), float(gp('yaw_tau_bidang'))
        self.yaw_batas_tag, self.yaw_kb = float(gp('yaw_batas_tag')), float(gp('yaw_kb'))
        self.yaw_miring_f, self.yaw_t_last, self.yaw_t_log = None, None, -1e9
        self.get_logger().warn(f'yaw_mode = {self.yaw_mode} (bidang: kp {self.yaw_kp_b} us/deg, db {self.yaw_db_b} deg, '
                               f'maks {self.yaw_maks_b} us, tau {self.yaw_tau_b} s, pengaman sudut tag {self.yaw_batas_tag} deg)')
        self.get_logger().warn(f'PWM: pwm_per_N = {self.pwm_per_N}, skala_translasi = {self.skala_translasi.tolist()}; '
                               f'yaw_tag = {self.yaw_tag} (tanda {self.yaw_tanda}, kp {self.yaw_kp} us/deg, db {self.yaw_db_deg} deg, '
                               f'maks {self.yaw_maks} us, yaw_dz {self.yaw_dz} us)')
        self._gain_override = {}           # dipasang ke controller setelah controller dibuat
        for g in self._gain_names:
            v = list(self.get_parameter(g).value)
            if len(v) == 6:
                self._gain_override[g] = np.array(v, dtype=float)
            elif v != [0.0]:
                self.get_logger().error(f'gain {g} harus 6 angka, diabaikan: {v}')
        if self.controller_mode not in ('classic', 'smc', 'stsmc'):
            raise ValueError(f"controller harus classic/smc/stsmc, bukan {self.controller_mode}")

        self.use_camera_ukf = True
        self.tag_was_initialized = False
        self.reset_on_reacquire = False
        
        # ------------------------ Timestamps -----------------------
        self.last_tag_time = None
        self.last_ukf_time = None
        self.last_fcu_imu_time = None
        self.last_cam_imu_time = None
        self.attitude_time = None
        self.q_fcu_latest = None
        self.q_fcu_latest_time = None
        self.last_camera_time = None
        self.control_dt = None

        # -------------------------- Timers --------------------------
        self.camera_imu_fcu_timeshift = 0.0070266278004497695
        self.camera_imu_cam_timeshift = -0.0011277133958297952
        self.TAG_TIMEOUT = 0.5  # seconds
        self.create_timer(0.1, self.tag_watchdog)
        self.create_timer(1.0/25.0, self.publish_rc)

        # ------------------------- Variables ------------------------
        self.detected_uv_left = None
        self.latest_distance_mean = None
        self.e_norm_left = None
        self.e_pixel_left = None
        self.last_camera_innovation = None

        self.get_logger().info(
            f"IBVS {'3D' if self.matrix_3d else '2D'} matrix framework "
            f"with {'delta' if self.matrix_delta else 'depth'} variable. "
            f"Control using {'DLS' if self.control_dls else 'Non-DLS'} "
            f"of {'Stereo' if self.stereo_cam else 'non-stereo'} cam "
            f"with FCU-CAM UKF using {'Fossen' if self.ukf_fossen else 'IMU'} model. "
            f"Controller = {self.controller_mode}, heave_bias = {self.heave_bias}, heave_sign = {self.heave_sign}.")

    # =========================================================
    def reset_state(self):
        self.controller.reset()
        self.estimator.reset()

        self.shared.last_distance = None
        self.shared.camera_measurement_valid = False
        self.last_camera_innovation = None

        self.get_logger().info("IBVS State variables successfully reset.")

    # =========================================================
    #  Estimator Zia (opsional, SEMUA MATI secara default -> perilaku sama dengan versi uji kering 25 Des)
    # =========================================================
    def setup_estimator_zia(self):
        P = self.declare_parameter
        P('est_komp', False)        # tau_total = tau - est_skala * F_d (hanya DOF translasi yang aktif)
        P('est_kecepatan', False)   # pakai kecepatan linear estimator Zia untuk sigma dan u_eq
        P('est_model', False)       # pakai nominal translasi Zia (M, DL, DQ) x est_skala untuk u_eq
        P('est_skala', [0.0, 0.0, 0.0])   # N perintah per 1 N nyata, per sumbu x y z (hasil hitung_skala.py). 0 = belum dikalibrasi
        P('est_batas', 3.0)         # batas |kompensasi| per sumbu [N perintah]
        P('est_timeout', 0.5)       # data estimator lebih tua dari ini [s] -> diabaikan (28 Des: 0.3 -> 0.5, putaran node ~125-200 ms)
        P('est_timeout_status', 1.0)  # status 'ok' berlaku selama ini [s] sejak pesan status terakhir
        P('est_topik', '/estimator')
        P('est_M', [40.099, 41.779, 67.359])   # nominal rov_supri_kolam.yaml (26,039 kg + massa tambah)
        P('est_DL', [36.18, 11.66, 30.44])
        P('est_DQ', [25.56, 199.29, 122.72])
        g = lambda n: self.get_parameter(n).value
        self.est_komp, self.est_kec, self.est_model = bool(g('est_komp')), bool(g('est_kecepatan')), bool(g('est_model'))
        sk = np.array(list(g('est_skala')), float).reshape(-1)
        self.est_skala = np.full(3, sk[0]) if sk.size == 1 else sk[:3] if sk.size >= 3 else np.zeros(3)
        self.est_batas, self.est_timeout = float(g('est_batas')), float(g('est_timeout'))
        self.est_timeout_st = float(g('est_timeout_status'))
        if (self.est_komp or self.est_model) and not np.all(self.est_skala > 0.0):
            self.get_logger().error('est_komp/est_model butuh est_skala > 0 di ketiga sumbu (hasil hitung_skala.py). Keduanya DIMATIKAN.')
            self.est_komp = self.est_model = False
        if (self.est_komp or self.est_kec or self.est_model) and self.controller_mode not in ('smc', 'stsmc'):
            self.get_logger().error('opsi est_* hanya untuk controller smc/stsmc. DIMATIKAN.')
            self.est_komp = self.est_kec = self.est_model = False
        self.est_Fd = None; self.est_v = None; self.est_status = ''
        self.est_t_Fd = self.est_t_v = self.est_t_st = -1e9
        self.est_aktif_terakhir = None
        if self.est_komp or self.est_kec or self.est_model:
            t = str(g('est_topik')).rstrip('/')
            self.create_subscription(Vector3Stamped, t + '/gaya_gangguan', self.cb_est_Fd, 1 if getattr(self, 'qos_terbaru', False) else 10)
            self.create_subscription(TwistStamped, t + '/kecepatan', self.cb_est_v, 1 if getattr(self, 'qos_terbaru', False) else 10)
            self.create_subscription(String, t + '/status', self.cb_est_st, 1 if getattr(self, 'qos_terbaru', False) else 10)
            self.komp_pub = self.create_publisher(Float32MultiArray, '/ibvs/smc/est_zia', 30)
            if self.est_model:
                s_ = self.est_skala
                self.controller.model_luar = dict(M=s_*np.array(g('est_M'), float), DL=s_*np.array(g('est_DL'), float),
                                                  DQ=s_*np.array(g('est_DQ'), float))
            if self.est_komp and self.heave_bias != 0:
                self.get_logger().warn('est_komp menyala dan heave_bias != 0: F_d Zia sudah memuat selisih apung (dB). '
                                       'Bila heave aktif, pertimbangkan heave_bias:=0 agar apung tidak dikompensasi dua kali.')
        self.get_logger().warn(f'estimator Zia: komp={self.est_komp}, kecepatan={self.est_kec}, model={self.est_model}, '
                               f'skala={self.est_skala.tolist()}, batas={self.est_batas} N, timeout={self.est_timeout} s, timeout status={self.est_timeout_st} s')

    def cb_est_Fd(self, msg):
        self.est_Fd = np.array([msg.vector.x, msg.vector.y, msg.vector.z], float); self.est_t_Fd = self.get_node_time_sec()

    def cb_est_v(self, msg):
        self.est_v = np.array([msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z], float); self.est_t_v = self.get_node_time_sec()

    def cb_est_st(self, msg):
        self.est_status = msg.data; self.est_t_st = self.get_node_time_sec()

    def yaw_dari_tag(self):
        """ch4 dari sudut horizontal pusat tag. Kamera: u ke kanan = sumbu y badan (kanan); ch4 > 1500 = putar kanan."""
        e = np.asarray(self.e_pixel_left, dtype=float).reshape(-1)
        k = 3 if self.matrix_3d else 2
        du = float(np.mean(e[0::k]))                  # pusat tag - pusat target [px], + = tag di kanan gambar
        sudut = float(np.degrees(np.arctan2(du, FX)))
        self.yaw_sudut = sudut
        if self.yaw_mode == 'bidang' and self.matrix_3d:
            # urutan pojok (desired_corners): P1 (-h,+h) dan P4 (-h,-h) = sisi KIRI gambar, P2 dan P3 = sisi KANAN.
            # kanan lebih jauh (miring > 0) -> ROV di kiri garis normal tag -> putar KIRI (ch4 < 1500), sway menengahkan tag.
            eZ = e[2::3]
            miring = float(np.degrees(np.arctan2(0.5 * (eZ[1] + eZ[2]) - 0.5 * (eZ[0] + eZ[3]), TAG_SIZE)))
            t = self.get_node_time_sec()
            if self.yaw_miring_f is None or self.yaw_t_last is None or t - self.yaw_t_last > 1.0:
                self.yaw_miring_f = miring
            else:
                h = max(t - self.yaw_t_last, 1e-3)
                self.yaw_miring_f += (miring - self.yaw_miring_f) * h / (self.yaw_tau_b + h)
            self.yaw_t_last = t
            mf = self.yaw_miring_f
            cmd = -self.yaw_kp_b * mf if abs(mf) > self.yaw_db_b else 0.0
            cmd = float(np.clip(cmd, -self.yaw_maks_b, self.yaw_maks_b))
            if abs(sudut) > self.yaw_batas_tag:        # pengaman: tag dekat tepi -> putar ke arah tag
                cmd += self.yaw_kb * np.sign(sudut) * (abs(sudut) - self.yaw_batas_tag)
            ch4 = int(1500 + self.yaw_tanda * np.clip(cmd, -self.yaw_maks, self.yaw_maks))
            if t - self.yaw_t_log > 1.0:
                self.yaw_t_log = t
                self.get_logger().info(f'yaw bidang: miring {miring:+.1f} deg (saring {mf:+.1f}), sudut tag {sudut:+.1f} deg, ch4 {ch4}')
            return ch4
        if abs(sudut) < self.yaw_db_deg:
            return 1500
        return int(1500 + self.yaw_tanda * np.clip(self.yaw_kp * sudut, -self.yaw_maks, self.yaw_maks))

    def apply_estimator_zia(self):
        """Isi controller.komp_Fd / v_luar tiap langkah. Data basi atau status bukan 'ok' -> None (kembali ke perilaku asli)."""
        if not (self.est_komp or self.est_kec or self.est_model):
            return
        now = self.get_node_time_sec()
        ok = self.est_status == 'ok' and (now - self.est_t_st) < self.est_timeout_st
        komp_ok = ok and self.est_komp and self.est_Fd is not None and (now - self.est_t_Fd) < self.est_timeout \
            and np.all(np.isfinite(self.est_Fd))
        v_ok = ok and self.est_kec and self.est_v is not None and (now - self.est_t_v) < self.est_timeout \
            and np.all(np.isfinite(self.est_v))
        if komp_ok:
            komp = np.clip(self.est_skala * self.est_Fd, -self.est_batas, self.est_batas)
            # hanya sumbu yang benar-benar dikendalikan (gain switching != 0). Sumbu dengan C kecil tapi rho = 0
            # (tahap 1-2: kolom ikut DLS saja) tidak boleh menerima kompensasi.
            c = self.controller
            dikendali = (np.asarray(c.smc_rho)[:3] != 0) if self.controller_mode == 'smc' else \
                ((np.asarray(c.st_k1)[:3] != 0) | (np.asarray(c.st_k2)[:3] != 0))
            self.controller.komp_Fd = np.where(dikendali, komp, 0.0)
        else:
            self.controller.komp_Fd = None
        self.controller.v_luar = self.est_v.copy() if v_ok else None
        aktif = (komp_ok or not self.est_komp) and (v_ok or not self.est_kec)
        if aktif != self.est_aktif_terakhir:
            # rclpy melarang satu baris log berganti severity -> info dan warn di baris terpisah
            if aktif:
                self.get_logger().info("estimator Zia dipakai")
            else:
                umur = lambda t0: f"{now - t0:.2f}s" if t0 > -1e8 else "belum ada"
                self.get_logger().warn(
                    f"estimator Zia TIDAK dipakai (status {self.est_status!r} umur {umur(self.est_t_st)}, "
                    f"F_d umur {umur(self.est_t_Fd)}, v umur {umur(self.est_t_v)})")
            self.est_aktif_terakhir = aktif
        m = Float32MultiArray()
        k = self.controller.komp_Fd if self.controller.komp_Fd is not None else np.zeros(3)
        m.data = [float(x) for x in k] + [float(komp_ok), float(v_ok)]
        self.komp_pub.publish(m)

    # =========================================================
    def update_estimator(self):
        self.s_hat    = self.estimator.ukf_x[self.estimator.idx_s].copy()
        self.qN_hat   = self.estimator.ukf_x[self.estimator.idx_qN].copy()
        self.pN_hat   = self.estimator.ukf_x[self.estimator.idx_pN].copy()
        self.vB_hat   = self.estimator.ukf_x[self.estimator.idx_vB].copy()
        self.wB_hat   = self.estimator.ukf_x[self.estimator.idx_wB].copy()
        self.bo_hat   = self.estimator.ukf_x[self.estimator.idx_bo].copy()
        self.bg_F_hat = self.estimator.ukf_x[self.estimator.idx_bg_F].copy()
        self.aB_hat   = self.estimator.ukf_x[self.estimator.idx_aB].copy()
        self.ba_F_hat = self.estimator.ukf_x[self.estimator.idx_ba_F].copy()
        self.bg_C_hat = self.estimator.ukf_x[self.estimator.idx_bg_C].copy()
        self.ba_C_hat = self.estimator.ukf_x[self.estimator.idx_ba_C].copy()
        
        self.nu_B_hat = np.concatenate([self.vB_hat, self.wB_hat]).reshape(6, 1)
        self.nu_C_hat = self.geometry.T_bc_0 @ self.nu_B_hat

    # =========================================================
    def cb_control(self, control_dt):
        if not self.shared.ukf_initialized or not self.shared.camera_measurement_valid or self.shared.last_distance is None:
            return

        if self.e_norm_left is None or self.e_pixel_left is None:
            return

        self.control_dt = control_dt

        distance_mean = self.latest_distance_mean
        self.apply_estimator_zia()
        tau = self.controller.compute_control(
                self.controller_mode,
                feature_hat=self.s_hat,
                last_distance = self.shared.last_distance,

                nu_B_hat=self.nu_B_hat,
                distance=distance_mean,

                e_norm=self.e_norm_left,
                e_pixel=self.e_pixel_left,

                dt=control_dt,
                tag_lost=self.shared.tag_lost,
                now=control_dt,)

        self.tau_ukf = np.asarray(tau, dtype=float).reshape(6,1)
        self.publish_torque(self.torque_pub, "body", self.get_clock().now().to_msg(), tau)
        if self.controller_mode in ('smc', 'stsmc'):
            sig = Float32MultiArray()
            sig.data = [float(x) for x in np.concatenate([self.controller.last_sigma, self.controller.last_eps, self.controller.st_z])]
            self.sigma_pub.publish(sig)

        tau_pwm = np.asarray(tau, dtype=float).reshape(6).copy()
        tau_pwm[2] *= self.heave_sign
        self.controller.pwm_per_N = self.pwm_per_N
        self.controller.skala_translasi = self.skala_translasi if np.any(self.skala_translasi != 1.0) else None
        pwm = self.controller.compute_force_pwm(tau_pwm, heave_bias=self.heave_bias)
        if self.yaw_tag:
            pwm[3] = self.yaw_dari_tag()
        if self.yaw_dz > 0 and abs(pwm[3] - 1500) >= 2:
            # STABILIZE membuang |ch4 - 1500| < ~20 us (dead zone laju yaw), jadi torsi yaw kecil hilang
            pwm[3] = int(np.clip(pwm[3] + np.sign(pwm[3] - 1500) * self.yaw_dz, 1100, 1900))
        self.current_pwm = pwm
        
        self.log_debug(tau, self.nu_B_hat, pwm)

    # ========================================================= 
    def predict_to_time(self, t_msg):
        if self.last_ukf_time is None:
            self.last_ukf_time = t_msg
            self.current_sigma_pred = self.estimator.generate_sigma_points(self.estimator.ukf_x, self.estimator.ukf_P)
            return True

        dt = t_msg - self.last_ukf_time
        if dt < -0.05:
            self.get_logger().warn(f"Out-of-order measurement: {dt:.6f} s")
            return False

        if dt <= 1e-4:
            self.current_sigma_pred = self.estimator.generate_sigma_points(self.estimator.ukf_x, self.estimator.ukf_P)
            return True

        if dt < self.ukf_gabung_dt:
            self.current_sigma_pred = self.estimator.generate_sigma_points(self.estimator.ukf_x, self.estimator.ukf_P)
            return True

        if dt > 0.2:
            self.get_logger().warn(f"Large timestamp gap ({dt:.4f} s); re-syncing UKF clock.")
            self.last_ukf_time = t_msg
            self.current_sigma_pred = self.estimator.generate_sigma_points(self.estimator.ukf_x, self.estimator.ukf_P)
            return True

        last_distance = self.shared.last_distance
        if last_distance is None:
            last_distance = getattr(self, 'prev_valid_distance', None)
            if last_distance is None:
                # Z_DES skalar -> ukf_process_model butuh N jarak (crash "size 1 into shape (4,)")
                last_distance = np.full(self.estimator.N, float(Z_DES))
        else:
            self.prev_valid_distance = last_distance

        x_pred, P_pred, sigma_pred = self.estimator.ukf_predict(self.estimator.ukf_x, self.estimator.ukf_P, dt, last_distance, self.tau_ukf)
        self.estimator.ukf_x = x_pred
        self.estimator.ukf_P = P_pred
        self.last_ukf_time = t_msg
        self.current_sigma_pred = sigma_pred
        return True

    # =========================================================
    def cb_camera_imu(self, msg):
        t = self.get_node_time_sec()
        if not self.shared.ukf_initialized:
            return
        
        # if self.last_cam_imu_time is not None:
        #     dt = t - self.last_cam_imu_time
        #     if dt <= 0.0 or dt > 0.1:
        #         self.get_logger().warn(f"Invalid camera IMU dt: {dt:.6f} s")
        #         return
        # self.last_cam_imu_time = t

        accel_cam = np.array([msg.linear_acceleration.x, 
                              msg.linear_acceleration.y, 
                              msg.linear_acceleration.z], dtype=np.float64)
        gyro_cam  = np.array([msg.angular_velocity.x, 
                              msg.angular_velocity.y, 
                              msg.angular_velocity.z], dtype=np.float64)

        if not np.isfinite(accel_cam).all() or not np.isfinite(gyro_cam).all():
            self.get_logger().warn("Invalid camera IMU sample.")
            return

        R_BI = T_BI[:3, :3]
        
        accel_cam_B, gyro_cam_B = self.imu_R_to_B(R_BI, accel_cam, gyro_cam)
        z_cam_imu = np.concatenate([accel_cam_B, gyro_cam_B])

        if not self.predict_to_time(t):
            return
        
        sigma_cam = self.current_sigma_pred
        self.estimator.ukf_x, self.estimator.ukf_P, ICam_innovation, S_ICam, K_ICam, ICam_meas_residual = self.estimator.ukf_update_imu_cam(self.estimator.ukf_x, self.estimator.ukf_P, sigma_cam, z_cam_imu)

        self.update_estimator()
        self.publish_position(self.pos_hat_pub, "odom", msg.header.stamp, self.pN_hat)
        self.publish_twist(self.nu_B_hat_pub, "nu_B_hat", msg.header.stamp, self.vB_hat, self.wB_hat)
        self.ukf_logging(source="cam_imu", innovation=ICam_innovation, K=K_ICam, z=z_cam_imu)
        self.cb_control(t)

    # =========================================================
    def cb_fcu_imu(self, msg):
        t = self.get_node_time_sec()
        if not self.shared.ukf_initialized:
            return       
        
        # if self.last_fcu_imu_time is not None:
        #     dt = t - self.last_fcu_imu_time
        #     if dt <= 0.0 or dt > 0.1:
        #         self.get_logger().warn(f"Invalid FCU IMU dt: {dt:.6f} s")
        #         return
        # self.last_fcu_imu_time = t

        accel_fcu = np.array([msg.linear_acceleration.x, 
                              msg.linear_acceleration.y, 
                              msg.linear_acceleration.z], dtype=np.float64)
        gyro_fcu  = np.array([msg.angular_velocity.x, 
                              msg.angular_velocity.y, 
                              msg.angular_velocity.z], dtype=np.float64)

        if not np.isfinite(accel_fcu).all() or not np.isfinite(gyro_fcu).all():
            self.get_logger().warn("Invalid FCU IMU sample.")
            return

        R_BF = T_BF[:3, :3]

        accel_fcu_B, gyro_fcu_B = self.imu_R_to_B(R_BF, accel_fcu, gyro_fcu)
        z_fcu_imu = np.concatenate([accel_fcu_B, gyro_fcu_B])

        if not self.predict_to_time(t):
            return

        sigma_fcu = self.current_sigma_pred
        self.estimator.ukf_x, self.estimator.ukf_P, fcu_innovation, S_fcu, K_fcu, _ = self.estimator.ukf_update_imu_fcu(self.estimator.ukf_x, self.estimator.ukf_P, sigma_fcu, z_fcu_imu)

        self.update_estimator()
        self.ukf_logging(source="fcu_imu", innovation=fcu_innovation, K=K_fcu, z=z_fcu_imu)

    # =========================================================
    def cb_fcu_att(self, msg):
        t = self.get_node_time_sec()

        q_fcu = np.array([
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ], dtype=np.float64)

        q_fcu = self.estimator._normalize_quaternion(q_fcu)

        if not np.isfinite(q_fcu).all():
            self.get_logger().warn("Invalid FCU quaternion received; ignoring.")
            return

        R_EF = self.quaternion_to_rotation(q_fcu)
        R_BF = T_BF[:3, :3]
        R_NB = R_NE @ R_EF @ R_BF.T

        q_NB = self.estimator._rotmat_to_quat(R_NB)

        self.R_NB_latest = R_NB
        self.q_fcu_latest = q_NB
        self.attitude_time = t

        if not self.shared.ukf_initialized:
            return

        if not self.predict_to_time(t):
            return

        sigma_q = self.current_sigma_pred        
        self.estimator.ukf_x, self.estimator.ukf_P, q_innov, S_q, K_q, _ = self.estimator.ukf_update_attitude_fcu(self.estimator.ukf_x, self.estimator.ukf_P, sigma_q, q_NB)
        self.update_estimator()
        self.ukf_logging(source="fcu_q", innovation=q_innov, K=K_q, z=self.q_fcu_latest)

    # =========================================================
    def cb_corners(self, msg):
        if self.detected_uv_left is None or len(msg.polygon.points) != self.N:
            return
        
        camera_time = self.stamp_to_sec(msg.header.stamp)
        camera_time_ukf = camera_time - self.camera_imu_fcu_timeshift

        if self.last_camera_time is None:
            camera_dt = 0.033
        else:
            camera_dt = camera_time_ukf - self.last_camera_time

        self.last_camera_time = camera_time_ukf
        self.last_camera_dt = camera_dt

        tag_reacquired = self.tag_was_initialized and self.shared.tag_lost
 
        self.last_tag_time = self.get_clock().now()
        self.shared.tag_lost = False

        result = self.compute_image_error_pixel(msg)
        if result is None:
            return

        distance_mean, e_pixel_img, e_pixel_left, e_norm_left, measurement_left = result

        z_cam = measurement_left.flatten()
        self.publish_error(e_pixel_left, e_norm_left, e_pixel_img)

        if not self.shared.ukf_initialized:
            q_N0 = getattr(self, "q_fcu_latest", None)
            self.estimator.initialize_ukf_from_camera(measurement_left, q_N0)
            self.shared.ukf_initialized = True
            self.tag_was_initialized = True
            self.shared.camera_measurement_valid = True
            self.get_logger().info("UKF initialized from camera.")
            return

        if tag_reacquired:
            self.get_logger().warn("AprilTag REACQUIRED -> resetting UKF/controller state.")
            self.reset_state()
            q_N0 = getattr(self, "q_fcu_latest", None)
            self.estimator.initialize_ukf_from_camera(measurement_left, q_N0)
            self.shared.ukf_initialized = True
            self.shared.camera_measurement_valid = True
            self.shared.tag_lost = False
            return

        t = self.get_node_time_sec()
        if not self.predict_to_time(t):
            return

        sigma_camera = self.current_sigma_pred
        self.estimator.ukf_x, self.estimator.ukf_P, cam_innovation, S_cam, K_cam, z_cam_mean = self.estimator.ukf_update_camera(self.estimator.ukf_x, self.estimator.ukf_P, sigma_camera, z_cam)

        self.update_estimator()
        self.ukf_logging(source="camera", innovation=cam_innovation, K=K_cam, z=z_cam)

        self.latest_distance_mean = distance_mean
        self.e_norm_left = e_norm_left.copy()
        self.e_pixel_left = e_pixel_left.copy()
        self.last_camera_innovation = cam_innovation.copy()
        self.shared.camera_measurement_valid = True

    # =========================================================
    def cb_slam_vel(self, msg):
        if msg is None:
            return
        
        slam_vel_flu = np.array([
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z])

        slam_rot_flu = np.array([
            msg.twist.angular.x,
            msg.twist.angular.y,
            msg.twist.angular.z])

        slam_vel_ned = np.array([
            slam_vel_flu[0],
            -slam_vel_flu[1],
            -slam_vel_flu[2]])
        
        slam_rot_ned = np.array([
            slam_rot_flu[0],
            -slam_rot_flu[1],
            -slam_rot_flu[2]])

        self.publish_twist(self.slam_vel_pub, "slam_vel", msg.header.stamp, slam_vel_ned, slam_rot_ned)




    # =========================================================
    def desired_corners(self, Z_DES, pitch_deg=0.0, yaw_deg=0.0, roll_deg=0.0):
        half = TAG_SIZE / 2.0

        corners = np.array([
            [-half,  half, 0],
            [ half,  half, 0],
            [ half, -half, 0],
            [-half, -half, 0]
        ], dtype=float)

        rx, ry, rz = np.deg2rad(pitch_deg), np.deg2rad(yaw_deg), np.deg2rad(roll_deg)

        Rx = np.array([[1,0,0],
                    [0,np.cos(rx),-np.sin(rx)],
                    [0,np.sin(rx), np.cos(rx)]])

        Ry = np.array([[ np.cos(ry),0,np.sin(ry)],
                    [0,1,0],
                    [-np.sin(ry),0,np.cos(ry)]])

        Rz = np.array([[np.cos(rz),-np.sin(rz),0],
                    [np.sin(rz), np.cos(rz),0],
                    [0,0,1]])

        # Rotate corners
        R = Rz @ Ry @ Rx
        corners = (R @ corners.T).T
        corners[:,2] += Z_DES

        # Perspective projection
        x = corners[:, 0] / corners[:,2]
        y = corners[:, 1] / corners[:,2]

        # Convert to pixels
        u = FX * x + CX
        v = FY * y + CY

        desired_pixels = np.column_stack((u, v))
        return desired_pixels, R

    # =========================================================
    def build_imu_measurement(self, msg):
        accel = np.array([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        ], dtype=np.float64)

        gyro = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ], dtype=np.float64)

        return np.hstack([accel, gyro])

    # =========================================================
    def imu_R_to_B(self, R, accel, gyro):
        accel  = np.asarray(accel , dtype=np.float64).reshape(3)
        gyro = np.asarray(gyro, dtype=np.float64).reshape(3)

        accel_B = R @ accel 
        gyro_B = R @ gyro

        return accel_B, gyro_B

    # =========================================================
    def cb_detection_left(self, msg):
        if len(msg.detections) == 0:
            self.detected_uv_left = None
            self.shared.last_distance = None
            return

        det = msg.detections[0]
        self.detected_uv_left = np.array([[c.x, c.y] for c in det.corners],dtype=np.float64)

    # =========================================================   
    def pixel_to_norm(self, u, v):
        x = (u - CX)/FX
        y = (v - CY)/FY

        return x, y
    
    # =========================================================
    def compute_image_error_pixel(self, msg):
        e_pixel_left = []
        e_norm_left = []
        measurement_left = []

        depth = []
        deltas = []
        e_pixel_img = []

        pts = np.array([[p.x, p.y, p.z] for p in msg.polygon.points])
        for i in range(4):
            u_l, v_l = self.detected_uv_left[i]
            Z = pts[i, 2]
            if not np.isfinite(Z) or Z <= 0 or Z < 1e-4:
                return None

            x_l, y_l = self.pixel_to_norm(u_l, v_l)
            delta =  bline / Z

            depth.append(Z)
            deltas.append(delta)

            ud_l, vd_l = self.desired_pts[i]

            xd_l, yd_l = self.pixel_to_norm(ud_l, vd_l)
            delta_des = bline / Z_DES

            e_pixel_img.extend([u_l - ud_l, v_l - vd_l])

            if self.matrix_3d and self.matrix_delta:
                measurement_left.extend([u_l, v_l, delta])
                e_pixel_left.extend([u_l - ud_l, v_l - vd_l, delta - delta_des])
                e_norm_left.extend([x_l - xd_l, y_l - yd_l, delta - delta_des])

            elif self.matrix_3d and not self.matrix_delta:
                measurement_left.extend([u_l, v_l, Z])
                e_pixel_left.extend([u_l - ud_l, v_l - vd_l, Z - Z_DES])
                e_norm_left.extend([x_l - xd_l, y_l - yd_l, Z - Z_DES])

            elif not self.matrix_3d and self.matrix_delta:
                measurement_left.extend([u_l, v_l])
                e_pixel_left.extend([u_l - ud_l, v_l - vd_l])
                e_norm_left.extend([x_l - xd_l, y_l - yd_l])

            elif not self.matrix_3d and not self.matrix_delta:
                measurement_left.extend([u_l, v_l])
                e_pixel_left.extend([u_l - ud_l, v_l - vd_l])
                e_norm_left.extend([x_l - xd_l, y_l - yd_l])

        if not self.matrix_delta:
            distance = np.asarray(depth, dtype=np.float64).reshape(4, 1)
            distance_mean = float(np.mean(depth))
        else:
            distance = np.asarray(deltas, dtype=np.float64).reshape(4, 1)
            distance_mean = float(np.mean(deltas))

        e_pixel_left = np.asarray(e_pixel_left).reshape(-1, 1)
        e_norm_left = np.asarray(e_norm_left).reshape(-1, 1)
        measurement_left = np.asarray(measurement_left,dtype=np.float64).reshape(-1, 1)    

        e_pixel_img = np.asarray(e_pixel_img).reshape(-1, 1)        
        self.shared.last_distance = distance.copy()

        return (distance_mean, e_pixel_img, e_pixel_left, e_norm_left, measurement_left)

    # =========================================================
    def quaternion_to_rotation(self, q):
        if hasattr(q, 'x'):
            x = q.x
            y = q.y
            z = q.z
            w = q.w
        else:
            q = np.asarray(q, dtype=np.float64).reshape(4)
            x, y, z, w = q

        q = np.array([x, y, z, w], dtype=np.float64)

        n = np.linalg.norm(q)
        if not np.isfinite(n) or n < 1e-12:
            raise ValueError("Invalid quaternion.")

        x, y, z, w = q / n

        R = np.array([
            [1.0 - 2.0*(y*y + z*z), 2.0*(x*y - z*w),       2.0*(x*z + y*w)],
            [2.0*(x*y + z*w),       1.0 - 2.0*(x*x + z*z), 2.0*(y*z - x*w)],
            [2.0*(x*z - y*w),       2.0*(y*z + x*w),       1.0 - 2.0*(x*x + y*y)]
        ], dtype=np.float64)

        return R
    
    # =========================================================
    def quaternion_to_euler(self, q):
        x, y, z, w = q.x, q.y, q.z, q.w

        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = np.arctan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = np.copysign(np.pi / 2.0, sinp)
        else:
            pitch = np.arcsin(sinp)

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = np.arctan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    # =========================================================
    def publish_twist(self, pub, frame, stamp, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame

        msg.twist.linear.x = float(linear[0])
        msg.twist.linear.y = float(linear[1])
        msg.twist.linear.z = float(linear[2])
        msg.twist.angular.x = float(angular[0])
        msg.twist.angular.y = float(angular[1])
        msg.twist.angular.z = float(angular[2])

        pub.publish(msg)

    # =========================================================
    def publish_torque(self, pub, frame, stamp, tau):
        msg = WrenchStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame

        tau = tau.flatten()

        msg.wrench.force.x = float(tau[0])
        msg.wrench.force.y = float(tau[1])
        msg.wrench.force.z = float(tau[2])
        msg.wrench.torque.x = float(tau[3])
        msg.wrench.torque.y = float(tau[4])
        msg.wrench.torque.z = float(tau[5])

        pub.publish(msg)

    # =========================================================
    def publish_position(self, pub, frame, stamp, pos):
        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame

        pos = np.asarray(pos, dtype=float).reshape(-1)
        msg.point.x = float(pos[0])
        msg.point.y = float(pos[1])
        msg.point.z = float(pos[2])

        pub.publish(msg)
        
    # =========================================================
    def ukf_logging(self, source, innovation, K, z, x_prior=None):
        innovation = np.asarray(innovation, dtype=np.float64).reshape(-1)
        K = np.asarray(K, dtype=np.float64)
        z = np.asarray(z, dtype=np.float64).reshape(-1)

        source_map = {"fcu_imu": 0.0, "cam_imu": 1.0, "camera": 2.0, "fcu_q": 3.0}
        source_id = source_map.get(source, -1.0)

        innovation_norm = np.linalg.norm(innovation)
        gain_norm = np.linalg.norm(K, ord="fro")

        state_correction = K @ innovation
        state_correction_norm = np.linalg.norm(state_correction)

        measurement_norm = np.linalg.norm(z)

        msg = Float32MultiArray()
        msg.data = [
            float(source_id),
            float(innovation_norm),
            float(gain_norm),
            float(state_correction_norm),
            float(measurement_norm),
        ]

        self.ukf_data_pub.publish(msg)

        self.get_logger().info(
            f"[UKF-{source.upper()}] "
            f"innov={innovation_norm:.5e} | "
            f"||K||={gain_norm:.5e} | "
            f"||K*innov||={state_correction_norm:.5e} | ",
            throttle_duration_sec=1.0
        )

    # =========================================================
    def log_debug(self, tau=None, nu_hat=None, pwm=None):
        nu_hat = np.asarray(nu_hat, dtype=np.float64).reshape(-1)
        tau = np.asarray(tau, dtype=np.float64).reshape(-1)
        pwm = np.asarray(pwm, dtype=np.float64).reshape(-1)
        
        if nu_hat is not None:
            nu_hat = np.asarray(nu_hat, dtype=np.float64).reshape(-1)
            self.get_logger().info(
                f"Surge = {nu_hat[0]:.2f} m/s|"
                f"Sway = {nu_hat[1]:.2f} m/s|"
                f"Heave = {nu_hat[2]:.2f} m/s|"
                f"Roll = {nu_hat[3]:.2f} m/s|"
                f"Pitch = {nu_hat[4]:.2f} m/s|"
                f"Yaw = {nu_hat[5]:.2f} m/s|",
                throttle_duration_sec=1.0)
            
        if tau is not None:
            tau = np.asarray(tau, dtype=np.float64).reshape(-1)
            self.get_logger().info(
                f"Surge = {tau[0]:.2f} N|"
                f"Sway = {tau[1]:.2f} N|"
                f"Heave = {tau[2]:.2f} N|"
                f"Roll = {tau[3]:.2f} N|"
                f"Pitch = {tau[4]:.2f} N|"
                f"Yaw = {tau[5]:.2f} N",
                throttle_duration_sec=1.0)
        
        if pwm is not None:
            pwm = np.asarray(pwm, dtype=np.float64).reshape(-1)
            self.get_logger().info(
                f"Surge={pwm[4]} |"
                f"Sway={pwm[5]} |"
                f"Heave={pwm[2]} |"
                f"Roll={pwm[1]} |"
                f"Pitch={pwm[0]} |"
                f"Yaw={pwm[3]}",
                throttle_duration_sec=1.0)

    # =========================================================
    def publish_rc(self):
        # --- penjaga: hanya satu controller boleh menulis /mavros/rc/override ---
        # 2 s pertama: tidak publish, hanya cek. Setelah itu dicek tiap 1 s.
        if not hasattr(self, '_rc_guard_t0'):
            self._rc_guard_t0 = self.get_node_time_sec()
            self._rc_guard_n = 0
        self._rc_guard_n += 1
        elapsed = self.get_node_time_sec() - self._rc_guard_t0
        if elapsed < 2.0 or self._rc_guard_n % 25 == 0:
            n_pub = self.count_publishers(self.rc_override_pub.topic_name)
            if n_pub > 1:
                self.get_logger().fatal(
                    f"Ada {n_pub - 1} penerbit lain di {self.rc_override_pub.topic_name} "
                    "(controller lama ibvs2 masih jalan?). ibvs_smc berhenti supaya tidak rebutan RC override.")
                raise SystemExit(1)
        if elapsed < 2.0:
            return
        rc_msg = OverrideRCIn()
        # rc_msg.channels = [int(c) for c in self.current_pwm]
        rc_msg.channels = list(map(int, self.current_pwm))
        self.rc_override_pub.publish(rc_msg)

    # =========================================================
    def publish_error(self, e_pixel, e_norm, e_img):
        err_px_msg = Float32MultiArray()
        err_px_msg.data = e_pixel.astype(np.float32).ravel().tolist()
        self.err_px_pub.publish(err_px_msg)

        err_no_msg = Float32MultiArray()
        err_no_msg.data = e_norm.astype(np.float32).ravel().tolist()
        self.err_no_pub.publish(err_no_msg)

        err_img_msg = Float32MultiArray()
        err_img_msg.data = e_img.astype(np.float32).ravel().tolist()
        self.err_img_pub.publish(err_img_msg)
        
    # =========================================================
    def tag_watchdog(self):
        if self.last_tag_time is None:
            return

        dt = (self.get_clock().now() - self.last_tag_time).nanoseconds * 1e-9

        if dt > self.TAG_TIMEOUT:
            if not self.shared.tag_lost:
                self.shared.tag_lost = True
                self.shared.camera_measurement_valid = False
                self.get_logger().warn("AprilTag LOST")
            
            # Only reset to neutral IF the tag is actually lost
            self.current_pwm = [1500] * 18
            # self.current_pwm[2] = 1500 + 100
            # self.current_pwm[5] = 1500 - 30

# =============================================================
def main():
    rclpy.init()
    node = IBVSRCController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == "__main__":
    main()
