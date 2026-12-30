#!/usr/bin/env python3
"""Uji IBVS di Gazebo: classic (sekarang) vs SMC vs STSMC pada skenario yang sama.

Pemakaian (setelah Gazebo + SITL + `ros2 launch ibvs_sim sim_ibvs.launch.py` jalan):
  ros2 run ibvs_sim uji_ibvs cek                 # cek topic, set laju MAVLink, tag terlihat?
  ros2 run ibvs_sim uji_ibvs arah                # cek arah tiap kanal RC (tanpa ibvs2)
  ros2 run ibvs_sim uji_ibvs uji --kendali stsmc --skenario S1
  ros2 run ibvs_sim uji_ibvs semua               # 3 kendali x 4 skenario + tabel
  ... --mode STABILIZE                           # uji di mode STABILIZE (default MANUAL)

Skenario sama dengan MATLAB (short-report/matlab-ibvs/ibvs_params.m):
  S1 mulai dari offset [x -0,4  y 0,25  z 0,15 m, yaw 10 deg] (body NED), tanpa arus, 40 s
  S2 tahan di pose tujuan, arus 0,5 m/s ke samping (kanan ROV), 50 s
  S3 tahan, arus 0,5 m/s ke arah tag, 50 s
  S4 tahan, arus 0,3 m/s ke bawah, 50 s
Arus naik linear 3 s mulai t = 5 s, dikirim ke /ocean_current (frame world Gazebo).
Galat dihitung dari ground truth Gazebo terhadap pose awal spawn (= pose tujuan).
Hasil: ~/hasil_uji_ibvs/<kendali>_<skenario>_<waktu>.csv/.png dan ringkasan.csv
"""
import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
import rclpy.utilities
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import WrenchStamped
from mavros_msgs.msg import OverrideRCIn, State
from mavros_msgs.srv import CommandBool, SetMode, MessageInterval
from std_msgs.msg import Bool, Float32MultiArray
from tf2_msgs.msg import TFMessage

from sensor_msgs.msg import Imu

from .kamera_virtual import PencariPose, rpy_to_R, quat_to_R

SKENARIO = {
    'S1': dict(nama='S1 konvergen dari offset', T=40.0, ofs=[-0.4, 0.25, 0.15, 0, 0, 10], arus=[0, 0, 0]),
    'S2': dict(nama='S2 tahan, arus 0,5 m/s ke samping', T=50.0, ofs=[0] * 6, arus=[0, 0.5, 0]),
    'S3': dict(nama='S3 tahan, arus 0,5 m/s ke arah tag', T=50.0, ofs=[0] * 6, arus=[0.5, 0, 0]),
    'S4': dict(nama='S4 tahan, arus 0,3 m/s ke bawah', T=50.0, ofs=[0] * 6, arus=[0, 0, 0.3]),
}
T_ON, T_RAMP = 5.0, 3.0
NED = np.diag([1.0, -1.0, -1.0])     # FLU <-> NED (body), dan arah world awal ROV


def R_to_eul(R):
    return np.array([math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1, min(1, R[2, 0]))), math.atan2(R[1, 0], R[0, 0])])


class Uji(Node):
    def __init__(self, a):
        super().__init__('uji_ibvs', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.a = a
        self.T_WB = None
        self.T_WB0 = np.eye(4)
        self.T_WB0[:3, :3] = rpy_to_R(0, 0, a.spawn_yaw)
        self.T_WB0[:3, 3] = a.spawn_xyz
        self.state = None
        self.tau = np.zeros(6)
        self.vis = False
        self.n_vis = 0
        self.n_tau = 0
        self.epx = float('nan')
        self.rc = [1500] * 8
        self.create_subscription(TFMessage, '/gz/dynamic_pose', self.cb_pose, 50)
        self.create_subscription(State, '/mavros/state', self.cb_state, 10)
        self.create_subscription(WrenchStamped, '/ibvs/torque', self.cb_tau, 30)
        self.create_subscription(Bool, '/sim/kamera/terlihat', self.cb_vis, 10)
        self.create_subscription(Float32MultiArray, '/ibvs/error/px', self.cb_epx, 30)
        self.create_subscription(OverrideRCIn, '/mavros/rc/override', self.cb_rc, 30)
        self.R_ekf = None
        self.create_subscription(Imu, '/mavros/imu/data', self.cb_imu, qos_profile_sensor_data)
        self.rc_pub = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)
        self.cli_arm = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.cli_mode = self.create_client(SetMode, '/mavros/set_mode')
        self.cli_int = self.create_client(MessageInterval, '/mavros/set_message_interval')

    # ---------------- callbacks ----------------
    def cb_pose(self, m):
        self.n_posemsg = getattr(self, 'n_posemsg', 0) + 1
        if not hasattr(self, 'cari'):
            self.cari = PencariPose(self.a.model, self.a.world, print)
        T = self.cari(m)
        if T is not None:
            self.T_WB = T
        else:
            self.nama_pose = sorted({tr.child_frame_id for tr in m.transforms})[:15]

    def tunggu_pose(self, maks=5.0):
        """Pastikan pose ground truth ROV masuk sebelum uji; kalau tidak, berhenti dengan pesan jelas."""
        t0 = time.time()
        while self.T_WB is None and time.time() - t0 < maks:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.T_WB is not None:
            return
        if getattr(self, 'n_posemsg', 0) == 0:
            raise SystemExit('[GAGAL] Tidak ada pesan di /gz/dynamic_pose. ros_gz_bridge tidak meneruskan '
                             f'/world/{self.a.world}/dynamic_pose/info (cek nama world & versi Gazebo).')
        raise SystemExit(f'[GAGAL] Pose masuk tapi model "{self.a.model}" tidak ditemukan. '
                         f'Nama yang ada: {getattr(self, "nama_pose", [])}. Pakai --model <nama>.')

    def cb_imu(self, m):
        self.n_imu = getattr(self, 'n_imu', 0) + 1
        q = m.orientation
        self.R_ekf = quat_to_R(q.x, q.y, q.z, q.w)

    def tunggu_ekf(self, maks=20.0, tol=2.0, stabil=2.0, netral=False, kedip=False):
        """Teleport memindah ROV seketika; gyro tidak merasakannya, jadi sikap EKF ArduSub tertinggal.
        Selama sikap EKF beda dari ground truth, STABILIZE menahan sudut yang salah. Tunggu sampai
        roll/pitch/yaw EKF = ground truth (< tol derajat) selama `stabil` detik."""
        t0, t_ok, d = time.time(), None, float('nan')
        msg = OverrideRCIn()
        msg.channels = [1500] * 18
        while time.time() - t0 < maks:
            rclpy.spin_once(self, timeout_sec=0.04)
            if netral:
                if kedip:
                    # stik yaw dikedip +/- bergantian (< 250 ms sekali) supaya heading-hold STABILIZE tidak
                    # pernah aktif: kalau aktif, ia memutar ROV ke heading EKF lama selama EKF menyusul
                    fase = (time.time() - t0) % 0.4
                    msg.channels[3] = 1530 if fase < 0.08 else (1470 if 0.2 <= fase < 0.28 else 1500)
                self.rc_pub.publish(msg)
            if self.R_ekf is None or self.T_WB is None:
                continue
            e_gt = R_to_eul(NED @ self.T_WB[:3, :3] @ NED)
            e_ek = R_to_eul(NED @ self.R_ekf @ NED)
            de = np.rad2deg(e_gt - e_ek)
            de = (de + 180.0) % 360.0 - 180.0             # bungkus +/-180 untuk ketiga sudut
            d = float(np.max(np.abs(de)))
            if np.max(np.abs(de[:2])) < tol and abs(de[2]) < 2.5 * tol:   # yaw (kompas) konvergen lebih lambat
                t_ok = t_ok or time.time()
                if time.time() - t_ok >= stabil:
                    print(f'EKF sudah cocok dengan ground truth (selisih roll/pitch/yaw maks {d:.1f} deg, '
                          f'{time.time() - t0:.0f} s)')
                    return True
            else:
                t_ok = None
        print(f'peringatan: sikap EKF belum cocok setelah {maks:.0f} s (selisih roll/pitch/yaw maks {d:.1f} deg)')
        return False

    def cb_state(self, m):
        self.state = m

    def cb_tau(self, m):
        f, t = m.wrench.force, m.wrench.torque
        self.tau = np.array([f.x, f.y, f.z, t.x, t.y, t.z])
        self.n_tau += 1

    def cb_vis(self, m):
        self.vis = m.data
        self.n_vis += 1

    def cb_epx(self, m):
        e = np.asarray(m.data).reshape(-1, 3)[:, :2]
        self.epx = float(np.sqrt(np.mean(e ** 2)))

    def cb_rc(self, m):
        self.rc = list(m.channels[:8])

    # ---------------- util ----------------
    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, dur, fn=None, dt_log=0.02):
        """Spin selama dur detik waktu SIMULASI, panggil fn tiap dt_log."""
        t0 = self.t()
        t_next = t0
        wall0 = time.time()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.005)
            now = self.t()
            if fn is not None and now >= t_next:
                fn(now - t0)
                t_next += dt_log
            if now - t0 >= dur:
                break
            if time.time() - wall0 > 20 * dur + 30:
                raise RuntimeError('Waktu simulasi tidak maju (cek /clock dari Gazebo).')

    def call(self, cli, req, name):
        if not cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'Service {name} tidak ada. MAVROS sudah jalan?')
        fut = cli.call_async(req)
        t0 = time.time()
        while rclpy.ok() and not fut.done() and time.time() - t0 < 10:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result()

    def set_mode(self, mode):
        if self.state is None:
            self.spin_for(2.0)
        for _ in range(5):
            self.call(self.cli_mode, SetMode.Request(custom_mode=mode), 'set_mode')
            self.spin_for(0.5)
            if self.state and self.state.mode == mode:
                return
        raise RuntimeError(f'Tidak bisa masuk mode {mode}')

    def arm(self, on):
        for _ in range(5):
            self.call(self.cli_arm, CommandBool.Request(value=on), 'arming')
            self.spin_for(0.7)
            if self.state and self.state.armed == on:
                return
        raise RuntimeError(f"Tidak bisa {'arm' if on else 'disarm'} (lihat pesan PreArm di konsol SITL)")

    def set_rates(self):
        # sama dengan setelan QGC di ROV asli: RAW_IMU 100 Hz, ATTITUDE 50 Hz
        for mid, hz in [(27, 100.0), (30, 50.0), (31, 50.0), (65, 10.0), (36, 10.0)]:
            self.call(self.cli_int, MessageInterval.Request(message_id=mid, message_rate=hz), 'set_message_interval')

    def arus(self, v_ned, blok=True):
        # NED world (x = arah depan ROV awal, y = kanan) -> world Gazebo (ENU, ROV menghadap +x)
        v = self.T_WB0[:3, :3] @ (NED @ np.asarray(v_ned, float))
        cmd = ['gz', 'topic', '-t', self.a.topic_arus, '-m', 'gz.msgs.Vector3d', '-p',
               f'x: {v[0]:.4f} y: {v[1]:.4f} z: {v[2]:.4f}']
        procs = getattr(self, '_arus_procs', [])
        if blok:
            # tunggu perintah arus non-blok yang masih jalan, supaya "arus 0" tidak disalip
            # perintah "arus penuh" yang datang belakangan (ROV lalu hanyut sebelum run berikutnya)
            for pr in procs:
                try:
                    pr.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    pr.kill()
            self._arus_procs = []
            subprocess.run(cmd, check=False, timeout=10)
        else:                               # saat uji: jangan hentikan perekaman data
            procs.append(subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
            self._arus_procs = procs

    def teleport(self, ofs, posisi_saja=False):
        """ofs = [x y z (m, body NED) roll pitch yaw (deg)] relatif pose tujuan.
        posisi_saja: sikap ROV sekarang dipertahankan, jadi EKF ArduSub tidak terganggu."""
        T_BB = np.eye(4)
        T_BB[:3, :3] = NED @ rpy_to_R(*np.deg2rad(ofs[3:])) @ NED
        T_BB[:3, 3] = NED @ np.asarray(ofs[:3], float)
        T = self.T_WB0 @ T_BB
        if posisi_saja and self.T_WB is not None:
            T[:3, :3] = self.T_WB[:3, :3]
        R = T[:3, :3]
        qw = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
        qx = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
        qy = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
        qz = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
        req = (f'name: "{self.a.model}", position: {{x: {T[0, 3]:.4f}, y: {T[1, 3]:.4f}, z: {T[2, 3]:.4f}}}, '
               f'orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}')
        subprocess.run(['gz', 'service', '-s', f'/world/{self.a.world}/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], check=False, timeout=15)

    def galat(self):
        """Pose ROV relatif pose tujuan: [x y z] body NED (m), [roll pitch yaw] (rad)."""
        T = np.linalg.inv(self.T_WB0) @ self.T_WB
        p = NED @ T[:3, 3]
        e = R_to_eul(NED @ T[:3, :3] @ NED)
        return p, e

    # ---------------- perintah ----------------
    def cek(self):
        self.spin_for(2.0)
        ok = True
        if self.T_WB is None:
            print('[GAGAL] Belum ada pose dari /gz/dynamic_pose (ros_gz_bridge / nama world?)'); ok = False
        else:
            p, e = self.galat()
            print(f'[OK] pose ROV terhadap pose tujuan: p={p.round(3)} m, rpy={np.rad2deg(e).round(1)} deg')
        if self.state is None or not self.state.connected:
            print('[GAGAL] MAVROS belum terhubung ke SITL (fcu_url tcp://127.0.0.1:5762?)'); ok = False
        else:
            print(f'[OK] MAVROS terhubung, mode={self.state.mode}, armed={self.state.armed}')
            self.set_rates()
            print('[OK] Laju MAVLink: RAW_IMU 100 Hz, ATTITUDE 50 Hz')
        print(f"[{'OK' if self.n_vis else 'GAGAL'}] kamera_virtual {'jalan' if self.n_vis else 'belum publish'}, "
              f"tag terlihat = {self.vis}")
        return ok

    def arah(self):
        """Beri 1600 di tiap kanal 2 s (MANUAL), ukur arah gerak dari ground truth."""
        self.tunggu_pose()
        if self.n_tau:
            print('Matikan ibvs2 dulu (dia juga menulis rc/override).')
            return
        self.set_rates()
        self.set_mode('MANUAL')
        self.arm(True)
        nama = {1: ('pitch', 4, +1), 2: ('roll', 3, +1), 3: ('heave', 2, +1), 4: ('yaw', 5, +1),
                5: ('surge', 0, +1), 6: ('sway', 1, +1)}
        hasil = []
        for ch in [5, 6, 3, 4, 2, 1]:
            self.teleport([0] * 6)
            self.neutral(2.0)
            p0, e0 = self.galat()
            msg = OverrideRCIn()
            ch_vals = [1500] * 18
            ch_vals[ch - 1] = 1600
            msg.channels = ch_vals
            self.spin_for(2.0, fn=lambda _t: self.rc_pub.publish(msg), dt_log=0.04)
            p1, e1 = self.galat()
            d = np.concatenate([p1 - p0, np.rad2deg(e1 - e0)])
            n, idx, ekspek = nama[ch]
            tanda = np.sign(d[idx])
            cocok = tanda == ekspek
            hasil.append((ch, n, d[idx], cocok))
            print(f'ch{ch} {n:6s}: perubahan {d[idx]:+.3f} {"m" if idx < 3 else "deg"} -> '
                  f"{'sesuai' if cocok else 'TERBALIK'}  (semua: {d.round(3)})")
        self.neutral(1.0)
        self.arm(False)
        print('\n"sesuai" = arah gerak sama dengan yang diasumsikan control.py + compute_force_pwm (body NED): '
              'ch5 maju, ch6 kanan, ch3 TURUN (tau_z + = ke bawah), ch4 searah jarum jam, ch2 roll kanan-bawah, '
              'ch1 hidung naik. Kalau hanya heave yang TERBALIK, pakai heave_sign -1 (default uji_ibvs).')

    def pastikan_laju_imu(self, min_hz=40.0):
        """Setel laju MAVLink dan cek /mavros/imu/data benar-benar naik (permintaan pertama setelah
        SITL baru nyala kadang belum berlaku)."""
        for _ in range(4):
            self.set_rates()
            n0, t0 = getattr(self, 'n_imu', 0), time.time()
            while time.time() - t0 < 2.0:
                rclpy.spin_once(self, timeout_sec=0.05)
            hz = (getattr(self, 'n_imu', 0) - n0) / (time.time() - t0)
            if hz >= min_hz:
                print(f'laju IMU MAVROS {hz:.0f} Hz')
                return
            print(f'laju IMU MAVROS baru {hz:.1f} Hz, setel ulang...')
        print('[TIDAK VALID] laju IMU MAVROS tetap rendah')

    def kedip_yaw(self):
        """STABILIZE menahan heading terakhir saat stik yaw dilepas. Setelah teleport, heading itu milik
        pose lama, jadi ArduSub memutar ROV kembali. Kedipan kecil stik yaw me-reset targetnya."""
        msg = OverrideRCIn()
        msg.channels = [1500] * 18
        msg.channels[3] = 1530
        self.spin_for(0.15, fn=lambda _t: self.rc_pub.publish(msg), dt_log=0.04)
        self.neutral(0.8)

    def neutral(self, dur):
        msg = OverrideRCIn()
        msg.channels = [1500] * 18
        self.spin_for(dur, fn=lambda _t: self.rc_pub.publish(msg), dt_log=0.04)

    def uji(self, kendali, sk):
        S = SKENARIO[sk]
        print(f'\n===== {kendali} | {S["nama"]} | mode {self.a.mode} =====')
        self.tunggu_pose()
        self.pastikan_laju_imu()           # tanpa ini IMU MAVROS cuma ~2 Hz -> kendali ibvs2 ikut 2 Hz
        self.arus([0, 0, 0])
        self.set_mode(self.a.mode)
        # ROV tanpa momen pemulih tidak stabil kalau dibiarkan pasif (disarm): sudutnya terus membesar.
        # Jadi ROV tetap ARMED dengan stik netral sepanjang persiapan supaya STABILIZE menahan sikap:
        #   teleport ke offset -> tunggu EKF cocok sambil stik yaw dikedip (heading-hold tidak aktif)
        #   -> teleport lagi ke offset (selisih kecil) -> tunggu EKF -> kedip yaw terakhir -> jalankan ibvs2.
        for coba in range(1, 4):           # ulang persiapan kalau sikap awal / EKF belum beres
            if not (self.state and self.state.armed):
                self.arm(True)
            self.neutral(2.0)
            self.teleport(S['ofs'])
            self.neutral(0.5)
            self.tunggu_ekf(maks=15.0, netral=True, kedip=True)
            self.teleport(S['ofs'])            # selisih sikap kecil sekarang (EKF sudah cocok)
            self.tunggu_ekf(maks=8.0, netral=True, kedip=True)   # informasi saja, bukan syarat
            self.kedip_yaw()                   # heading-hold mulai dari heading sekarang (= heading awal)
            self.neutral(0.5)
            p0, e0 = self.galat()
            d_ang = np.abs(np.rad2deg(e0) - np.asarray(S['ofs'][3:], float))
            d_ang = np.abs((d_ang + 180.0) % 360.0 - 180.0)
            print(f'kondisi awal (percobaan {coba}): p={p0.round(2)} m, rpy={np.rad2deg(e0).round(1)} deg '
                  f'(target ofs {S["ofs"]})')
            if d_ang.max() <= 25.0:            # yang penting sikap ROV sebenarnya (ground truth)
                break
            print('  belum bersih, persiapan diulang' if coba < 3 else
                  '[TIDAK VALID] sikap awal / EKF tetap belum beres setelah 3 percobaan')
        cmd = ['ros2', 'run', 'ibvs', 'ibvs2', '--ros-args', '-p', f'controller:={kendali}',
               '-p', f'heave_bias:={self.a.heave_bias}', '-p', f'heave_sign:={self.a.heave_sign}',
               '-p', 'use_sim_time:=true', '-p', f'yaw_dz:={self.a.yaw_dz}', '--log-level', 'warn']
        for g in (self.a.gain or []):
            k, v = g.split('=', 1)
            cmd[-2:-2] = ['-p', f'{k.strip()}:=[{",".join(str(float(x)) for x in v.split(","))}]']
        logf = open(os.path.join(self.a.out, f'ibvs2_{self.a.mode}_{kendali}{self.a.tag}_{sk}.log'), 'w')
        proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        try:
            self.n_tau = 0
            self.tau = np.full(6, np.nan)          # jangan sampai nilai run sebelumnya ikut tercatat
            self.vis, self.n_vis, self.epx = False, 0, float('nan')
            # UKF inisialisasi dari kamera; stik netral terus dikirim sampai ibvs2 mulai publish
            msg = OverrideRCIn()
            msg.channels = [1500] * 18
            t0 = time.time()
            while self.n_tau == 0 and time.time() - t0 < 10.0:
                self.spin_for(0.04)
                self.rc_pub.publish(msg)
            self.spin_for(0.5)
            rows = []
            arus_set = [-1.0]

            def log(tt):
                if any(S['arus']):
                    r = min(max((tt - T_ON) / T_RAMP, 0.0), 1.0)
                    if abs(r - arus_set[0]) > 0.16 or (r == 1.0 and arus_set[0] != 1.0):
                        self.arus(np.asarray(S['arus']) * r * self.a.skala_arus, blok=False)
                        arus_set[0] = r
                p, e = self.galat()
                rows.append([tt, *p, *np.rad2deg(e), *self.tau, int(self.vis), self.epx, *self.rc[:6]])

            n_tau0, n_vis0 = self.n_tau, self.n_vis
            self.spin_for(S['T'], fn=log, dt_log=0.05)
            hz_tau = (self.n_tau - n_tau0) / S['T']
            hz_vis = (self.n_vis - n_vis0) / S['T']
            print(f'laju data selama uji: /ibvs/torque {hz_tau:.1f} Hz, /sim/kamera/terlihat {hz_vis:.1f} Hz')
            if proc.poll() is not None:
                print(f'[TIDAK VALID] ibvs2 berhenti di tengah uji (kode {proc.returncode}), lihat log ibvs2_*.log')
            if hz_tau < 15:
                print('[TIDAK VALID] kendali ibvs2 terlalu jarang (< 15 Hz): laju IMU MAVROS rendah?')
            if hz_vis < 10:
                print('[TIDAK VALID] kamera_virtual hampir tidak publish (pose Gazebo tidak masuk?)')
        finally:
            self.arus([0, 0, 0])
            try:
                self.arm(False)
            except Exception as ex:          # noqa
                print('peringatan:', ex)
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=10)
            except ProcessLookupError:      # ibvs2 sudah mati sendiri
                pass
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
            logf.close()
        return self.simpan(kendali, sk, np.array(rows))

    def simpan(self, kendali, sk, D):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        base = os.path.join(self.a.out, f'{self.a.mode}_{kendali}{self.a.tag}_{sk}_{stamp}')
        hdr = ['t', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'tau_x', 'tau_y', 'tau_z', 'tau_k', 'tau_m', 'tau_n',
               'tag_terlihat', 'epx_rms', 'ch1', 'ch2', 'ch3', 'ch4', 'ch5', 'ch6']
        with open(base + '.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(hdr)
            w.writerows(D.tolist())
        m = metrik(D, sk)
        print(f"HASIL {kendali} {sk}: ok={m['ok']} e_max={m['e_max']:.3f} m  e_rms={m['e_rms']:.3f} m  "
              f"e_ss={m['e_ss']:.3f} m  a_max={m['a_max']:.1f} deg  t_set={m['t_set']:.1f} s  "
              f"px={m['px']:.1f}  riak_tau={m['riak']:.2f} N  tag_terlihat={m['lihat']:.0f}%")
        ring = os.path.join(self.a.out, 'ringkasan.csv')
        baru = not os.path.exists(ring)
        with open(ring, 'a', newline='') as f:
            w = csv.writer(f)
            if baru:
                w.writerow(['waktu', 'mode', 'kendali', 'skenario'] + list(m.keys()) + ['gain'])
            w.writerow([stamp, self.a.mode, kendali + self.a.tag, sk] + [m[k] for k in m] + [';'.join((self.a.gain or []) + [f'yaw_dz={self.a.yaw_dz}', f'skala_arus={self.a.skala_arus}'])])
        try:
            plot(D, base + '.png', f'{kendali} | {SKENARIO[sk]["nama"]} | {self.a.mode}')
        except Exception as ex:  # noqa
            print('grafik gagal:', ex)
        return m


def metrik(D, sk):
    t = D[:, 0]
    ep = np.linalg.norm(D[:, 1:4], axis=1)
    ea = np.max(np.abs(D[:, 4:7]), axis=1)
    w = t >= (15.0 if sk == 'S1' else T_ON)
    wl = t >= t[-1] - 10
    inn = (ep < 0.05) & (ea < 3)
    j = np.where(~inn)[0]
    t_set = 0.0 if len(j) == 0 else (float('nan') if j[-1] == len(t) - 1 else float(t[j[-1] + 1]))
    tau = D[w, 7:10]
    n = max(1, int(round(1.0 / np.median(np.diff(t)))))
    k = np.ones(n) / n
    lp = np.column_stack([np.convolve(tau[:, i], k, mode='same') for i in range(3)])
    e_ss_ = float(ep[wl].mean())
    ok = (D[:, 13][t > 1].min() > 0) and ep.max() < 5 and e_ss_ < 0.3 and np.isfinite(D[:, 7]).mean() > 0.9
    return dict(ok=int(ok), e_max=float(ep[w].max()),
                e_rms=float(np.sqrt(np.mean(ep[w] ** 2))), e_ss=float(ep[wl].mean()), a_max=float(ea[w].max()),
                t_set=t_set, px=float(np.sqrt(np.nanmean(D[wl, 14] ** 2))),
                riak=float(np.sqrt(np.mean(np.sum((tau - lp) ** 2, axis=1)))), lihat=float(100 * D[:, 13].mean()))


def plot(D, path, judul):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = D[:, 0]
    fig, ax = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    for i, n in enumerate(['x maju', 'y kanan', 'z bawah']):
        ax[0].plot(t, D[:, 1 + i], label=n)
    ax[0].set_ylabel('posisi [m]')
    for i, n in enumerate(['roll', 'pitch', 'yaw']):
        ax[1].plot(t, D[:, 4 + i], label=n)
    ax[1].set_ylabel('sudut [deg]')
    for i, n in enumerate(['tau_x', 'tau_y', 'tau_z']):
        ax[2].plot(t, D[:, 7 + i], label=n)
    ax[2].set_ylabel('tau perintah [N]')
    ax[3].plot(t, D[:, 14], 'k', label='galat piksel RMS')
    ax[3].plot(t, 20 * D[:, 13], 'g:', label='tag terlihat (x20)')
    ax[3].set_ylabel('px')
    ax[3].set_xlabel('t [s]')
    for a in ax:
        a.grid(True)
        a.legend(loc='upper right', fontsize=8)
    fig.suptitle(judul)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('perintah', choices=['cek', 'arah', 'uji', 'semua'])
    ap.add_argument('--kendali', default='stsmc', choices=['classic', 'smc', 'stsmc'])
    ap.add_argument('--skenario', default='S1', choices=list(SKENARIO))
    ap.add_argument('--mode', default='MANUAL', choices=['MANUAL', 'STABILIZE'],
                    help='mode ArduSub selama uji (arah selalu MANUAL)')
    ap.add_argument('--model', default='udin_rov')
    ap.add_argument('--gain', action='append', help="override gain, mis. --gain st_k1=1,1,1,0.6,0.6,0.6 (boleh berulang)")
    ap.add_argument('--yaw-dz', dest='yaw_dz', type=int, default=0,
                    help='kompensasi dead zone ch4 STABILIZE [us] di ibvs2, mis. 20')
    ap.add_argument('--skala-arus', dest='skala_arus', type=float, default=1.0,
                    help='pengali kecepatan arus skenario, mis. 0.6 -> 0,5 m/s jadi 0,3 m/s')
    ap.add_argument('--skenario-list', dest='skenario_list', default='S1,S2,S3,S4',
                    help='skenario untuk perintah semua, mis. S3')
    ap.add_argument('--tag', default='', help='akhiran nama hasil, mis. _k1rendah')
    ap.add_argument('--world', default='bluerov2_underwater')
    ap.add_argument('--topic-arus', dest='topic_arus', default='/ocean_current')
    ap.add_argument('--spawn-xyz', dest='spawn_xyz', type=float, nargs=3, default=[0.0, 0.0, -2.0])
    ap.add_argument('--spawn-yaw', dest='spawn_yaw', type=float, default=0.0)
    ap.add_argument('--heave-bias', dest='heave_bias', type=int, default=0)
    ap.add_argument('--heave-sign', dest='heave_sign', type=int, default=-1)
    ap.add_argument('--out', default=os.path.expanduser('~/hasil_uji_ibvs'))
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = Uji(a)
    try:
        if a.perintah == 'cek':
            node.cek()
        elif a.perintah == 'arah':
            node.arah()
        elif a.perintah == 'uji':
            node.uji(a.kendali, a.skenario)
        else:
            for sk in [x.strip() for x in a.skenario_list.split(',') if x.strip()]:
                for k in ['classic', 'smc', 'stsmc']:
                    try:
                        node.uji(k, sk)
                    except Exception as ex:      # noqa  satu run gagal jangan hentikan semua
                        print(f'[GAGAL JALAN] {k} {sk}: {ex}')
            print(f'\nRingkasan: {os.path.join(a.out, "ringkasan.csv")}')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.arus([0, 0, 0])
        except Exception:  # noqa
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
