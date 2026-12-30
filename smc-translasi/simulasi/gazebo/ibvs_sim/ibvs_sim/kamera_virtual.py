#!/usr/bin/env python3
"""Kamera stereo + deteksi AprilTag virtual untuk simulasi IBVS di Gazebo.

Pengganti rantai RealSense IR kiri/kanan -> apriltag_ros -> stereo_triangulator.
Pose ROV diambil dari ground truth Gazebo (/world/<w>/dynamic_pose/info lewat
ros_gz_bridge), pojok tag diproyeksikan dengan intrinsik kamera kiri yang sama
dengan parameter.py, lalu diberi derau piksel, delay, dan dipotong batas gambar.

Topic keluaran (sama dengan di ROV asli):
  /detection1        apriltag_msgs/AprilTagDetectionArray   (kamera kiri, piksel)
  /detection2        apriltag_msgs/AprilTagDetectionArray   (kamera kanan, piksel)
  /apriltag/corners  geometry_msgs/PolygonStamped           (3D, frame kamera kiri, Z dari disparitas)
  /sim/kamera/terlihat std_msgs/Bool                         (tag di dalam gambar atau tidak)

Kenapa tidak me-render kamera Gazebo: render 2 kamera 848x480 butuh GPU/RAM besar
dan GUI (laptop sudah berat), sedangkan yang diuji adalah hukum kendali. Geometri,
intrinsik, baseline, laju 30 Hz, derau dan delay tetap disamakan.
"""
import collections

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
from geometry_msgs.msg import PolygonStamped, Point32
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

# ---- sama dengan IBVS/ibvs/parameter.py ----
FX, FY, CX, CY = 422.639, 424.172, 426.330, 240.828
W, H = 848, 480
BLINE = 0.0963889490758516
TAG_SIZE = 0.2065
Z_DES = 1.5
T_CF_LEFT = np.array([
    [0.02514123, -0.99910152, -0.03411855, 0.06240867],
    [-0.08710579, 0.03181017, -0.99569106, 0.00550117],
    [0.99588177, 0.02800482, -0.08622778, -0.19851982],
    [0.0, 0.0, 0.0, 1.0]])


def quat_to_R(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def _T_dari(tr):
    t, q = tr.transform.translation, tr.transform.rotation
    T = np.eye(4)
    T[:3, :3] = quat_to_R(q.x, q.y, q.z, q.w)
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def find_pose(msg, model):
    """Ambil pose model dari TFMessage hasil bridge Pose_V (kalau child_frame_id terisi)."""
    for tr in msg.transforms:
        cid = tr.child_frame_id
        if cid == model or cid.endswith('/' + model) or cid.endswith('::' + model):
            return _T_dari(tr)
    return None


class GzPoseStream:
    """Baca pose model langsung dari `gz topic -e` (stream terus, di thread terpisah).

    Dipakai karena bridge ros_gz Jazzy/Harmonic mengirim child_frame_id kosong untuk Pose_V, dan
    isi /dynamic_pose/info tidak selalu sama (entity yang tidak bergerak bisa tidak dikirim),
    jadi pencarian berdasarkan indeks tidak bisa dipercaya. Teks protobuf memuat nama tiap pose.
    """

    def __init__(self, model, world, log=print):
        import subprocess
        import threading
        self.model, self.log = model, log
        self.T, self.n, self.t_wall = None, 0, 0.0
        import shutil
        pre = ['stdbuf', '-oL'] if shutil.which('stdbuf') else []     # supaya output tidak ditahan buffer pipe
        self.proc = subprocess.Popen(pre + ['gz', 'topic', '-e', '-t', f'/world/{world}/dynamic_pose/info'],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        import atexit
        atexit.register(self.stop)
        threading.Thread(target=self._baca, daemon=True).start()
        log(f'Pose "{model}" dibaca langsung dari gz topic /world/{world}/dynamic_pose/info')

    def _baca(self):
        import time
        stack, nama, val = [], None, None
        for line in self.proc.stdout:
            line = line.strip()
            if not line:
                continue
            if line.endswith('{'):
                blk = line[:-1].strip()
                stack.append(blk)
                if blk == 'pose' and len(stack) == 1:
                    nama, val = None, {'position': [0.0, 0.0, 0.0], 'orientation': [0.0, 0.0, 0.0, 0.0],
                                       'ada_q': False}
                continue
            if line == '}':
                blk = stack.pop() if stack else None
                if blk == 'pose' and not stack and nama == self.model and val is not None:
                    q = val['orientation'] if val['ada_q'] else [0.0, 0.0, 0.0, 1.0]
                    if sum(v * v for v in q) < 1e-9:
                        q = [0.0, 0.0, 0.0, 1.0]
                    T = np.eye(4)
                    T[:3, :3] = quat_to_R(*q)
                    T[:3, 3] = val['position']
                    self.T, self.n, self.t_wall = T, self.n + 1, time.time()
                continue
            if ':' not in line or val is None or not stack or stack[0] != 'pose':
                continue
            k, v = [x.strip() for x in line.split(':', 1)]
            if len(stack) == 1 and k == 'name':
                nama = v.strip('"')
            elif len(stack) == 2 and stack[1] in ('position', 'orientation'):
                idx = 'xyzw'.find(k)
                if idx >= 0 and (stack[1] == 'orientation' or idx < 3):
                    val[stack[1]][idx] = float(v)
                    if stack[1] == 'orientation':
                        val['ada_q'] = True

    def stop(self):
        try:
            self.proc.terminate()
        except Exception:     # noqa
            pass


class PencariPose:
    """Ground truth ROV: dari child_frame_id kalau terisi, kalau tidak dari GzPoseStream."""

    def __init__(self, model, world, log=print):
        self.model, self.world, self.log = model, world, log
        self.stream = None

    def __call__(self, msg=None):
        if msg is not None:
            T = find_pose(msg, self.model)
            if T is not None:
                return T
        if self.stream is None:
            self.stream = GzPoseStream(self.model, self.world, self.log)
        return self.stream.T


class KameraVirtual(Node):
    def __init__(self):
        super().__init__('kamera_virtual')
        p = self.declare_parameter
        p('pose_topic', '/gz/dynamic_pose')
        p('model', 'udin_rov')
        p('world', 'bluerov2_underwater')
        p('spawn_xyz', [0.0, 0.0, -2.0])     # pose awal ROV di world (ENU), sama dengan world file
        p('spawn_yaw', 0.0)
        p('rate', 30.0)
        p('delay', 0.05)                     # [s]
        p('px_std', 0.3)                     # derau pojok [px]
        p('disp_std', 0.3)                   # derau u kamera kanan [px] -> derau Z
        p('tag_id', 0)
        p('seed', 1)
        gp = lambda n: self.get_parameter(n).value
        self.model = gp('model')
        self.cari = PencariPose(self.model, gp('world'), self.get_logger().info)
        self.delay = float(gp('delay'))
        self.px_std = float(gp('px_std'))
        self.disp_std = float(gp('disp_std'))
        self.tag_id = int(gp('tag_id'))
        self.rng = np.random.default_rng(int(gp('seed')))

        # Pose tag: frame tag = frame kamera kiri saat ROV di pose awal, digeser Z_DES ke depan.
        T_WB0 = np.eye(4)
        T_WB0[:3, :3] = rpy_to_R(0.0, 0.0, float(gp('spawn_yaw')))
        T_WB0[:3, 3] = gp('spawn_xyz')
        T_off = np.eye(4)
        T_off[2, 3] = Z_DES
        self.T_FC = np.linalg.inv(T_CF_LEFT)         # kamera di frame base_link (FLU) = IMU FCU
        self.T_WT = T_WB0 @ self.T_FC @ T_off
        h = TAG_SIZE / 2.0
        q_tag = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]]).T   # urutan pojok apriltag
        self.corn_W = (self.T_WT[:3, :3] @ q_tag) + self.T_WT[:3, 3:4]
        self.get_logger().info(
            f"Tag di world: xyz={self.T_WT[:3, 3].round(4)}  (harus sama dengan world file)")

        self.T_WB = None
        self.create_subscription(TFMessage, gp('pose_topic'), self.cb_pose, 50)
        self.pub_d1 = self.create_publisher(AprilTagDetectionArray, '/detection1', qos_profile_sensor_data)
        self.pub_d2 = self.create_publisher(AprilTagDetectionArray, '/detection2', qos_profile_sensor_data)
        self.pub_c = self.create_publisher(PolygonStamped, '/apriltag/corners', qos_profile_sensor_data)
        self.pub_vis = self.create_publisher(Bool, '/sim/kamera/terlihat', 10)
        self.queue = collections.deque()
        self.create_timer(1.0 / float(gp('rate')), self.cb_capture)
        self.create_timer(0.002, self.cb_release)
        self.n_pose = 0

    def cb_pose(self, msg):
        self.n_msg = getattr(self, 'n_msg', 0) + 1
        T = self.cari(msg)
        if T is not None:
            self.T_WB = T
            self.n_pose += 1
        else:
            self.nama_terlihat = sorted({tr.child_frame_id for tr in msg.transforms})[:15]

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_capture(self):
        if self.T_WB is None:
            if getattr(self, 'n_msg', 0) == 0:
                txt = 'Belum ada pesan sama sekali di ' + self.get_parameter('pose_topic').value + ' (cek ros_gz_bridge / nama world).'
            else:
                txt = (f'Pesan pose masuk, tapi model "{self.model}" tidak ada. '
                       f'Nama yang ada: {getattr(self, "nama_terlihat", [])}')
            self.get_logger().warn(txt, throttle_duration_sec=5.0)
            return
        t_cap = self.get_clock().now()
        T_CW = T_CF_LEFT @ np.linalg.inv(self.T_WB)
        Pc = T_CW[:3, :3] @ self.corn_W + T_CW[:3, 3:4]        # kamera kiri (optical)
        Pr = Pc - np.array([[BLINE], [0.0], [0.0]])             # kamera kanan
        ok = bool(np.all(Pc[2] > 0.1))
        meas = None
        if ok:
            u = FX * Pc[0] / Pc[2] + CX + self.px_std * self.rng.standard_normal(4)
            v = FY * Pc[1] / Pc[2] + CY + self.px_std * self.rng.standard_normal(4)
            ur = FX * Pr[0] / Pr[2] + CX + self.disp_std * self.rng.standard_normal(4)
            vr = FY * Pr[1] / Pr[2] + CY
            ok = bool(np.all((u >= 0) & (u < W) & (v >= 0) & (v < H) & (ur >= 0) & (ur < W)))
            disp = u - ur
            ok = ok and bool(np.all(disp > 1e-3))
            if ok:
                Z = FX * BLINE / disp                               # stereo_triangulator
                X = (u - CX) * Z / FX
                Y = (v - CY) * Z / FY
                meas = (u, v, ur, vr, X, Y, Z)
        self.queue.append((self.now_s() + self.delay, t_cap.to_msg(), ok, meas))

    def cb_release(self):
        t = self.now_s()
        while self.queue and self.queue[0][0] <= t:
            _, stamp, ok, meas = self.queue.popleft()
            self.publish(stamp, ok, meas)

    def det_array(self, stamp, frame, uu, vv):
        arr = AprilTagDetectionArray()
        arr.header.stamp = stamp
        arr.header.frame_id = frame
        if uu is None:
            return arr
        d = AprilTagDetection()
        d.family = '36h11'
        d.id = self.tag_id
        d.hamming = 0
        d.decision_margin = 100.0
        d.centre.x = float(np.mean(uu))
        d.centre.y = float(np.mean(vv))
        for i in range(4):
            d.corners[i].x = float(uu[i])
            d.corners[i].y = float(vv[i])
        arr.detections.append(d)
        return arr

    def publish(self, stamp, ok, meas):
        self.pub_vis.publish(Bool(data=ok))
        if not ok:
            self.pub_d1.publish(self.det_array(stamp, 'left_camera_optical_frame', None, None))
            self.pub_d2.publish(self.det_array(stamp, 'right_camera_optical_frame', None, None))
            return
        u, v, ur, vr, X, Y, Z = meas
        # urutan sama dengan ROV asli: detection dulu, baru corners
        self.pub_d1.publish(self.det_array(stamp, 'left_camera_optical_frame', u, v))
        self.pub_d2.publish(self.det_array(stamp, 'right_camera_optical_frame', ur, vr))
        poly = PolygonStamped()
        poly.header.stamp = stamp
        poly.header.frame_id = 'left_camera_optical_frame'
        for i in range(4):
            poly.polygon.points.append(Point32(x=float(X[i]), y=float(Y[i]), z=float(Z[i])))
        self.pub_c.publish(poly)


def main():
    rclpy.init()
    node = KameraVirtual()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
