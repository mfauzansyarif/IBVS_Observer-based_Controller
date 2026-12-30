#!/usr/bin/env python3
"""IMU kamera (RealSense) virtual untuk UKF ibvs2.

Model Gazebo SUPRI tidak punya IMU kamera dan model.sdf tidak diubah. IMU kamera
dibuat dari IMU FCU SITL (/mavros/imu/data_raw, FLU) yang diputar ke frame IMU
kamera, kebalikan persis dari yang dilakukan ibvs2.cb_camera_imu:
    a_B = R_BI a_I   ->   a_I = R_BI^T R_BF a_F
Lengan tuas (offset ~20 cm) diabaikan, lalu ditambah derau dan bias sendiri.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu

T_CF_LEFT = np.array([
    [0.02514123, -0.99910152, -0.03411855, 0.06240867],
    [-0.08710579, 0.03181017, -0.99569106, 0.00550117],
    [0.99588177, 0.02800482, -0.08622778, -0.19851982],
    [0.0, 0.0, 0.0, 1.0]])
T_CI_LEFT = np.array([
    [0.99992266, -0.00464711, -0.01153608, 0.02432047],
    [0.00466818, 0.99998748, 0.00180012, -0.0191817],
    [0.01152757, -0.00185383, 0.99993184, -0.02754048],
    [0.0, 0.0, 0.0, 1.0]])
T_BF = np.eye(4)
T_BF[:3, :3] = np.diag([1.0, -1.0, -1.0])
T_BI = T_BF @ np.linalg.inv(T_CF_LEFT) @ T_CI_LEFT       # sama dengan parameter.py
R_IF = T_BI[:3, :3].T @ T_BF[:3, :3]


class ImuKamera(Node):
    def __init__(self):
        super().__init__('imu_kamera')
        self.declare_parameter('acc_std', 0.02)       # [m/s^2]
        self.declare_parameter('gyro_std', 0.002)     # [rad/s]
        self.declare_parameter('acc_bias', [0.02, -0.01, 0.015])
        self.declare_parameter('gyro_bias', [0.001, -0.0005, 0.0008])
        g = lambda n: self.get_parameter(n).value
        self.acc_std, self.gyro_std = float(g('acc_std')), float(g('gyro_std'))
        self.acc_bias, self.gyro_bias = np.array(g('acc_bias')), np.array(g('gyro_bias'))
        self.rng = np.random.default_rng(2)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=25)
        self.pub = self.create_publisher(Imu, '/camera/imu', qos)
        self.create_subscription(Imu, '/mavros/imu/data_raw', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        a = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        a = R_IF @ a + self.acc_bias + self.acc_std * self.rng.standard_normal(3)
        w = R_IF @ w + self.gyro_bias + self.gyro_std * self.rng.standard_normal(3)
        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'camera_imu_optical_frame'
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = map(float, a)
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = map(float, w)
        out.orientation_covariance[0] = -1.0
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ImuKamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
