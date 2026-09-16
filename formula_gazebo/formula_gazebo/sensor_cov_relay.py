"""Relay que injeta covariancia realista nas mensagens do Gazebo (que chegam com covariancia zero).

robot_localization interpreta covariancia zero como quase-certeza absoluta; com gate de rejeicao isso faz
o filtro descartar medidas normais e correr em malha aberta (validacao 2026-09-16: posicao fugindo >100 m
com yaw correto). Este no republica:
  /odom_wheel -> /odom_wheel/cov   (twist: vx, vyaw)
  /imu/data   -> /imu/data/cov     (angular_velocity, linear_acceleration)
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class SensorCovRelay(Node):
    def __init__(self):
        super().__init__('sensor_cov_relay')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('wheel_v_std', 0.10)        # m/s
        self.declare_parameter('wheel_yaw_rate_std', 0.05)  # rad/s
        self.declare_parameter('gyro_std', 0.01)            # rad/s
        self.declare_parameter('accel_std', 0.20)           # m/s^2
        self.pub_odom = self.create_publisher(Odometry, '/odom_wheel/cov', 10)
        self.pub_imu = self.create_publisher(Imu, '/imu/data/cov', 10)
        self.create_subscription(Odometry, '/odom_wheel', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)

    def on_odom(self, msg: Odometry):
        v = float(self.get_parameter('wheel_v_std').value) ** 2
        w = float(self.get_parameter('wheel_yaw_rate_std').value) ** 2
        cov = [0.0] * 36
        cov[0], cov[7], cov[14] = v, v, v          # vx vy vz
        cov[21], cov[28], cov[35] = w, w, w        # vroll vpitch vyaw
        msg.twist.covariance = cov
        msg.pose.covariance = [1e3 if i in (0, 7, 14, 21, 28, 35) else 0.0 for i in range(36)]  # pose: nao confiar
        self.pub_odom.publish(msg)

    def on_imu(self, msg: Imu):
        g = float(self.get_parameter('gyro_std').value) ** 2
        a = float(self.get_parameter('accel_std').value) ** 2
        msg.angular_velocity_covariance = [g, 0.0, 0.0, 0.0, g, 0.0, 0.0, 0.0, g]
        msg.linear_acceleration_covariance = [a, 0.0, 0.0, 0.0, a, 0.0, 0.0, 0.0, a]
        msg.orientation_covariance = [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]   # sem orientacao
        self.pub_imu.publish(msg)


def main():
    rclpy.init()
    node = SensorCovRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
