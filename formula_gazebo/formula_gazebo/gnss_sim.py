"""GNSS RTK simulado: posicao real do Gazebo + ruido gaussiano (+ dropout opcional), publicada como Odometry.

Motivacao (bag de 2026-09-16): odometria de rodas e inobservavel a patinagem (carro parado contra um cone,
rodas a 1.8 m/s) e o EKF sem medida absoluta integra posicao fantasma a ~1.7 m/s. Um receptor RTK
(sigma 2-5 cm) ou GNSS simples (sigma 0.3-1 m) torna a posicao observavel e o filtro limitado.

Entrada : /ground_truth/odom   Saida: /gnss/odom (pose x,y em `odom`, covariancia = sigma^2)
"""
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class GnssSim(Node):
    def __init__(self):
        super().__init__('gnss_sim')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('sigma_xy', 0.05)         # m (RTK ~ 0.02-0.05; GNSS simples ~ 0.5-1.5)
        self.declare_parameter('dropout_prob', 0.0)      # fracao de amostras descartadas (perda de fix)
        self.declare_parameter('latency_s', 0.0)         # atraso simulado (aplicado no stamp)
        self.declare_parameter('seed', 42)
        self.rng = random.Random(int(self.get_parameter('seed').value))
        self.pub = self.create_publisher(Odometry, '/gnss/odom', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 20)
        self.last_pub = None
        self.n_pub = 0

    def on_truth(self, msg: Odometry):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        period = 1.0 / float(self.get_parameter('rate_hz').value)
        if self.last_pub is not None and t - self.last_pub < period - 1e-6:
            return
        self.last_pub = t
        if self.rng.random() < float(self.get_parameter('dropout_prob').value):
            return
        s = float(self.get_parameter('sigma_xy').value)
        out = Odometry()
        out.header.stamp = msg.header.stamp
        lat = float(self.get_parameter('latency_s').value)
        if lat > 0.0:
            total = t - lat
            out.header.stamp.sec = int(total)
            out.header.stamp.nanosec = int((total - int(total)) * 1e9)
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = msg.pose.pose.position.x + self.rng.gauss(0.0, s)
        out.pose.pose.position.y = msg.pose.pose.position.y + self.rng.gauss(0.0, s)
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0] = cov[7] = s * s
        cov[14] = cov[21] = cov[28] = cov[35] = 1e6      # z e orientacao: nao medidos
        out.pose.covariance = cov
        out.twist.covariance = [1e6 if i in (0, 7, 14, 21, 28, 35) else 0.0 for i in range(36)]
        self.pub.publish(out)
        self.n_pub += 1
        if self.n_pub == 1:
            self.get_logger().info(f'GNSS simulado ativo: {self.get_parameter("rate_hz").value} Hz, sigma {s} m')


def main():
    rclpy.init()
    node = GnssSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
