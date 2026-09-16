"""Avalia a localizacao estimada (/odom) contra o ground truth do Gazebo (/ground_truth/odom).

Publica /localization/ate (erro de posicao instantaneo, m) e loga media/RMS/maximo a cada 5 s.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32


class LocalizationEval(Node):
    def __init__(self):
        super().__init__('localization_eval')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('estimate_topic', '/odom')
        self.declare_parameter('truth_topic', '/ground_truth/odom')
        self.truth = None
        self.n = 0
        self.sum_e = 0.0
        self.sum_e2 = 0.0
        self.max_e = 0.0
        self.sum_yaw = 0.0
        self.pub = self.create_publisher(Float32, '/localization/ate', 10)
        self.create_subscription(Odometry, self.get_parameter('truth_topic').value, self.on_truth, 20)
        self.create_subscription(Odometry, self.get_parameter('estimate_topic').value, self.on_estimate, 20)
        self.create_timer(5.0, self.report)

    @staticmethod
    def yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def on_truth(self, msg):
        self.truth = msg

    def on_estimate(self, msg):
        if self.truth is None:
            return
        dx = msg.pose.pose.position.x - self.truth.pose.pose.position.x
        dy = msg.pose.pose.position.y - self.truth.pose.pose.position.y
        e = math.hypot(dx, dy)
        dyaw = (self.yaw(msg.pose.pose.orientation) - self.yaw(self.truth.pose.pose.orientation) + math.pi) % (2 * math.pi) - math.pi
        self.n += 1
        self.sum_e += e
        self.sum_e2 += e * e
        self.max_e = max(self.max_e, e)
        self.sum_yaw += abs(dyaw)
        self.pub.publish(Float32(data=float(e)))

    def report(self):
        if self.n == 0:
            self.get_logger().info('[ATE] aguardando /odom e /ground_truth/odom ...')
            return
        self.get_logger().info(
            f"[ATE] n={self.n} media={self.sum_e / self.n:.3f} m rms={math.sqrt(self.sum_e2 / self.n):.3f} m "
            f"max={self.max_e:.3f} m | erro yaw medio={math.degrees(self.sum_yaw / self.n):.2f} graus")


def main():
    rclpy.init()
    node = LocalizationEval()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
