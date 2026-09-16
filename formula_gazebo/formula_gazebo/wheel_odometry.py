"""Odometria de rodas MEDIDA a partir de /joint_states (rodas traseiras tracionadas + esterco dianteiro).

Motivacao (validacao 2026-09-16): o /odom_wheel do plugin AckermannSteering publica a velocidade COMANDADA
(igual ao comando ate 1e-10), o que enviesa o EKF quando o carro nao segue o comando (aceleracao forte,
frenagem, escorregamento). Aqui:
    v      = r * (w_rl + w_rr) / 2
    delta  = equivalente Ackermann de (steer_fl, steer_fr)   [cot(delta) = (cot dL + cot dR) / 2]
    yaw_rt = v * tan(delta) / L
Publica nav_msgs/Odometry em /odom_wheel/measured (twist com covariancia; pose com covariancia enorme).
Se o JointState vier sem velocidades, deriva as posicoes (continuas) numericamente.
"""
import math
from typing import Optional, Sequence, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def ackermann_equivalent_steer(steer_left: float, steer_right: float) -> float:
    if abs(steer_left) < 1e-4 or abs(steer_right) < 1e-4 or (steer_left * steer_right) < 0.0:
        return float((steer_left + steer_right) / 2.0)
    cot = (1.0 / math.tan(steer_left) + 1.0 / math.tan(steer_right)) / 2.0
    return float(math.atan(1.0 / cot))


def wheel_odometry(w_rl: float, w_rr: float, steer_fl: float, steer_fr: float,
                   wheel_radius: float, wheelbase: float) -> Tuple[float, float, float]:
    """(v, yaw_rate, delta) a partir das velocidades angulares das rodas traseiras e dos angulos de esterco."""
    v = wheel_radius * (w_rl + w_rr) / 2.0
    delta = ackermann_equivalent_steer(steer_fl, steer_fr)
    yaw_rate = v * math.tan(delta) / wheelbase
    return float(v), float(yaw_rate), float(delta)


def unwrap_diff(a_new: float, a_old: float) -> float:
    d = a_new - a_old
    return (d + math.pi) % (2.0 * math.pi) - math.pi


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('wheel_radius', 0.255)
        self.declare_parameter('wheelbase', 1.60)
        self.declare_parameter('v_std', 0.08)             # m/s
        self.declare_parameter('yaw_rate_std', 0.06)      # rad/s
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('output_topic', '/odom_wheel/measured')
        self.r = float(self.get_parameter('wheel_radius').value)
        self.L = float(self.get_parameter('wheelbase').value)
        self.pub = self.create_publisher(Odometry, self.get_parameter('output_topic').value, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self._prev: Optional[Tuple[float, float, float]] = None   # (t, pos_rl, pos_rr)
        self._mode_logged = False

    def _get(self, names: Sequence[str], values: Sequence[float], key: str) -> Optional[float]:
        try:
            i = names.index(key)
        except ValueError:
            return None
        return float(values[i]) if len(values) > i else None

    def on_joints(self, msg: JointState):
        names = list(msg.name)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        w_rl = self._get(names, msg.velocity, 'wheel_rl_joint')
        w_rr = self._get(names, msg.velocity, 'wheel_rr_joint')
        mode = 'velocity'
        if w_rl is None or w_rr is None:
            p_rl = self._get(names, msg.position, 'wheel_rl_joint')
            p_rr = self._get(names, msg.position, 'wheel_rr_joint')
            if p_rl is None or p_rr is None:
                return
            if self._prev is None or t <= self._prev[0]:
                self._prev = (t, p_rl, p_rr)
                return
            dt = t - self._prev[0]
            w_rl = unwrap_diff(p_rl, self._prev[1]) / dt
            w_rr = unwrap_diff(p_rr, self._prev[2]) / dt
            self._prev = (t, p_rl, p_rr)
            mode = 'position-diff'
        s_fl = self._get(names, msg.position, 'steer_fl_joint') or 0.0
        s_fr = self._get(names, msg.position, 'steer_fr_joint') or 0.0
        if not self._mode_logged:
            self.get_logger().info(f'wheel_odometry ativo (fonte: {mode}) -> {self.get_parameter("output_topic").value}')
            self._mode_logged = True

        v, yaw_rate, _delta = wheel_odometry(w_rl, w_rr, s_fl, s_fr, self.r, self.L)
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.get_parameter('odom_frame').value
        odom.child_frame_id = self.get_parameter('base_frame').value
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = yaw_rate
        sv = float(self.get_parameter('v_std').value) ** 2
        sw = float(self.get_parameter('yaw_rate_std').value) ** 2
        cov = [0.0] * 36
        cov[0], cov[7], cov[14] = sv, sv, sv
        cov[21], cov[28], cov[35] = sw, sw, sw
        odom.twist.covariance = cov
        odom.pose.covariance = [1e3 if i in (0, 7, 14, 21, 28, 35) else 0.0 for i in range(36)]
        self.pub.publish(odom)


def main():
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
