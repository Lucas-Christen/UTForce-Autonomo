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
from std_msgs.msg import Bool, Float32, Float32MultiArray
from geometry_msgs.msg import TwistWithCovarianceStamped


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
        # source: 'joint_states' (Gazebo) | 'can_like' (/vehicle/wheel_speeds + /vehicle/steering_angle: contrato da ponte CAN)
        self.declare_parameter('source', 'joint_states')
        self.r = float(self.get_parameter('wheel_radius').value)
        self.L = float(self.get_parameter('wheelbase').value)
        self.pub = self.create_publisher(Odometry, self.get_parameter('output_topic').value, 10)
        self.steer = 0.0
        # Deteccao de patinagem: rodas x velocidade GNSS (Doppler). Quando |v_rodas - v_gnss| > slip_threshold por
        # > slip_hold_s, infla a covariancia de v (o EKF passa a seguir o GNSS) e publica /vehicle/slip = True.
        self.declare_parameter('gnss_velocity_topic', '/gps/vel')
        self.declare_parameter('slip_threshold', 0.8)     # m/s
        self.declare_parameter('slip_hold_s', 0.4)
        self.declare_parameter('slip_v_std', 3.0)         # m/s, covariancia inflada durante patinagem
        self.gnss_v = None
        self.slip_since = None
        self.slipping = False
        self.pub_slip = self.create_publisher(Bool, '/vehicle/slip', 5)
        if self.get_parameter('gnss_velocity_topic').value:
            self.create_subscription(TwistWithCovarianceStamped, self.get_parameter('gnss_velocity_topic').value,
                                     self.on_gnss_vel, qos_profile_sensor_data)
        if self.get_parameter('source').value == 'can_like':
            self.create_subscription(Float32MultiArray, '/vehicle/wheel_speeds', self.on_wheel_speeds, qos_profile_sensor_data)
            self.create_subscription(Float32, '/vehicle/steering_angle', self.on_steer, qos_profile_sensor_data)
        else:
            self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self._prev: Optional[Tuple[float, float, float]] = None   # (t, pos_rl, pos_rr)
        self._mode_logged = False

    def _get(self, names: Sequence[str], values: Sequence[float], key: str) -> Optional[float]:
        try:
            i = names.index(key)
        except ValueError:
            return None
        return float(values[i]) if len(values) > i else None

    def on_steer(self, msg: Float32):
        self.steer = float(msg.data)

    def on_wheel_speeds(self, msg: Float32MultiArray):
        """Contrato CAN: [fl, fr, rl, rr] em m/s (ja em SI). Guinada pelo esterco equivalente recebido."""
        if len(msg.data) < 4:
            return
        v = float(msg.data[2] + msg.data[3]) / 2.0
        yaw_rate = v * math.tan(self.steer) / self.L
        if not self._mode_logged:
            self.get_logger().info(f'wheel_odometry ativo (fonte: can_like) -> {self.get_parameter("output_topic").value}')
            self._mode_logged = True
        self._publish(self.get_clock().now().to_msg(), v, yaw_rate)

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
        self._publish(msg.header.stamp, v, yaw_rate)

    def on_gnss_vel(self, msg: TwistWithCovarianceStamped):
        self.gnss_v = (math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y),
                       msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def _update_slip(self, v_wheel: float, t: float) -> bool:
        if self.gnss_v is None or abs(t - self.gnss_v[1]) > 0.6:
            return False
        if abs(abs(v_wheel) - self.gnss_v[0]) > float(self.get_parameter('slip_threshold').value):
            if self.slip_since is None:
                self.slip_since = t
            slipping = (t - self.slip_since) >= float(self.get_parameter('slip_hold_s').value)
        else:
            self.slip_since = None
            slipping = False
        if slipping != self.slipping:
            self.slipping = slipping
            self.pub_slip.publish(Bool(data=slipping))
            self.get_logger().warn(f"{'⚠️ PATINAGEM: rodas ' + f'{v_wheel:.2f}' + ' m/s x GNSS ' + f'{self.gnss_v[0]:.2f}' + ' m/s' if slipping else '✅ patinagem encerrada'}")
        return slipping

    def _publish(self, stamp, v: float, yaw_rate: float):
        t = stamp.sec + stamp.nanosec * 1e-9
        slipping = self._update_slip(v, t)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.get_parameter('odom_frame').value
        odom.child_frame_id = self.get_parameter('base_frame').value
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = yaw_rate
        sv = float(self.get_parameter('slip_v_std' if slipping else 'v_std').value) ** 2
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
