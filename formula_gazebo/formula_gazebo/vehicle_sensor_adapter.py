"""Adaptador: sensores do Gazebo -> contrato de sensores da telemetria CAN (o que a ponte can_to_ros2_bridge publica no carro).

  /joint_states        -> /vehicle/wheel_speeds  (Float32MultiArray [fl, fr, rl, rr] m/s, 100 Hz)
                       -> /vehicle/steering_angle (Float32 rad, esquerda +, equivalente Ackermann)
  /imu/data (gz)       -> /imu/data_raw (Imu sem orientacao, ruido BNO085)
                       -> /imu/data_fused (Imu com orientacao: yaw real + ruido/bias lento; simula BNO085 9-DoF)
  /ground_truth/odom   -> /gps/fix (NavSatFix lat/lon em torno de um datum, sigma, atraso, dropout; NEO-M8N)
                       -> /gps/vel (TwistWithCovarianceStamped: velocidade e rumo GNSS)
Acima deste no a pilha de localizacao e identica a do carro.
"""
import math
import random
from collections import deque

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, NavSatFix, NavSatStatus
from std_msgs.msg import Float32, Float32MultiArray

from formula_gazebo.wheel_odometry import ackermann_equivalent_steer

R_EARTH = 6378137.0


def enu_to_latlon(x: float, y: float, lat0: float, lon0: float):
    """ENU local (m) -> lat/lon (graus) por aproximacao equiretangular (erro < 1 cm em ~1 km)."""
    lat = lat0 + math.degrees(y / R_EARTH)
    lon = lon0 + math.degrees(x / (R_EARTH * math.cos(math.radians(lat0))))
    return lat, lon


def latlon_to_enu(lat: float, lon: float, lat0: float, lon0: float):
    y = math.radians(lat - lat0) * R_EARTH
    x = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return x, y


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class VehicleSensorAdapter(Node):
    def __init__(self):
        super().__init__('vehicle_sensor_adapter')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        p = self.declare_parameter
        p('wheel_radius', 0.255)
        p('gps_rate_hz', 10.0)
        p('gps_sigma', 1.5)              # m  (NEO-M8N ~1.5-2.5; RTK 0.02-0.05)
        p('gps_latency', 0.15)           # s
        p('gps_dropout', 0.0)            # fracao de fixes perdidos
        p('datum_lat', -25.0945)         # UTFPR Ponta Grossa (aprox.)
        p('datum_lon', -50.1633)
        p('heading_sigma_deg', 1.0)      # BNO085 fundido
        p('heading_bias_deg', 0.5)
        p('gyro_sigma', 0.004)           # rad/s
        p('accel_sigma', 0.05)           # m/s^2
        p('seed', 7)
        self.rng = random.Random(int(self.get_parameter('seed').value))
        self.r = float(self.get_parameter('wheel_radius').value)

        self.pub_wheels = self.create_publisher(Float32MultiArray, '/vehicle/wheel_speeds', 10)
        self.pub_steer = self.create_publisher(Float32, '/vehicle/steering_angle', 10)
        self.pub_imu_raw = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.pub_imu_fused = self.create_publisher(Imu, '/imu/data_fused', 10)
        self.pub_fix = self.create_publisher(NavSatFix, '/gps/fix', 10)
        self.pub_gvel = self.create_publisher(TwistWithCovarianceStamped, '/gps/vel', 10)

        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 20)
        self.truth_yaw = 0.0
        self.heading_bias = math.radians(float(self.get_parameter('heading_bias_deg').value))
        self.gps_queue = deque()
        self.last_gps_t = None
        self.n_fix = 0

    # ------------------------------------------------------------ rodas / volante
    def on_joints(self, msg: JointState):
        names = list(msg.name)
        if not msg.velocity or len(msg.velocity) < len(names):
            return
        try:
            w = [msg.velocity[names.index(j)] for j in ('wheel_fl_joint', 'wheel_fr_joint', 'wheel_rl_joint', 'wheel_rr_joint')]
            s_fl = msg.position[names.index('steer_fl_joint')]
            s_fr = msg.position[names.index('steer_fr_joint')]
        except ValueError:
            return
        arr = Float32MultiArray()
        arr.data = [float(self.r * wi) for wi in w]
        self.pub_wheels.publish(arr)
        self.pub_steer.publish(Float32(data=float(ackermann_equivalent_steer(s_fl, s_fr))))

    # ------------------------------------------------------------ IMU
    def on_imu(self, msg: Imu):
        gs = float(self.get_parameter('gyro_sigma').value)
        as_ = float(self.get_parameter('accel_sigma').value)
        raw = Imu()
        raw.header = msg.header
        raw.header.frame_id = 'imu_link'
        raw.angular_velocity.x = msg.angular_velocity.x + self.rng.gauss(0, gs)
        raw.angular_velocity.y = msg.angular_velocity.y + self.rng.gauss(0, gs)
        raw.angular_velocity.z = msg.angular_velocity.z + self.rng.gauss(0, gs)
        raw.linear_acceleration.x = msg.linear_acceleration.x + self.rng.gauss(0, as_)
        raw.linear_acceleration.y = msg.linear_acceleration.y + self.rng.gauss(0, as_)
        raw.linear_acceleration.z = msg.linear_acceleration.z + self.rng.gauss(0, as_)
        raw.angular_velocity_covariance = [gs * gs, 0, 0, 0, gs * gs, 0, 0, 0, gs * gs]
        raw.linear_acceleration_covariance = [as_ * as_, 0, 0, 0, as_ * as_, 0, 0, 0, as_ * as_]
        raw.orientation_covariance = [-1.0] + [0.0] * 8
        self.pub_imu_raw.publish(raw)

        fused = Imu()
        fused.header = raw.header
        fused.angular_velocity = raw.angular_velocity
        fused.linear_acceleration = raw.linear_acceleration
        fused.angular_velocity_covariance = raw.angular_velocity_covariance
        fused.linear_acceleration_covariance = raw.linear_acceleration_covariance
        hs = math.radians(float(self.get_parameter('heading_sigma_deg').value))
        # bias lento (random walk limitado) + ruido branco no heading
        self.heading_bias += self.rng.gauss(0, 1e-4)
        self.heading_bias = max(-math.radians(2.0), min(math.radians(2.0), self.heading_bias))
        yaw = self.truth_yaw + self.heading_bias + self.rng.gauss(0, hs)
        fused.orientation.z = math.sin(yaw / 2.0)
        fused.orientation.w = math.cos(yaw / 2.0)
        fused.orientation_covariance = [1e-3, 0, 0, 0, 1e-3, 0, 0, 0, hs * hs]
        self.pub_imu_fused.publish(fused)

    # ------------------------------------------------------------ GNSS
    def on_truth(self, msg: Odometry):
        self.truth_yaw = yaw_from_quat(msg.pose.pose.orientation)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        period = 1.0 / float(self.get_parameter('gps_rate_hz').value)
        if self.last_gps_t is not None and t - self.last_gps_t < period - 1e-6:
            self._flush_gps(t)
            return
        self.last_gps_t = t
        if self.rng.random() < float(self.get_parameter('gps_dropout').value):
            return
        s = float(self.get_parameter('gps_sigma').value)
        x = msg.pose.pose.position.x + self.rng.gauss(0, s)
        y = msg.pose.pose.position.y + self.rng.gauss(0, s)
        lat, lon = enu_to_latlon(x, y, float(self.get_parameter('datum_lat').value), float(self.get_parameter('datum_lon').value))
        vx, vy = msg.twist.twist.linear.x, msg.twist.twist.linear.y
        speed = math.hypot(vx, vy)
        heading = self.truth_yaw
        # entra na fila com o atraso do receptor; publicada quando o tempo de sim alcancar t + latency
        self.gps_queue.append((t + float(self.get_parameter('gps_latency').value), t, lat, lon, s, speed, heading))
        self._flush_gps(t)

    def _flush_gps(self, now: float):
        while self.gps_queue and self.gps_queue[0][0] <= now:
            _release, t_meas, lat, lon, s, speed, heading = self.gps_queue.popleft()
            fix = NavSatFix()
            fix.header.stamp.sec = int(t_meas)
            fix.header.stamp.nanosec = int((t_meas - int(t_meas)) * 1e9)
            fix.header.frame_id = 'gps_link'
            fix.status.status = NavSatStatus.STATUS_FIX
            fix.status.service = NavSatStatus.SERVICE_GPS
            fix.latitude, fix.longitude, fix.altitude = lat, lon, 900.0
            fix.position_covariance = [s * s, 0, 0, 0, s * s, 0, 0, 0, (2 * s) ** 2]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            self.pub_fix.publish(fix)
            vel = TwistWithCovarianceStamped()
            vel.header = fix.header
            vel.twist.twist.linear.x = speed * math.cos(heading)
            vel.twist.twist.linear.y = speed * math.sin(heading)
            vel.twist.covariance = [0.1] * 0 + [0.0] * 36
            vel.twist.covariance[0] = vel.twist.covariance[7] = 0.1 ** 2
            self.pub_gvel.publish(vel)
            self.n_fix += 1
            if self.n_fix == 1:
                self.get_logger().info(f'GNSS (contrato CAN) ativo: sigma {s} m, atraso {self.get_parameter("gps_latency").value} s')


def main():
    rclpy.init()
    node = VehicleSensorAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
