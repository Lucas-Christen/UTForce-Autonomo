"""gnss_enu: sensor_msgs/NavSatFix -> nav_msgs/Odometry (x, y ENU no frame `map`) com datum fixo.

Substitui o navsat_transform_node (que exigia heading/odometria para alinhar o frame e, na validacao de
2026-09-16, publicava (0, 0)). Datum: parametros `datum_lat/lon`, ou o PRIMEIRO fix valido se nao informados.
Covariancia: copiada do fix (position_covariance) ou `default_sigma`. Fixes sem status >= FIX sao descartados.
Roda identico no carro (ponte CAN) e no simulador (vehicle_sensor_adapter).
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus

from formula_autonomy.localization.geo import latlon_to_enu


class GnssEnu(Node):
    def __init__(self):
        super().__init__('gnss_enu')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('datum_lat', float('nan'))
        self.declare_parameter('datum_lon', float('nan'))
        self.declare_parameter('default_sigma', 1.5)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_footprint')
        self.declare_parameter('fix_topic', '/gps/fix')
        self.declare_parameter('output_topic', '/odometry/gps')
        lat, lon = self.get_parameter('datum_lat').value, self.get_parameter('datum_lon').value
        self.datum = None if (math.isnan(lat) or math.isnan(lon)) else (float(lat), float(lon))
        self.pub = self.create_publisher(Odometry, self.get_parameter('output_topic').value, 10)
        self.create_subscription(NavSatFix, self.get_parameter('fix_topic').value, self.on_fix, qos_profile_sensor_data)
        self.n = 0

    def on_fix(self, msg: NavSatFix):
        if msg.status.status < NavSatStatus.STATUS_FIX or math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        if self.datum is None:
            self.datum = (float(msg.latitude), float(msg.longitude))
            self.get_logger().info(f'datum fixado no primeiro fix: {self.datum}')
        x, y = latlon_to_enu(msg.latitude, msg.longitude, *self.datum)
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.get_parameter('frame_id').value
        odom.child_frame_id = self.get_parameter('child_frame_id').value
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.w = 1.0
        s2 = float(self.get_parameter('default_sigma').value) ** 2
        cxx = msg.position_covariance[0] if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN and msg.position_covariance[0] > 0 else s2
        cyy = msg.position_covariance[4] if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN and msg.position_covariance[4] > 0 else s2
        cov = [0.0] * 36
        cov[0], cov[7] = float(cxx), float(cyy)
        cov[14] = cov[21] = cov[28] = cov[35] = 1e6
        odom.pose.covariance = cov
        odom.twist.covariance = [1e6 if i in (0, 7, 14, 21, 28, 35) else 0.0 for i in range(36)]
        self.pub.publish(odom)
        self.n += 1
        if self.n == 1:
            self.get_logger().info(f'gnss_enu ativo: {self.get_parameter("fix_topic").value} -> {self.get_parameter("output_topic").value}')


def main():
    rclpy.init()
    node = GnssEnu()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
