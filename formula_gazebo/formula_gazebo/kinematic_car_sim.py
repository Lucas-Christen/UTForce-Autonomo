"""Simulador cinematico Ackermann (bicycle model) para o modo RViz-only.

Substitui o Gazebo em display.launch.py: recebe /cmd_vel, integra a pose a 50 Hz,
publica /joint_states e a TF odom -> base_footprint. Puramente cinematico (sem massa
nem escorregamento). Antes chamado car_controller.py. Desde v2.1 interpreta /cmd_vel.angular.z
como taxa de guinada (rad/s), igual ao Gazebo.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
import math

class KinematicCarSim(Node):
    def __init__(self):
        super().__init__('kinematic_car_sim')

        # Parâmetros Veiculares (em metros)
        self.wheelbase = 1.60       # Entre-eixos (L)
        self.track_width = 1.22      # Bitola dianteira (W)
        self.wheel_radius = 0.255    # Raio das rodas (R)
        self.max_steer = 0.45        # Ângulo máximo de esterçamento (~26 graus)

        # Estado da Pose no mundo (Odometria)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # Entradas e velocidades suavizadas
        self.target_v = 0.0
        self.target_steer = 0.0
        self.current_v = 0.0
        self.current_steer = 0.0
        self.wheel_angle = 0.0

        # Watchdog para parada suave ao soltar teclas
        self.last_cmd_time = self.get_clock().now()

        # Subscrição ao /cmd_vel
        self.sub_cmd_vel = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Publicadores
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Loop de controle a 50 Hz (20 ms)
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.update_physics)

        self.get_logger().info("Controlador Ackermann Suave Inicializado com Sucesso!")

    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = self.get_clock().now()

        # Velocidade linear desejada
        self.target_v = msg.linear.x

        # angular.z e taxa de guinada (Twist padrao ROS), como no plugin AckermannSteering do Gazebo:
        # delta = atan(L * omega / v). Com v ~ 0 e omega != 0, satura no batente (pre-esterco parado).
        w = msg.angular.z
        if abs(w) < 1e-6:
            raw_steer = 0.0
        elif abs(self.target_v) < 1e-3:
            raw_steer = math.copysign(self.max_steer, w)
        else:
            raw_steer = math.atan(self.wheelbase * w / self.target_v)
        self.target_steer = max(-self.max_steer, min(self.max_steer, raw_steer))

    def update_physics(self):
        now = self.get_clock().now()

        # Watchdog: se não receber comandos por mais de 0.8s, reduz a velocidade suavemente
        time_since_cmd = (now - self.last_cmd_time).nanoseconds * 1e-9
        if time_since_cmd > 0.8:
            self.target_v = 0.0
            self.target_steer = 0.0

        # 1. Filtro de suavização (Inércia realista do carro e da caixa de direção)
        # Evita transições bruscas que fazem as rodas pularem/vibrarem
        self.current_v += (self.target_v - self.current_v) * 0.10
        self.current_steer += (self.target_steer - self.current_steer) * 0.12

        # 2. Cinemática de Ackermann exata (rodas dianteiras com raios concêntricos)
        tan_delta = math.tan(self.current_steer)
        if abs(tan_delta) > 1e-4:
            r_turn = self.wheelbase / tan_delta
            steer_left = math.atan(self.wheelbase / (r_turn - self.track_width / 2.0))
            steer_right = math.atan(self.wheelbase / (r_turn + self.track_width / 2.0))
        else:
            steer_left = self.current_steer
            steer_right = self.current_steer

        # 3. Integração de Movimento (Bicycle Model)
        v = self.current_v
        if abs(self.current_steer) > 1e-4 and abs(v) > 0.01:
            w = (v / self.wheelbase) * math.tan(self.current_steer)
        else:
            w = 0.0

        self.yaw += w * self.dt
        self.x += v * math.cos(self.yaw) * self.dt
        self.y += v * math.sin(self.yaw) * self.dt

        # 4. Rotação das Rodas (com normalização de 0 a 2*pi para evitar jitter de float)
        wheel_speed = v / self.wheel_radius
        self.wheel_angle = math.fmod(self.wheel_angle + wheel_speed * self.dt, 2.0 * math.pi)

        # 5. Publicação de TF (odom -> base_footprint)
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(self.yaw / 2.0)
        t.transform.rotation.w = math.cos(self.yaw / 2.0)
        self.tf_broadcaster.sendTransform(t)

        # 6. Publicação do estado das juntas (JointState)
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = [
            'steer_fl_joint',
            'steer_fr_joint',
            'wheel_fl_joint',
            'wheel_fr_joint',
            'wheel_rl_joint',
            'wheel_rr_joint'
        ]
        js.position = [
            steer_left,
            steer_right,
            self.wheel_angle,
            self.wheel_angle,
            self.wheel_angle,
            self.wheel_angle
        ]
        self.joint_pub.publish(js)

def main():
    rclpy.init()
    node = KinematicCarSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
