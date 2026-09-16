"""
Visualizador da Câmera Dianteira com HUD de Telemetria F1
Abre uma janela gráfica dedicada mostrando o que a câmera do bico enxerga em tempo real.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np

from formula_autonomy.geometry import yaw_rate_to_steer

class CameraViewer(Node):
    def __init__(self):
        super().__init__('camera_viewer')
        self.bridge = CvBridge()

        self.sub_cam = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )
        self.sub_odom = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        self.sub_cmd = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        self.current_speed_kmh = 0.0
        self.current_speed_v = 0.0
        self.current_steer = 0.0
        self.frame_count = 0
        self.window_name = "🏎️ Câmera Onboard Dianteira - Fórmula Prototype"

        self.get_logger().info("=====================================================")
        self.get_logger().info("📷 JANELA DE CÂMERA ONBOARD INICIALIZADA!")
        self.get_logger().info("Aguardando frames do tópico /camera/image_raw...")
        self.get_logger().info("=====================================================")

    def odom_callback(self, msg: Odometry):
        self.current_speed_v = float(msg.twist.twist.linear.x)
        self.current_speed_kmh = abs(self.current_speed_v) * 3.6

    def cmd_callback(self, msg: Twist):
        # angular.z e taxa de guinada; converte para angulo de volante (bicycle model, L = 1.60 m)
        v = msg.linear.x if abs(msg.linear.x) > 1e-3 else self.current_speed_v
        self.current_steer = yaw_rate_to_steer(v, msg.angular.z, wheelbase=1.60, max_steer=0.45)

    def image_callback(self, msg: Image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Erro ao decodificar frame de imagem: {e}")
            return

        self.frame_count += 1
        h, w, _ = cv_image.shape

        # -------------------------------------------------------------
        # HUD de Telemetria de Corrida F1
        # -------------------------------------------------------------
        # Barras translúcidas de fundo
        overlay = cv_image.copy()
        cv2.rectangle(overlay, (0, 0), (w, 50), (15, 15, 20), -1)
        cv2.rectangle(overlay, (0, h - 50), (w, h), (15, 15, 20), -1)
        cv2.addWeighted(overlay, 0.65, cv_image, 0.35, 0, cv_image)

        # Cabeçalho Superior
        cv2.putText(cv_image, "FÓRMULA PROTOTYPE // ONBOARD VISION", (20, 32),
                    cv2.FONT_HERSHEY_DUPLEX, 0.7, (240, 240, 245), 2)
        cv2.putText(cv_image, "PILOTO: AUTÔNOMO", (w - 240, 32),
                    cv2.FONT_HERSHEY_DUPLEX, 0.6, (0, 255, 120), 2)

        # Rodapé: Velocidade Digital
        speed_text = f"VELOCIDADE: {self.current_speed_kmh:4.1f} km/h"
        cv2.putText(cv_image, speed_text, (20, h - 18),
                    cv2.FONT_HERSHEY_DUPLEX, 0.65, (0, 220, 255), 2)

        # Rodapé: Barra do Volante / Esterçamento
        cx, cy = w // 2, h - 25
        bar_len = int(np.clip(self.current_steer * 80, -100, 100))
        cv2.line(cv_image, (cx - 100, cy), (cx + 100, cy), (70, 70, 75), 2)
        cv2.circle(cv_image, (cx, cy), 4, (200, 200, 200), -1)
        if bar_len != 0:
            color = (0, 140, 255) if bar_len < 0 else (0, 255, 140)
            cv2.line(cv_image, (cx, cy), (cx + bar_len, cy), color, 4)
            cv2.circle(cv_image, (cx + bar_len, cy), 6, color, -1)
        cv2.putText(cv_image, "VOLANTE", (cx - 30, cy - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (160, 160, 170), 1)

        # Rodapé: Resolução
        res_text = f"{w}x{h}"
        cv2.putText(cv_image, res_text, (w - 110, h - 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)

        # Mira Central Suave no Horizonte
        mid_x, mid_y = w // 2, h // 2
        cv2.drawMarker(cv_image, (mid_x, mid_y), (0, 220, 255), cv2.MARKER_CROSS, 18, 1)

        cv2.imshow(self.window_name, cv_image)
        cv2.waitKey(1)

def main():
    rclpy.init()
    node = CameraViewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
