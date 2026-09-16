"""Piloto Autonomo Formula Student Driverless (no orquestrador).

- Volta 1 (RECONHECIMENTO): ~8 km/h, navegacao 100% por percepcao de cones (Delaunay + Pure Pursuit),
  grava a linha central e mapeia os cones; amostra o gradiente de subesterco K_us.
- Voltas 2+ (RACING_LINE): segue a racing line de curvatura minima com perfil de velocidade G-G,
  esterco fisico (K_us + yaw-rate feedback + slew rate) e trail braking.
- Seguranca: anel de proximidade (camada 2), memoria espacial (camada 3) e FSM anti-stuck.

Toda a logica vive nos sub-pacotes perception/planning/control/viz; este arquivo apenas
conecta callbacks ROS, estado e ordem de execucao do laco de controle (30 Hz).
"""
import math
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan, PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

from formula_autonomy.config import load_config_from_node
from formula_autonomy.control import (
    RecoveryFSM,
    VehiclePhysics,
    apply_proximity_braking,
    describe_driving_state,
    plan_speed,
)
from formula_autonomy.geometry import (
    ackermann_equivalent_steer,
    local_to_global,
    pure_pursuit_curvature,
    steer_to_yaw_rate,
    yaw_from_quaternion,
)
from formula_autonomy.perception import (
    ConeDetector,
    GlobalConeMap,
    SpatialMemory,
    compute_proximity_zones,
    default_zones,
)
from formula_autonomy.planning import (
    LapTimer,
    RacingLineFollower,
    RacingLineOptimizer,
    TrackTriangulator,
    estimate_upcoming_curvature,
    fallback_recorded_target,
    select_cone_target,
)
from formula_autonomy.viz import (
    hazard_markers,
    mapped_cone_markers,
    path_from_points,
    perceived_path,
    persistent_cone_markers,
    proximity_markers,
    target_marker,
    triangulation_markers,
)


class FSDAutonomousRacingPilot(Node):
    def __init__(self):
        super().__init__('autonomous_pilot')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)

        self.cfg = load_config_from_node(self)
        cfg, veh = self.cfg, self.cfg.vehicle

        # --- Componentes ---------------------------------------------------
        self.detector = ConeDetector()
        self.cone_map = GlobalConeMap()
        self.spatial_memory = SpatialMemory()
        self.triangulator = TrackTriangulator(min_track_width=cfg.min_track_width, max_track_width=cfg.max_track_width)
        self.racing_optimizer = RacingLineOptimizer(track_half_width=cfg.track_half_width,
                                                    safety_margin=cfg.racing_line_safety_margin)
        self.physics = VehiclePhysics(mass=veh.mass, wheelbase=veh.wheelbase, track_width=veh.track_width,
                                      cg_height=veh.cg_height, weight_dist_front=veh.weight_dist_front,
                                      mu_base=veh.mu_base, safety_margin=veh.friction_safety_margin)
        self.recovery = RecoveryFSM(max_steer=veh.max_steer, max_attempts=cfg.recovery_max_attempts,
                                    safe_stop_duration=cfg.recovery_safe_stop_duration)
        self.lap_timer = LapTimer(cfg.finish_radius, cfg.finish_rearm_radius, cfg.min_lap_time)
        self.racing_line = None          # RacingLineFollower apos a volta 1
        self._optimizer_pool = ThreadPoolExecutor(max_workers=1)
        self._optimizer_future = None    # otimizacao da racing line roda fora do laco de controle

        # --- Estado --------------------------------------------------------
        self.mode = 'RECONHECIMENTO'     # RECONHECIMENTO | OTIMIZANDO | RACING_LINE | CORRIDA
        self.filtered_steer = 0.0
        self.in_recovery = False         # sem cones visiveis, seguindo centerline gravada
        self.driving_state_str = 'ACELERAÇÃO'

        self.current_x = self.current_y = self.current_yaw = self.current_v = 0.0
        self.has_odom = False
        self.current_ax = self.current_ay = self.current_wz = 0.0
        self.measured_steer = 0.0        # angulo de estercamento medido nas juntas (bicycle equivalente)

        self.local_left_cones = []
        self.local_right_cones = []
        self.frontal_hazards = []
        self.proximity_zones = default_zones()

        self.recorded_centerline = []
        self.last_record_pos = None

        self.trail_msg = Path()
        self.trail_msg.header.frame_id = 'odom'

        # --- ROS I/O -------------------------------------------------------
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PointCloud2, '/lidar/points', self.lidar_callback, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/sensors/proximity_scan', self.proximity_callback, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, qos_profile_sensor_data)

        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_cones_marker = self.create_publisher(MarkerArray, '/racing/detected_cones', 1)
        self.pub_target_marker = self.create_publisher(Marker, '/racing/target_point', 1)
        self.pub_perceived_path = self.create_publisher(Path, '/racing/perceived_path', 1)
        self.pub_trail = self.create_publisher(Path, '/racing/car_trail', 1)
        self.pub_optimal_line = self.create_publisher(Path, '/racing/optimal_line', 1)
        self.pub_centerline = self.create_publisher(Path, '/racing/centerline', 1)
        self.pub_hazards = self.create_publisher(MarkerArray, '/racing/frontal_hazards', 1)
        self.pub_proximity_markers = self.create_publisher(MarkerArray, '/racing/proximity_zones', 1)
        self.pub_persistent_markers = self.create_publisher(MarkerArray, '/racing/persistent_cones', 1)
        self.pub_triangulation_markers = self.create_publisher(MarkerArray, '/racing/delaunay_triangulation', 1)

        self.create_timer(cfg.control_period, self.control_loop)
        self.create_timer(cfg.telemetry_period, self.log_telemetry)

        self.get_logger().info("=====================================================")
        self.get_logger().info("🏎️  FÓRMULA STUDENT DRIVERLESS - RACING PILOT ATIVO")
        self.get_logger().info("Volta 1: Reconhecimento e Gravação da Pista (~8 km/h)")
        self.get_logger().info("Voltas 2+: Traçado Ótimo (Racing Line) com Limite de Aderência G-G")
        self.get_logger().info("Camada 2: Anel de Proximidade 360° em Altura de Para-Choque Ativo")
        self.get_logger().info("Camada 3: Memória Espacial Persistente de Cones Ativa")
        self.get_logger().info("=====================================================")

    # ------------------------------------------------------------------ util
    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def zero_stamp():
        return rclpy.time.Time().to_msg()

    @property
    def pose(self):
        return (self.current_x, self.current_y, self.current_yaw)

    # ------------------------------------------------------------- callbacks
    def odom_callback(self, msg: Odometry):
        self.current_x = float(msg.pose.pose.position.x)
        self.current_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.current_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.current_v = float(msg.twist.twist.linear.x)
        if not self.has_odom:
            self.has_odom = True
            self.lap_timer.start(self.now_sec(), self.current_x, self.current_y, self.current_yaw)
            self.last_record_pos = (self.current_x, self.current_y)
            self.get_logger().info(f"🟢 ODOMETRIA CONECTADA em ({self.current_x:.2f}, {self.current_y:.2f})")

    def imu_callback(self, msg: Imu):
        self.current_ax = float(msg.linear_acceleration.x)
        self.current_ay = float(msg.linear_acceleration.y)
        self.current_wz = float(msg.angular_velocity.z)
        self.physics.update_imu(self.current_ax, self.current_ay, self.current_wz, self.current_v)

    def joint_state_callback(self, msg: JointState):
        """Le o esterco real das rodas dianteiras (usado na calibracao de K_us, nao o comando)."""
        try:
            i_l = msg.name.index('steer_fl_joint')
            i_r = msg.name.index('steer_fr_joint')
        except ValueError:
            return
        if len(msg.position) > max(i_l, i_r):
            self.measured_steer = ackermann_equivalent_steer(msg.position[i_l], msg.position[i_r])

    def lidar_callback(self, msg: PointCloud2):
        try:
            arr = pc2.read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        except Exception:
            return
        det = self.detector.detect(arr)
        if det.status == 'skip':
            return
        if det.status == 'empty':
            self.local_left_cones = []
            self.local_right_cones = []
            return

        self.local_left_cones = det.left
        self.local_right_cones = det.right
        self.frontal_hazards = det.frontal_hazards

        if self.has_odom:
            now = self.now_sec()
            x, y, yaw = self.pose
            for side, cones in (('left', self.local_left_cones), ('right', self.local_right_cones)):
                for lx, ly in cones:
                    gx, gy = local_to_global(x, y, yaw, lx, ly)
                    self.cone_map.add(gx, gy, side)
                    self.spatial_memory.remember_local(x, y, yaw, lx, ly, now, side)

        self.pub_cones_marker.publish(mapped_cone_markers(self.cone_map.cones, self.get_clock().now().to_msg()))
        self.pub_hazards.publish(hazard_markers(self.frontal_hazards, self.zero_stamp()))

    def proximity_callback(self, msg: LaserScan):
        self.proximity_zones = compute_proximity_zones(msg.ranges, msg.angle_min, msg.angle_increment,
                                                       msg.range_min, msg.range_max)
        self.pub_proximity_markers.publish(proximity_markers(self.proximity_zones, self.zero_stamp()))

    # ----------------------------------------------------------- control loop
    def control_loop(self):
        if not self.has_odom:
            return
        cfg = self.cfg
        now = self.now_sec()
        self.lap_timer.track_speed(abs(self.current_v) * 3.6)

        # Camada 3
        if self.has_odom:
            self.frontal_hazards = self.spatial_memory.update(*self.pose, now, self.frontal_hazards)
            self.pub_persistent_markers.publish(persistent_cone_markers(self.spatial_memory.values(), self.zero_stamp()))

        self.recovery.reset_attempts_if_far(self.current_x, self.current_y)

        # 1. Cronometro
        event = self.lap_timer.update(self.current_x, self.current_y, now)
        if event is not None:
            self.on_lap_completed(event)
        if self.mode == 'OTIMIZANDO' and self._optimizer_future is not None and self._optimizer_future.done():
            self.on_racing_line_ready()

        # 2/3. Alvo e velocidade-alvo
        tri_pts, _tri_widths = self.update_delaunay_triangulation()
        recovery_state_at_start = self.recovery.state

        if self.mode == 'RACING_LINE' and self.racing_line is not None and recovery_state_at_start == 'NORMAL':
            target_x, target_y, target_speed = self.racing_line.target(
                self.pose, self.current_v, self.lap_timer.lap_count,
                self.local_left_cones, self.local_right_cones, self.frontal_hazards, cfg)
            min_corner_speed = cfg.racing_line_min_corner_speed
        elif recovery_state_at_start == 'CRAWLING' and len(self.recorded_centerline) > 10:
            target_x, target_y = fallback_recorded_target(self.recorded_centerline, self.pose, cfg.crawl_lookahead)
            target_speed = cfg.crawl_speed
            min_corner_speed = cfg.crawl_min_corner_speed
        else:
            target_x, target_y, self.in_recovery = select_cone_target(
                tri_pts, self.local_left_cones, self.local_right_cones, self.frontal_hazards,
                self.current_v, self.recorded_centerline, self.pose, cfg)
            if self.mode in ('RECONHECIMENTO', 'OTIMIZANDO'):
                target_speed = cfg.recon_speed
                min_corner_speed = cfg.recon_min_corner_speed
                if self.mode == 'RECONHECIMENTO':
                    self.record_centerline_point()
            else:
                speed_idx = min(self.lap_timer.lap_count - 1, len(cfg.racing_speeds) - 1)
                target_speed = cfg.racing_speeds[max(0, speed_idx)]
                min_corner_speed = cfg.corner_speeds[max(0, speed_idx)]

        target_x, target_y = float(target_x), float(target_y)

        # 4. Esterco fisico (K_us + yaw-rate FB + slew rate)
        curvature = pure_pursuit_curvature(target_x, target_y)
        steer_cmd, _ff, _fb, _yaw_err = self.physics.compute_dynamic_steering(
            target_curvature=curvature, current_v=self.current_v, steer_current=self.filtered_steer,
            wz_imu=self.current_wz, dt=cfg.control_period)
        self.filtered_steer = steer_cmd

        if self.mode == 'RECONHECIMENTO' and self.recovery.state == 'NORMAL' and cfg.kus_online_calibration:
            self.physics.update_calibration_sample(ay_imu=self.current_ay, wz_imu=self.current_wz,
                                                   target_curvature=curvature, current_v=self.current_v,
                                                   steer_applied=self.measured_steer, mode=cfg.kus_estimator)

        # 5. Velocidade (G-G / trail braking)
        if self.mode == 'RACING_LINE' and self.racing_line is not None:
            kappa_ahead, dist_ahead = self.racing_line.upcoming_curvature(start_dist=0.8, max_dist=7.5)
        else:
            kappa_ahead, dist_ahead = estimate_upcoming_curvature(tri_pts, start_dist=1.0, end_dist=6.5)
            ld_sq = target_x ** 2 + target_y ** 2
            pred_curvature = 2.0 * abs(target_y) / max(0.5, ld_sq)
            if kappa_ahead <= 0.04 and pred_curvature > 0.05:
                kappa_ahead = pred_curvature
                dist_ahead = math.hypot(target_x, target_y)

        plan = plan_speed(self.mode, target_speed, min_corner_speed, target_x, target_y, self.filtered_steer,
                          cfg.vehicle.max_steer, kappa_ahead, dist_ahead, self.current_v, self.physics,
                          self.in_recovery, cfg.recovery_speed, dt=cfg.control_period)
        final_speed = plan.final_speed

        self.driving_state_str = describe_driving_state(
            self.in_recovery, self.recovery.state, plan.braking_accel_cmd, self.current_ax, self.current_ay,
            self.current_v, min_corner_speed, self.filtered_steer, plan.total_severity)

        # 6. Anti-stuck (pode assumir o comando e encerrar o ciclo)
        step = self.recovery.step(now, self.proximity_zones, self.frontal_hazards, self.current_v,
                                  final_speed, self.filtered_steer, self.current_x, self.current_y,
                                  self.get_logger())
        if step.command is not None:
            self.publish_cmd(*step.command)
            return
        final_speed = step.final_speed
        self.filtered_steer = step.filtered_steer

        # 7. Frenagem proativa por proximidade
        final_speed = apply_proximity_braking(final_speed, self.proximity_zones, self.frontal_hazards,
                                              self.filtered_steer, min_corner_speed)

        self.publish_cmd(final_speed, self.filtered_steer)

        # 8. Visualizacao
        self.pub_target_marker.publish(target_marker(target_x, target_y, self.zero_stamp()))
        self.pub_perceived_path.publish(perceived_path(target_x, target_y, self.zero_stamp()))
        self.update_trail()

    # ------------------------------------------------------------ auxiliares
    def publish_cmd(self, linear_x: float, steer: float):
        """Publica Twist padrao: linear.x em m/s e angular.z como TAXA DE GUINADA (rad/s).

        Internamente o piloto raciocina em angulo de volante; a conversao omega = v*tan(delta)/L e a
        mesma que o plugin AckermannSteering do Gazebo inverte. Ate v2.0 angular.z carregava o angulo
        diretamente, o que esterçava v/L vezes mais do que o pretendido.
        """
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = steer_to_yaw_rate(float(linear_x), float(steer), self.cfg.vehicle.wheelbase)
        self.pub_cmd_vel.publish(cmd)

    def record_centerline_point(self):
        if self.last_record_pos is None or math.hypot(self.current_x - self.last_record_pos[0],
                                                      self.current_y - self.last_record_pos[1]) > self.cfg.centerline_record_spacing:
            self.recorded_centerline.append((float(self.current_x), float(self.current_y)))
            self.last_record_pos = (float(self.current_x), float(self.current_y))

    def update_delaunay_triangulation(self):
        tri_left = [c for c in self.local_left_cones if -0.5 < c[0] < 10.0]
        tri_right = [c for c in self.local_right_cones if -0.5 < c[0] < 10.0]
        centerline_pts, widths, cross_edges, left_edges, right_edges = self.triangulator.triangulate(tri_left, tri_right)
        self.pub_triangulation_markers.publish(
            triangulation_markers(cross_edges, left_edges, right_edges, centerline_pts, self.zero_stamp()))
        return centerline_pts, widths

    def on_lap_completed(self, event):
        log = self.get_logger()
        if self.mode == 'RECONHECIMENTO':
            log.info("============================================================")
            log.info(f"🏁 VOLTA 1 (RECONHECIMENTO) CONCLUÍDA! Tempo: {event.lap_duration:.2f}s")
            log.info(f"🗺️ PISTA TOTALMENTE MAPEADA COM {len(self.cone_map)} CONES REAIS!")

            kus_rad, kus_deg_g, count = self.physics.finalize_calibration()
            log.info(f"🎯 [AUTO-CALIBRAÇÃO MÉTODO 1] K_us identificado: {kus_deg_g:.2f}°/G ({kus_rad:.5f} rad/(m/s²)) com {count} amostras!")
            log.info("🏎️  Compensação Dinâmica de Subesterço ativada para as Voltas Rápidas!")
            log.info("⚡ EXECUTANDO OTIMIZADOR DE TRAÇADO (RACING LINE / MIN CURVATURE) EM SEGUNDO PLANO...")
            centerline_snapshot = list(self.recorded_centerline)
            self._optimizer_future = self._optimizer_pool.submit(
                self.racing_optimizer.generate_optimal_racing_line, centerline_snapshot)
            self.mode = 'OTIMIZANDO'
        else:
            is_record = self.lap_timer.consider_record(event.lap_duration)
            record_str = "⭐ NOVO RECORDE!" if is_record else ""
            log.info("------------------------------------------------------------")
            log.info(f"🏁 VOLTA {event.lap_count} CONCLUÍDA! Tempo: {event.lap_duration:.2f}s | Vel. Máx: {event.top_speed_kmh:.1f} km/h {record_str}")
            log.info(f"   Melhor Volta Geral: {self.lap_timer.best_lap_time:.2f}s")
            log.info("------------------------------------------------------------")

    def on_racing_line_ready(self):
        """Chamado no laco de controle quando a thread do otimizador termina."""
        log = self.get_logger()
        try:
            pts, vels, curvs = self._optimizer_future.result()
            self.racing_line = RacingLineFollower(pts, vels, curvs)
            self.mode = 'RACING_LINE'
            self.publish_optimal_line_path()
            self.publish_recorded_centerline_path()
            log.info(f"🏎️ RACING LINE CALCULADA COM {len(pts)} WAYPOINTS ÓTIMOS!")
            log.info(f"🚀 VELOCIDADES FÍSICAS G-G: Curvas {np.min(vels)*3.6:.1f} km/h | Retas {np.max(vels)*3.6:.1f} km/h")
            log.info("🔥 INICIANDO MODO RACING: TANGENCIANDO ÁPICES (OUT-IN-OUT)!")
            log.info("============================================================")
        except Exception as e:
            log.error(f"Erro no otimizador de racing line: {e}. Prosseguindo no modo adaptativo.")
            self.mode = 'CORRIDA'
        finally:
            self._optimizer_future = None

    # ---------------------------------------------------------- visualizacao
    def update_trail(self):
        if len(self.trail_msg.poses) == 0 or math.hypot(
                self.trail_msg.poses[-1].pose.position.x - self.current_x,
                self.trail_msg.poses[-1].pose.position.y - self.current_y) > 0.35:
            p = PoseStamped()
            p.header.frame_id = 'odom'
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x = float(self.current_x)
            p.pose.position.y = float(self.current_y)
            p.pose.position.z = 0.08
            self.trail_msg.poses.append(p)
            if len(self.trail_msg.poses) > 500:
                self.trail_msg.poses.pop(0)
            self.pub_trail.publish(self.trail_msg)

    def publish_optimal_line_path(self):
        if self.racing_line is None:
            return
        self.pub_optimal_line.publish(path_from_points(self.racing_line.pts, 'odom', self.get_clock().now().to_msg(), 0.05))

    def publish_recorded_centerline_path(self):
        if len(self.recorded_centerline) < 5:
            return
        self.pub_centerline.publish(path_from_points(self.recorded_centerline, 'odom', self.get_clock().now().to_msg(), 0.02))

    # ------------------------------------------------------------- telemetria
    def log_telemetry(self):
        speed_kmh = abs(self.current_v) * 3.6
        if self.racing_line is not None:
            self.publish_optimal_line_path()
        if len(self.recorded_centerline) > 10:
            self.publish_recorded_centerline_path()

        ph = self.physics
        g_tot = ph.g_total_imu
        g_lat = self.current_ay / 9.81
        kamm_pct = int(ph.friction_utilization * 100)
        kus_deg = ph.K_us * 9.81 * (180.0 / math.pi)
        lap = self.lap_timer.lap_count

        if self.mode == 'RACING_LINE':
            self.get_logger().info(
                f"🏎️  [RACING LINE (V{lap+1})] Vel: {speed_kmh:4.1f} km/h | G-G: {g_tot:.2f}G (Lat: {g_lat:+.2f}G) "
                f"| Kamm: {kamm_pct:2d}% | Kus: {kus_deg:.1f}°/G | YawErr: {ph.last_yaw_error:+.2f} | {self.driving_state_str}")
        else:
            fl_fr = f"FL:{int(ph.wheel_loads['fl'])}N/FR:{int(ph.wheel_loads['fr'])}N"
            status_extra = " ⚠️ [RECUPERAÇÃO]" if self.in_recovery else ""
            self.get_logger().info(
                f"[{self.mode} (V{lap+1}){status_extra}] Vel: {speed_kmh:4.1f} km/h | G: {g_tot:.2f}G | Kamm: {kamm_pct:2d}% "
                f"| Kus: {kus_deg:.1f}°/G | {fl_fr} | {self.driving_state_str}")


def main():
    rclpy.init()
    node = FSDAutonomousRacingPilot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node._optimizer_pool.shutdown(wait=False)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
