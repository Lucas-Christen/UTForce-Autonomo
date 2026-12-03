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
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster
from sensor_msgs.msg import Image, Imu, JointState, LaserScan, PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

from formula_autonomy.config import load_config_from_node
from formula_autonomy.control import (
    RecoveryFSM,
    VehiclePhysics,
    apply_proximity_braking,
    describe_driving_state,
    plan_speed,
)
from formula_autonomy.localization import (
    LandmarkMap,
    adaptive_gate,
    associate_and_correct,
    landmark_pose_measurement,
)
from formula_autonomy.geometry import (
    ackermann_equivalent_steer,
    local_to_global,
    pure_pursuit_curvature,
    steer_to_yaw_rate,
    yaw_from_quaternion,
)
from formula_autonomy.perception.cone_color import ConeColorClassifier, bgr_to_hsv, detect_cone_blobs, fuse_side
from formula_autonomy.perception import (
    ConeDetector,
    GlobalConeMap,
    SpatialMemory,
    WorldConeColors,
    compute_proximity_zones,
    default_zones,
)
from formula_autonomy.telemetry import TelemetryRecorder
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from formula_autonomy.planning import (
    FsdPathPlanner,
    clamp_lateral,
    constrain_to_corridor,
    hold_last_target,
    LapTimer,
    Mission,
    RacingLineFollower,
    RacingLineOptimizer,
    TrackTriangulator,
    estimate_upcoming_curvature,
    fallback_recorded_target,
    lookahead_cones,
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
        self.color_classifier = ConeColorClassifier() if cfg.use_camera_color else None
        self.last_image = None          # (numpy BGR, stamp_sec)
        self.color_stats = {'blue': 0, 'yellow': 0, 'orange': 0, 'none': 0}
        self.cone_map = GlobalConeMap()
        self.fsd_planner = None
        if cfg.path_planner == 'fsd':
            self.fsd_planner = FsdPathPlanner(cfg.fsd_mission, cfg.fsd_cone_radius, cfg.fsd_path_stale_s)
            if self.fsd_planner.available:
                self.fsd_planner.warm_up()
                self.get_logger().info(f'🧭 Planejador de caminho: ft-fsd-path-planning (missão {cfg.fsd_mission})')
            else:
                self.get_logger().warn('🧭 path_planner=fsd mas fsd_path_planning não está instalado; usando Delaunay')
                self.fsd_planner = None
        self.fsd_stats = {'used': 0, 'fallback': 0}
        self.world_colors = None
        if cfg.sim_cone_colors_world:
            self.world_colors = WorldConeColors.from_world(cfg.sim_cone_colors_world)
            self.get_logger().warn(f'🎨 [SÓ SIMULAÇÃO] cor dos cones lida do mundo {cfg.sim_cone_colors_world} '
                                   f'({len(self.world_colors.cones)} cones)')
        # P3-B: mapa de landmarks e deslocamento map<-odom (dx, dy, dyaw). Pose "de trabalho" do piloto = pose em map.
        self.landmarks = LandmarkMap(gate=cfg.landmark_gate, min_obs_for_use=cfg.landmark_min_obs)
        self.map_offset = (0.0, 0.0, 0.0)
        # P9: 'offset' corrige internamente + TF map->odom; 'ekf' publica medida de pose para o ekf_global
        self.landmark_to_ekf = cfg.use_landmark_correction and cfg.landmark_output == 'ekf'
        self.tf_broadcaster = TransformBroadcaster(self) if (cfg.use_landmark_correction and not self.landmark_to_ekf) else None
        self.landmark_stats = {'n': 0, 'rms': 0.0, 'gate': cfg.landmark_gate, 'step': 0.0, 'pub': 0, 'skip': 0}
        self.corridor_stats = {'n': 0, 'clamped': 0, 'shift_sum': 0.0, 'shift_max': 0.0}
        self.perception_stats = {'n': 0, 'used': 0}
        self.dr_pose = (0.0, 0.0, 0.0)   # dead reckoning local (v + giroscopio) para a memoria espacial
        self._last_percep_target = None  # (tx, ty, t) ultimo alvo por percepcao (modo perception)
        self._perception_log_t = 0.0
        self._corridor_log_t = 0.0
        self._landmark_log_t = 0.0
        self.spatial_memory = SpatialMemory()
        self.triangulator = TrackTriangulator(min_track_width=cfg.min_track_width, max_track_width=cfg.max_track_width)
        fr = cfg.friction
        self.racing_optimizer = RacingLineOptimizer(
            track_half_width=cfg.track_half_width, safety_margin=cfg.racing_line_safety_margin,
            a_lat_max=fr.a_lat_max, a_brake=fr.a_brake_max, a_accel=fr.a_accel_max,
            v_min=fr.v_profile_min, v_max=fr.v_profile_max,
            curvature_speed_limit_threshold=cfg.curvature_speed_limit_threshold,
            smoothing_window=cfg.centerline_smoothing_window)
        self.physics = VehiclePhysics(mass=veh.mass, wheelbase=veh.wheelbase, track_width=veh.track_width,
                                      cg_height=veh.cg_height, weight_dist_front=veh.weight_dist_front,
                                      mu_base=fr.mu, safety_margin=fr.lateral_margin)
        self.physics.steer_lead_time = veh.steer_lead_time
        self.physics.steer_lead_filter_tau = veh.steer_lead_filter_tau
        self.recovery = RecoveryFSM(max_steer=veh.max_steer, max_attempts=cfg.recovery_max_attempts,
                                    safe_stop_duration=cfg.recovery_safe_stop_duration,
                                    safe_stop_latch=cfg.recovery_safe_stop_latch)
        self.mission = Mission(cfg.mission, None if cfg.mission_laps < 0 else cfg.mission_laps,
                               stop_distance=cfg.mission_stop_distance)
        self.mission_trigger_pos = None
        self.distance_travelled = 0.0
        self._last_dist_pos = None
        self.ebs_active = False
        self.lap_timer = LapTimer(cfg.finish_radius, cfg.finish_rearm_radius, cfg.min_lap_time)
        self.racing_line = None          # RacingLineFollower apos a volta 1
        self.telemetry = TelemetryRecorder(cfg.telemetry_csv)
        if self.telemetry.enabled:
            self.get_logger().info(f'Telemetria CSV: {cfg.telemetry_csv}')
        self._optimizer_pool = ThreadPoolExecutor(max_workers=1)
        self._optimizer_future = None    # otimizacao da racing line roda fora do laco de controle

        # --- Estado --------------------------------------------------------
        self.mode = 'RECONHECIMENTO'     # RECONHECIMENTO | OTIMIZANDO | RACING_LINE | CORRIDA
        self.filtered_steer = 0.0
        self.in_recovery = False         # sem cones visiveis, seguindo centerline gravada
        self.driving_state_str = 'ACELERAÇÃO'

        self.current_x = self.current_y = self.current_yaw = self.current_v = 0.0
        self.odom_x = self.odom_y = self.odom_yaw = 0.0
        self.odom_sigma_xy = 0.0         # desvio-padrao da pose (da covariancia do /odom); 0 com ground truth
        self.has_odom = False
        self.current_ax = self.current_ay = self.current_wz = 0.0
        self.measured_steer = 0.0        # angulo de estercamento medido nas juntas (bicycle equivalente)
        self.gnss_speed = None           # (v, stamp) do GNSS Doppler, se configurado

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
        if cfg.use_camera_color:
            self.create_subscription(Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        if cfg.gnss_velocity_topic:
            self.create_subscription(TwistWithCovarianceStamped, cfg.gnss_velocity_topic, self.gnss_vel_callback, qos_profile_sensor_data)

        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_ebs = self.create_publisher(Bool, '/ebs', 1)
        self.pub_mission = self.create_publisher(Bool, '/mission/finished', 1)
        self.pub_landmark_pose = self.create_publisher(Odometry, cfg.landmark_topic, 5) if self.landmark_to_ekf else None
        self.create_service(Trigger, '~/reset_ebs', self.on_reset_ebs)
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
        self.get_logger().info(
            f"Config: kus_estimator={cfg.kus_estimator} smoothing={cfg.centerline_smoothing_window} "
            f"gnss_vel='{cfg.gnss_velocity_topic}' alvo_rl={cfg.racing_target_source} memoria={cfg.spatial_memory_frame} corredor={cfg.corridor_constraint} landmarks={cfg.use_landmark_correction}/{cfg.landmark_output} "
            f"gate={cfg.landmark_gate}..{cfg.landmark_gate_max} m mission={cfg.mission}")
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

    @property
    def memory_pose(self):
        """Pose usada pela memoria espacial: dead reckoning local ou a pose de trabalho."""
        return self.dr_pose if self.cfg.spatial_memory_frame == 'dead_reckoning' else self.pose

    # ------------------------------------------------------------- callbacks
    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.odom_x = float(msg.pose.pose.position.x)
        self.odom_y = float(msg.pose.pose.position.y)
        self.odom_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.current_v = float(msg.twist.twist.linear.x)
        cov = msg.pose.covariance
        var = max(float(cov[0]), float(cov[7]))
        self.odom_sigma_xy = math.sqrt(var) if 0.0 < var < 1e4 else 0.0
        self.apply_map_offset()
        if not self.has_odom:
            self.has_odom = True
            self.lap_timer.start(self.now_sec(), self.current_x, self.current_y, self.current_yaw)
            self.last_record_pos = (self.current_x, self.current_y)
            self.get_logger().info(f"🟢 ODOMETRIA CONECTADA em ({self.current_x:.2f}, {self.current_y:.2f})")

    def on_reset_ebs(self, _req, resp):
        self.recovery.reset()
        self.ebs_active = False
        self.pub_ebs.publish(Bool(data=False))
        resp.success = True
        resp.message = 'EBS rearmado; anti-stuck em NORMAL'
        self.get_logger().warn('🔄 EBS rearmado por servico')
        return resp

    def apply_map_offset(self):
        """Pose de trabalho (frame map) = offset map<-odom aplicado a pose de odometria."""
        dx, dy, dyaw = self.map_offset
        c, sn = math.cos(dyaw), math.sin(dyaw)
        self.current_x = dx + c * self.odom_x - sn * self.odom_y
        self.current_y = dy + sn * self.odom_x + c * self.odom_y
        self.current_yaw = math.atan2(math.sin(self.odom_yaw + dyaw), math.cos(self.odom_yaw + dyaw))

    def update_landmark_localization(self, stamp_msg):
        """P3-B/P9: apos a volta 1 (mapa congelado), alinha os cones observados aos landmarks.

        - modo 'offset': compoe a correcao (com ganho) no deslocamento map<-odom interno e publica TF map->odom;
        - modo 'ekf'   : publica a pose corrigida (x, y, yaw + covariancia) como Odometry para o ekf_global fundir.
        Gate de associacao adaptativo a incerteza da pose do /odom; associacao iterativa e ciente do lado.
        """
        cfg = self.cfg
        if not cfg.use_landmark_correction:
            return
        obs, sides, ranges = [], [], []
        x, y, yaw = self.pose
        for side, cones in (('left', self.local_left_cones), ('right', self.local_right_cones)):
            for lx, ly in cones:
                if 0.8 < lx < 12.0:
                    obs.append(local_to_global(x, y, yaw, lx, ly))
                    sides.append(side)
                    ranges.append(math.hypot(lx, ly))
        reliable, lm_sides = self.landmarks.reliable_arrays()
        gate = adaptive_gate(cfg.landmark_gate, self.odom_sigma_xy, cfg.landmark_gate_cov_scale, cfg.landmark_gate_max)
        max_xy, max_yaw = (gate, 0.35) if self.landmark_to_ekf else (0.5, 0.10)
        res = associate_and_correct(obs, reliable, gate=gate, min_pairs=cfg.landmark_min_pairs,
                                    max_step_xy=max_xy, max_step_yaw=max_yaw, iterations=cfg.landmark_iterations,
                                    observed_sides=sides if cfg.landmark_side_aware else None,
                                    landmark_sides=lm_sides if cfg.landmark_side_aware else None)
        st = self.landmark_stats
        st['gate'] = gate
        if res is None:
            st['skip'] += 1
            self._log_landmarks()
            return
        st['n'], st['rms'], st['step'] = res.n_pairs, res.rms, math.hypot(res.dx, res.dy)

        if self.landmark_to_ekf:
            mean_range = sum(ranges) / len(ranges) if ranges else 5.0
            mx, my, myaw, var_xy, var_yaw = landmark_pose_measurement(
                (x, y, yaw), res, mean_range, cfg.landmark_min_sigma_xy, math.radians(cfg.landmark_min_sigma_yaw_deg))
            m = Odometry()
            m.header.stamp = stamp_msg
            m.header.frame_id = 'map'
            m.child_frame_id = 'base_footprint'
            m.pose.pose.position.x, m.pose.pose.position.y = mx, my
            m.pose.pose.orientation.z = math.sin(myaw / 2.0)
            m.pose.pose.orientation.w = math.cos(myaw / 2.0)
            c = [0.0] * 36
            c[0] = c[7] = var_xy
            c[14] = c[21] = c[28] = 1e3
            c[35] = var_yaw
            m.pose.covariance = c
            self.pub_landmark_pose.publish(m)
            st['pub'] += 1
            self._log_landmarks()
            return

        g = cfg.landmark_correction_gain
        # a correcao (dx, dy, dyaw) e uma transformacao rigida no frame map aplicada sobre a pose atual:
        # compomos com o offset existente: T_new = C * T_old
        ox, oy, oyaw = self.map_offset
        c, sn = math.cos(g * res.dyaw), math.sin(g * res.dyaw)
        self.map_offset = (g * res.dx + c * ox - sn * oy, g * res.dy + sn * ox + c * oy,
                           math.atan2(math.sin(oyaw + g * res.dyaw), math.cos(oyaw + g * res.dyaw)))
        self.apply_map_offset()
        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'map'
            t.child_frame_id = 'odom'
            t.transform.translation.x, t.transform.translation.y = self.map_offset[0], self.map_offset[1]
            t.transform.rotation.z = math.sin(self.map_offset[2] / 2.0)
            t.transform.rotation.w = math.cos(self.map_offset[2] / 2.0)
            self.tf_broadcaster.sendTransform(t)
        self._log_landmarks()

    def _track_perception_target(self, used, now):
        st = self.perception_stats
        st['n'] += 1
        st['used'] += 1 if used else 0
        if now - self._perception_log_t >= 5.0:
            self._perception_log_t = now
            self.get_logger().info(
                f"👀 [ALVO-PERCEPÇÃO] cones vistos em {st['used']}/{st['n']} ciclos "
                f"({100.0 * st['used'] / max(1, st['n']):.0f}%), resto pelo waypoint global")

    def _track_corridor(self, shift, now):
        st = self.corridor_stats
        st['n'] += 1
        if shift != 0.0:
            st['clamped'] += 1
            st['shift_sum'] += abs(shift)
            st['shift_max'] = max(st['shift_max'], abs(shift))
        if now - self._corridor_log_t >= 5.0 and st['n'] > 0:
            self._corridor_log_t = now
            mean = st['shift_sum'] / st['clamped'] if st['clamped'] else 0.0
            self.get_logger().info(
                f"🛤️ [CORREDOR] alvo ajustado em {st['clamped']}/{st['n']} ciclos ({100.0 * st['clamped'] / st['n']:.0f}%) "
                f"| desloc. medio {mean:.2f} m, max {st['shift_max']:.2f} m")

    def _log_landmarks(self):
        now = self.now_sec()
        if now - self._landmark_log_t < 5.0:
            return
        self._landmark_log_t = now
        st = self.landmark_stats
        self.get_logger().info(
            f"🗺️ [LANDMARKS] pares={st['n']} rms={st['rms']:.2f} m gate={st['gate']:.2f} m "
            f"passo={st['step']:.2f} m sigma_odom={self.odom_sigma_xy:.2f} m pub={st['pub']} sem_par={st['skip']}")

    def imu_callback(self, msg: Imu):
        self.current_ax = float(msg.linear_acceleration.x)
        self.current_ay = float(msg.linear_acceleration.y)
        self.current_wz = float(msg.angular_velocity.z)
        self.physics.update_imu(self.current_ax, self.current_ay, self.current_wz, self.current_v)

    def gnss_vel_callback(self, msg: TwistWithCovarianceStamped):
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.gnss_speed = (v, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def ground_speed_for_stuck_detection(self) -> float:
        """Velocidade usada pelo anti-stuck: a MENOR entre a do /odom (rodas/EKF) e a do GNSS recente.
        Rodas patinando com o carro parado dao v_odom alto e v_gnss ~ 0 -> o anti-stuck passa a enxergar a parada."""
        v = abs(self.current_v)
        if self.gnss_speed is not None and abs(self.now_sec() - self.gnss_speed[1]) < 0.6:
            v = min(v, self.gnss_speed[0])
        return v

    def joint_state_callback(self, msg: JointState):
        """Le o esterco real das rodas dianteiras (usado na calibracao de K_us, nao o comando)."""
        try:
            i_l = msg.name.index('steer_fl_joint')
            i_r = msg.name.index('steer_fr_joint')
        except ValueError:
            return
        if len(msg.position) > max(i_l, i_r):
            self.measured_steer = ackermann_equivalent_steer(msg.position[i_l], msg.position[i_r])

    def image_callback(self, msg: Image):
        """Guarda a ultima imagem como array BGR (sem cv_bridge): suporta rgb8 e bgr8."""
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width, :]
        if msg.encoding == 'rgb8':
            arr = arr[:, :, ::-1]
        self.last_image = (arr, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def classify_sides_by_color(self, det):
        """P4: reatribui esquerda/direita pela cor da camera quando ha imagem recente e confiavel.

        Devolve (left, right, cores) com cores = {(cx, cy): 'blue'|'yellow'|'orange'} das leituras confiaveis,
        que viram votos no mapa global (a cor de um cone so e usada pelo planejador apos varias leituras)."""
        if self.color_classifier is None or self.last_image is None:
            return det.left, det.right, {}
        img, stamp = self.last_image
        if abs(self.now_sec() - stamp) > self.cfg.camera_color_max_age:
            return det.left, det.right, {}
        cones = [(c, 'left') for c in det.left] + [(c, 'right') for c in det.right]
        offset = self.detector.p.sensor_x_offset
        hsv = bgr_to_hsv(img)
        results = self.color_classifier.classify(img, [(cx + offset, cy) for (cx, cy), _ in cones], hsv=hsv)
        # cones coloridos vistos so pela camera (longe, fora do alcance do LiDAR): votos para o mapa global
        if self.has_odom:
            x, y, yaw = self.pose
            for b in detect_cone_blobs(img, self.color_classifier.cam, hsv=hsv):
                gx, gy = local_to_global(x, y, yaw, b['x'] - offset, b['y'])
                self.cone_map.add_color_observation(gx, gy, b['color'])
                self.color_stats['far'] = self.color_stats.get('far', 0) + 1
        left, right, colors = [], [], {}
        for ((cx, cy), geo_side), res in zip(cones, results):
            self.color_stats[res['color'] or 'none'] += 1
            if res['color']:
                colors[(cx, cy)] = res['color']
            (left if fuse_side(res['color'], geo_side) == 'left' else right).append((cx, cy))
        return sorted(left, key=lambda q: q[0]), sorted(right, key=lambda q: q[0]), colors

    def cone_color_source(self):
        """Cor dos cones para o planejador FSD: oraculo do mundo (so sim) > votos da camera no mapa > nenhuma."""
        if self.world_colors is not None:
            return self.world_colors.color_at
        if self.color_classifier is not None:
            return self.cone_map.color_at
        return None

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

        self.local_left_cones, self.local_right_cones, cam_colors = self.classify_sides_by_color(det)
        self.frontal_hazards = det.frontal_hazards

        if self.has_odom:
            now = self.now_sec()
            x, y, yaw = self.pose
            for side, cones in (('left', self.local_left_cones), ('right', self.local_right_cones)):
                for lx, ly in cones:
                    gx, gy = local_to_global(x, y, yaw, lx, ly)
                    self.cone_map.add(gx, gy, side, cam_colors.get((lx, ly)))
                    self.spatial_memory.remember_local(*self.memory_pose, lx, ly, now, side)
                    if self.cfg.use_landmark_correction and 0.8 < lx < 10.0:
                        self.landmarks.observe(gx, gy, side, now)
            if self.landmarks.frozen:
                self.update_landmark_localization(msg.header.stamp)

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

        # Camada 3 (frame da memoria: pose global ou dead reckoning local)
        if cfg.spatial_memory_frame == 'dead_reckoning':
            dx, dy, dyaw = self.dr_pose
            dt = cfg.control_period
            dyaw_new = math.atan2(math.sin(dyaw + self.current_wz * dt), math.cos(dyaw + self.current_wz * dt))
            self.dr_pose = (dx + self.current_v * dt * math.cos(dyaw), dy + self.current_v * dt * math.sin(dyaw), dyaw_new)
        if self.has_odom:
            self.frontal_hazards = self.spatial_memory.update(*self.memory_pose, now, self.frontal_hazards)
            self.pub_persistent_markers.publish(persistent_cone_markers(self.spatial_memory.values(), self.zero_stamp()))

        self.recovery.reset_attempts_if_far(self.current_x, self.current_y)

        # distancia percorrida (missoes acceleration / parada controlada)
        if self._last_dist_pos is not None:
            self.distance_travelled += math.hypot(self.current_x - self._last_dist_pos[0], self.current_y - self._last_dist_pos[1])
        self._last_dist_pos = (self.current_x, self.current_y)
        self.mission.on_distance(self.distance_travelled)

        # 1. Cronometro
        event = self.lap_timer.update(self.current_x, self.current_y, now)
        if event is not None:
            self.on_lap_completed(event)
            self.mission.on_lap_completed(event.lap_count)

        # Missao: parada controlada / fim de prova
        if self.mission.state != 'RUN':
            if self.mission_trigger_pos is None:
                self.mission_trigger_pos = (self.current_x, self.current_y, self.distance_travelled)
                self.get_logger().info(f"🏁 [MISSÃO {self.mission.name}] alvo atingido; parada controlada em {self.cfg.mission_stop_distance:.0f} m")
            status = self.mission.update(self.distance_travelled - self.mission_trigger_pos[2], self.current_v)
            if status.state == 'FINISHED':
                self.publish_cmd(0.0, 0.0)
                self.pub_mission.publish(Bool(data=True))
                return
            mission_speed_cap = status.speed_cap
        else:
            mission_speed_cap = None
        if self.mode == 'OTIMIZANDO' and self._optimizer_future is not None and self._optimizer_future.done():
            self.on_racing_line_ready()

        # 2/3. Alvo e velocidade-alvo
        tri_pts, tri_widths = self.update_delaunay_triangulation()
        if self.fsd_planner is not None:
            self.fsd_planner.request(self.cone_map.cones, self.pose, now,
                                     color_of=self.cone_color_source())
        recovery_state_at_start = self.recovery.state
        fsd_target = None
        follow_racing_line = (self.mode == 'RACING_LINE' and self.racing_line is not None
                              and not (cfg.racing_target_source == 'fsd' and self.fsd_planner is not None))

        if follow_racing_line and recovery_state_at_start == 'NORMAL':
            if cfg.racing_target_source == 'perception':
                target_x, target_y, target_speed, used = self.racing_line.perception_target(
                    self.pose, self.current_v, self.lap_timer.lap_count, tri_pts, tri_widths,
                    self.local_left_cones, self.local_right_cones, self.frontal_hazards, cfg,
                    self.recorded_centerline)
                if used:
                    self._last_percep_target = (target_x, target_y, now)
                else:
                    held = hold_last_target(self._last_percep_target, now, self.current_v, self.current_wz,
                                            cfg.control_period, cfg.perception_hold_s)
                    if held is not None:
                        target_x, target_y, _ = held
                        self._last_percep_target = held
                        used = True
                    else:
                        target_x, target_y = clamp_lateral(target_x, target_y, cfg.global_fallback_max_lateral)
                self._track_perception_target(used, now)
            else:
                target_x, target_y, target_speed = self.racing_line.target(
                    self.pose, self.current_v, self.lap_timer.lap_count,
                    self.local_left_cones, self.local_right_cones, self.frontal_hazards, cfg)
            if cfg.corridor_constraint:
                target_x, target_y, shift = constrain_to_corridor(
                    target_x, target_y, tri_pts, tri_widths, cfg.track_half_width, cfg.racing_line_safety_margin,
                    slack=cfg.corridor_slack)
                self._track_corridor(shift, now)
            min_corner_speed = cfg.racing_line_min_corner_speed
        elif recovery_state_at_start == 'CRAWLING' and len(self.recorded_centerline) > 10:
            target_x, target_y = fallback_recorded_target(self.recorded_centerline, self.pose, cfg.crawl_lookahead,
                                                          closed=(self.mode != 'RECONHECIMENTO' or cfg.v1_no_cone_fallback != 'arc'))
            target_speed = cfg.crawl_speed
            min_corner_speed = cfg.crawl_min_corner_speed
        else:
            if self.fsd_planner is not None:
                fsd_target = self.fsd_planner.target(self.pose, lookahead_cones(self.current_v, cfg), now)
                self.fsd_stats['used' if fsd_target is not None else 'fallback'] += 1
            if fsd_target is not None:
                (target_x, target_y), self.in_recovery = fsd_target, False
            else:
                target_x, target_y, self.in_recovery = select_cone_target(
                    tri_pts, self.local_left_cones, self.local_right_cones, self.frontal_hazards,
                    self.current_v, self.recorded_centerline, self.pose, cfg,
                    recording_closed=(self.mode != 'RECONHECIMENTO' or cfg.v1_no_cone_fallback != 'arc'))
            if not self.in_recovery:
                self._last_percep_target = (target_x, target_y, now)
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
        steer_cmd, steer_ff, steer_fb, yaw_err = self.physics.compute_dynamic_steering(
            target_curvature=curvature, current_v=self.current_v, steer_current=self.filtered_steer,
            wz_imu=self.current_wz, dt=cfg.control_period)
        self.filtered_steer = steer_cmd

        if self.mode == 'RECONHECIMENTO' and self.recovery.state == 'NORMAL' and cfg.kus_online_calibration:
            self.physics.update_calibration_sample(ay_imu=self.current_ay, wz_imu=self.current_wz,
                                                   target_curvature=curvature, current_v=self.current_v,
                                                   steer_applied=self.measured_steer, mode=cfg.kus_estimator)

        # 5. Velocidade (G-G / trail braking)
        if follow_racing_line:
            kappa_ahead, dist_ahead = self.racing_line.upcoming_curvature(start_dist=0.8, max_dist=7.5)
        else:
            upcoming = None
            if fsd_target is not None:
                upcoming = self.fsd_planner.upcoming_curvature(self.pose, now, start_dist=1.0, end_dist=6.5,
                                                               kappa_cap=cfg.curvature_cap)
            if upcoming is not None:
                kappa_ahead, dist_ahead = upcoming
            else:
                kappa_ahead, dist_ahead = estimate_upcoming_curvature(tri_pts, start_dist=1.0, end_dist=6.5,
                                                                      kappa_cap=cfg.curvature_cap)
            ld_sq = target_x ** 2 + target_y ** 2
            pred_curvature = 2.0 * abs(target_y) / max(0.5, ld_sq)
            if kappa_ahead <= cfg.curvature_corner_threshold and pred_curvature > 0.05:
                kappa_ahead = pred_curvature
                dist_ahead = math.hypot(target_x, target_y)

        plan = plan_speed(self.mode, target_speed, min_corner_speed, target_x, target_y, self.filtered_steer,
                          cfg.vehicle.max_steer, kappa_ahead, dist_ahead, self.current_v, self.physics,
                          self.in_recovery, cfg.recovery_speed, dt=cfg.control_period,
                          kappa_corner_threshold=cfg.curvature_corner_threshold,
                          severity_kappa_ref=cfg.curvature_severity_ref)
        final_speed = plan.final_speed

        self.driving_state_str = describe_driving_state(
            self.in_recovery, self.recovery.state, plan.braking_accel_cmd, self.current_ax, self.current_ay,
            self.current_v, min_corner_speed, self.filtered_steer, plan.total_severity)

        if self.telemetry.enabled:
            e_lat = min((abs(p[1]) for p in tri_pts if 0.0 < p[0] < 1.0), default='')
            self.telemetry.record(
                t=now, x=self.current_x, y=self.current_y, yaw=self.current_yaw, v=self.current_v,
                mode=self.mode, recovery_state=self.recovery.state,
                target_x=target_x, target_y=target_y, kappa_target=curvature,
                kappa_real=(self.current_wz / self.current_v) if abs(self.current_v) > 0.2 else '',
                delta_ff=steer_ff, delta_fb=steer_fb, delta_cmd=self.filtered_steer, delta_meas=self.measured_steer,
                yaw_err=yaw_err, ay=self.current_ay, ax=self.current_ax, wz=self.current_wz, kus=self.physics.K_us,
                final_speed=final_speed, e_lat=e_lat,
                zone_front_min=min(self.proximity_zones['FRONT_LEFT'], self.proximity_zones['FRONT_RIGHT']),
                n_left=len(self.local_left_cones), n_right=len(self.local_right_cones), n_hazards=len(self.frontal_hazards))

        # 6. Anti-stuck (pode assumir o comando e encerrar o ciclo)
        step = self.recovery.step(now, self.proximity_zones, self.frontal_hazards, self.ground_speed_for_stuck_detection(),
                                  final_speed, self.filtered_steer, self.current_x, self.current_y,
                                  self.get_logger())
        if step.command is not None:
            if self.recovery.state == 'SAFE_STOP' and not self.ebs_active:
                self.ebs_active = True
                self.pub_ebs.publish(Bool(data=True))
            self.publish_cmd(*step.command)
            return
        final_speed = step.final_speed
        self.filtered_steer = step.filtered_steer

        # 7. Frenagem proativa por proximidade
        final_speed = apply_proximity_braking(final_speed, self.proximity_zones, self.frontal_hazards,
                                              self.filtered_steer, min_corner_speed)
        if mission_speed_cap is not None:
            final_speed = min(final_speed, mission_speed_cap)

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

            merged = self.landmarks.freeze(merge_radius=self.cfg.landmark_merge_radius)
            if self.cfg.use_landmark_correction:
                log.info(f"🗺️ [LANDMARKS] mapa congelado: {len(self.landmarks)} cones ({merged} duplicatas fundidas), "
                         f"{len(self.landmarks.reliable())} confiáveis")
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
            pts, vels, curvs, offsets = self._optimizer_future.result()
            self.racing_line = RacingLineFollower(pts, vels, curvs, offsets)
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

        if self.fsd_planner is not None:
            st, fp = self.fsd_stats, self.fsd_planner
            total = max(1, st['used'] + st['fallback'])
            err = f" | último erro: {fp.last_error[:80]}" if fp.last_error else ""
            self.get_logger().info(f"[FSD-PATH] alvo da biblioteca em {100 * st['used'] / total:.0f}% dos ciclos "
                                   f"(fallback Delaunay {st['fallback']}) | falhas {fp.failures}{err}")
            self.fsd_stats = {'used': 0, 'fallback': 0}
        if self.color_classifier is not None:
            cs = self.color_stats
            n_col = sum(1 for i in range(len(self.cone_map)) if self.cone_map.color_of_index(i))
            self.get_logger().info(f"[COR] leituras: azul={cs['blue']} amarelo={cs['yellow']} laranja={cs['orange']} "
                                   f"indefinido={cs['none']} longe={cs.get('far', 0)} | mapa: {n_col}/{len(self.cone_map)} cones com cor")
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
    node.telemetry.close()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
