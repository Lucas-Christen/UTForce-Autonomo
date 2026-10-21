"""Parametros do piloto autonomo.

Os valores padrao reproduzem exatamente as constantes historicas do autonomous_pilot.py.
Podem ser sobrescritos por parametros ROS (ver config/pilot.yaml e load_config_from_node).
"""
from dataclasses import dataclass, field, fields
from typing import List


@dataclass
class FrictionEnvelope:
    """Envelope de aderencia unico, usado pelo modelo online (VehiclePhysics) e pelo perfil offline da racing line.

    a_lat_max = mu * g * lateral_margin ; a_brake_max / a_accel_max limitam os passos backward/forward do perfil.
    """
    mu: float = 1.35
    lateral_margin: float = 0.82            # fracao do limite de aderencia usada em curva (Kamm)
    a_brake_max: float = 2.8                # m/s^2, frenagem no perfil de velocidade
    a_accel_max: float = 1.8                # m/s^2, aceleracao no perfil de velocidade
    v_profile_min: float = 2.2              # m/s, piso do perfil de velocidade da racing line
    v_profile_max: float = 3.8              # m/s, teto do perfil de velocidade da racing line

    @property
    def a_lat_max(self) -> float:
        return self.mu * 9.81 * self.lateral_margin


@dataclass
class VehicleParams:
    """Geometria e massa usadas pelo modelo de dinamica veicular."""
    wheelbase: float = 1.60
    track_width: float = 1.22
    mass: float = 278.0
    cg_height: float = 0.25
    weight_dist_front: float = 0.45
    max_steer: float = 0.44
    steer_lead_time: float = 0.0            # s; >0 ativa a compensacao de avanco do atuador (atraso medido ~0.6 s)
    steer_lead_filter_tau: float = 0.15     # s; passa-baixa na derivada do lead (0 = sem filtro)


@dataclass
class PilotConfig:
    """Parametros de comportamento do piloto (velocidades, lookahead, pista, cronometro)."""
    # Pista
    track_half_width: float = 1.80
    racing_line_safety_margin: float = 1.05
    centerline_smoothing_window: int = 1      # pontos (0.55 m cada); 7 recomendado com pose GNSS ruidosa
    min_track_width: float = 1.9
    max_track_width: float = 5.5

    # Velocidades (m/s)
    recon_speed: float = 2.2
    racing_speeds: List[float] = field(default_factory=lambda: [2.8, 3.4, 4.0])
    corner_speeds: List[float] = field(default_factory=lambda: [1.9, 2.1, 2.3])
    racing_line_min_corner_speed: float = 2.4
    recon_min_corner_speed: float = 1.8
    crawl_speed: float = 1.2
    crawl_min_corner_speed: float = 1.1
    recovery_speed: float = 1.3

    # Lookahead do Pure Pursuit (m)
    lookahead_base: float = 1.8
    lookahead_min: float = 2.1
    lookahead_gain_cones: float = 0.15
    lookahead_max_cones: float = 2.8
    lookahead_gain_racing: float = 0.16
    lookahead_max_racing: float = 3.0
    crawl_lookahead: float = 2.4

    # Limiares de curvatura (kappa REAL, 1/R em m^-1) — reavaliados na v2.3 apos a correcao de Menger
    curvature_corner_threshold: float = 0.04    # acima disto (R < 25 m) o piloto antecipa frenagem de curva
    curvature_speed_limit_threshold: float = 0.02   # acima disto o perfil G-G aplica v = sqrt(a_lat/kappa)
    curvature_severity_ref: float = 0.16        # kappa do Pure Pursuit que conta como severidade 1.0
    curvature_cap: float = 0.65                 # cap de kappa nas estimativas (R >= 1.5 m)

    # Gravacao da centerline na volta 1
    centerline_record_spacing: float = 0.3

    # Cronometro
    finish_radius: float = 2.5
    finish_rearm_radius: float = 5.0
    min_lap_time: float = 12.0

    # Calibracao online do gradiente de subesterco na volta 1
    kus_online_calibration: bool = True
    kus_estimator: str = 'vehicle'           # 'vehicle' (fisico: curvatura realizada; padrao desde v2.2, A/B 2026-09-16) | 'tracking_trim'

    # Missao (P5): endurance (sem limite, historico) | trackdrive | autocross | skidpad | acceleration
    mission: str = 'endurance'
    mission_laps: int = -1                   # -1 = padrao da missao (trackdrive 10, autocross 1, skidpad 4)
    mission_stop_distance: float = 30.0      # m apos a linha para parar (regra FS)

    # Anti-stuck
    recovery_max_attempts: int = 3
    recovery_safe_stop_duration: float = 5.0
    recovery_safe_stop_latch: bool = False   # true = SAFE_STOP definitivo (EBS): nao retoma sozinho

    # Localizacao por landmarks (P3-B): corrige a pose odom->map alinhando cones observados ao mapa da volta 1.
    use_landmark_correction: bool = False
    landmark_gate: float = 1.0               # m, raio de associacao
    landmark_min_obs: int = 3                # observacoes minimas para um cone virar landmark confiavel
    landmark_min_pairs: int = 4
    landmark_correction_gain: float = 0.3    # fracao da correcao aplicada por ciclo (filtro; modo 'offset')
    # P9: 'offset' = o piloto corrige a pose internamente e publica TF map->odom (uso com localization ground_truth/ekf);
    #     'ekf'    = publica a pose corrigida como nav_msgs/Odometry para o ekf_global fundir (localization:=ekf_can)
    landmark_output: str = 'offset'
    landmark_topic: str = '/odometry/landmarks'
    landmark_gate_max: float = 2.5           # m; teto do gate adaptativo (< meio espacamento dos cones de um lado)
    landmark_gate_cov_scale: float = 2.0     # gate = base + scale * sigma_pose (da covariancia do /odom)
    landmark_iterations: int = 3             # passos de re-associacao (ICP curto)
    landmark_side_aware: bool = True         # so associa cone esquerdo com landmark esquerdo (e vice-versa)
    landmark_min_sigma_xy: float = 0.15      # m; piso da incerteza da medida de pose por landmarks
    landmark_min_sigma_yaw_deg: float = 1.0
    landmark_merge_radius: float = 1.2       # m; ao congelar, funde landmarks do mesmo lado mais proximos que isso

    # P9 (corredor): nas voltas 2+, limita o alvo da racing line ao corredor dos cones vistos agora
    # (|lateral ate a centerline de Delaunay| <= half_width - safety_margin + slack). Imune ao erro de pose entre voltas.
    corridor_constraint: bool = False
    # P9-c: fonte do alvo nas voltas 2+. 'global' = waypoint da racing line (pose global precisa; ground truth/RTK);
    # 'perception' = centerline de Delaunay dos cones vistos + offset lateral e velocidade da racing line (pose ruidosa)
    # 'fsd' = ignora a racing line e segue o caminho do ft-fsd-path-planning (centro da pista) com racing_speeds;
    #         exige path_planner: fsd. A racing line atual nao conhece as bordas reais (autocross_a: alvo a 0.03 m de cone).
    racing_target_source: str = 'global'
    perception_hold_s: float = 1.5           # s sem cone (voltas 2+): mantem a direcao do ultimo alvo de percepcao antes do global
    # Volta 1 sem cone algum: 'wrap' = ponto da centerline gravada (indice pode dar a volta; comportamento da run G, 3 voltas
    # com M8N) | 'arc' = extrapola o arco dos ultimos 3 m gravados (com pose ruidosa a curvatura estimada e aleatoria: run K)
    v1_no_cone_fallback: str = 'wrap'
    global_fallback_max_lateral: float = 1.5 # m; |ty| maximo do waypoint global usado como fallback (pose ruidosa)
    # Frame da memoria espacial (camada 3, TTL 4.5 s): 'pose' = pose global do /odom; 'dead_reckoning' = integra
    # v e giroscopio localmente (imune aos saltos da pose GNSS, que criam perigos fantasmas a frente do carro)
    spatial_memory_frame: str = 'pose'
    corridor_slack: float = 0.15             # m alem do afastamento maximo de projeto da racing line

    # Percepcao: classificacao de cor via camera (P4). Sem camera/imagem recente cai na geometria (sinal de y).
    use_camera_color: bool = False
    camera_color_max_age: float = 0.15       # s; imagem mais velha que isso e ignorada

    # Planejador de caminho entre cones fora da racing line (volta 1, CORRIDA, fallback):
    # 'delaunay' = triangulacao + heuristicas proprias (historico) | 'fsd' = ft-fsd-path-planning da FaSTTUBe sobre o
    # mapa global de cones (sem cor). Sem a biblioteca instalada ou sem caminho recente, cai no Delaunay.
    path_planner: str = 'delaunay'
    fsd_mission: str = 'autocross'           # MissionTypes da biblioteca (autocross | trackdrive | acceleration | skidpad)
    fsd_cone_radius: float = 20.0            # m; cones do mapa global passados ao planejador
    fsd_path_stale_s: float = 0.5            # s; caminho mais velho que isso e ignorado
    # SO SIMULACAO: cor dos cones lida do mundo SDF (nome do mundo do formula_gazebo ou caminho .sdf) para
    # validar planejamento/controle sem depender da camera. '' = desligado (cones sem cor ao planejador).
    sim_cone_colors_world: str = ''

    # Velocidade GNSS (Doppler) para detectar parada/patinagem independente das rodas ('' = desligado)
    gnss_velocity_topic: str = ''

    # Telemetria CSV para analise offline ('' = desligado)
    telemetry_csv: str = ''

    # Temporizacao
    control_period: float = 0.033
    telemetry_period: float = 1.0

    vehicle: VehicleParams = field(default_factory=VehicleParams)
    friction: FrictionEnvelope = field(default_factory=FrictionEnvelope)


def _declare_and_get(node, name, default):
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    return node.get_parameter(name).value


def load_config_from_node(node) -> PilotConfig:
    """Declara cada campo como parametro ROS (com o padrao do dataclass) e devolve o PilotConfig."""
    cfg = PilotConfig()
    for f in fields(PilotConfig):
        if f.name in ('vehicle', 'friction'):
            continue
        value = _declare_and_get(node, f.name, getattr(cfg, f.name))
        setattr(cfg, f.name, list(value) if isinstance(value, (list, tuple)) else value)
    for f in fields(VehicleParams):
        value = _declare_and_get(node, f'vehicle.{f.name}', getattr(cfg.vehicle, f.name))
        setattr(cfg.vehicle, f.name, value)
    for f in fields(FrictionEnvelope):
        value = _declare_and_get(node, f'friction.{f.name}', getattr(cfg.friction, f.name))
        setattr(cfg.friction, f.name, value)
    return cfg
