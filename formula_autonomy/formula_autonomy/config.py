"""Parametros do piloto autonomo.

Os valores padrao reproduzem exatamente as constantes historicas do autonomous_pilot.py.
Podem ser sobrescritos por parametros ROS (ver config/pilot.yaml e load_config_from_node).
"""
from dataclasses import dataclass, field, fields
from typing import List


@dataclass
class VehicleParams:
    """Geometria e massa usadas pelo modelo de dinamica veicular."""
    wheelbase: float = 1.60
    track_width: float = 1.22
    mass: float = 278.0
    cg_height: float = 0.25
    weight_dist_front: float = 0.45
    mu_base: float = 1.35
    friction_safety_margin: float = 0.82
    max_steer: float = 0.44


@dataclass
class PilotConfig:
    """Parametros de comportamento do piloto (velocidades, lookahead, pista, cronometro)."""
    # Pista
    track_half_width: float = 1.80
    racing_line_safety_margin: float = 1.05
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

    # Gravacao da centerline na volta 1
    centerline_record_spacing: float = 0.3

    # Cronometro
    finish_radius: float = 2.5
    finish_rearm_radius: float = 5.0
    min_lap_time: float = 12.0

    # Calibracao online do gradiente de subesterco na volta 1
    kus_online_calibration: bool = True
    kus_estimator: str = 'tracking_trim'     # 'tracking_trim' (padrao, comprovado) | 'vehicle' (fisico, experimental)

    # Anti-stuck
    recovery_max_attempts: int = 3
    recovery_safe_stop_duration: float = 5.0

    # Temporizacao
    control_period: float = 0.033
    telemetry_period: float = 1.0

    vehicle: VehicleParams = field(default_factory=VehicleParams)


def _declare_and_get(node, name, default):
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    return node.get_parameter(name).value


def load_config_from_node(node) -> PilotConfig:
    """Declara cada campo como parametro ROS (com o padrao do dataclass) e devolve o PilotConfig."""
    cfg = PilotConfig()
    for f in fields(PilotConfig):
        if f.name == 'vehicle':
            continue
        value = _declare_and_get(node, f.name, getattr(cfg, f.name))
        setattr(cfg, f.name, list(value) if isinstance(value, (list, tuple)) else value)
    for f in fields(VehicleParams):
        value = _declare_and_get(node, f'vehicle.{f.name}', getattr(cfg.vehicle, f.name))
        setattr(cfg.vehicle, f.name, value)
    return cfg
