"""Camada 2: anel perimetrico de 10 setores a partir do LaserScan do sensor de para-choque (14 cm)."""
import math
from typing import Dict, Sequence

ZONE_NAMES = (
    'FRONT_LEFT', 'FRONT_RIGHT', 'DIAG_FL', 'DIAG_FR', 'SIDE_LEFT',
    'SIDE_RIGHT', 'DIAG_RL', 'DIAG_RR', 'REAR_LEFT', 'REAR_RIGHT',
)
FREE_RANGE = 4.5
SELF_REFLECTION_RADIUS = 0.28
SENSOR_X_OFFSET = 1.44          # sensor no bico, frame do chassi
CHASSIS_X_MIN, CHASSIS_X_MAX, CHASSIS_Y_ABS_MAX = -1.35, 1.50, 0.78


def default_zones() -> Dict[str, float]:
    return {name: FREE_RANGE for name in ZONE_NAMES}


def _sector(deg: float):
    if 0.0 <= deg < 22.0:
        return 'FRONT_LEFT'
    if -22.0 < deg < 0.0:
        return 'FRONT_RIGHT'
    if 22.0 <= deg < 65.0:
        return 'DIAG_FL'
    if -65.0 < deg <= -22.0:
        return 'DIAG_FR'
    if 65.0 <= deg < 115.0:
        return 'SIDE_LEFT'
    if -115.0 < deg <= -65.0:
        return 'SIDE_RIGHT'
    if 115.0 <= deg < 155.0:
        return 'DIAG_RL'
    if -155.0 < deg <= -115.0:
        return 'DIAG_RR'
    if 155.0 <= deg <= 180.0:
        return 'REAR_LEFT'
    if -180.0 <= deg <= -155.0:
        return 'REAR_RIGHT'
    return None


def compute_proximity_zones(ranges: Sequence[float], angle_min: float, angle_increment: float,
                            range_min: float, range_max: float) -> Dict[str, float]:
    """Menor distancia valida por setor. Ignora auto-reflexao e feixes que caem dentro do chassi."""
    zones = default_zones()
    angle = angle_min
    for r in ranges:
        if math.isfinite(r) and range_min <= r <= range_max:
            r_val = float(r)
            if r_val < SELF_REFLECTION_RADIUS:
                angle += angle_increment
                continue
            x_local = r_val * math.cos(angle) + SENSOR_X_OFFSET
            y_local = r_val * math.sin(angle)
            if CHASSIS_X_MIN <= x_local <= CHASSIS_X_MAX and abs(y_local) <= CHASSIS_Y_ABS_MAX:
                angle += angle_increment
                continue
            deg = math.degrees(angle)
            deg = (deg + 180.0) % 360.0 - 180.0
            name = _sector(deg)
            if name is not None:
                zones[name] = min(zones[name], r_val)
        angle += angle_increment
    return zones
