"""Modulacao de velocidade: severidade de curva, envelope G-G / trail braking e frenagem proativa."""
from dataclasses import dataclass
from typing import Dict, Sequence, Tuple

from .vehicle_physics import VehiclePhysics

Point2D = Tuple[float, float]


@dataclass
class SpeedPlan:
    final_speed: float
    braking_accel_cmd: float
    total_severity: float


def plan_speed(mode: str, target_speed: float, min_corner_speed: float, target_x: float, target_y: float,
               filtered_steer: float, max_steer: float, kappa_ahead: float, dist_ahead: float,
               current_v: float, physics: VehiclePhysics, in_recovery: bool, recovery_speed: float,
               dt: float = 0.033, kappa_corner_threshold: float = 0.04, severity_kappa_ref: float = 0.16) -> SpeedPlan:
    """Reproduz a secao 5 do control_loop historico."""
    ld_sq = target_x ** 2 + target_y ** 2
    pred_curvature = 2.0 * abs(target_y) / max(0.5, ld_sq)
    curve_demand_target = min(1.0, pred_curvature / severity_kappa_ref)
    curve_demand_steer = min(1.0, abs(filtered_steer) / max_steer)
    total_severity = max(curve_demand_target, curve_demand_steer)

    braking_accel_cmd = 0.0
    if kappa_ahead > kappa_corner_threshold:
        corner_v_phys = physics.get_corner_speed_limit(kappa_ahead)
        corner_v_target = max(min_corner_speed, min(target_speed, corner_v_phys))
        v_phys, _state, braking_accel_cmd = physics.compute_trail_braking(
            current_v, corner_v_target, dist_ahead, filtered_steer, dt=dt)
    else:
        v_phys = target_speed

    if in_recovery:
        final_speed = recovery_speed
    elif mode == 'RACING_LINE':
        final_speed = min(target_speed, v_phys) * (1.0 - 0.10 * (total_severity ** 1.3))
        final_speed = max(min_corner_speed, final_speed)
    else:
        final_speed = min(target_speed, v_phys) - (target_speed - min_corner_speed) * (total_severity ** 0.9) * 0.35
        final_speed = max(min_corner_speed, final_speed)

    return SpeedPlan(float(final_speed), float(braking_accel_cmd), float(total_severity))


def describe_driving_state(recovery_active: bool, recovery_state: str, braking_accel_cmd: float,
                           ax: float, ay: float, current_v: float, min_corner_speed: float,
                           filtered_steer: float, total_severity: float) -> str:
    """Texto de telemetria que reflete a manobra instantanea."""
    ay_g = abs(ay) / 9.81
    ax_g = ax / 9.81
    steer_abs = abs(filtered_steer)

    if recovery_active or recovery_state != 'NORMAL':
        return f"RECUPERAÇÃO ({recovery_state})"
    if braking_accel_cmd > 0.35 or (ax_g < -0.12 and current_v > min_corner_speed):
        freio_g = max(braking_accel_cmd / 9.81, abs(ax_g))
        if steer_abs > 0.06 or ay_g > 0.12:
            return f"TRAIL BRAKING ({freio_g:.2f}G freio | {ay_g:.2f}G lat)"
        return f"FRENAGEM RETILÍNEA ({freio_g:.2f}G)"
    if ay_g > 0.14 or steer_abs > 0.08 or total_severity > 0.25:
        if ax_g > 0.05 and current_v >= min_corner_speed:
            return f"SAÍDA DE CURVA / TRAÇÃO ({ay_g:.2f}G lat)"
        return f"CURVA / ÁPICE ({ay_g:.2f}G lat)"
    return "ACELERAÇÃO EM RETA"


def apply_proximity_braking(final_speed: float, zones: Dict[str, float], hazards: Sequence[Point2D],
                            filtered_steer: float, min_corner_speed: float) -> float:
    """Frenagem proativa pelo anel de proximidade / perigo frontal, considerando o lado do estercamento."""
    if filtered_steer > 0.06:
        relevant_clearance = zones['FRONT_LEFT']
    elif filtered_steer < -0.06:
        relevant_clearance = zones['FRONT_RIGHT']
    else:
        relevant_clearance = min(zones['FRONT_LEFT'], zones['FRONT_RIGHT'])

    if relevant_clearance < 1.25:
        safe_speed_limit = max(min_corner_speed * 0.85, relevant_clearance * 1.5)
        return min(final_speed, safe_speed_limit)
    if len(hazards) > 0:
        hx, hy = hazards[0]
        if hx < 1.40 and abs(hy) < 0.45:
            safe_speed_limit = max(min_corner_speed * 0.85, float(hx) * 1.4)
            return min(final_speed, safe_speed_limit)
    return final_speed
