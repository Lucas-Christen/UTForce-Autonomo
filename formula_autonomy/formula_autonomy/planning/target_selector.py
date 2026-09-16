"""Selecao do ponto-alvo do Pure Pursuit (frame do carro) e antecipacao de curvatura.

Tres fontes de alvo, em ordem de preferencia no piloto:
  - RacingLineFollower   (voltas 2+): waypoint da racing line otimizada + velocidade do perfil G-G
  - select_cone_target   (volta 1 / fallback): centerline de Delaunay -> pares de cones -> centerline gravada
  - fallback_recorded_target: ponto a frente na trajetoria gravada na volta 1
"""
import math
from typing import Optional, Sequence, Tuple

import numpy as np

from ..config import PilotConfig
from ..geometry import global_to_local, menger_curvature

Point2D = Tuple[float, float]
Pose2D = Tuple[float, float, float]   # x, y, yaw


def lookahead_cones(v: float, cfg: PilotConfig) -> float:
    return max(cfg.lookahead_min, min(cfg.lookahead_max_cones, cfg.lookahead_base + cfg.lookahead_gain_cones * abs(v)))


def lookahead_racing(v: float, cfg: PilotConfig) -> float:
    return max(cfg.lookahead_min, min(cfg.lookahead_max_racing, cfg.lookahead_base + cfg.lookahead_gain_racing * abs(v)))


def _avoid_hazard_wide(ty: float, hazards: Sequence[Point2D]) -> float:
    """Desvio de perigo frontal usado no modo por cones (ganho alto, ate 3.2 m)."""
    if len(hazards) > 0:
        hx, hy = hazards[0]
        if hx < 3.2:
            if hy >= 0.0:
                ty -= max(0.20, (0.95 - hy) * 0.70)
            else:
                ty += max(0.20, (0.95 + hy) * 0.70)
    return ty


def fallback_recorded_target(recorded_centerline: Sequence[Point2D], pose: Pose2D, lookahead: float) -> Point2D:
    """Ponto ~lookahead a frente na centerline gravada na volta 1, no frame do carro."""
    n = len(recorded_centerline)
    if n < 5:
        return float(lookahead), 0.0
    x, y, yaw = pose
    min_d = float('inf')
    closest_i = 0
    for i, (wx, wy) in enumerate(recorded_centerline):
        d = math.hypot(wx - x, wy - y)
        if d < min_d:
            min_d = d
            closest_i = i
    step_ahead = max(4, min(14, int(round(lookahead / 0.3))))
    gx, gy = recorded_centerline[(closest_i + step_ahead) % n]
    tx, ty = global_to_local(x, y, yaw, gx, gy)
    if tx < 0.6:
        tx = max(0.8, math.hypot(tx, ty) * 0.5)
    return float(tx), float(ty)


def select_cone_target(triangulated_pts: Optional[Sequence[Point2D]], left: Sequence[Point2D],
                       right: Sequence[Point2D], hazards: Sequence[Point2D], v: float,
                       recorded_centerline: Sequence[Point2D], pose: Pose2D,
                       cfg: PilotConfig) -> Tuple[float, float, bool]:
    """Alvo por percepcao de cones. Retorna (tx, ty, in_recovery)."""
    lookahead = lookahead_cones(v, cfg)
    w = cfg.track_half_width

    # 1. Centerline de Delaunay
    if triangulated_pts is not None:
        valid_pts = [p for p in triangulated_pts if p[0] > 0.4]
        if len(valid_pts) >= 2:
            best_p = min(valid_pts, key=lambda p: abs(math.hypot(p[0], p[1]) - lookahead))
            tx, ty = float(best_p[0]), float(best_p[1])
            ty = _avoid_hazard_wide(ty, hazards)
            return float(tx), float(ty), False

    # 2. Heuristica por pares de cones
    front_left = [c for c in left if 0.5 < c[0] < 7.5]
    front_right = [c for c in right if 0.5 < c[0] < 7.5]
    has_l, has_r = len(front_left) > 0, len(front_right) > 0

    if has_l and has_r:
        cl_l = min(front_left, key=lambda c: abs(c[0] - lookahead))
        cl_r = min(front_right, key=lambda c: abs(c[0] - lookahead))
        if abs(cl_l[0] - cl_r[0]) <= 1.8:
            tx = (cl_l[0] + cl_r[0]) / 2.0
            ty = (cl_l[1] + cl_r[1]) / 2.0
        elif abs(cl_l[0] - lookahead) <= abs(cl_r[0] - lookahead):
            tx, ty = cl_l[0], cl_l[1] - w
        else:
            tx, ty = cl_r[0], cl_r[1] + w
    elif has_l:
        cl_l = min(front_left, key=lambda c: abs(c[0] - lookahead))
        tx, ty = cl_l[0], cl_l[1] - w
    elif has_r:
        cl_r = min(front_right, key=lambda c: abs(c[0] - lookahead))
        tx, ty = cl_r[0], cl_r[1] + w
    elif len(recorded_centerline) > 10:
        tx, ty = fallback_recorded_target(recorded_centerline, pose, lookahead)
        return float(tx), float(ty), True
    else:
        return float(lookahead), 0.0, False

    ty = _avoid_hazard_wide(ty, hazards)
    return float(tx), float(ty), False


def estimate_upcoming_curvature(points: Optional[Sequence[Point2D]], start_dist: float = 1.0,
                                end_dist: float = 6.5, kappa_cap: float = 0.65) -> Tuple[float, float]:
    """Curvatura (Menger em 3 pontos) e distancia ate a curva a partir da centerline de Delaunay."""
    if points is None or len(points) < 3:
        return 0.0, end_dist
    pts_ahead = [p for p in points if start_dist <= math.hypot(p[0], p[1]) <= end_dist]
    if len(pts_ahead) < 3:
        if len(pts_ahead) == 2:
            p_far = pts_ahead[1]
            ld_sq = p_far[0] ** 2 + p_far[1] ** 2
            if ld_sq > 0.4:
                k_est = 2.0 * abs(p_far[1]) / ld_sq
                return min(kappa_cap, float(k_est)), float(math.hypot(p_far[0], p_far[1]))
        return 0.0, end_dist

    p1 = pts_ahead[0]
    p2 = pts_ahead[len(pts_ahead) // 2]
    p3 = pts_ahead[-1]
    d1 = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    d2 = math.hypot(p3[0] - p2[0], p3[1] - p2[1])
    chord = math.hypot(p3[0] - p1[0], p3[1] - p1[1])
    if d1 > 0.15 and d2 > 0.15 and chord > 0.20:
        kappa = menger_curvature(p1, p2, p3)
        if kappa > 0.0:
            return min(kappa_cap, float(kappa)), float(math.hypot(p1[0], p1[1]))
    return 0.0, end_dist


class RacingLineFollower:
    """Segue a racing line otimizada (waypoints em odom) com busca localizada e lookahead adaptativo."""

    def __init__(self, pts: np.ndarray, vels: np.ndarray, curvs: np.ndarray):
        self.pts = np.asarray(pts, dtype=np.float64)
        self.vels = np.asarray(vels, dtype=np.float64)
        self.curvs = np.asarray(curvs, dtype=np.float64)
        self.last_idx: Optional[int] = None

    def __len__(self) -> int:
        return len(self.pts)

    def target(self, pose: Pose2D, v: float, lap_count: int, left: Sequence[Point2D], right: Sequence[Point2D],
               hazards: Sequence[Point2D], cfg: PilotConfig) -> Tuple[float, float, float]:
        """Retorna (tx, ty, target_v) no frame do carro."""
        x, y, yaw = pose
        pts = self.pts
        n = len(pts)

        diffs = pts - np.array([x, y])
        dists = np.hypot(diffs[:, 0], diffs[:, 1])
        if self.last_idx is None:
            closest_idx = int(np.argmin(dists))
        else:
            window_size = min(35, n)
            candidates = [(self.last_idx - 5 + i) % n for i in range(window_size)]
            closest_idx = candidates[int(np.argmin(dists[candidates]))]
        self.last_idx = closest_idx

        lookahead = lookahead_racing(v, cfg)
        target_idx = closest_idx
        accum_d = 0.0
        for step in range(1, 35):
            idx_next = (closest_idx + step) % n
            accum_d += np.linalg.norm(pts[idx_next] - pts[(idx_next - 1) % n])
            if accum_d >= lookahead:
                target_idx = idx_next
                break

        gx, gy = pts[target_idx]
        target_v = float(self.vels[target_idx])
        # V2: 1.00x | V3: 1.08x | V4+: 1.16x
        speed_factor = 1.0 + 0.08 * min(2, max(0, lap_count - 1))
        target_v *= speed_factor

        tx, ty = global_to_local(x, y, yaw, gx, gy)
        if tx < 0.6:
            tx = max(0.8, math.hypot(tx, ty) * 0.5)

        # Guardiao de cones laterais (invasao critica < 0.65 m)
        for lx, ly in left:
            if 0.35 < lx < 2.5 and ly < 0.65:
                ty -= max(0.08, (0.65 - ly) * 0.45)
        for rx, ry in right:
            if 0.35 < rx < 2.5 and ry > -0.65:
                ty += max(0.08, (0.65 + ry) * 0.45)

        # Desvio de perigo no corredor central do bico
        if len(hazards) > 0:
            hx, hy = hazards[0]
            if 0.35 < hx < 2.2 and abs(hy) < 0.45:
                avoid_dir = -1.0 if hy >= 0.0 else 1.0
                ty += avoid_dir * max(0.10, (0.45 - abs(hy)) * 0.50)

        return float(tx), float(ty), float(target_v)

    def upcoming_curvature(self, start_dist: float = 0.8, max_dist: float = 7.5) -> Tuple[float, float]:
        """Curvatura maxima ate max_dist a frente (em arco) e distancia ate ela."""
        pts, curvs = self.pts, self.curvs
        n = len(pts)
        closest_idx = self.last_idx if self.last_idx is not None else 0
        k_here = float(curvs[closest_idx % n])
        max_k = k_here
        dist_to_max_k = 0.2
        accum_d = 0.0
        for step in range(1, 35):
            idx_curr = (closest_idx + step) % n
            idx_prev = (closest_idx + step - 1) % n
            accum_d += float(np.linalg.norm(pts[idx_curr] - pts[idx_prev]))
            if accum_d > max_dist:
                break
            k = float(curvs[idx_curr])
            if k > max_k:
                max_k = k
                dist_to_max_k = max(0.2, accum_d)
        return float(max_k), float(dist_to_max_k)
