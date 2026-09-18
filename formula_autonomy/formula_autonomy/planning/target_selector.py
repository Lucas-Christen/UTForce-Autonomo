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


def constrain_to_corridor(tx: float, ty: float, centerline_pts: Sequence[Point2D], widths: Sequence[float],
                          half_width: float, safety_margin: float, slack: float = 0.15,
                          min_pts: int = 3) -> Tuple[float, float, float]:
    """P9 (corredor): limita o alvo da racing line ao corredor definido pelos cones VISTOS AGORA.

    `centerline_pts`/`widths` sao a centerline de Delaunay (frame do carro) e a largura local da pista. A racing line
    foi construida com a pose da volta 1; a centerline ao vivo carrega a pose de agora. A diferenca lateral entre elas
    e exatamente o erro de pose acumulado entre as voltas, que e o que joga o carro no cone com GNSS ruidoso.
    Se o alvo esta mais longe da centerline ao vivo do que a racing line jamais estaria por projeto
    (half_width - safety_margin + slack), ele e puxado para esse limite. Devolve (tx, ty, deslocamento aplicado).
    """
    if len(centerline_pts) < min_pts:
        return tx, ty, 0.0
    pts = np.asarray(centerline_pts, dtype=float)
    # segmento mais proximo do alvo (projecao ortogonal limitada ao segmento)
    a = pts[:-1]
    b = pts[1:]
    ab = b - a
    seg_len2 = np.maximum(1e-9, np.sum(ab ** 2, axis=1))
    t = np.clip(np.sum((np.array([tx, ty]) - a) * ab, axis=1) / seg_len2, 0.0, 1.0)
    proj = a + ab * t[:, None]
    d = np.hypot(proj[:, 0] - tx, proj[:, 1] - ty)
    i = int(np.argmin(d))
    # alvo fora da extensao da centerline (antes do 1o ponto ou depois do ultimo): nao ha corredor para comparar
    if (i == 0 and t[0] <= 0.0) or (i == len(ab) - 1 and t[i] >= 1.0):
        return tx, ty, 0.0
    px, py = proj[i]
    dirv = ab[i] / math.sqrt(seg_len2[i])
    nx, ny = -dirv[1], dirv[0]                               # normal (esquerda da direcao da pista)
    lateral = (tx - px) * nx + (ty - py) * ny
    w = widths[min(i, len(widths) - 1)] if len(widths) else 2.0 * half_width
    hw = min(half_width, 0.5 * float(w)) if w and w > 0 else half_width
    allowed = max(0.25, hw - safety_margin) + slack
    if abs(lateral) <= allowed:
        return tx, ty, 0.0
    new_lat = math.copysign(allowed, lateral)
    shift = new_lat - lateral
    return float(tx + shift * nx), float(ty + shift * ny), float(shift)


def hold_last_target(last: Optional[Tuple[float, float, float]], now: float, v: float, wz: float, dt: float,
                     hold_s: float = 1.5) -> Optional[Tuple[float, float, float]]:
    """Sem cone algum a frente, mantem a DIRECAO do ultimo alvo de percepcao por ate `hold_s`, girando-a pela guinada
    do carro (dead reckoning angular) e mantendo a distancia original. Nao recua o alvo: com tx encolhendo a curvatura
    do Pure Pursuit (2 ty / d^2) explodiria e o carro giraria para um alvo velho (regressao vista na baseline J).
    Devolve (tx, ty, t0) ou None."""
    if last is None or now - last[2] > hold_s:
        return None
    tx, ty, t0 = last
    dist = max(1.0, math.hypot(tx, ty))
    theta = math.atan2(ty, tx) - wz * dt
    theta = max(-0.6, min(0.6, theta))          # nunca mais de ~35 graus para o lado
    return float(dist * math.cos(theta)), float(dist * math.sin(theta)), t0


def clamp_lateral(tx: float, ty: float, max_abs_ty: float = 1.5) -> Tuple[float, float]:
    """Alvo global com pose ruidosa: limita o desvio lateral (um waypoint 4 m ao lado vira giro fechado no cone)."""
    return tx, max(-max_abs_ty, min(max_abs_ty, ty))


def extrapolate_recorded_arc(recorded_centerline: Sequence[Point2D], lookahead: float, n_pts: int = 10) -> Point2D:
    """Alvo no frame do carro que continua o arco dos ultimos `n_pts` pontos gravados (curvatura media).
    Assume que o carro esta no fim da gravacao com o rumo do ultimo trecho (e ele quem grava)."""
    pts = list(recorded_centerline)[-n_pts:]
    if len(pts) < 4:
        return float(lookahead), 0.0
    headings = [math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]) for i in range(len(pts) - 1)]
    length = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))
    dtheta = sum(math.atan2(math.sin(headings[i + 1] - headings[i]), math.cos(headings[i + 1] - headings[i]))
                 for i in range(len(headings) - 1))
    kappa = dtheta / length if length > 1e-6 else 0.0
    kappa = max(-0.5, min(0.5, kappa))
    if abs(kappa) < 1e-4:
        return float(lookahead), 0.0
    a = kappa * lookahead
    return float(math.sin(a) / kappa), float((1.0 - math.cos(a)) / kappa)


def fallback_recorded_target(recorded_centerline: Sequence[Point2D], pose: Pose2D, lookahead: float,
                             closed: bool = True) -> Point2D:
    """Ponto ~lookahead a frente na centerline gravada na volta 1, no frame do carro.

    `closed=False` (volta 1 ainda gravando): o indice NAO da a volta — antes, `(i + passo) % n` mandava o alvo para o
    INICIO da pista (24 m atras do carro) em cada janela sem cones da V1. Nesse caso EXTRAPOLA O ARCO da centerline
    gravada (curvatura media dos ultimos ~3 m): numa curva a esquerda o alvo continua curvando a esquerda
    (seguir reto tira o carro da pista em qualquer curva).
    """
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
    if not closed and closest_i + step_ahead >= n:
        return extrapolate_recorded_arc(recorded_centerline, lookahead)
    gx, gy = recorded_centerline[(closest_i + step_ahead) % n]
    tx, ty = global_to_local(x, y, yaw, gx, gy)
    if tx < 0.6:
        tx = max(0.8, math.hypot(tx, ty) * 0.5)
    return float(tx), float(ty)


def select_cone_target(triangulated_pts: Optional[Sequence[Point2D]], left: Sequence[Point2D],
                       right: Sequence[Point2D], hazards: Sequence[Point2D], v: float,
                       recorded_centerline: Sequence[Point2D], pose: Pose2D,
                       cfg: PilotConfig, recording_closed: bool = True) -> Tuple[float, float, bool]:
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
        # trajetoria gravada (aberta durante a volta 1: sem dar a volta no indice)
        tx, ty = fallback_recorded_target(recorded_centerline, pose, lookahead, closed=recording_closed)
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

    def __init__(self, pts: np.ndarray, vels: np.ndarray, curvs: np.ndarray, offsets: Optional[np.ndarray] = None):
        self.pts = np.asarray(pts, dtype=np.float64)
        self.vels = np.asarray(vels, dtype=np.float64)
        self.curvs = np.asarray(curvs, dtype=np.float64)
        # deslocamento lateral de projeto (m, + = esquerda) de cada waypoint em relacao a centerline da volta 1
        self.offsets = np.zeros(len(self.pts)) if offsets is None else np.asarray(offsets, dtype=np.float64)
        self.last_idx: Optional[int] = None

    def __len__(self) -> int:
        return len(self.pts)

    def target(self, pose: Pose2D, v: float, lap_count: int, left: Sequence[Point2D], right: Sequence[Point2D],
               hazards: Sequence[Point2D], cfg: PilotConfig) -> Tuple[float, float, float]:
        """Retorna (tx, ty, target_v) no frame do carro."""
        x, y, yaw = pose
        lookahead = lookahead_racing(v, cfg)
        _closest_idx, target_idx = self._lookahead_index(pose, lookahead)
        gx, gy = self.pts[target_idx]
        target_v = self._target_speed(target_idx, lap_count)

        tx, ty = global_to_local(x, y, yaw, gx, gy)
        if tx < 0.6:
            tx = max(0.8, math.hypot(tx, ty) * 0.5)
        tx, ty = self._apply_guardians(tx, ty, left, right, hazards)
        return float(tx), float(ty), float(target_v)

    def _lookahead_index(self, pose: Pose2D, lookahead: float) -> Tuple[int, int]:
        """(indice mais proximo, indice ~lookahead a frente em arco); busca localizada em torno do ultimo indice."""
        x, y, _yaw = pose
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

        target_idx = closest_idx
        accum_d = 0.0
        for step in range(1, 35):
            idx_next = (closest_idx + step) % n
            accum_d += np.linalg.norm(pts[idx_next] - pts[(idx_next - 1) % n])
            if accum_d >= lookahead:
                target_idx = idx_next
                break
        return closest_idx, target_idx

    def _target_speed(self, idx: int, lap_count: int) -> float:
        # V2: 1.00x | V3: 1.08x | V4+: 1.16x
        speed_factor = 1.0 + 0.08 * min(2, max(0, lap_count - 1))
        return float(self.vels[idx]) * speed_factor

    def perception_target(self, pose: Pose2D, v: float, lap_count: int, centerline_pts: Sequence[Point2D],
                          widths: Sequence[float], left: Sequence[Point2D], right: Sequence[Point2D],
                          hazards: Sequence[Point2D], cfg: PilotConfig,
                          recorded_centerline: Sequence[Point2D] = ()) -> Tuple[float, float, float, bool]:
        """P9-c: alvo dirigido pela PERCEPCAO nas voltas 2+.

        A centerline de Delaunay dos cones vistos agora (frame do carro) define ONDE esta a pista; a racing line
        fornece apenas o deslocamento lateral de projeto (offset em relacao a centerline da volta 1) e a velocidade
        G-G no ponto correspondente. O erro de pose global so afeta o casamento da posicao no arco (velocidade/offset
        deslocados de ~1 m), nunca a posicao lateral do alvo.
        Sem Delaunay (LiDAR 360x24 ve ~1 cone por lado: Delaunay existe em poucos % dos ciclos) usa a MESMA
        heuristica de pares/cone unico da volta 1 (`select_cone_target`), que so recorre a centerline gravada
        (global) quando nao ha cone algum a frente. Retorna (tx, ty, target_v, usou_percepcao).
        """
        lookahead = lookahead_racing(v, cfg)
        _closest_idx, target_idx = self._lookahead_index(pose, lookahead)
        target_v = self._target_speed(target_idx, lap_count)

        valid = [(float(p[0]), float(p[1])) for p in centerline_pts if p[0] > 0.4]
        if len(valid) < 2:
            has_cones = any(0.5 < c[0] < 7.5 for c in list(left) + list(right))
            if has_cones:
                tx, ty, _rec = select_cone_target(None, left, right, hazards, v, recorded_centerline, pose, cfg)
                return float(tx), float(ty), target_v, True
            tx, ty, _ = self.target(pose, v, lap_count, left, right, hazards, cfg)
            return tx, ty, target_v, False
        # ponto da centerline ao vivo mais proximo do lookahead e sua normal (esquerda da direcao da pista)
        j = min(range(len(valid)), key=lambda k: abs(math.hypot(valid[k][0], valid[k][1]) - lookahead))
        p_prev = valid[max(0, j - 1)]
        p_next = valid[min(len(valid) - 1, j + 1)]
        dx, dy = p_next[0] - p_prev[0], p_next[1] - p_prev[1]
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            dx, dy, norm = 1.0, 0.0, 1.0
        nx, ny = -dy / norm, dx / norm
        w = widths[min(j, len(widths) - 1)] if len(widths) else 2.0 * cfg.track_half_width
        hw = min(cfg.track_half_width, 0.5 * float(w)) if w and w > 0 else cfg.track_half_width
        allowed = max(0.0, hw - cfg.racing_line_safety_margin)
        off = max(-allowed, min(allowed, float(self.offsets[target_idx])))
        tx, ty = valid[j][0] + off * nx, valid[j][1] + off * ny
        if tx < 0.6:
            tx = max(0.8, math.hypot(tx, ty) * 0.5)
        tx, ty = self._apply_guardians(tx, ty, left, right, hazards)
        return float(tx), float(ty), float(target_v), True

    @staticmethod
    def _apply_guardians(tx: float, ty: float, left: Sequence[Point2D], right: Sequence[Point2D],
                         hazards: Sequence[Point2D]) -> Tuple[float, float]:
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
        return float(tx), float(ty)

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
