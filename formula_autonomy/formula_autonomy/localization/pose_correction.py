"""Correcao de pose por alinhamento rigido 2D (Umeyama/Kabsch sem escala) entre cones observados e landmarks.

P9: associacao iterativa (ICP de poucos passos), opcionalmente ciente do lado (esquerda/direita) e com gate
adaptativo a incerteza da pose; a correcao vira uma medida de pose (x, y, yaw + covariancia) para o EKF.
"""
import math
from typing import NamedTuple, Optional, Sequence, Tuple

import numpy as np

Point2D = Tuple[float, float]


class Correction(NamedTuple):
    dx: float
    dy: float
    dyaw: float
    n_pairs: int
    rms: float          # residuo RMS (m) apos o alinhamento


def umeyama_2d(src: np.ndarray, dst: np.ndarray) -> Tuple[float, float, float]:
    """Transformacao rigida (dx, dy, dyaw) que leva src -> dst minimizando o erro quadratico."""
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    mu_s, mu_d = src.mean(axis=0), dst.mean(axis=0)
    H = (src - mu_s).T @ (dst - mu_d)
    U, _S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, d if d != 0 else 1.0])
    R = Vt.T @ D @ U.T
    yaw = math.atan2(R[1, 0], R[0, 0])
    t = mu_d - R @ mu_s
    return float(t[0]), float(t[1]), float(yaw)


def adaptive_gate(base_gate: float, pose_sigma: float, scale: float = 2.0, gate_max: float = 2.5) -> float:
    """Raio de associacao = gate base + `scale` desvios-padrao da pose, limitado a `gate_max` (< meio espacamento
    entre cones do mesmo lado, para nao associar ao cone vizinho)."""
    if not math.isfinite(pose_sigma) or pose_sigma < 0.0:
        pose_sigma = 0.0
    return float(min(gate_max, max(base_gate, base_gate + scale * pose_sigma)))


def _transform(points: np.ndarray, dx: float, dy: float, dyaw: float) -> np.ndarray:
    c, s = math.cos(dyaw), math.sin(dyaw)
    R = np.array([[c, -s], [s, c]])
    return points @ R.T + np.array([dx, dy])


def _compose(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """T = b o a (aplica a, depois b)."""
    ax, ay, ayaw = a
    bx, by, byaw = b
    c, s = math.cos(byaw), math.sin(byaw)
    return (bx + c * ax - s * ay, by + s * ax + c * ay,
            math.atan2(math.sin(ayaw + byaw), math.cos(ayaw + byaw)))


def associate_and_correct(observed_global: Sequence[Point2D], landmarks: Sequence[Point2D],
                          gate: float = 1.0, min_pairs: int = 4, max_step_xy: float = 0.5,
                          max_step_yaw: float = 0.10, iterations: int = 1,
                          observed_sides: Optional[Sequence[str]] = None,
                          landmark_sides: Optional[Sequence[str]] = None) -> Optional[Correction]:
    """Associa observacoes (ja no frame global estimado) a landmarks por vizinho mais proximo dentro de `gate`
    e devolve a correcao rigida (dx, dy, dyaw) a aplicar a pose, limitada por passo, ou None.

    `iterations` > 1 re-associa apos cada alinhamento (ICP curto): permite gate largo sem travar em pares errados.
    Com `observed_sides`/`landmark_sides` ('left'|'right') a associacao so cruza cones do mesmo lado.
    """
    if len(observed_global) < min_pairs or len(landmarks) < min_pairs:
        return None
    obs0 = np.asarray(observed_global, dtype=float)[:, :2]
    lm = np.asarray(landmarks, dtype=float)[:, :2]
    side_aware = observed_sides is not None and landmark_sides is not None
    if side_aware:
        o_side = np.asarray(observed_sides)
        l_side = np.asarray(landmark_sides)

    total = (0.0, 0.0, 0.0)
    n_pairs, rms = 0, 0.0
    for _ in range(max(1, iterations)):
        obs = _transform(obs0, *total)
        src, dst = [], []
        for i, (ox, oy) in enumerate(obs):
            d = np.hypot(lm[:, 0] - ox, lm[:, 1] - oy)
            if side_aware:
                d = np.where(l_side == o_side[i], d, np.inf)
            j = int(np.argmin(d))
            if d[j] < gate:
                src.append((ox, oy))
                dst.append(tuple(lm[j]))
        if len(src) < min_pairs:
            return None
        src_a, dst_a = np.array(src), np.array(dst)
        step = umeyama_2d(src_a, dst_a)
        total = _compose(total, step)
        resid = _transform(src_a, *step) - dst_a
        rms = float(np.sqrt(np.mean(np.sum(resid ** 2, axis=1))))
        n_pairs = len(src)
        if math.hypot(step[0], step[1]) < 1e-3 and abs(step[2]) < 1e-4:
            break

    dx, dy, dyaw = total
    n = math.hypot(dx, dy)
    if n > max_step_xy:
        dx, dy = dx * max_step_xy / n, dy * max_step_xy / n
    dyaw = max(-max_step_yaw, min(max_step_yaw, dyaw))
    return Correction(dx, dy, dyaw, n_pairs, rms)


def apply_correction_to_pose(pose: Tuple[float, float, float], corr: Correction) -> Tuple[float, float, float]:
    """Pose corrigida = C * pose (C e a transformacao rigida no frame map que leva observacoes aos landmarks)."""
    return _compose(pose, (corr.dx, corr.dy, corr.dyaw))


def landmark_pose_measurement(pose: Tuple[float, float, float], corr: Correction, mean_range: float,
                              min_sigma_xy: float = 0.15, min_sigma_yaw: float = math.radians(1.0)
                              ) -> Tuple[float, float, float, float, float]:
    """Medida de pose (x, y, yaw, var_xy, var_yaw) para o EKF a partir da correcao por landmarks.

    Incerteza do alinhamento ~ residuo RMS / sqrt(n_pares); o yaw herda a mesma incerteza dividida pela
    distancia media aos cones (braco de alavanca). Pisos evitam que a medida domine o filtro com n pequeno.
    """
    x, y, yaw = apply_correction_to_pose(pose, corr)
    n = max(1, corr.n_pairs)
    sigma_xy = max(min_sigma_xy, corr.rms / math.sqrt(n))
    sigma_yaw = max(min_sigma_yaw, sigma_xy / max(1.0, mean_range))
    return x, y, yaw, sigma_xy ** 2, sigma_yaw ** 2
