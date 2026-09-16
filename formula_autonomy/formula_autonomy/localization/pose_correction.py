"""Correcao de pose por alinhamento rigido 2D (Umeyama/Kabsch sem escala) entre cones observados e landmarks."""
import math
from typing import Optional, Sequence, Tuple

import numpy as np

Point2D = Tuple[float, float]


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


def associate_and_correct(observed_global: Sequence[Point2D], landmarks: Sequence[Point2D],
                          gate: float = 1.0, min_pairs: int = 4, max_step_xy: float = 0.5,
                          max_step_yaw: float = 0.10) -> Optional[Tuple[float, float, float, int]]:
    """Associa observacoes (ja no frame global estimado) a landmarks por vizinho mais proximo dentro de `gate`
    e devolve a correcao (dx, dy, dyaw, n_pares) a aplicar a pose, limitada por passo, ou None."""
    if len(observed_global) < min_pairs or len(landmarks) < min_pairs:
        return None
    lm = np.asarray(landmarks, dtype=float)[:, :2]
    src, dst = [], []
    for ox, oy in observed_global:
        d = np.hypot(lm[:, 0] - ox, lm[:, 1] - oy)
        j = int(np.argmin(d))
        if d[j] < gate:
            src.append((ox, oy))
            dst.append(tuple(lm[j]))
    if len(src) < min_pairs:
        return None
    dx, dy, dyaw = umeyama_2d(np.array(src), np.array(dst))
    n = math.hypot(dx, dy)
    if n > max_step_xy:
        dx, dy = dx * max_step_xy / n, dy * max_step_xy / n
    dyaw = max(-max_step_yaw, min(max_step_yaw, dyaw))
    return dx, dy, dyaw, len(src)
