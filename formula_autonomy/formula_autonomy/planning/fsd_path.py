"""Planejador de caminho entre cones da FaSTTUBe (ft-fsd-path-planning, MIT) como alternativa ao Delaunay.

A biblioteca recebe os cones do mapa global (com ou sem cor) e a pose do carro e devolve uma b-spline
amostrada (s, x, y, kappa) no frame odom. Ela liga os cones em fileiras esquerda/direita sem triangulacao,
o que aguenta um lado da pista invisivel (interno de curva) e areas de largada com cones laranja.
Sem cor ela erra entradas de curva quando so ~6 m de pista estao visiveis (autocross_a, 2026-10-21:
3/56 pontos com o caminho a < 0.9 m de um cone; com cor, 0/56) — use com cor sempre que houver.

O calculo roda numa thread (as primeiras chamadas compilam funcoes Numba; depois ~3 ms) e o laco de
controle so consome o ultimo caminho pronto, transformado para a pose atual. Sem caminho recente,
o piloto cai no seletor por Delaunay.
"""
import math
from concurrent.futures import ThreadPoolExecutor
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from ..geometry import global_to_local

try:
    from fsd_path_planning import ConeTypes, MissionTypes, PathPlanner
    FSD_AVAILABLE = True
    # azul = borda esquerda, amarelo = direita (regra FS); laranja grande = linha de largada/chegada
    _COLOR_TO_TYPE = {None: ConeTypes.UNKNOWN, 'blue': ConeTypes.LEFT, 'yellow': ConeTypes.RIGHT,
                      'orange': ConeTypes.START_FINISH_LINE}
except ImportError:  # dependencia opcional: pip install fsd-path-planning (ver README)
    FSD_AVAILABLE = False
    _COLOR_TO_TYPE = {}

Point2D = Tuple[float, float]
Pose2D = Tuple[float, float, float]


def path_target_local(path: np.ndarray, pose: Pose2D, lookahead: float) -> Optional[Point2D]:
    """Ponto do caminho (colunas s, x, y, kappa; frame odom) a `lookahead` m adiante do ponto mais proximo
    do carro, no frame do carro. None se o caminho acabar antes ou ficar atras do carro."""
    if path is None or len(path) < 2:
        return None
    x, y, yaw = pose
    d = np.hypot(path[:, 1] - x, path[:, 2] - y)
    i0 = int(np.argmin(d))
    s_goal = path[i0, 0] + lookahead
    if s_goal > path[-1, 0]:
        return None
    gx = float(np.interp(s_goal, path[:, 0], path[:, 1]))
    gy = float(np.interp(s_goal, path[:, 0], path[:, 2]))
    tx, ty = global_to_local(x, y, yaw, gx, gy)
    if tx <= 0.3:
        return None
    return tx, ty


def path_upcoming_curvature(path: np.ndarray, pose: Pose2D, start_dist: float = 1.0, end_dist: float = 6.5,
                            kappa_cap: float = 0.65) -> Tuple[float, float]:
    """|kappa| maximo e distancia ate ele no trecho [start_dist, end_dist] a frente do carro (mesma interface
    de estimate_upcoming_curvature)."""
    if path is None or len(path) < 2:
        return 0.0, end_dist
    x, y, _ = pose
    i0 = int(np.argmin(np.hypot(path[:, 1] - x, path[:, 2] - y)))
    rel = path[:, 0] - path[i0, 0]
    win = (rel >= start_dist) & (rel <= end_dist)
    if not np.any(win):
        return 0.0, end_dist
    k = np.abs(path[win, 3])
    j = int(np.argmax(k))
    return float(min(kappa_cap, k[j])), float(rel[win][j])


class FsdPathPlanner:
    """Roda o PathPlanner da FaSTTUBe em segundo plano sobre o mapa global de cones (sem cor)."""

    def __init__(self, mission: str = 'autocross', cone_radius: float = 20.0, stale_s: float = 0.5):
        self.available = FSD_AVAILABLE
        self.cone_radius = cone_radius
        self.stale_s = stale_s
        self.path: Optional[np.ndarray] = None
        self.path_stamp = -math.inf
        self.failures = 0
        self.last_error = ''
        self._future = None
        self._pool = ThreadPoolExecutor(max_workers=1) if self.available else None
        if self.available:
            mission_type = getattr(MissionTypes, mission, MissionTypes.autocross)
            self._planner = PathPlanner(mission_type)

    def request(self, cones: Sequence[Tuple[float, float, str]], pose: Pose2D, now: float,
                color_of: Optional[Callable[[float, float], Optional[str]]] = None) -> None:
        """Recolhe o resultado anterior (se pronto) e dispara um novo calculo se a thread estiver livre.
        `color_of(x, y)` -> 'blue' | 'yellow' | 'orange' | None rotula os cones; sem ele, todos vao como UNKNOWN."""
        if not self.available:
            return
        if self._future is not None:
            if not self._future.done():
                return
            self._collect()
        x, y, yaw = pose
        near = [(cx, cy) for cx, cy, _ in cones if math.hypot(cx - x, cy - y) < self.cone_radius]
        if len(near) < 4:
            return
        colors = [color_of(cx, cy) if color_of is not None else None for cx, cy in near]
        self._future = self._pool.submit(self._compute, np.array(near, dtype=float), colors, (x, y, yaw), now)

    def _compute(self, near: np.ndarray, colors: List[Optional[str]], pose: Pose2D, stamp: float):
        global_cones = [np.zeros((0, 2)) for _ in ConeTypes]
        for color, cone_type in _COLOR_TO_TYPE.items():
            mask = np.array([c == color for c in colors], dtype=bool)
            if mask.any():
                global_cones[cone_type] = near[mask]
        path = self._planner.calculate_path_in_global_frame(global_cones, np.array(pose[:2]), pose[2])
        return path, stamp

    def _collect(self) -> None:
        try:
            path, stamp = self._future.result()
            if path is not None and len(path) >= 2:
                self.path, self.path_stamp = np.asarray(path, dtype=float), stamp
        except Exception as e:  # a biblioteca levanta em geometrias degeneradas (ex.: circle_fit colinear)
            self.failures += 1
            self.last_error = f'{type(e).__name__}: {e}'
        self._future = None

    def fresh_path(self, now: float) -> Optional[np.ndarray]:
        return self.path if now - self.path_stamp <= self.stale_s else None

    def target(self, pose: Pose2D, lookahead: float, now: float) -> Optional[Point2D]:
        return path_target_local(self.fresh_path(now), pose, lookahead)

    def upcoming_curvature(self, pose: Pose2D, now: float, start_dist: float, end_dist: float,
                           kappa_cap: float) -> Optional[Tuple[float, float]]:
        path = self.fresh_path(now)
        if path is None:
            return None
        return path_upcoming_curvature(path, pose, start_dist, end_dist, kappa_cap)

    def warm_up(self) -> None:
        """Compila as funcoes Numba fora do laco de controle (uma pista reta curta de cones)."""
        if not self.available:
            return
        cones = [(float(i), side * 1.6, '') for i in range(0, 16, 3) for side in (-1.0, 1.0)]
        cones += [(float(i) + 1.5, side * 1.6 + 0.05 * i, '') for i in range(0, 16, 3) for side in (-1.0, 1.0)]
        self.request(cones, (0.0, 0.0, 0.0), -math.inf)
