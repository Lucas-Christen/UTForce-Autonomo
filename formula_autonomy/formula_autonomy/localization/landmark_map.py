"""Mapa de landmarks (cones) com associacao por vizinho mais proximo e contagem de observacoes."""
import math
from typing import List, Optional, Tuple

Point2D = Tuple[float, float]


class Landmark:
    __slots__ = ('x', 'y', 'side', 'n_obs', 'last_seen')

    def __init__(self, x, y, side, t):
        self.x, self.y, self.side, self.n_obs, self.last_seen = float(x), float(y), side, 1, float(t)


class LandmarkMap:
    def __init__(self, gate: float = 1.0, alpha: float = 0.2, min_obs_for_use: int = 3):
        self.gate = gate
        self.alpha = alpha
        self.min_obs_for_use = min_obs_for_use
        self.landmarks: List[Landmark] = []
        self.frozen = False          # apos a volta 1 o mapa deixa de crescer (so refina)

    def __len__(self):
        return len(self.landmarks)

    def nearest(self, x: float, y: float) -> Tuple[Optional[Landmark], float]:
        best, best_d = None, float('inf')
        for lm in self.landmarks:
            d = math.hypot(lm.x - x, lm.y - y)
            if d < best_d:
                best, best_d = lm, d
        return best, best_d

    def observe(self, gx: float, gy: float, side: str, t: float) -> Optional[Landmark]:
        """Associa (gate) e refina, ou cria landmark novo (se o mapa nao estiver congelado)."""
        lm, d = self.nearest(gx, gy)
        if lm is not None and d < self.gate:
            lm.x = (1.0 - self.alpha) * lm.x + self.alpha * gx
            lm.y = (1.0 - self.alpha) * lm.y + self.alpha * gy
            lm.n_obs += 1
            lm.last_seen = t
            return lm
        if self.frozen:
            return None
        lm = Landmark(gx, gy, side, t)
        self.landmarks.append(lm)
        return lm

    def reliable(self) -> List[Landmark]:
        return [lm for lm in self.landmarks if lm.n_obs >= self.min_obs_for_use]

    def as_tuples(self) -> List[Tuple[float, float, str]]:
        return [(lm.x, lm.y, lm.side) for lm in self.landmarks]
