"""Mapa de landmarks (cones) com associacao por vizinho mais proximo e contagem de observacoes."""
import math
from typing import List, Optional, Tuple

Point2D = Tuple[float, float]


class Landmark:
    __slots__ = ('x', 'y', 'side', 'n_obs', 'last_seen')

    def __init__(self, x, y, side, t):
        self.x, self.y, self.side, self.n_obs, self.last_seen = float(x), float(y), side, 1, float(t)


class LandmarkMap:
    def __init__(self, gate: float = 1.0, alpha: float = 0.2, min_obs_for_use: int = 3, alpha_frozen: float = 0.0):
        self.gate = gate
        self.alpha = alpha
        self.alpha_frozen = alpha_frozen   # P9: com o mapa congelado os cones NAO derivam com o erro de pose das voltas 2+
        self.min_obs_for_use = min_obs_for_use
        self.landmarks: List[Landmark] = []
        self.frozen = False          # apos a volta 1 o mapa deixa de crescer (e so refina se alpha_frozen > 0)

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
            a = self.alpha_frozen if self.frozen else self.alpha
            lm.x = (1.0 - a) * lm.x + a * gx
            lm.y = (1.0 - a) * lm.y + a * gy
            lm.n_obs += 1
            lm.last_seen = t
            return lm
        if self.frozen:
            return None
        lm = Landmark(gx, gy, side, t)
        self.landmarks.append(lm)
        return lm

    def freeze(self, merge_radius: float = 1.2) -> int:
        """Congela o mapa e funde landmarks do mesmo lado a menos de `merge_radius` (duplicatas criadas pelo ruido
        de pose da volta 1), ponderando pela contagem de observacoes. Devolve quantos foram fundidos."""
        self.frozen = True
        merged = 0
        pool = sorted(self.landmarks, key=lambda lm: -lm.n_obs)
        kept: List[Landmark] = []
        for lm in pool:
            target = None
            for k in kept:
                if k.side == lm.side and math.hypot(k.x - lm.x, k.y - lm.y) < merge_radius:
                    target = k
                    break
            if target is None:
                kept.append(lm)
                continue
            w = target.n_obs + lm.n_obs
            target.x = (target.x * target.n_obs + lm.x * lm.n_obs) / w
            target.y = (target.y * target.n_obs + lm.y * lm.n_obs) / w
            target.n_obs = w
            target.last_seen = max(target.last_seen, lm.last_seen)
            merged += 1
        self.landmarks = kept
        return merged

    def reliable(self) -> List[Landmark]:
        return [lm for lm in self.landmarks if lm.n_obs >= self.min_obs_for_use]

    def as_tuples(self) -> List[Tuple[float, float, str]]:
        return [(lm.x, lm.y, lm.side) for lm in self.landmarks]

    def reliable_arrays(self) -> Tuple[List[Tuple[float, float]], List[str]]:
        rel = self.reliable()
        return [(lm.x, lm.y) for lm in rel], [lm.side for lm in rel]
