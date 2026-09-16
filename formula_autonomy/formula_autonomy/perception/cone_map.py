"""Mapa global de cones (sem duplicatas) e memoria espacial de curto prazo (ponto cego do bico)."""
import math
from typing import Dict, List, Tuple

from ..geometry import global_to_local, local_to_global

Point2D = Tuple[float, float]
MappedCone = Tuple[float, float, str]


class GlobalConeMap:
    """Lista de cones em odom. Cones a < merge_radius sao fundidos por media exponencial."""

    def __init__(self, merge_radius: float = 1.0, alpha_new: float = 0.2):
        self.merge_radius = merge_radius
        self.alpha_new = alpha_new
        self.cones: List[MappedCone] = []

    def add(self, gx: float, gy: float, side: str) -> None:
        gx, gy = float(gx), float(gy)
        for i, (mgx, mgy, mside) in enumerate(self.cones):
            if math.hypot(mgx - gx, mgy - gy) < self.merge_radius:
                new_x = float((1.0 - self.alpha_new) * mgx + self.alpha_new * gx)
                new_y = float((1.0 - self.alpha_new) * mgy + self.alpha_new * gy)
                self.cones[i] = (new_x, new_y, mside)
                return
        self.cones.append((gx, gy, side))

    def __len__(self) -> int:
        return len(self.cones)


class SpatialMemory:
    """Camada 3: mantem cones recem-vistos que cairam no ponto cego inferior do LiDAR.

    Chave: celula de 1/3 m em odom. Valor: (gx, gy, t_visto, lado).
    """

    def __init__(self, cell_div: float = 3.0, remember_x_min: float = 0.8, remember_x_max: float = 7.5,
                 ttl: float = 4.5, passed_x: float = -0.30,
                 blind_x_min: float = 0.15, blind_x_max: float = 1.35, blind_y_abs_max: float = 0.85,
                 dedup_radius: float = 0.35):
        self.cell_div = cell_div
        self.remember_x_min = remember_x_min
        self.remember_x_max = remember_x_max
        self.ttl = ttl
        self.passed_x = passed_x
        self.blind_x_min = blind_x_min
        self.blind_x_max = blind_x_max
        self.blind_y_abs_max = blind_y_abs_max
        self.dedup_radius = dedup_radius
        self.cones: Dict[Tuple[float, float], Tuple[float, float, float, str]] = {}

    def remember_local(self, x: float, y: float, yaw: float, lx: float, ly: float, now_sec: float, side: str):
        """Registra um cone visto em coordenadas locais (aplica o filtro de alcance de memorizacao)."""
        if not (self.remember_x_min < lx < self.remember_x_max):
            return
        gx, gy = local_to_global(x, y, yaw, lx, ly)
        key = (round(gx * self.cell_div) / self.cell_div, round(gy * self.cell_div) / self.cell_div)
        self.cones[key] = (gx, gy, now_sec, side)

    def update(self, x: float, y: float, yaw: float, now_sec: float,
               frontal_hazards: List[Point2D]) -> List[Point2D]:
        """Expira cones velhos/ultrapassados e devolve frontal_hazards mesclado com os do ponto cego."""
        expired = []
        blind = []
        for key, (gx, gy, t_seen, _side) in self.cones.items():
            if now_sec - t_seen > self.ttl:
                expired.append(key)
                continue
            lx, ly = global_to_local(x, y, yaw, gx, gy)
            if lx < self.passed_x:
                expired.append(key)
                continue
            if self.blind_x_min < lx < self.blind_x_max and abs(ly) < self.blind_y_abs_max:
                blind.append((lx, ly))
        for k in expired:
            self.cones.pop(k, None)

        merged = list(frontal_hazards)
        for bx, by in blind:
            already = any(math.hypot(bx - hx, by - hy) < self.dedup_radius for hx, hy in merged)
            if not already:
                merged.append((bx, by))
        merged.sort(key=lambda q: q[0])
        return merged

    def values(self):
        return self.cones.values()
