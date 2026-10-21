"""Cor 'verdadeira' dos cones lida do mundo SDF do Gazebo (oraculo SO para simulacao).

Serve para validar planejamento e controle isolados da percepcao de cor: cada cone do mapa global recebe a cor
do cone do mundo mais proximo. No carro real a cor vem da camera (perception/cone_color.py); este modulo nao
deve ser usado fora do simulador.
"""
import math
import os
import re
from typing import Dict, List, Optional, Tuple

_MODEL_RE = re.compile(r"<model name=['\"]cone_([a-z_]+?)_\d+['\"]>.*?<pose>([-\d.eE+ ]+)</pose>", re.S)
# nomes dos mundos gerados (cone_blue_N ...) e do track.sdf antigo (cone_bot_l_N, cone_top_r_N)
_NAME_TO_COLOR = {'blue': 'blue', 'yellow': 'yellow', 'orange': 'orange'}


def _color_from_name(name: str) -> Optional[str]:
    if name in _NAME_TO_COLOR:
        return _NAME_TO_COLOR[name]
    if name.endswith('_l') or name == 'l':
        return 'blue'
    if name.endswith('_r') or name == 'r':
        return 'yellow'
    return None


def parse_world_cones(sdf_text: str) -> List[Tuple[float, float, str]]:
    cones = []
    for m in _MODEL_RE.finditer(sdf_text):
        color = _color_from_name(m.group(1))
        if color is None:
            continue
        x, y = (float(v) for v in m.group(2).split()[:2])
        cones.append((x, y, color))
    return cones


def resolve_world_path(world: str) -> str:
    """Aceita caminho de um .sdf ou o nome de um mundo do pacote formula_gazebo (ex.: autocross_a)."""
    if world.endswith('.sdf') or os.path.sep in world:
        return os.path.expanduser(world)
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('formula_gazebo'), 'worlds', f'{world}.sdf')


class WorldConeColors:
    """Busca a cor do cone do mundo mais proximo de (x, y) em grade de 1 m."""

    def __init__(self, cones: List[Tuple[float, float, str]], match_radius: float = 0.8):
        self.match_radius = match_radius
        self.cones = cones
        self._grid: Dict[Tuple[int, int], List[Tuple[float, float, str]]] = {}
        for c in cones:
            self._grid.setdefault((math.floor(c[0]), math.floor(c[1])), []).append(c)

    @classmethod
    def from_world(cls, world: str, match_radius: float = 0.8) -> 'WorldConeColors':
        with open(resolve_world_path(world), encoding='utf-8') as f:
            return cls(parse_world_cones(f.read()), match_radius)

    def color_at(self, x: float, y: float) -> Optional[str]:
        best, best_d = None, self.match_radius
        gx, gy = math.floor(x), math.floor(y)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for cx, cy, color in self._grid.get((gx + dx, gy + dy), ()):
                    d = math.hypot(cx - x, cy - y)
                    if d < best_d:
                        best, best_d = color, d
        return best
