"""Gerador de pistas Formula Student Driverless (SDF + metadados YAML).

Linha central: pontos de controle -> spline Catmull-Rom fechada -> reamostragem a passo fixo.
Cones: azuis a esquerda (+normal), amarelos a direita, espacamento adaptado a curvatura
(regra FS: <= 5 m; largura >= 3 m), par laranja no portao de largada.

Uso (entry point `gen_track`):
    ros2 run formula_gazebo gen_track --layout autocross_a --out-dir formula_gazebo/worlds
    ros2 run formula_gazebo gen_track --layout oval --half-width 1.8 --list
"""
import argparse
import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]

# ----------------------------------------------------------------------------- layouts
LAYOUTS: Dict[str, dict] = {
    # Oval historica: retas de 22.5 m em y=0 e y=24, semicirculos R=12. Largada em (0,0) sentido +X.
    'oval': dict(
        control_points=[(-11.25, 0), (0, 0), (11.25, 0), (19.7, 3.5), (23.25, 12), (19.7, 20.5),
                        (11.25, 24), (0, 24), (-11.25, 24), (-19.7, 20.5), (-23.25, 12), (-19.7, 3.5)],
        half_width=1.8, straight_spacing=2.5, corner_spacing=2.5, min_radius=8.0, start_pose=(0.0, 0.0, 0.0),
        description='Oval de referencia (2 retas + 2 semicirculos R~12 m)'),
    # Autocross: hairpin R~4.5 m, chicane, slalom e retas curtas. Sentido anti-horario.
    'autocross_a': dict(
        control_points=[(0, 0), (12, 0), (22, 1.5), (28, 6), (29, 12), (25, 16.5),           # reta + curva larga
                        (18, 17), (12, 20), (10, 26), (14, 31), (20, 32), (25, 36), (23, 42),  # chicane
                        (16, 45), (8, 43), (4, 38), (0, 40), (-4, 44), (-10, 43), (-14, 38),   # slalom
                        (-16, 30), (-12, 24), (-16, 18), (-20, 12), (-16, 5), (-8, 1)],       # hairpin + retorno
        half_width=1.6, straight_spacing=4.0, corner_spacing=2.5, min_radius=4.5, start_pose=(0.0, 0.0, 0.0),
        description='Autocross: curva larga, chicane, slalom e hairpin R~4.5 m'),
    # Skidpad FS: dois circulos de raio 9.125 m (linha central) formando um 8; largada na reta central.
    'skidpad': dict(
        control_points=None, half_width=1.5, straight_spacing=3.0, corner_spacing=3.0, min_radius=9.125,
        description='Skidpad: 8 com circulos de R=9.125 m'),
    # Aceleracao: reta de 75 m + area de frenagem.
    'acceleration': dict(
        control_points=None, half_width=1.5, straight_spacing=5.0, corner_spacing=5.0, min_radius=0.0,
        description='Acceleration: reta de 75 m com 100 m de frenagem'),
}

CONE_H, CONE_R = 0.30, 0.12
COLORS = {'blue': '0.05 0.35 0.95 1', 'yellow': '0.95 0.85 0.05 1', 'orange': '1.0 0.4 0.0 1'}


@dataclass
class Track:
    name: str
    centerline: np.ndarray                  # (n, 2) fechada ou aberta
    closed: bool
    half_width: float
    left: List[Point] = field(default_factory=list)
    right: List[Point] = field(default_factory=list)
    orange: List[Point] = field(default_factory=list)
    start_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    description: str = ''
    min_radius: float = 0.0

    @property
    def length(self) -> float:
        d = np.diff(self.centerline, axis=0)
        total = float(np.sum(np.hypot(d[:, 0], d[:, 1])))
        if self.closed:
            total += float(np.hypot(*(self.centerline[0] - self.centerline[-1])))
        return total


# ----------------------------------------------------------------------------- geometria
def catmull_rom_closed(points: Sequence[Point], samples_per_segment: int = 40) -> np.ndarray:
    """Spline Catmull-Rom centripeta fechada passando pelos pontos de controle."""
    p = np.asarray(points, dtype=float)
    n = len(p)
    out = []
    for i in range(n):
        p0, p1, p2, p3 = p[(i - 1) % n], p[i], p[(i + 1) % n], p[(i + 2) % n]
        for s in np.linspace(0.0, 1.0, samples_per_segment, endpoint=False):
            s2, s3 = s * s, s * s * s
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * s + (2 * p0 - 5 * p1 + 4 * p2 - p3) * s2
                              + (-p0 + 3 * p1 - 3 * p2 + p3) * s3))
    return np.array(out)


def resample(path: np.ndarray, spacing: float, closed: bool) -> np.ndarray:
    pts = np.vstack([path, path[0]]) if closed else path
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.insert(np.cumsum(seg), 0, 0.0)
    total = cum[-1]
    n = max(4, int(round(total / spacing)))
    s = np.linspace(0.0, total, n, endpoint=not closed)
    return np.column_stack([np.interp(s, cum, pts[:, 0]), np.interp(s, cum, pts[:, 1])])


def tangents_normals(c: np.ndarray, closed: bool):
    if closed:
        t = np.roll(c, -1, axis=0) - np.roll(c, 1, axis=0)
    else:
        t = np.gradient(c, axis=0)
    t /= np.maximum(np.hypot(t[:, 0], t[:, 1])[:, None], 1e-9)
    n = np.column_stack([-t[:, 1], t[:, 0]])          # esquerda da direcao de percurso
    return t, n


def curvature(c: np.ndarray, closed: bool) -> np.ndarray:
    prev = np.roll(c, 1, axis=0) if closed else np.vstack([c[0], c[:-1]])
    nxt = np.roll(c, -1, axis=0) if closed else np.vstack([c[1:], c[-1]])
    v1, v2 = c - prev, nxt - c
    d1, d2 = np.hypot(*v1.T), np.hypot(*v2.T)
    chord = np.hypot(*(nxt - prev).T)
    cross = np.abs(v1[:, 0] * v2[:, 1] - v1[:, 1] * v2[:, 0])
    with np.errstate(divide='ignore', invalid='ignore'):
        k = np.where((d1 > 1e-6) & (d2 > 1e-6) & (chord > 1e-6), 2.0 * cross / (d1 * d2 * chord), 0.0)
    return k


def enforce_min_radius(c: np.ndarray, r_min: float, closed: bool, step: float = 0.5, max_iters: int = 400) -> np.ndarray:
    """Suaviza localmente (Laplaciano) os trechos com raio < r_min ate a pista ser dirigivel; reamostra a cada passo."""
    if r_min <= 0.0:
        return c
    k_max = 1.0 / r_min
    for _ in range(max_iters):
        k = curvature(c, closed)
        bad = k > k_max * 1.02
        if not bad.any():
            break
        # alarga a mascara para os vizinhos para suavizar o entorno
        bad = bad | np.roll(bad, 1) | np.roll(bad, -1)
        prev, nxt = np.roll(c, 1, axis=0), np.roll(c, -1, axis=0)
        if not closed:
            bad[0] = bad[-1] = False
        c = c.copy()
        c[bad] = 0.5 * c[bad] + 0.25 * (prev[bad] + nxt[bad])
        c = resample(c, step, closed)
    return c


def place_cones(c: np.ndarray, closed: bool, half_width: float, straight_spacing: float,
                corner_spacing: float, curvature_threshold: float = 0.05):
    """Cones a cada `spacing` ao longo do arco; espacamento menor onde |kappa| > limiar (regra FS: <= 5 m)."""
    _t, n = tangents_normals(c, closed)
    k = curvature(c, closed)
    pts = np.vstack([c, c[0]]) if closed else c
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.insert(np.cumsum(seg), 0, 0.0)
    left, right = [], []
    s_next = 0.0
    i = 0
    while i < len(c):
        if cum[i] >= s_next - 1e-9:
            left.append(tuple((c[i] + half_width * n[i]).round(3)))
            right.append(tuple((c[i] - half_width * n[i]).round(3)))
            spacing = corner_spacing if k[i] > curvature_threshold else straight_spacing
            s_next = cum[i] + min(spacing, 5.0)
        i += 1
    # em circuito fechado, o ultimo par pode ficar colado ao primeiro
    if closed and len(left) > 2 and math.dist(left[-1], left[0]) < 0.5 * min(straight_spacing, corner_spacing):
        left.pop(); right.pop()
    return left, right


def build_skidpad(half_width: float, spacing: float) -> Track:
    r = 9.125
    ang = np.linspace(0, 2 * math.pi, 120, endpoint=False)
    right_circle = np.column_stack([r * np.cos(ang), r * np.sin(ang) - r])      # centro (0, -r)
    left_circle = np.column_stack([r * np.cos(ang), r * np.sin(ang) + r])       # centro (0, +r)
    entry = np.column_stack([np.zeros(10), np.linspace(-25, -r - 0.5, 10)])
    exit_ = np.column_stack([np.zeros(10), np.linspace(r + 0.5, 25, 10)])
    # Percurso de referencia para o piloto: entrada, circulo direito (horario), circulo esquerdo, saida.
    center = np.vstack([entry, right_circle[::-1] + [0, 0], left_circle, exit_])
    c = resample(center, 0.5, closed=False)
    _t, n = tangents_normals(c, False)
    left, right = [], []
    for circ, sign in ((right_circle, -1), (left_circle, 1)):
        cc = np.array([0.0, sign * r])
        for a in np.linspace(0, 2 * math.pi, int(2 * math.pi * r / spacing), endpoint=False):
            inner = cc + (r - half_width) * np.array([math.cos(a), math.sin(a)])
            outer = cc + (r + half_width) * np.array([math.cos(a), math.sin(a)])
            # no skidpad os cones internos/externos alternam de cor conforme o sentido; usamos azul dentro/amarelo fora
            # do circulo esquerdo (anti-horario) e o inverso no direito (horario)
            if sign > 0:
                left.append(tuple(inner.round(3))); right.append(tuple(outer.round(3)))
            else:
                right.append(tuple(inner.round(3))); left.append(tuple(outer.round(3)))
    for y in np.arange(-25, -r - 1, spacing):
        left.append((-half_width, round(float(y), 3))); right.append((half_width, round(float(y), 3)))
    for y in np.arange(r + 1, 25, spacing):
        left.append((-half_width, round(float(y), 3))); right.append((half_width, round(float(y), 3)))
    orange = [(-half_width, 0.0), (half_width, 0.0)]
    return Track('skidpad', c, False, half_width, left, right, orange, (0.0, -22.0, math.pi / 2),
                 LAYOUTS['skidpad']['description'], 9.125)


def build_acceleration(half_width: float, spacing: float) -> Track:
    c = np.column_stack([np.linspace(-5.0, 175.0, 361), np.zeros(361)])
    left = [(round(float(x), 3), half_width) for x in np.arange(0.0, 75.0 + 1e-6, spacing)]
    right = [(x, -half_width) for x, _ in left]
    # area de frenagem: cones a cada 10 m, mais largos
    for x in np.arange(80.0, 175.0, 10.0):
        left.append((round(float(x), 3), half_width + 1.0)); right.append((round(float(x), 3), -half_width - 1.0))
    orange = [(0.0, half_width), (0.0, -half_width), (75.0, half_width), (75.0, -half_width)]
    return Track('acceleration', c, False, half_width, left, right, orange, (-3.0, 0.0, 0.0),
                 LAYOUTS['acceleration']['description'], 0.0)


def build_track(layout: str, half_width: float = None, straight_spacing: float = None,
                corner_spacing: float = None, resample_step: float = 0.5) -> Track:
    if layout not in LAYOUTS:
        raise ValueError(f"layout desconhecido: {layout}. Opcoes: {', '.join(LAYOUTS)}")
    cfg = LAYOUTS[layout]
    hw = half_width or cfg['half_width']
    ss = straight_spacing or cfg['straight_spacing']
    cs = corner_spacing or cfg['corner_spacing']
    if layout == 'skidpad':
        return build_skidpad(hw, cs)
    if layout == 'acceleration':
        return build_acceleration(hw, ss)
    spline = catmull_rom_closed(cfg['control_points'])
    c = resample(spline, resample_step, closed=True)
    c = enforce_min_radius(c, cfg.get('min_radius', 0.0), closed=True, step=resample_step)
    # rotaciona a linha para comecar no ponto mais proximo da largada pedida e mede o yaw local
    sx, sy, _ = cfg.get('start_pose', (float(c[0, 0]), float(c[0, 1]), 0.0))
    i0 = int(np.argmin(np.hypot(c[:, 0] - sx, c[:, 1] - sy)))
    c = np.roll(c, -i0, axis=0)
    t, n = tangents_normals(c, True)
    start = (float(c[0, 0]), float(c[0, 1]), float(math.atan2(t[0, 1], t[0, 0])))
    left, right = place_cones(c, True, hw, ss, cs)
    # portao laranja ~0.5 m a frente da largada
    i_gate = 1
    orange = [tuple((c[i_gate] + hw * n[i_gate]).round(3)), tuple((c[i_gate] - hw * n[i_gate]).round(3))]
    k = curvature(c, True)
    r_min = float(1.0 / k.max()) if k.max() > 1e-6 else 0.0
    return Track(layout, c, True, hw, left, right, orange, start, cfg['description'], r_min)


# ----------------------------------------------------------------------------- SDF
def cone_sdf(name: str, x: float, y: float, color: str, static: bool = True) -> str:
    return f"""
    <model name='{name}'>
      <static>{'true' if static else 'false'}</static>
      <pose>{x:.3f} {y:.3f} {CONE_H / 2:.2f} 0 0 0</pose>
      <link name='link'>
        <inertial><mass>0.45</mass><inertia><ixx>0.004</ixx><iyy>0.004</iyy><izz>0.003</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name='collision'>
          <geometry><cylinder><radius>{CONE_R}</radius><length>{CONE_H}</length></cylinder></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name='visual'>
          <geometry><cone><radius>{CONE_R}</radius><length>{CONE_H}</length></cone></geometry>
          <material><ambient>{COLORS[color]}</ambient><diffuse>{COLORS[color]}</diffuse><specular>0.3 0.3 0.3 1</specular></material>
        </visual>
      </link>
    </model>"""


WORLD_HEADER = """<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="formula_track">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 50 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.4 0.4 0.4 1</specular>
      <direction>-0.5 0.3 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <material><ambient>0.22 0.22 0.24 1</ambient><diffuse>0.25 0.25 0.27 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>
        </visual>
      </link>
    </model>
"""


def track_to_sdf(track: Track, dynamic_cones: bool = False) -> str:
    parts = [WORLD_HEADER, f"\n    <!-- Pista '{track.name}': {track.description} | {len(track.left)} azuis, "
                           f"{len(track.right)} amarelos, {len(track.orange)} laranjas | {track.length:.1f} m -->"]
    for i, (x, y) in enumerate(track.left):
        parts.append(cone_sdf(f'cone_blue_{i}', x, y, 'blue', not dynamic_cones))
    for i, (x, y) in enumerate(track.right):
        parts.append(cone_sdf(f'cone_yellow_{i}', x, y, 'yellow', not dynamic_cones))
    for i, (x, y) in enumerate(track.orange):
        parts.append(cone_sdf(f'cone_orange_{i}', x, y, 'orange', not dynamic_cones))
    parts.append("\n  </world>\n</sdf>\n")
    return ''.join(parts)


def track_metadata(track: Track) -> str:
    x, y, yaw = track.start_pose
    lines = [
        f"name: {track.name}",
        f"description: \"{track.description}\"",
        f"closed: {'true' if track.closed else 'false'}",
        f"length_m: {track.length:.2f}",
        f"track_width_m: {2 * track.half_width:.2f}",
        f"min_radius_m: {track.min_radius:.2f}",
        f"cones: {{blue: {len(track.left)}, yellow: {len(track.right)}, orange: {len(track.orange)}}}",
        "start_pose:",
        f"  x: {x:.3f}",
        f"  y: {y:.3f}",
        "  z: 0.28",
        f"  yaw: {yaw:.4f}",
    ]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    ap = argparse.ArgumentParser(description='Gerador de pistas FSD (SDF + YAML)')
    ap.add_argument('--layout', default='oval', choices=sorted(LAYOUTS))
    ap.add_argument('--out-dir', default='.')
    ap.add_argument('--name', default=None, help='nome do arquivo (padrao: layout)')
    ap.add_argument('--half-width', type=float, default=None)
    ap.add_argument('--straight-spacing', type=float, default=None)
    ap.add_argument('--corner-spacing', type=float, default=None)
    ap.add_argument('--dynamic-cones', action='store_true', help='cones nao estaticos (podem ser derrubados)')
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args(argv)
    if args.list:
        for k, v in LAYOUTS.items():
            print(f"{k:14s} {v['description']}")
        return 0
    track = build_track(args.layout, args.half_width, args.straight_spacing, args.corner_spacing)
    name = args.name or args.layout
    os.makedirs(args.out_dir, exist_ok=True)
    sdf_path = os.path.join(args.out_dir, f'{name}.sdf')
    yaml_path = os.path.join(args.out_dir, f'{name}.yaml')
    with open(sdf_path, 'w') as f:
        f.write(track_to_sdf(track, args.dynamic_cones))
    with open(yaml_path, 'w') as f:
        f.write(track_metadata(track))
    print(f"{sdf_path}: {len(track.left)}+{len(track.right)}+{len(track.orange)} cones, {track.length:.1f} m, "
          f"largada {track.start_pose}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
