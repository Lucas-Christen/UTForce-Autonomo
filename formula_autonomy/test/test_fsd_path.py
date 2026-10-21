import math
import time

import numpy as np
import pytest

from formula_autonomy.planning.fsd_path import (
    FSD_AVAILABLE,
    FsdPathPlanner,
    path_target_local,
    path_upcoming_curvature,
)


def straight_path(length=10.0, step=0.5, y=0.0):
    s = np.arange(0.0, length + 1e-9, step)
    return np.column_stack([s, s, np.full_like(s, y), np.zeros_like(s)])


def test_target_is_lookahead_ahead_in_car_frame():
    path = straight_path(y=0.5)
    tx, ty = path_target_local(path, (2.0, 0.0, 0.0), 3.0)
    assert tx == pytest.approx(3.0, abs=0.01) and ty == pytest.approx(0.5, abs=0.01)
    tx, ty = path_target_local(path, (2.0, 0.0, math.pi / 2), 3.0)     # carro virado 90 graus: alvo a direita
    assert tx == pytest.approx(0.5, abs=0.01) and ty == pytest.approx(-3.0, abs=0.01)


def test_target_none_when_path_runs_out_or_is_behind():
    path = straight_path(length=4.0)
    assert path_target_local(path, (3.0, 0.0, 0.0), 3.0) is None
    assert path_target_local(path, (2.0, 0.0, math.pi), 1.0) is None   # caminho fica atras do carro
    assert path_target_local(None, (0.0, 0.0, 0.0), 2.0) is None


def test_upcoming_curvature_picks_max_in_window():
    path = straight_path()
    path[10:13, 3] = [0.1, -0.3, 0.2]                                   # s = 5.0, 5.5, 6.0
    k, d = path_upcoming_curvature(path, (0.0, 0.0, 0.0), 1.0, 6.5, kappa_cap=0.65)
    assert k == pytest.approx(0.3) and d == pytest.approx(5.5)
    k, _ = path_upcoming_curvature(path, (0.0, 0.0, 0.0), 1.0, 6.5, kappa_cap=0.25)
    assert k == pytest.approx(0.25)


@pytest.mark.skipif(not FSD_AVAILABLE, reason='fsd_path_planning nao instalado')
def test_planner_follows_straight_corridor_of_unknown_cones():
    planner = FsdPathPlanner('autocross', cone_radius=20.0, stale_s=10.0)
    cones = [(float(x), side * 1.6 + 0.02 * x, '') for x in np.arange(0.0, 18.0, 2.5) for side in (-1.0, 1.0)]
    deadline = time.time() + 120.0                                     # 1a vez compila Numba
    while planner.fresh_path(0.0) is None and time.time() < deadline:
        planner.request(cones, (0.0, 0.0, 0.0), 0.0)
        time.sleep(0.05)
    target = planner.target((0.0, 0.0, 0.0), 3.0, 0.0)
    assert target is not None, planner.last_error
    assert target[0] == pytest.approx(3.0, abs=0.3) and abs(target[1]) < 0.4   # meio do corredor
    assert planner.target((0.0, 0.0, 0.0), 3.0, 20.0) is None             # caminho velho e descartado


@pytest.mark.skipif(not FSD_AVAILABLE, reason='fsd_path_planning nao instalado')
def test_planner_uses_colors_to_turn_into_left_curve():
    # reta que vira a esquerda: azul (esquerda) por dentro, amarelo (direita) por fora
    left, right = [], []
    for i in range(12):
        a = max(0.0, (i - 4) * 0.18)
        cx, cy = (2.0 * i, 0.0) if a == 0.0 else (8.0 + 6.0 * math.sin(a), 6.0 - 6.0 * math.cos(a))
        nx, ny = -math.sin(a), math.cos(a)
        left.append((cx + 1.6 * nx, cy + 1.6 * ny, 'left'))
        right.append((cx - 1.6 * nx, cy - 1.6 * ny, 'right'))
    colors = {(round(c[0], 3), round(c[1], 3)): 'blue' for c in left}
    colors.update({(round(c[0], 3), round(c[1], 3)): 'yellow' for c in right})
    planner = FsdPathPlanner('autocross', cone_radius=30.0, stale_s=10.0)
    pose = (4.0, 0.0, 0.0)
    deadline = time.time() + 120.0
    while planner.fresh_path(0.0) is None and time.time() < deadline:
        planner.request(left + right, pose, 0.0, color_of=lambda x, y: colors.get((round(x, 3), round(y, 3))))
        time.sleep(0.05)
    k, _ = planner.upcoming_curvature(pose, 0.0, 1.0, 12.0, kappa_cap=0.65)
    assert planner.fresh_path(0.0) is not None, planner.last_error
    assert k > 0.08                                                        # enxerga a curva a frente (R ~ 6 m)
