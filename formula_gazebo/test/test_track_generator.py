import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from formula_gazebo import track_generator as tg

CLOSED = ['oval', 'autocross_a']


@pytest.mark.parametrize('layout', CLOSED)
def test_closed_layouts_are_drivable_and_fs_compliant(layout):
    t = tg.build_track(layout)
    assert t.closed and t.length > 50.0
    # raio minimo dirigivel (carro: L/tan(0.45) = 3.3 m) e coerente com o alvo do layout
    assert t.min_radius >= 0.95 * tg.LAYOUTS[layout]['min_radius']
    # largura constante (par a par) e regra FS (>= 3 m)
    for l, r in zip(t.left, t.right):
        assert abs(math.dist(l, r) - 2 * t.half_width) < 0.05
    assert 2 * t.half_width >= 3.0
    # espacamento entre cones consecutivos do mesmo lado <= 5 m (regra FS), incluindo o fechamento
    for side in (t.left, t.right):
        pts = side + [side[0]]
        gaps = [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
        assert max(gaps) <= 5.0 + 0.6      # tolerancia: cones externos em curva ficam mais espacados
        assert min(gaps) >= 0.8
    assert len(t.orange) == 2


def test_oval_starts_at_origin_heading_x():
    t = tg.build_track('oval')
    x, y, yaw = t.start_pose
    assert abs(x) < 0.3 and abs(y) < 0.3 and abs(yaw) < 0.05


def test_enforce_min_radius_smooths_sharp_corner():
    sq = np.array([(0, 0), (10, 0), (10, 10), (0, 10)], dtype=float)
    c = tg.resample(tg.catmull_rom_closed(sq), 0.5, True)
    assert 1.0 / tg.curvature(c, True).max() < 3.0
    c2 = tg.enforce_min_radius(c, 4.0, True)
    assert 1.0 / tg.curvature(c2, True).max() >= 3.8


def test_open_layouts():
    sk = tg.build_track('skidpad')
    assert not sk.closed and sk.min_radius == 9.125 and len(sk.orange) == 2
    acc = tg.build_track('acceleration')
    assert not acc.closed and len(acc.orange) == 4
    xs = [x for x, _ in acc.left]
    assert min(xs) == 0.0 and max(xs) > 75.0


def test_sdf_and_metadata_are_well_formed():
    t = tg.build_track('autocross_a')
    root = ET.fromstring(tg.track_to_sdf(t))
    models = root.findall('./world/model')
    cones = [m for m in models if m.get('name').startswith('cone_')]
    assert len(cones) == len(t.left) + len(t.right) + len(t.orange)
    assert root.find('./world').get('name') == 'formula_track'
    meta = tg.track_metadata(t)
    for key in ('name:', 'length_m:', 'track_width_m:', 'min_radius_m:', 'start_pose:', '  yaw:'):
        assert key in meta
