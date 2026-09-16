import numpy as np

from formula_autonomy.perception import ConeDetector


def cone_cloud(cx, cy, n=12, seed=0):
    rng = np.random.default_rng(seed)
    ang = rng.uniform(0, 2 * np.pi, n)
    r = rng.uniform(0.0, 0.11, n)
    z = rng.uniform(-0.92, -0.70, n)          # 6 a 28 cm acima do solo (solo em -0.98)
    return np.column_stack([cx + r * np.cos(ang), cy + r * np.sin(ang), z])


def ground_cloud(n=500, seed=1):
    rng = np.random.default_rng(seed)
    return np.column_stack([rng.uniform(1, 12, n), rng.uniform(-4, 4, n), np.full(n, -0.98)])


def test_detects_left_right_and_hazard():
    det = ConeDetector()
    arr = np.vstack([
        cone_cloud(5.0, 1.8, seed=1),     # esquerda
        cone_cloud(5.0, -1.8, seed=2),    # direita
        cone_cloud(3.0, 0.2, seed=3),     # no corredor frontal
        ground_cloud(),
    ])
    res = det.detect(arr)
    assert res.status == 'ok'
    assert any(abs(x - (5.0 - 0.15)) < 0.1 and abs(y - 1.8) < 0.1 for x, y in res.left)
    assert any(abs(x - (5.0 - 0.15)) < 0.1 and abs(y + 1.8) < 0.1 for x, y in res.right)
    assert len(res.frontal_hazards) == 1
    assert len(res.left) == 2 and len(res.right) == 1      # cone frontal (y=0.2) classificado a esquerda


def test_ground_only_is_empty_and_self_reflection_skipped():
    det = ConeDetector()
    assert det.detect(ground_cloud()).status == 'empty'
    body = np.column_stack([np.zeros(10), np.zeros(10), np.full(10, -0.8)])
    assert det.detect(body).status == 'skip'
    assert det.detect(np.zeros((0, 3))).status == 'skip'


def test_flat_blob_is_rejected():
    det = ConeDetector()
    flat = np.column_stack([np.full(10, 5.0) + np.linspace(0, 0.1, 10), np.full(10, 1.0), np.full(10, -0.80)])
    res = det.detect(flat)
    assert res.status == 'ok' and res.left == [] and res.right == []
