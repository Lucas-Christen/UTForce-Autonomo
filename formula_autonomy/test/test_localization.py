import math

import numpy as np

from formula_autonomy.localization import LandmarkMap, associate_and_correct, umeyama_2d


def test_umeyama_recovers_known_transform():
    rng = np.random.default_rng(1)
    src = rng.uniform(-10, 10, (12, 2))
    yaw, tx, ty = 0.3, 1.5, -0.7
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    dst = (R @ src.T).T + [tx, ty]
    dx, dy, dyaw = umeyama_2d(src, dst)
    assert abs(dx - tx) < 1e-9 and abs(dy - ty) < 1e-9 and abs(dyaw - yaw) < 1e-9


def test_associate_and_correct_with_outliers_and_step_limit():
    lm = [(float(i) * 2.5, 1.8) for i in range(10)] + [(float(i) * 2.5, -1.8) for i in range(10)]
    obs = [(x + 0.3, y + 0.1) for x, y in lm[:12]] + [(50.0, 50.0)]          # deslocado + 1 outlier
    res = associate_and_correct(obs, lm, gate=1.0, min_pairs=4, max_step_xy=0.5)
    assert res is not None
    dx, dy, dyaw, n = res
    assert n == 12 and abs(dx + 0.3) < 1e-6 and abs(dy + 0.1) < 1e-6 and abs(dyaw) < 1e-6
    res2 = associate_and_correct([(x + 1.3, y) for x, y in lm], lm, gate=1.0)   # 1.2 m do vizinho mais proximo: fora do gate
    assert res2 is None


def test_landmark_map_merge_and_freeze():
    m = LandmarkMap(gate=1.0, min_obs_for_use=2)
    m.observe(0.0, 0.0, 'left', 0.0)
    m.observe(0.2, 0.1, 'left', 0.1)                    # mesmo cone
    m.observe(5.0, 0.0, 'right', 0.2)
    assert len(m) == 2 and len(m.reliable()) == 1
    m.frozen = True
    assert m.observe(20.0, 20.0, 'left', 1.0) is None and len(m) == 2
