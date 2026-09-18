import math

import numpy as np

from formula_autonomy.localization import (
    LandmarkMap,
    adaptive_gate,
    apply_correction_to_pose,
    associate_and_correct,
    landmark_pose_measurement,
    umeyama_2d,
)


def _two_rows(n=10, spacing=2.5, half_width=1.8):
    left = [(float(i) * spacing, half_width) for i in range(n)]
    right = [(float(i) * spacing, -half_width) for i in range(n)]
    return left + right, ['left'] * n + ['right'] * n


def test_umeyama_recovers_known_transform():
    rng = np.random.default_rng(1)
    src = rng.uniform(-10, 10, (12, 2))
    yaw, tx, ty = 0.3, 1.5, -0.7
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    dst = (R @ src.T).T + [tx, ty]
    dx, dy, dyaw = umeyama_2d(src, dst)
    assert abs(dx - tx) < 1e-9 and abs(dy - ty) < 1e-9 and abs(dyaw - yaw) < 1e-9


def test_associate_and_correct_with_outliers_and_step_limit():
    lm, _ = _two_rows()
    obs = [(x + 0.3, y + 0.1) for x, y in lm[:12]] + [(50.0, 50.0)]          # deslocado + 1 outlier
    res = associate_and_correct(obs, lm, gate=1.0, min_pairs=4, max_step_xy=0.5)
    assert res is not None
    assert res.n_pairs == 12 and abs(res.dx + 0.3) < 1e-6 and abs(res.dy + 0.1) < 1e-6 and abs(res.dyaw) < 1e-6
    assert res.rms < 1e-6
    res2 = associate_and_correct([(x + 1.3, y) for x, y in lm], lm, gate=1.0)   # 1.2 m do vizinho mais proximo: fora do gate
    assert res2 is None


def test_iterative_association_recovers_large_offset_with_wide_gate():
    """Erro de pose de 1.2 m (classe M8N): gate 2.5 m + 3 iteracoes convergem para a correcao exata."""
    lm, _ = _two_rows(n=12)
    obs = [(x + 1.2, y - 0.4) for x, y in lm[2:14]]
    res = associate_and_correct(obs, lm, gate=2.5, min_pairs=4, max_step_xy=3.0, max_step_yaw=0.5, iterations=3)
    assert res is not None
    assert abs(res.dx + 1.2) < 1e-6 and abs(res.dy - 0.4) < 1e-6 and abs(res.dyaw) < 1e-6
    assert res.rms < 1e-6


def test_side_aware_association_rejects_cross_row_pairs():
    """Deslocamento lateral de 2.0 m: sem lado, os cones esquerdos casam com a fileira direita (erro 1.6 m);
    ciente do lado, a correcao devolve o deslocamento verdadeiro."""
    lm, lm_sides = _two_rows(n=12, half_width=1.8)
    obs = [(x, y - 2.0) for x, y in lm[:12]]                                     # so a fileira esquerda, 2 m para baixo
    naive = associate_and_correct(obs, lm, gate=2.5, min_pairs=4, max_step_xy=5.0, max_step_yaw=0.5, iterations=3)
    assert naive is not None and abs(naive.dy - 2.0) > 0.5                       # associou a fileira errada
    aware = associate_and_correct(obs, lm, gate=2.5, min_pairs=4, max_step_xy=5.0, max_step_yaw=0.5, iterations=3,
                                  observed_sides=['left'] * 12, landmark_sides=lm_sides)
    assert aware is not None and abs(aware.dy - 2.0) < 1e-6 and abs(aware.dx) < 1e-6


def test_adaptive_gate_bounds():
    assert adaptive_gate(1.0, 0.0) == 1.0
    assert abs(adaptive_gate(1.0, 0.5, scale=2.0, gate_max=2.5) - 2.0) < 1e-9
    assert adaptive_gate(1.0, 5.0, gate_max=2.5) == 2.5
    assert adaptive_gate(1.0, float('nan')) == 1.0


def test_pose_measurement_applies_rigid_correction_and_covariance_floor():
    lm, _ = _two_rows(n=12)
    yaw_err = 0.05
    c, s = math.cos(yaw_err), math.sin(yaw_err)
    # observacoes = landmarks rotacionados/deslocados (pose estimada errada)
    obs = [(c * x - s * y + 0.8, s * x + c * y - 0.3) for x, y in lm[:12]]
    res = associate_and_correct(obs, lm, gate=2.5, min_pairs=4, max_step_xy=3.0, max_step_yaw=0.5, iterations=3)
    assert res is not None and abs(res.dyaw + yaw_err) < 1e-6
    pose = (10.0, 2.0, 0.7)
    x, y, yaw, var_xy, var_yaw = landmark_pose_measurement(pose, res, mean_range=6.0, min_sigma_xy=0.15)
    px, py, pyaw = apply_correction_to_pose(pose, res)
    assert (x, y, yaw) == (px, py, pyaw)
    # a mesma correcao aplicada a uma observacao a devolve ao landmark
    ox, oy = obs[3]
    cx = res.dx + math.cos(res.dyaw) * ox - math.sin(res.dyaw) * oy
    cy = res.dy + math.sin(res.dyaw) * ox + math.cos(res.dyaw) * oy
    assert abs(cx - lm[3][0]) < 1e-6 and abs(cy - lm[3][1]) < 1e-6
    assert abs(yaw - (pyaw)) < 1e-12 and abs(var_xy - 0.15 ** 2) < 1e-12          # residuo ~0: piso vale
    assert var_yaw >= math.radians(1.0) ** 2
    noisy = res._replace(rms=0.6, n_pairs=4)                                       # rms/sqrt(n) = 0.3 > piso
    _, _, _, var_xy2, _ = landmark_pose_measurement(pose, noisy, mean_range=6.0, min_sigma_xy=0.15)
    assert abs(var_xy2 - 0.3 ** 2) < 1e-12


def test_landmark_map_merge_and_freeze():
    m = LandmarkMap(gate=1.0, min_obs_for_use=2)
    m.observe(0.0, 0.0, 'left', 0.0)
    m.observe(0.2, 0.1, 'left', 0.1)                    # mesmo cone
    m.observe(5.0, 0.0, 'right', 0.2)
    assert len(m) == 2 and len(m.reliable()) == 1
    m.frozen = True
    assert m.observe(20.0, 20.0, 'left', 1.0) is None and len(m) == 2


def test_frozen_map_does_not_drift_with_biased_observations():
    m = LandmarkMap(gate=1.0, min_obs_for_use=1)
    m.observe(0.0, 0.0, 'left', 0.0)
    m.frozen = True
    for k in range(20):
        lm = m.observe(0.6, 0.0, 'left', float(k))       # volta 2 com erro de pose de 0.6 m
        assert lm is not None
    assert abs(m.landmarks[0].x) < 1e-12 and m.landmarks[0].n_obs == 21
    pts, sides = m.reliable_arrays()
    assert pts == [(0.0, 0.0)] and sides == ['left']


def test_freeze_merges_same_side_duplicates_weighted():
    m = LandmarkMap(gate=0.5, min_obs_for_use=1)
    for _ in range(3):
        m.observe(0.0, 0.0, 'left', 0.0)          # cone real, 3 obs
    m.observe(0.9, 0.0, 'left', 1.0)              # duplicata (erro de pose), 1 obs
    m.observe(0.9, -3.6, 'right', 1.0)            # outro lado: nao funde
    assert len(m) == 3
    merged = m.freeze(merge_radius=1.2)
    assert merged == 1 and len(m) == 2 and m.frozen
    left = [lm for lm in m.landmarks if lm.side == 'left'][0]
    assert abs(left.x - 0.9 / 4.0) < 1e-9 and left.n_obs == 4
