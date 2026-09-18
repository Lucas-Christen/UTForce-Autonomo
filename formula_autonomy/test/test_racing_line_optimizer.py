import math

import numpy as np

from formula_autonomy.planning import RacingLineOptimizer


def oval(n=400, straight=22.5, r=12.0):
    pts = []
    for i in range(n):
        s = i / n * (2 * straight + 2 * math.pi * r)
        if s < straight:
            pts.append((-straight / 2 + s, 0.0))
        elif s < straight + math.pi * r:
            a = -math.pi / 2 + (s - straight) / r
            pts.append((straight / 2 + r * math.cos(a), r + r * math.sin(a)))
        elif s < 2 * straight + math.pi * r:
            pts.append((straight / 2 - (s - straight - math.pi * r), 2 * r))
        else:
            a = math.pi / 2 + (s - 2 * straight - math.pi * r) / r
            pts.append((-straight / 2 + r * math.cos(a), r + r * math.sin(a)))
    return pts


def test_pipeline_shapes_and_bounds():
    opt = RacingLineOptimizer(track_half_width=1.80, safety_margin=1.05)
    pts, vels, curvs, offsets = opt.generate_optimal_racing_line(oval())
    n = len(pts)
    assert n >= 30 and vels.shape == (n,) and curvs.shape == (n,) and offsets.shape == (n,)
    assert np.all(np.abs(offsets) <= 1.80 - 1.05 + 1e-6)
    assert np.all(vels >= 2.2 - 1e-9) and np.all(vels <= 3.8 + 1e-9)
    assert np.all(curvs >= 0.0) and np.all(curvs <= 0.60)


def test_analytic_gradient_matches_finite_differences():
    opt = RacingLineOptimizer(track_half_width=1.80, safety_margin=1.05)
    pts = opt.resample_track(oval())
    _t, normals = opt.compute_tangents_and_normals(pts)
    f = RacingLineOptimizer.build_cost_and_grad(pts, normals, 0.35)
    rng = np.random.default_rng(0)
    alpha = rng.uniform(-0.5, 0.5, len(pts))
    cost, grad = f(alpha)
    for i in (0, 7, len(pts) // 2, len(pts) - 1):
        a2 = alpha.copy()
        a2[i] += 1e-6
        fd = (f(a2)[0] - cost) / 1e-6
        assert abs(fd - grad[i]) < 1e-4 * max(1.0, abs(grad[i]))


def test_cost_measures_curvature_not_length():
    """Num circulo, deslocar a linha para FORA (raio maior) deve reduzir o custo; para dentro, aumentar."""
    opt = RacingLineOptimizer(track_half_width=1.80, safety_margin=1.05)
    circle = [(12 * math.cos(a), 12 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 300, endpoint=False)]
    pts = opt.resample_track(circle)
    _t, normals = opt.compute_tangents_and_normals(pts)
    f = RacingLineOptimizer.build_cost_and_grad(pts, normals, 0.35)
    n = len(pts)
    j0, j_out, j_in = f(np.zeros(n))[0], f(-0.75 * np.ones(n))[0], f(0.75 * np.ones(n))[0]
    assert j_out < j0 < j_in


def test_optimizer_pushes_outward_on_circle():
    opt = RacingLineOptimizer(track_half_width=1.80, safety_margin=1.05)
    circle = [(12 * math.cos(a), 12 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 300, endpoint=False)]
    resampled = opt.resample_track(circle)
    opt_pts, alpha = opt.optimize_racing_line(resampled)
    radii = np.hypot(opt_pts[:, 0], opt_pts[:, 1])
    assert np.all(np.abs(alpha) <= opt.max_offset + 1e-9)
    assert np.mean(radii) > 12.0 + 0.70                       # usa quase toda a margem (0.75 m)


def test_oval_optimized_line_has_lower_peak_curvature():
    opt = RacingLineOptimizer(track_half_width=1.80, safety_margin=1.05)
    center = opt.resample_track(oval())
    opt_pts, alpha = opt.optimize_racing_line(center)
    k_center = opt.compute_curvatures(center)
    k_opt = opt.compute_curvatures(opt_pts)
    assert k_opt.max() < k_center.max()
    assert np.abs(np.diff(alpha)).max() < 0.10                # sem zig-zag entre vizinhos (0.55 m)


def test_velocity_profile_respects_brake_and_accel_limits():
    opt = RacingLineOptimizer()
    pts, vels, curvs, _offsets = opt.generate_optimal_racing_line(oval())
    n = len(pts)
    for i in range(n):
        ds = np.linalg.norm(pts[(i + 1) % n] - pts[i])
        assert vels[i] ** 2 <= vels[(i + 1) % n] ** 2 + 2 * 2.8 * ds + 1e-6      # frenagem
        assert vels[(i + 1) % n] ** 2 <= vels[i] ** 2 + 2 * 1.8 * ds + 1e-6      # aceleracao


def test_centerline_smoothing_reduces_pose_noise():
    rng = np.random.default_rng(3)
    clean = np.array(oval())
    noisy = clean + rng.normal(0.0, 0.5, clean.shape)          # pose GNSS sigma 0.5 m
    opt_raw = RacingLineOptimizer(smoothing_window=1)
    opt_smooth = RacingLineOptimizer(smoothing_window=7)
    r_raw = opt_raw.resample_track(noisy)
    r_smooth = opt_smooth.resample_track(noisy)
    ref = opt_raw.resample_track(clean)

    def err(a):
        d = np.array([np.min(np.hypot(ref[:, 0] - x, ref[:, 1] - y)) for x, y in a])
        return d.mean()
    assert err(r_smooth) < 0.75 * err(r_raw)          # ~30 % menos erro de posicao (janela 7 = 3.9 m)
    assert opt_raw.compute_curvatures(r_smooth).mean() < 0.7 * opt_raw.compute_curvatures(r_raw).mean()   # linha menos "serrilhada"
