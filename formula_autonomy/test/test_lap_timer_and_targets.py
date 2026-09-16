import math

from formula_autonomy.config import PilotConfig
from formula_autonomy.planning import LapTimer, RacingLineFollower, fallback_recorded_target, select_cone_target


def test_lap_timer_counts_only_after_leaving_and_min_time():
    lt = LapTimer()
    lt.start(0.0)
    assert lt.update(0.5, 0.0, 1.0) is None            # ainda na largada
    assert lt.update(10.0, 0.0, 5.0) is None           # rearma (> 5 m)
    assert lt.update(0.5, 0.0, 8.0) is None            # volta < 12 s: ignorada
    assert lt.update(10.0, 0.0, 9.0) is None
    ev = lt.update(0.5, 0.0, 30.0)
    assert ev is not None and ev.lap_count == 1 and abs(ev.lap_duration - 30.0) < 1e-9
    assert lt.consider_record(30.0) is True
    assert lt.consider_record(31.0) is False


def test_fallback_recorded_target_points_forward():
    line = [(float(i) * 0.3, 0.0) for i in range(100)]
    tx, ty = fallback_recorded_target(line, (3.0, 0.5, 0.0), lookahead=2.4)
    assert tx > 0.6 and abs(ty + 0.5) < 1e-9


def test_select_cone_target_prefers_delaunay_then_pairs():
    cfg = PilotConfig()
    pose = (0.0, 0.0, 0.0)
    tri = [(1.0, 0.1), (2.5, 0.2), (4.0, 0.3)]
    tx, ty, rec = select_cone_target(tri, [], [], [], 2.0, [], pose, cfg)
    assert (tx, ty) == (2.5, 0.2) and rec is False

    left = [(2.5, 1.8)]
    right = [(2.6, -1.8)]
    tx, ty, rec = select_cone_target(None, left, right, [], 2.0, [], pose, cfg)
    assert abs(tx - 2.55) < 1e-9 and abs(ty) < 1e-9

    tx, ty, rec = select_cone_target(None, left, [], [], 2.0, [], pose, cfg)
    assert abs(ty - (1.8 - cfg.track_half_width)) < 1e-9

    tx, ty, rec = select_cone_target(None, [], [], [], 2.0, [(float(i) * 0.3, 0.0) for i in range(20)], pose, cfg)
    assert rec is True


def test_racing_line_follower_lookahead_and_frame():
    cfg = PilotConfig()
    pts = [(float(i) * 0.55, 0.0) for i in range(100)]
    vels = [3.0] * 100
    curvs = [0.0] * 100
    f = RacingLineFollower(pts, vels, curvs)
    tx, ty, tv = f.target((10.0, 0.0, 0.0), 3.0, lap_count=1, left=[], right=[], hazards=[], cfg=cfg)
    assert 2.1 <= tx <= 3.2 and abs(ty) < 1e-9 and abs(tv - 3.0) < 1e-9
    _, _, tv3 = f.target((10.5, 0.0, 0.0), 3.0, lap_count=3, left=[], right=[], hazards=[], cfg=cfg)
    assert abs(tv3 - 3.0 * 1.16) < 1e-9
    k, d = f.upcoming_curvature()
    assert k == 0.0


def test_lap_timer_relative_to_start_pose():
    lt = LapTimer()
    lt.start(0.0, x=10.0, y=5.0, yaw=math.pi / 2)          # largada em (10, 5) olhando para +Y
    assert lt.update(10.0, 5.5, 1.0) is None
    assert lt.update(10.0, 15.0, 5.0) is None              # afastou > 5 m: rearma
    assert lt.update(10.0, 3.0, 20.0) is None              # 2 m atras da linha (x_local = -2 < -1.5): ignora
    assert lt.update(10.0, 15.0, 21.0) is None
    ev = lt.update(10.2, 5.5, 30.0)                        # chegando pela frente (x_local = +0.5)
    assert ev is not None and ev.lap_count == 1
