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


def test_corridor_constraint_clamps_target_outside_live_corridor():
    from formula_autonomy.planning import constrain_to_corridor
    center = [(float(i), 0.0) for i in range(0, 11)]          # pista reta a frente, centerline ao vivo em y = 0
    widths = [3.6] * 11
    # alvo da racing line 1.5 m a esquerda (erro de pose de ~0.75 m somado ao afastamento de projeto de 0.75 m)
    tx, ty, shift = constrain_to_corridor(3.0, 1.5, center, widths, half_width=1.8, safety_margin=1.05, slack=0.15)
    assert abs(tx - 3.0) < 1e-9 and abs(ty - 0.90) < 1e-9 and abs(shift + 0.6) < 1e-9
    # dentro do corredor: intocado
    tx, ty, shift = constrain_to_corridor(3.0, 0.5, center, widths, 1.8, 1.05)
    assert (tx, ty, shift) == (3.0, 0.5, 0.0)
    # pista mais estreita (2.6 m): meio = 1.3 -> permitido 1.3-1.05+0.15 = 0.40
    tx, ty, shift = constrain_to_corridor(3.0, -1.0, center, [2.6] * 11, 1.8, 1.05)
    assert abs(ty + 0.40) < 1e-9 and shift > 0
    # sem centerline suficiente ou alvo alem da extensao: nao interfere
    assert constrain_to_corridor(3.0, 2.0, center[:2], widths[:2], 1.8, 1.05) == (3.0, 2.0, 0.0)
    assert constrain_to_corridor(15.0, 2.0, center, widths, 1.8, 1.05) == (15.0, 2.0, 0.0)


def test_corridor_constraint_follows_curved_centerline_normal():
    from formula_autonomy.planning import constrain_to_corridor
    import math as _m
    # centerline em arco (raio 8 m) virando a esquerda
    center = [(8.0 * _m.sin(a), 8.0 - 8.0 * _m.cos(a)) for a in [i * 0.08 for i in range(16)]]
    widths = [3.6] * len(center)
    # alvo 2 m para fora do arco (lado direito/externo) no meio do trecho
    a = 0.6
    ox, oy = 10.0 * _m.sin(a), 8.0 - 10.0 * _m.cos(a)
    tx, ty, shift = constrain_to_corridor(ox, oy, center, widths, 1.8, 1.05, slack=0.15)
    r = _m.hypot(tx, ty - 8.0)
    assert abs(r - (8.0 + 0.90)) < 0.03 and shift != 0.0


def test_perception_target_uses_live_centerline_with_design_offset():
    cfg = PilotConfig()
    n = 100
    pts = [(float(i) * 0.55, 0.0) for i in range(n)]          # racing line no frame global (pista reta)
    f = RacingLineFollower(pts, [3.0] * n, [0.0] * n, offsets=[0.7] * n)
    # pose global com erro de 1.2 m para a esquerda (y=1.2); centerline ao vivo (frame do carro) diz que a pista esta em y=0
    pose = (10.0, 1.2, 0.0)
    live = [(float(i) * 0.5, 0.0) for i in range(1, 20)]
    tx, ty, tv, used = f.perception_target(pose, 3.0, 2, live, [3.6] * len(live), [], [], [], cfg)
    assert used and abs(ty - 0.7) < 1e-9 and 2.0 < tx < 3.3 and abs(tv - 3.0 * 1.08) < 1e-9   # V2 = 1.08x
    # alvo global (sem percepcao) estaria em y = -1.2 (erro de pose vira erro lateral)
    gx, gy, _ = f.target(pose, 3.0, 2, [], [], [], cfg)
    assert abs(gy + 1.2) < 1e-9
    # offset limitado pela largura vista: pista de 2.6 m -> 1.3 - 1.05 = 0.25
    _, ty2, _, used2 = f.perception_target(pose, 3.0, 2, live, [2.6] * len(live), [], [], [], cfg)
    assert used2 and abs(ty2 - 0.25) < 1e-9
    # sem Delaunay e sem cone algum: cai no alvo global e sinaliza
    tx3, ty3, _, used3 = f.perception_target(pose, 3.0, 2, [(1.0, 0.0)], [3.6], [], [], [], cfg)
    assert not used3 and abs(ty3 + 1.2) < 1e-9
    # sem Delaunay mas com par de cones a frente: heuristica da volta 1 (meio do par), ainda percepcao
    tx4, ty4, _, used4 = f.perception_target(pose, 3.0, 2, [], [], [(3.0, 1.8)], [(3.0, -1.8)], [], cfg)
    assert used4 and abs(ty4) < 1e-9 and abs(tx4 - 3.0) < 1e-9


def test_perception_target_offset_follows_live_normal_in_curve():
    import math as _m
    cfg = PilotConfig()
    n = 100
    pts = [(float(i) * 0.55, 0.0) for i in range(n)]
    f = RacingLineFollower(pts, [3.0] * n, [0.0] * n, offsets=[-0.5] * n)   # 0.5 m para a direita
    # centerline ao vivo em arco a esquerda (raio 6 m)
    live = [(6.0 * _m.sin(a), 6.0 - 6.0 * _m.cos(a)) for a in [i * 0.06 for i in range(1, 30)]]
    tx, ty, _, used = f.perception_target((0.0, 0.0, 0.0), 3.0, 2, live, [3.6] * len(live), [], [], [], cfg)
    assert used
    r = _m.hypot(tx, ty - 6.0)
    assert abs(r - 6.5) < 0.02          # offset negativo = lado externo (direita) do arco


def test_hold_last_target_propagates_and_expires():
    from formula_autonomy.planning import clamp_lateral, hold_last_target
    import math as _m
    last = (3.0, 0.5, 10.0)
    h = hold_last_target(last, 10.5, v=2.0, wz=0.0, dt=0.1)
    assert h is not None and abs(_m.hypot(h[0], h[1]) - _m.hypot(3.0, 0.5)) < 1e-9 and h[2] == 10.0   # distancia mantida
    assert abs(h[1] - 0.5) < 1e-9                                                  # sem guinada: mesma direcao
    # girando a esquerda (wz > 0) o alvo aparece mais a direita no frame do carro
    h2 = hold_last_target(last, 10.5, v=0.0, wz=1.0, dt=0.1)
    assert h2 is not None and h2[1] < 0.5
    assert hold_last_target(last, 12.0, 2.0, 0.0, 0.1, hold_s=1.5) is None       # expirou
    h3 = hold_last_target((0.9, 0.9, 10.0), 10.1, 2.0, 0.0, 0.1)                 # alvo lateral proximo: limitado a ~35 graus
    assert h3 is not None and abs(_m.atan2(h3[1], h3[0])) <= 0.6 + 1e-9 and _m.hypot(h3[0], h3[1]) >= 1.0
    assert clamp_lateral(2.0, 3.9) == (2.0, 1.5) and clamp_lateral(2.0, -0.4) == (2.0, -0.4)


def test_open_recording_fallback_never_wraps_to_track_start():
    line = [(float(i) * 0.3, 0.0) for i in range(40)]           # 12 m gravados, carro no fim
    pose = (11.7, 0.0, 0.0)
    tx, ty = fallback_recorded_target(line, pose, 2.4, closed=False)
    assert (tx, ty) == (2.4, 0.0)                                 # segue reto, nao volta ao inicio
    tx_c, _ = fallback_recorded_target(line, pose, 2.4, closed=True)
    assert tx_c < 0.0 or tx_c >= 0.8                              # fechado: pode dar a volta (comportamento antigo)
    cfg = PilotConfig()
    tx2, ty2, rec = select_cone_target(None, [], [], [], 2.0, line, pose, cfg, recording_closed=False)
    assert rec and (tx2, ty2) == (2.1, 0.0)                     # lookahead_cones(2.0) = 2.1


def test_open_recording_fallback_extrapolates_recorded_arc():
    import math as _m
    from formula_autonomy.planning import extrapolate_recorded_arc
    R = 12.0
    arc = [(R * _m.sin(a), R - R * _m.cos(a)) for a in [i * 0.3 / R for i in range(60)]]   # curva a esquerda, 0.3 m/pt
    tx, ty = extrapolate_recorded_arc(arc, 2.4)
    assert tx > 2.0 and ty > 0.15                                 # alvo curva a esquerda (y > 0)
    assert abs(_m.hypot(tx, ty - R) - R) < 0.05                   # sobre o mesmo circulo
    x, y = arc[-1]
    yaw = _m.atan2(arc[-1][1] - arc[-2][1], arc[-1][0] - arc[-2][0])
    fx, fy = fallback_recorded_target(arc, (x, y, yaw), 2.4, closed=False)
    assert fx > 2.0 and fy > 0.15                                 # fim da gravacao aberta: segue o arco
