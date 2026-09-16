import math

from formula_autonomy.geometry import (
    ackermann_equivalent_steer,
    global_to_local,
    local_to_global,
    menger_curvature,
    pure_pursuit_curvature,
    steer_to_yaw_rate,
    yaw_from_quaternion,
    yaw_rate_to_steer,
)


def test_yaw_from_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.7, 2.5):
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        assert abs(yaw_from_quaternion(*q) - yaw) < 1e-9


def test_frame_transforms_are_inverse():
    x, y, yaw = 3.0, -2.0, 0.9
    lx, ly = 2.5, -0.4
    gx, gy = local_to_global(x, y, yaw, lx, ly)
    bx, by = global_to_local(x, y, yaw, gx, gy)
    assert abs(bx - lx) < 1e-9 and abs(by - ly) < 1e-9


def test_pure_pursuit_curvature_sign_and_straight():
    assert pure_pursuit_curvature(2.0, 0.0) == 0.0
    assert pure_pursuit_curvature(2.0, 1.0) > 0.0     # alvo a esquerda -> curva a esquerda
    assert pure_pursuit_curvature(2.0, -1.0) < 0.0
    assert pure_pursuit_curvature(0.1, 0.1) == 0.0    # abaixo do ld^2 minimo


def test_menger_curvature_of_circle():
    r = 12.0
    for da in (0.05, 0.1, 0.3):
        pts = [(r * math.cos(a), r * math.sin(a)) for a in (0.0, da, 2 * da)]
        assert abs(menger_curvature(*pts) - 1.0 / r) / (1.0 / r) < 1e-6      # Menger e exato num circulo
    assert menger_curvature((0, 0), (1, 0), (2, 0)) == 0.0


def test_steer_yaw_rate_roundtrip_and_zero_speed():
    L = 1.6
    for v, d in ((3.0, 0.2), (-1.4, -0.37), (0.5, 0.44)):
        w = steer_to_yaw_rate(v, d, L)
        assert abs(w - v * math.tan(d) / L) < 1e-12
        assert abs(yaw_rate_to_steer(v, w, L, 0.45) - d) < 1e-9
    assert steer_to_yaw_rate(2.0, 0.0, L) == 0.0
    assert steer_to_yaw_rate(0.0, 0.3, L) == 1.0 and steer_to_yaw_rate(0.0, -0.3, L) == -1.0   # pre-esterco parado
    assert yaw_rate_to_steer(0.0, -0.5, L, 0.45) == -0.45


def test_ackermann_equivalent_steer():
    L, W = 1.6, 1.22
    delta = 0.3
    R = L / math.tan(delta)
    d_l = math.atan(L / (R - W / 2))
    d_r = math.atan(L / (R + W / 2))
    assert abs(ackermann_equivalent_steer(d_l, d_r) - delta) < 1e-9
    assert ackermann_equivalent_steer(0.0, 0.0) == 0.0
