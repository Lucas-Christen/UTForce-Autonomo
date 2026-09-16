import math

from formula_gazebo.wheel_odometry import ackermann_equivalent_steer, unwrap_diff, wheel_odometry


def test_straight_and_turning():
    v, w, d = wheel_odometry(10.0, 10.0, 0.0, 0.0, 0.255, 1.6)
    assert abs(v - 2.55) < 1e-9 and w == 0.0 and d == 0.0
    L, W, delta = 1.6, 1.22, 0.3
    R = L / math.tan(delta)
    d_l, d_r = math.atan(L / (R - W / 2)), math.atan(L / (R + W / 2))
    v, w, d = wheel_odometry(8.0, 8.0, d_l, d_r, 0.255, L)
    assert abs(d - delta) < 1e-9
    assert abs(w - v * math.tan(delta) / L) < 1e-12


def test_reverse_and_unwrap():
    v, w, _ = wheel_odometry(-4.0, -4.0, 0.2, 0.2, 0.255, 1.6)
    assert v < 0 and w < 0                               # re com volante a esquerda gira a direita
    assert abs(unwrap_diff(-3.1, 3.1) - (2 * math.pi - 6.2)) < 1e-9
    assert ackermann_equivalent_steer(0.0, 0.0) == 0.0
