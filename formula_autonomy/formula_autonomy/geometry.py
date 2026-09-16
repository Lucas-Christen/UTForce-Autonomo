"""Utilidades geometricas 2D compartilhadas (frames, quaternion, curvatura)."""
import math
from typing import Sequence, Tuple


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extrai o yaw (rotacao em Z) de um quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return float(math.atan2(siny_cosp, cosy_cosp))


def local_to_global(x: float, y: float, yaw: float, lx: float, ly: float) -> Tuple[float, float]:
    """Ponto (lx, ly) no frame do carro -> frame odom."""
    c, s = math.cos(yaw), math.sin(yaw)
    return float(x + lx * c - ly * s), float(y + lx * s + ly * c)


def global_to_local(x: float, y: float, yaw: float, gx: float, gy: float) -> Tuple[float, float]:
    """Ponto (gx, gy) no frame odom -> frame do carro."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = gx - x, gy - y
    return float(dx * c + dy * s), float(-dx * s + dy * c)


def pure_pursuit_curvature(tx: float, ty: float, min_ld_sq: float = 0.05) -> float:
    """Curvatura do arco tangente ao eixo X que passa pelo alvo (tx, ty): kappa = 2*ty / ld^2."""
    ld_sq = tx ** 2 + ty ** 2
    return float(2.0 * ty / ld_sq) if ld_sq > min_ld_sq else 0.0


def menger_curvature(p1: Sequence[float], p2: Sequence[float], p3: Sequence[float]) -> float:
    """Curvatura discreta de Menger (circulo circunscrito) de tres pontos, sem sinal.

    kappa = 4*Area / (|p1p2| * |p2p3| * |p1p3|) = 2*|v1 x v2| / (d1 * d2 * corda).
    Retorna 0 em casos degenerados (colineares ou pontos coincidentes).
    Historico: ate v2.0 o denominador usava (d1+d2)/2 no lugar da corda e devolvia ~2/R.
    """
    v1 = (p2[0] - p1[0], p2[1] - p1[1])
    v2 = (p3[0] - p2[0], p3[1] - p2[1])
    d1 = math.hypot(v1[0], v1[1])
    d2 = math.hypot(v2[0], v2[1])
    chord = math.hypot(p3[0] - p1[0], p3[1] - p1[1])
    cross = abs(v1[0] * v2[1] - v1[1] * v2[0])
    if cross > 1e-4 and chord > 1e-4 and d1 > 0.0 and d2 > 0.0:
        return float((2.0 * cross) / (d1 * d2 * chord))
    return 0.0


def steer_to_yaw_rate(linear_v: float, steer: float, wheelbase: float) -> float:
    """Converte angulo de estercamento (bicycle model) em taxa de guinada para um Twist padrao.

    omega = v * tan(delta) / L. Com v == 0 devolve copysign(1, delta) (nao nulo) para que o plugin
    AckermannSteering do Gazebo (raio = v/omega -> 0 -> clamp no raio minimo) pre-esterce ate o
    batente no sentido desejado com o carro parado.
    """
    if abs(steer) < 1e-6:
        return 0.0
    if linear_v == 0.0:
        return math.copysign(1.0, steer)
    return float(linear_v * math.tan(steer) / wheelbase)


def yaw_rate_to_steer(linear_v: float, yaw_rate: float, wheelbase: float, max_steer: float) -> float:
    """Inverso de steer_to_yaw_rate: delta = atan(L * omega / v), saturado em +-max_steer."""
    if abs(yaw_rate) < 1e-6:
        return 0.0
    if abs(linear_v) < 1e-3:
        return math.copysign(max_steer, yaw_rate)
    delta = math.atan(wheelbase * yaw_rate / linear_v)
    return float(max(-max_steer, min(max_steer, delta)))


def ackermann_equivalent_steer(steer_left: float, steer_right: float) -> float:
    """Angulo de bicycle model equivalente a partir dos angulos das duas rodas dianteiras.

    Usa a media das cotangentes (geometria de Ackermann exata): cot(delta) = (cot(dL) + cot(dR)) / 2.
    Cai na media aritmetica quando algum angulo e ~0.
    """
    if abs(steer_left) < 1e-4 or abs(steer_right) < 1e-4 or (steer_left * steer_right) < 0.0:
        return float((steer_left + steer_right) / 2.0)
    cot = (1.0 / math.tan(steer_left) + 1.0 / math.tan(steer_right)) / 2.0
    return float(math.atan(1.0 / cot))
