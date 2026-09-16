import math

from formula_autonomy.perception import ZONE_NAMES, compute_proximity_zones, default_zones


def scan(hits):
    """hits: {deg: range}. 180 feixes de -pi a pi."""
    n = 180
    inc = 2 * math.pi / n
    ranges = [float('inf')] * n
    for deg, r in hits.items():
        idx = int(round((math.radians(deg) + math.pi) / inc)) % n
        ranges[idx] = r
    return ranges, -math.pi, inc


def test_default_zones_free():
    z = default_zones()
    assert set(z) == set(ZONE_NAMES) and all(v == 4.5 for v in z.values())


def test_front_and_rear_sectors():
    ranges, amin, inc = scan({10: 1.0, -10: 2.0, 170: 3.5})   # 1.5 m a 170 graus cairia dentro do chassi
    z = compute_proximity_zones(ranges, amin, inc, 0.1, 4.5)
    assert z['FRONT_LEFT'] == 1.0
    assert z['FRONT_RIGHT'] == 2.0
    assert z['REAR_LEFT'] == 3.5
    assert z['SIDE_LEFT'] == 4.5


def test_self_reflection_and_chassis_filtered():
    ranges, amin, inc = scan({0: 0.2, 180: 2.0})     # 0.2 m < 0.28; 2 m atras cai dentro do chassi (x=-0.56)
    z = compute_proximity_zones(ranges, amin, inc, 0.1, 4.5)
    assert z['FRONT_LEFT'] == 4.5 and z['FRONT_RIGHT'] == 4.5
    assert z['REAR_LEFT'] == 4.5 and z['REAR_RIGHT'] == 4.5
