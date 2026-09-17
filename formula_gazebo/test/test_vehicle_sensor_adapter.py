import math

from formula_gazebo.vehicle_sensor_adapter import enu_to_latlon, latlon_to_enu


def test_enu_latlon_roundtrip_and_scale():
    lat0, lon0 = -25.0945, -50.1633
    for x, y in ((0.0, 0.0), (120.0, 30.0), (-800.0, 650.0), (1000.0, -1000.0)):
        lat, lon = enu_to_latlon(x, y, lat0, lon0)
        xb, yb = latlon_to_enu(lat, lon, lat0, lon0)
        assert abs(xb - x) < 1e-6 and abs(yb - y) < 1e-6
    lat, lon = enu_to_latlon(0.0, 111.0, lat0, lon0)
    assert abs((lat - lat0) * 111319.5 - 111.0) < 0.2      # 1 grau de latitude ~ 111.3 km


def test_kmh_factor_note():
    # 0x201: u16 x 0.01 km/h -> m/s no contrato
    raw = 3600
    assert abs(raw * 0.01 / 3.6 - 10.0) < 1e-9
    assert abs(math.degrees(0.1) - 5.7296) < 1e-3          # 0x10x steer_angle i16 x 0.1 grau
