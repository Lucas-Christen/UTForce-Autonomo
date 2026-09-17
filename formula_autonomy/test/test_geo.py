from formula_autonomy.localization.geo import enu_to_latlon, latlon_to_enu


def test_enu_roundtrip_and_latitude_scale():
    lat0, lon0 = -25.0945, -50.1633
    for x, y in ((0, 0), (250.0, -80.0), (-1500.0, 900.0)):
        lat, lon = enu_to_latlon(x, y, lat0, lon0)
        xb, yb = latlon_to_enu(lat, lon, lat0, lon0)
        assert abs(xb - x) < 1e-6 and abs(yb - y) < 1e-6
    x, y = latlon_to_enu(lat0 + 0.001, lon0, lat0, lon0)
    assert abs(y - 111.32) < 0.2 and abs(x) < 1e-9
