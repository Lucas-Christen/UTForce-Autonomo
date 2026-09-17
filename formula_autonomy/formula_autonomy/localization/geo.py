"""Conversao lat/lon <-> ENU local (equiretangular), suficiente para pistas de ate alguns km."""
import math

R_EARTH = 6378137.0


def latlon_to_enu(lat: float, lon: float, lat0: float, lon0: float):
    y = math.radians(lat - lat0) * R_EARTH
    x = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return float(x), float(y)


def enu_to_latlon(x: float, y: float, lat0: float, lon0: float):
    lat = lat0 + math.degrees(y / R_EARTH)
    lon = lon0 + math.degrees(x / (R_EARTH * math.cos(math.radians(lat0))))
    return float(lat), float(lon)
