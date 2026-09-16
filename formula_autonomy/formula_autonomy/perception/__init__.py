"""Percepcao: deteccao de cones no LiDAR 3D, anel de proximidade e memoria espacial."""
from .cone_detector import ConeDetection, ConeDetector
from .cone_map import GlobalConeMap, SpatialMemory
from .proximity_ring import ZONE_NAMES, compute_proximity_zones, default_zones

__all__ = [
    'ConeDetection', 'ConeDetector', 'GlobalConeMap', 'SpatialMemory',
    'ZONE_NAMES', 'compute_proximity_zones', 'default_zones',
]
