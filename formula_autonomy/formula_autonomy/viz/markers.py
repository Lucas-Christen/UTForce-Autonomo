"""Funcoes puras que montam mensagens RViz a partir do estado do piloto (sem publicar)."""
from typing import Dict, Iterable, Sequence, Tuple

import numpy as np
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

Point2D = Tuple[float, float]

SECTOR_COORDS = {
    'FRONT_LEFT': (1.45, 0.22),
    'FRONT_RIGHT': (1.45, -0.22),
    'DIAG_FL': (1.35, 0.58),
    'DIAG_FR': (1.35, -0.58),
    'SIDE_LEFT': (0.00, 0.68),
    'SIDE_RIGHT': (0.00, -0.68),
    'DIAG_RL': (-0.85, 0.58),
    'DIAG_RR': (-0.85, -0.58),
    'REAR_LEFT': (-1.15, 0.28),
    'REAR_RIGHT': (-1.15, -0.28),
}


def _cylinder(frame, stamp, ns, mid, x, y, z, sx, sy, sz, r, g, b, a) -> Marker:
    m = Marker()
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.ns = ns
    m.id = mid
    m.type = Marker.CYLINDER
    m.action = Marker.ADD
    m.pose.position.x = float(x)
    m.pose.position.y = float(y)
    m.pose.position.z = float(z)
    m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
    return m


def _line_list(frame, stamp, ns, mid, width, r, g, b, a, segments: Iterable, z: float) -> Marker:
    m = Marker()
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.ns = ns
    m.id = mid
    m.type = Marker.LINE_LIST
    m.action = Marker.ADD
    m.scale.x = width
    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
    for seg in segments:
        p1, p2 = seg[0], seg[1]
        m.points.append(Point(x=float(p1[0]), y=float(p1[1]), z=z))
        m.points.append(Point(x=float(p2[0]), y=float(p2[1]), z=z))
    return m


def proximity_markers(zones: Dict[str, float], stamp) -> MarkerArray:
    """10 discos (verde/amarelo/vermelho) nos setores do anel de proximidade."""
    ma = MarkerArray()
    for idx, (name, dist) in enumerate(zones.items()):
        sx, sy = SECTOR_COORDS[name]
        if dist < 0.80:
            rgb = (1.0, 0.05, 0.05)
        elif dist < 1.80:
            rgb = (1.0, 0.85, 0.05)
        else:
            rgb = (0.1, 0.95, 0.2)
        ma.markers.append(_cylinder('base_footprint', stamp, 'proximity_sectors', idx, sx, sy, 0.16,
                                    0.14, 0.14, 0.08, *rgb, 0.85))
    return ma


def persistent_cone_markers(cones: Iterable[Tuple[float, float, float, str]], stamp) -> MarkerArray:
    ma = MarkerArray()
    for m_id, (gx, gy, _t, side) in enumerate(cones):
        left = side == 'left'
        ma.markers.append(_cylinder('odom', stamp, 'persistent_cones', m_id, gx, gy, 0.12, 0.22, 0.22, 0.24,
                                    0.3 if left else 0.95, 0.7 if left else 0.75, 0.95 if left else 0.2, 0.55))
    return ma


def mapped_cone_markers(cones: Iterable[Tuple[float, float, str]], stamp) -> MarkerArray:
    ma = MarkerArray()
    for m_id, (gx, gy, side) in enumerate(cones):
        if side == 'left':
            rgb = (0.05, 0.40, 0.95)
        else:
            rgb = (0.95, 0.85, 0.05)
        ma.markers.append(_cylinder('odom', stamp, 'mapped_cones', m_id, gx, gy, 0.15, 0.28, 0.28, 0.32, *rgb, 0.95))
    return ma


def hazard_markers(hazards: Sequence[Point2D], stamp) -> MarkerArray:
    ma = MarkerArray()
    for idx, (hx, hy) in enumerate(hazards):
        ma.markers.append(_cylinder('base_footprint', stamp, 'frontal_hazards', idx, hx, hy, 0.20,
                                    0.35, 0.35, 0.38, 1.0, 0.1, 0.1, 0.90))
    return ma


def triangulation_markers(cross_edges, left_edges, right_edges, centerline_pts, stamp) -> MarkerArray:
    ma = MarkerArray()
    ma.markers.append(_line_list('base_footprint', stamp, 'delaunay_cross', 0, 0.05, 0.15, 0.90, 1.00, 0.75,
                                 cross_edges, 0.06))
    ma.markers.append(_line_list('base_footprint', stamp, 'delaunay_left', 1, 0.04, 0.10, 0.45, 1.00, 0.80,
                                 left_edges, 0.06))
    ma.markers.append(_line_list('base_footprint', stamp, 'delaunay_right', 2, 0.04, 1.00, 0.85, 0.00, 0.80,
                                 right_edges, 0.06))
    m_mid = Marker()
    m_mid.header.frame_id = 'base_footprint'
    m_mid.header.stamp = stamp
    m_mid.ns = 'delaunay_midpoints'
    m_mid.id = 3
    m_mid.type = Marker.SPHERE_LIST
    m_mid.action = Marker.ADD
    m_mid.scale.x = m_mid.scale.y = m_mid.scale.z = 0.16
    m_mid.color.r, m_mid.color.g, m_mid.color.b, m_mid.color.a = 0.00, 1.00, 0.40, 0.95
    for mx, my in centerline_pts:
        m_mid.points.append(Point(x=float(mx), y=float(my), z=0.08))
    ma.markers.append(m_mid)
    return ma


def target_marker(tx: float, ty: float, stamp) -> Marker:
    m = Marker()
    m.header.frame_id = 'base_footprint'
    m.header.stamp = stamp
    m.ns = 'target'
    m.id = 999
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.position.x = float(tx)
    m.pose.position.y = float(ty)
    m.pose.position.z = 0.35
    m.scale.x = m.scale.y = m.scale.z = 0.45
    m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.2, 0.95
    return m


def perceived_path(tx: float, ty: float, stamp) -> Path:
    msg = Path()
    msg.header.frame_id = 'base_footprint'
    msg.header.stamp = stamp
    for step in np.linspace(0.0, 1.0, 12):
        p = PoseStamped()
        p.header = msg.header
        p.pose.position.x = float(float(tx) * float(step))
        p.pose.position.y = float(float(ty) * (float(step) ** 1.3))
        p.pose.position.z = 0.05
        msg.poses.append(p)
    return msg


def path_from_points(points: Iterable[Point2D], frame: str, stamp, z: float) -> Path:
    msg = Path()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    for x, y in points:
        p = PoseStamped()
        p.header = msg.header
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.position.z = z
        msg.poses.append(p)
    return msg
