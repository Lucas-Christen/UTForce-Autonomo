"""Deteccao de cones a partir da nuvem de pontos do LiDAR 3D (frame lidar_link).

Pipeline (identico ao lidar_callback historico):
  1. remove auto-reflexao da carroceria
  2. ROI frontal + faixa de altura dos cones (anti-solo)
  3. clusterizacao euclidiana single-pass com KD-Tree
  4. centroide, compensacao do offset do sensor e classificacao esquerda/direita pelo sinal de y
"""
from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np
from scipy.spatial import KDTree

Point2D = Tuple[float, float]


@dataclass
class ConeDetectorParams:
    # 1. caixa de auto-reflexao (frame do LiDAR)
    self_x_min: float = -1.15
    self_x_max: float = 1.65
    self_y_abs_max: float = 0.75
    # 2. ROI e altura (LiDAR a 0.98 m: solo em z=-0.98, cones entre -0.98 e -0.68)
    roi_x_min: float = 0.8
    roi_x_max: float = 12.0
    roi_y_abs_max: float = 4.5
    z_min: float = -0.93
    z_max: float = -0.63
    # 3. clusterizacao
    cluster_radius: float = 0.35
    cluster_min_points: int = 3
    cluster_max_points: int = 35
    cluster_min_dz: float = 0.05
    cluster_max_dx: float = 0.42
    cluster_max_dy: float = 0.42
    # 4. classificacao
    sensor_x_offset: float = 0.15          # LiDAR esta 0.15 m atras da origem do chassi
    hazard_x_min: float = 0.25
    hazard_x_max: float = 4.5
    hazard_y_abs_max: float = 0.90


@dataclass
class ConeDetection:
    """Resultado de um scan.

    status: 'skip'  -> nuvem vazia/so carroceria: nao alterar estado anterior
            'empty' -> ROI com < 3 pontos: limpar listas de cones locais (perigos mantidos)
            'ok'    -> listas validas
    """
    status: str
    left: List[Point2D] = field(default_factory=list)
    right: List[Point2D] = field(default_factory=list)
    frontal_hazards: List[Point2D] = field(default_factory=list)


class ConeDetector:
    def __init__(self, params: ConeDetectorParams = None):
        self.p = params or ConeDetectorParams()

    def detect(self, arr: np.ndarray) -> ConeDetection:
        """arr: (N, 3) float com colunas x, y, z no frame do LiDAR."""
        p = self.p
        if arr is None or len(arr) == 0:
            return ConeDetection('skip')

        mask_self = (arr[:, 0] >= p.self_x_min) & (arr[:, 0] <= p.self_x_max) & (np.abs(arr[:, 1]) <= p.self_y_abs_max)
        arr_clean = arr[~mask_self]
        if len(arr_clean) == 0:
            return ConeDetection('skip')

        mask_cones = (arr_clean[:, 0] > p.roi_x_min) & (arr_clean[:, 0] < p.roi_x_max) & \
                     (np.abs(arr_clean[:, 1]) < p.roi_y_abs_max) & \
                     (arr_clean[:, 2] > p.z_min) & (arr_clean[:, 2] < p.z_max)
        pts_roi = arr_clean[mask_cones]
        if len(pts_roi) < 3:
            return ConeDetection('empty')

        cones_local = self._cluster(pts_roi)

        left, right, frontal = [], [], []
        for cx_raw, cy in cones_local:
            cx = float(cx_raw) - p.sensor_x_offset
            cy = float(cy)
            if p.hazard_x_min < cx < p.hazard_x_max and abs(cy) < p.hazard_y_abs_max:
                frontal.append((cx, cy))
            if cy >= 0.0:
                left.append((cx, cy))
            else:
                right.append((cx, cy))

        return ConeDetection(
            'ok',
            left=sorted(left, key=lambda q: q[0]),
            right=sorted(right, key=lambda q: q[0]),
            frontal_hazards=sorted(frontal, key=lambda q: q[0]),
        )

    def _cluster(self, pts_roi: np.ndarray) -> List[Point2D]:
        p = self.p
        pts_2d = pts_roi[:, :2]
        tree = KDTree(pts_2d)
        visited = np.zeros(len(pts_roi), dtype=bool)
        cones = []
        for i in range(len(pts_roi)):
            if visited[i]:
                continue
            neighbors = tree.query_ball_point(pts_2d[i], p.cluster_radius)
            if len(neighbors) < p.cluster_min_points:
                continue
            cluster_indices = []
            for idx in neighbors:
                if not visited[idx]:
                    visited[idx] = True
                    cluster_indices.append(idx)
            if p.cluster_min_points <= len(cluster_indices) <= p.cluster_max_points:
                cluster_pts = pts_roi[cluster_indices]
                dz = np.ptp(cluster_pts[:, 2])
                dx = np.ptp(cluster_pts[:, 0])
                dy = np.ptp(cluster_pts[:, 1])
                if dz >= p.cluster_min_dz and dx < p.cluster_max_dx and dy < p.cluster_max_dy:
                    centroid = np.mean(cluster_pts[:, :2], axis=0)
                    cones.append((float(centroid[0]), float(centroid[1])))
        return cones
