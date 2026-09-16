"""Classificacao de cor de cones via camera: projeta centroides (frame do LiDAR) na imagem e le HSV.

Sem ROS: recebe a imagem BGR (numpy), a pose relativa camera<-lidar e os centroides.
"""
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

Point2D = Tuple[float, float]

# Faixas HSV (OpenCV: H em [0,180), S e V em [0,255])
HSV_RANGES = {
    'blue': ((100, 130), 90, 60),
    'yellow': ((20, 38), 90, 90),
    'orange': ((5, 19), 110, 90),
}


@dataclass
class CameraModel:
    width: int = 640
    height: int = 360
    hfov: float = 1.3962634          # rad (80 graus)
    # pose da camera no frame do LiDAR (base): camera em (1.36, 0, 0.26), lidar em (-0.15, 0, 0.98)
    cam_from_lidar_xyz: Tuple[float, float, float] = (1.36 + 0.15, 0.0, 0.26 - 0.98)

    @property
    def fx(self) -> float:
        return self.width / (2.0 * math.tan(self.hfov / 2.0))

    def project(self, x: float, y: float, z: float) -> Optional[Tuple[float, float, float]]:
        """Ponto no frame do LiDAR -> (u, v, profundidade) em pixels; None se atras da camera ou fora da imagem."""
        cx, cy, cz = self.cam_from_lidar_xyz
        xc, yc, zc = x - cx, y - cy, z - cz                     # frame da camera (x frente, y esq, z cima)
        if xc <= 0.2:
            return None
        u = self.width / 2.0 - self.fx * (yc / xc)
        v = self.height / 2.0 - self.fx * (zc / xc)
        if not (0 <= u < self.width and 0 <= v < self.height):
            return None
        return float(u), float(v), float(xc)


def bgr_to_hsv(bgr: np.ndarray) -> np.ndarray:
    """Conversao BGR->HSV (convencao OpenCV) em numpy puro, para nao exigir cv2 nos testes."""
    b, g, r = bgr[..., 0].astype(float) / 255, bgr[..., 1].astype(float) / 255, bgr[..., 2].astype(float) / 255
    mx, mn = np.max(bgr, axis=-1).astype(float) / 255, np.min(bgr, axis=-1).astype(float) / 255
    diff = mx - mn + 1e-12
    h = np.zeros_like(mx)
    m_r, m_g, m_b = (mx == r), (mx == g) & ~(mx == r), (mx == b) & ~(mx == r) & ~(mx == g)
    h[m_r] = (60.0 * ((g - b) / diff))[m_r] % 360
    h[m_g] = (120.0 + 60.0 * ((b - r) / diff))[m_g]
    h[m_b] = (240.0 + 60.0 * ((r - g) / diff))[m_b]
    s = np.where(mx > 0, diff / (mx + 1e-12), 0.0)
    return np.stack([h / 2.0, s * 255.0, mx * 255.0], axis=-1)


def classify_roi(hsv_roi: np.ndarray) -> Tuple[Optional[str], float]:
    """Cor dominante e confianca (fracao de pixels na classe vencedora)."""
    if hsv_roi.size == 0:
        return None, 0.0
    h, s, v = hsv_roi[..., 0], hsv_roi[..., 1], hsv_roi[..., 2]
    scores: Dict[str, float] = {}
    for name, ((h0, h1), s_min, v_min) in HSV_RANGES.items():
        mask = (h >= h0) & (h <= h1) & (s >= s_min) & (v >= v_min)
        scores[name] = float(mask.mean())
    best = max(scores, key=scores.get)
    return (best if scores[best] > 0.0 else None), scores[best]


class ConeColorClassifier:
    def __init__(self, cam: CameraModel = None, cone_height: float = 0.30, min_confidence: float = 0.35):
        self.cam = cam or CameraModel()
        self.cone_height = cone_height
        self.min_confidence = min_confidence

    def classify(self, image_bgr: np.ndarray, cones_lidar: Sequence[Point2D], ground_z: float = -0.98) -> List[dict]:
        """Para cada centroide (x, y) no frame do LiDAR devolve {'color', 'confidence', 'uv'} (color=None se sem dados)."""
        hsv = bgr_to_hsv(image_bgr)
        out = []
        for (x, y) in cones_lidar:
            proj = self.cam.project(x, y, ground_z + self.cone_height / 2.0)
            if proj is None:
                out.append({'color': None, 'confidence': 0.0, 'uv': None})
                continue
            u, v, depth = proj
            half_h = max(3, int(self.cam.fx * (self.cone_height / 2.0) / depth))
            half_w = max(2, int(half_h * 0.6))
            u0, u1 = int(max(0, u - half_w)), int(min(self.cam.width, u + half_w))
            v0, v1 = int(max(0, v - half_h)), int(min(self.cam.height, v + half_h))
            color, conf = classify_roi(hsv[v0:v1, u0:u1])
            if conf < self.min_confidence:
                color = None
            out.append({'color': color, 'confidence': conf, 'uv': (u, v)})
        return out


def fuse_side(color: Optional[str], geometric_side: str) -> str:
    """Combina cor (se confiavel) com o lado geometrico: azul->left, amarelo->right, laranja/None->geometria."""
    if color == 'blue':
        return 'left'
    if color == 'yellow':
        return 'right'
    return geometric_side
