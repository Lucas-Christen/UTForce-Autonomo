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


    def ground_point(self, u: float, v: float, ground_z: float) -> Optional[Tuple[float, float]]:
        """Pixel (u, v) que toca o solo (z = ground_z no frame do LiDAR) -> (x, y) no frame do LiDAR; None acima do horizonte."""
        cx, cy, cz = self.cam_from_lidar_xyz
        dz = cz - ground_z                                      # altura da camera acima do solo
        dv = v - self.height / 2.0
        if dv <= 0.5 or dz <= 0.0:
            return None
        xc = self.fx * dz / dv
        yc = -(u - self.width / 2.0) * xc / self.fx
        return xc + cx, yc + cy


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


def classify_roi(hsv_roi: np.ndarray, min_colored_frac: float = 0.04,
                 min_colored_px: int = 6) -> Tuple[Optional[str], float]:
    """Cor dominante e confianca = fracao dos pixels COLORIDOS (em alguma faixa) que sao da classe vencedora.

    O cone e um triangulo dentro de uma caixa retangular: asfalto e ceu (sem saturacao) ocupam boa parte da
    caixa e nao devem diluir a confianca. Exige um minimo de pixels coloridos para nao decidir com ruido.
    """
    if hsv_roi.size == 0:
        return None, 0.0
    h, s, v = hsv_roi[..., 0], hsv_roi[..., 1], hsv_roi[..., 2]
    counts: Dict[str, int] = {}
    for name, ((h0, h1), s_min, v_min) in HSV_RANGES.items():
        counts[name] = int(((h >= h0) & (h <= h1) & (s >= s_min) & (v >= v_min)).sum())
    colored = sum(counts.values())
    if colored < max(min_colored_px, min_colored_frac * h.size):
        return None, 0.0
    best = max(counts, key=counts.get)
    return best, counts[best] / colored


class ConeColorClassifier:
    def __init__(self, cam: CameraModel = None, cone_height: float = 0.30, min_confidence: float = 0.7,
                 roi_width_ratio: float = 1.2):
        self.cam = cam or CameraModel()
        self.cone_height = cone_height
        self.min_confidence = min_confidence
        self.roi_width_ratio = roi_width_ratio   # meia-largura / meia-altura da caixa (folga p/ desalinhamento)

    def classify(self, image_bgr: np.ndarray, cones_lidar: Sequence[Point2D], ground_z: float = -0.98,
                 hsv: Optional[np.ndarray] = None) -> List[dict]:
        """Para cada centroide (x, y) no frame do LiDAR devolve {'color', 'confidence', 'uv'} (color=None se sem dados)."""
        if hsv is None:
            hsv = bgr_to_hsv(image_bgr)
        out = []
        for (x, y) in cones_lidar:
            proj = self.cam.project(x, y, ground_z + self.cone_height / 2.0)
            if proj is None:
                out.append({'color': None, 'confidence': 0.0, 'uv': None})
                continue
            u, v, depth = proj
            half_h = max(3, int(self.cam.fx * (self.cone_height / 2.0) / depth))
            half_w = max(3, int(half_h * self.roi_width_ratio))
            u0, u1 = int(max(0, u - half_w)), int(min(self.cam.width, u + half_w))
            v0, v1 = int(max(0, v - half_h)), int(min(self.cam.height, v + half_h))
            color, conf = classify_roi(hsv[v0:v1, u0:u1])
            if conf < self.min_confidence:
                color = None
            out.append({'color': color, 'confidence': conf, 'uv': (u, v)})
        return out


def detect_cone_blobs(image_bgr: np.ndarray, cam: CameraModel, ground_z: float = -0.98,
                      min_px: int = 12, max_range: float = 15.0,
                      hsv: Optional[np.ndarray] = None) -> List[dict]:
    """Detecta cones pela cor na imagem inteira (alem do alcance do LiDAR) e estima a posicao no solo.

    Cada mancha conexa de uma cor vira {'color', 'x', 'y', 'px'} no frame do LiDAR. A distancia vem da base
    da mancha (camera de altura conhecida, solo plano). Serve para dar cor aos cones ANTES de o LiDAR os
    detectar; a posicao e grosseira (~10 % da distancia) e so e usada para associar o voto ao cone do mapa.
    """
    from scipy import ndimage
    if hsv is None:
        hsv = bgr_to_hsv(image_bgr)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    out = []
    for name, ((h0, h1), s_min, v_min) in HSV_RANGES.items():
        mask = (h >= h0) & (h <= h1) & (s >= s_min) & (v >= v_min)
        if mask.sum() < min_px:
            continue
        labels, n = ndimage.label(mask)
        for sl, idx in zip(ndimage.find_objects(labels), range(1, n + 1)):
            if sl is None:
                continue
            blob = labels[sl] == idx
            npx = int(blob.sum())
            if npx < min_px:
                continue
            rows = np.nonzero(blob.any(axis=1))[0]
            v_bottom = sl[0].start + rows[-1] + 0.5
            u_mid = sl[1].start + float(np.nonzero(blob[rows[-1]])[0].mean())
            gp = cam.ground_point(u_mid, v_bottom, ground_z)
            if gp is None or not (0.5 < gp[0] - cam.cam_from_lidar_xyz[0] < max_range):
                continue
            out.append({'color': name, 'x': gp[0], 'y': gp[1], 'px': npx})
    return out


def fuse_side(color: Optional[str], geometric_side: str) -> str:
    """Combina cor (se confiavel) com o lado geometrico: azul->left, amarelo->right, laranja/None->geometria."""
    if color == 'blue':
        return 'left'
    if color == 'yellow':
        return 'right'
    return geometric_side
