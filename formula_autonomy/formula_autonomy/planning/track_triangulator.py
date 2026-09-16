"""
Módulo de Triangulação de Delaunay para Pistas de Fórmula Student Driverless (FSD)
Calcula a malha topológica do circuito a partir de cones azuis (esquerda) e amarelos (direita).
Extrai arestas transversais, pontos médios (centerline) e largura real da pista.
"""

import numpy as np
from scipy.spatial import Delaunay
import math

class TrackTriangulator:
    def __init__(self, min_track_width=2.0, max_track_width=5.5, max_boundary_edge=6.5):
        """
        :param min_track_width: Largura mínima admissível da pista (em metros)
        :param max_track_width: Largura máxima admissível da pista (em metros)
        :param max_boundary_edge: Comprimento máximo para arestas de borda (azul-azul, amarelo-amarelo)
        """
        self.min_track_width = float(min_track_width)
        self.max_track_width = float(max_track_width)
        self.max_boundary_edge = float(max_boundary_edge)

    def triangulate(self, left_cones, right_cones):
        """
        Executa a triangulação de Delaunay em 2D.
        :param left_cones: Lista ou array de tuplas/listas (x, y) de cones azuis (esquerda)
        :param right_cones: Lista ou array de tuplas/listas (x, y) de cones amarelos (direita)
        :return: (centerline_pts, track_widths, cross_edges, left_edges, right_edges)
        """
        nl = len(left_cones)
        nr = len(right_cones)

        # Delaunay necessita de pelo menos 3 pontos no total e cones em ambos os lados
        if nl == 0 or nr == 0 or (nl + nr) < 3:
            return [], [], [], [], []

        l_arr = np.array(left_cones, dtype=np.float64)[:, :2]
        r_arr = np.array(right_cones, dtype=np.float64)[:, :2]

        pts = np.vstack([l_arr, r_arr])
        # Rótulos: 0 = esquerda (azul), 1 = direita (amarelo)
        labels = np.array([0] * nl + [1] * nr, dtype=np.int32)

        try:
            tri = Delaunay(pts)
        except Exception:
            return [], [], [], [], []

        # Extrai todas as arestas únicas dos triângulos
        edge_set = set()
        for simplex in tri.simplices:
            for i in range(3):
                u, v = int(simplex[i]), int(simplex[(i + 1) % 3])
                if u > v:
                    u, v = v, u
                edge_set.add((u, v))

        cross_edges = []
        left_edges = []
        right_edges = []
        midpoint_data = []

        for u, v in edge_set:
            p1 = pts[u]
            p2 = pts[v]
            dist = float(np.linalg.norm(p1 - p2))

            lbl1, lbl2 = labels[u], labels[v]

            if lbl1 != lbl2:
                # Aresta transversal cruzando a pista (Azul <-> Amarelo)
                if self.min_track_width <= dist <= self.max_track_width:
                    mid = (p1 + p2) / 2.0
                    cross_edges.append((p1, p2, dist))
                    midpoint_data.append((float(mid[0]), float(mid[1]), dist))
            elif lbl1 == 0 and lbl2 == 0:
                # Borda esquerda (Azul <-> Azul)
                if dist <= self.max_boundary_edge:
                    left_edges.append((p1, p2))
            elif lbl1 == 1 and lbl2 == 1:
                # Borda direita (Amarelo <-> Amarelo)
                if dist <= self.max_boundary_edge:
                    right_edges.append((p1, p2))

        if len(midpoint_data) == 0:
            return [], [], cross_edges, left_edges, right_edges

        # Ordena os pontos médios pelo avanço longitudinal no referencial do carro (+X)
        midpoint_data.sort(key=lambda m: m[0])

        # Remove pontos duplicados ou muito próximos (< 0.35m)
        filtered_midpoints = []
        filtered_widths = []
        for mx, my, w in midpoint_data:
            if len(filtered_midpoints) == 0:
                filtered_midpoints.append((mx, my))
                filtered_widths.append(w)
            else:
                last_x, last_y = filtered_midpoints[-1]
                if math.hypot(mx - last_x, my - last_y) >= 0.35:
                    filtered_midpoints.append((mx, my))
                    filtered_widths.append(w)

        # Gera uma spline suave ao longo dos pontos médios
        smooth_centerline = self.smooth_path(filtered_midpoints)

        return smooth_centerline, filtered_widths, cross_edges, left_edges, right_edges

    def smooth_path(self, points, num_samples=25):
        """
        Gera uma interpolação paramétrica suave através dos pontos médios.
        """
        if len(points) < 2:
            return points

        pts = np.array(points, dtype=np.float64)
        if len(pts) == 2:
            steps = np.linspace(0.0, 1.0, 8)
            interp_x = pts[0, 0] + steps * (pts[1, 0] - pts[0, 0])
            interp_y = pts[0, 1] + steps * (pts[1, 1] - pts[0, 1])
            return list(zip(interp_x.tolist(), interp_y.tolist()))

        diffs = np.diff(pts, axis=0)
        dists = np.linalg.norm(diffs, axis=1)
        cum_dist = np.insert(np.cumsum(dists), 0, 0.0)
        total_len = cum_dist[-1]

        if total_len < 0.2:
            return points

        sample_dists = np.linspace(0.0, total_len, max(num_samples, len(points) * 3))
        smooth_x = np.interp(sample_dists, cum_dist, pts[:, 0])
        smooth_y = np.interp(sample_dists, cum_dist, pts[:, 1])

        return list(zip(smooth_x.tolist(), smooth_y.tolist()))
