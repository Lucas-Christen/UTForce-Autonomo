"""
Otimizador de Traçado de Corrida (Racing Line Optimizer) - Formula Student Driverless
Implementa a formulação de Curvatura Mínima (Minimum Curvature Trajectory):
1. Reamostragem uniforme da linha central percorrida na Volta 1.
2. Cálculo de vetores tangentes e normais contínuos do circuito fechado.
3. Otimização (L-BFGS-B com gradiente analítico) com limites de margem de pista:
   Minimiza a curvatura ao quadrado J = sum(kappa_i^2), kappa_i = ||p_{i+1} - 2p_i + p_{i-1}|| / s_i^2,
   sujeito a: alpha_min <= alpha_i <= alpha_max.
4. Perfilador de Velocidade Dinâmica (Círculo de Tração G-G):
   - Velocidade limite de curva: v_lat = sqrt(mu * g / kappa)
   - Backward pass: frenagem ótima retropropagada (braking points)
   - Forward pass: aceleração máxima nas saídas e retas
"""

import numpy as np
from scipy.optimize import minimize
import math

class RacingLineOptimizer:
    def __init__(self, track_half_width=1.80, safety_margin=1.05, a_lat_max=None, a_brake=2.8, a_accel=1.8,
                 v_min=2.2, v_max=3.8, curvature_speed_limit_threshold=0.02, smoothing_window=1):
        self.track_half_width = track_half_width
        self.smoothing_window = int(smoothing_window)   # >1 liga a media movel da centerline gravada (pose ruidosa)
        self.safety_margin = safety_margin
        # Envelope de aderencia (compartilhado com VehiclePhysics via FrictionEnvelope); padrao historico 1.10*g*0.65
        self.a_lat_max = float(a_lat_max) if a_lat_max is not None else 1.10 * 9.81 * 0.65
        self.a_brake = float(a_brake)
        self.a_accel = float(a_accel)
        self.v_min = float(v_min)
        self.v_max = float(v_max)
        self.kappa_speed_threshold = float(curvature_speed_limit_threshold)
        # Margem de segurança lateral estrita:
        # Pista: 1.80m | Carro + rodas esterçadas: 0.83m | Folga mínima do cone: 0.22m
        # max_offset = 1.80 - 1.05 = 0.75m (impede qualquer toque no cone!)
        self.max_offset = max(0.35, track_half_width - safety_margin) # ~0.75 m

    def resample_track(self, raw_points, target_spacing=0.55):
        """
        Garante espaçamento regular ao longo de todo o circuito fechado.
        """
        pts = np.array(raw_points, dtype=np.float64)
        if len(pts) < 10:
            return pts
        # Pose ruidosa (EKF+GNSS): a media movel precisa vir ANTES da reamostragem por arco, senao o serrilhado
        # infla o comprimento de arco (392 waypoints em vez de ~220 na validacao de 2026-09-16) e fixa o ruido.
        if self.smoothing_window > 1:
            raw_step = float(np.median(np.hypot(*np.diff(pts, axis=0).T))) or target_spacing
            w_raw = int(round(self.smoothing_window * target_spacing / max(raw_step, 1e-3))) | 1
            pts = self.smooth_closed(pts, max(3, w_raw))

        # Garante fechamento do loop conectando o último ponto ao primeiro
        if np.linalg.norm(pts[-1] - pts[0]) > 0.4:
            pts = np.vstack([pts, pts[0]])

        # Distâncias acumuladas
        diffs = np.diff(pts, axis=0)
        dists = np.linalg.norm(diffs, axis=1)
        cum_dist = np.insert(np.cumsum(dists), 0, 0.0)
        total_len = cum_dist[-1]

        if total_len < 10.0:
            return pts

        n_samples = max(30, int(round(total_len / target_spacing)))
        sample_dists = np.linspace(0.0, total_len, n_samples, endpoint=False)

        resampled_x = np.interp(sample_dists, cum_dist, pts[:, 0])
        resampled_y = np.interp(sample_dists, cum_dist, pts[:, 1])
        out = np.column_stack([resampled_x, resampled_y])
        return self.smooth_closed(out, 3) if self.smoothing_window > 1 else out

    @staticmethod
    def smooth_closed(pts, window):
        """Media movel circular (janela impar) sobre a linha reamostrada: remove o ruido de pose (GNSS) da
        centerline gravada antes da otimizacao. Com 0.55 m/pt, janela 7 ~ 3.9 m."""
        pts = np.asarray(pts, dtype=np.float64)
        w = int(window) | 1
        if len(pts) < w:
            return pts
        k = np.ones(w) / w
        half = w // 2
        padded = np.vstack([pts[-half:], pts, pts[:half]])
        sx = np.convolve(padded[:, 0], k, mode='valid')
        sy = np.convolve(padded[:, 1], k, mode='valid')
        return np.column_stack([sx, sy])

    def compute_tangents_and_normals(self, pts):
        """
        Calcula vetores tangentes unitários e normais (apontando para a esquerda da pista).
        """
        n = len(pts)
        tangents = np.zeros_like(pts)
        normals = np.zeros_like(pts)

        for i in range(n):
            prev_p = pts[(i - 1) % n]
            next_p = pts[(i + 1) % n]
            t = next_p - prev_p
            norm_t = np.linalg.norm(t)
            if norm_t > 1e-6:
                t = t / norm_t
            else:
                t = np.array([1.0, 0.0])
            tangents[i] = t
            # Normal à esquerda da trajetória: (-ty, tx)
            normals[i] = np.array([-t[1], t[0]])

        return tangents, normals

    def optimize_racing_line(self, centerline_pts, smooth_weight=0.35, maxiter=2000):
        """
        Resolve o tracado de curvatura minima: alpha_i e o deslocamento lateral ao longo da normal_i.

        Custo:  J(alpha) = sum_i kappa_i^2 + lambda * sum_i (alpha_{i+1} - alpha_i)^2
        com     kappa_i = ||p_{i+1} - 2 p_i + p_{i-1}|| / s_i^2,   s_i = (|e_i| + |e_{i-1}|) / 2,
                e_i = p_{i+1} - p_i,   p_i = c_i + alpha_i n_i.

        A normalizacao por s_i^2 (espacamento REAL dos pontos deslocados) e o que torna J uma medida
        de curvatura: sem ela (v1/v2.0) o custo era proporcional ao comprimento do caminho e o
        otimizador preferia ENCURTAR a linha (cortar por dentro) em vez de suaviza-la.
        Gradiente analitico vetorizado; L-BFGS-B com limites |alpha_i| <= max_offset.
        O objetivo e quase plano perto do otimo (gradientes ~1e-3), por isso ~1.5-2 mil iteracoes
        (~0.7 s para 220 pontos): o piloto roda esta funcao em thread separada.
        """
        n = len(centerline_pts)
        if n < 15:
            return centerline_pts, np.zeros(n)

        c = np.asarray(centerline_pts, dtype=np.float64)
        _tangents, normals = self.compute_tangents_and_normals(c)
        cost_and_grad = self.build_cost_and_grad(c, normals, smooth_weight)

        bounds = [(-self.max_offset, self.max_offset)] * n
        res = minimize(
            cost_and_grad,
            np.zeros(n),
            jac=True,
            bounds=bounds,
            method='L-BFGS-B',
            options={'maxiter': int(maxiter), 'ftol': 1e-12, 'gtol': 1e-9},
        )

        opt_alpha = res.x
        opt_points = c + opt_alpha[:, None] * normals
        return opt_points, opt_alpha

    @staticmethod
    def build_cost_and_grad(c, normals, smooth_weight=0.35):
        """Devolve f(alpha) -> (custo, gradiente) para a linha central c (n x 2) e suas normais."""
        c = np.asarray(c, dtype=np.float64)
        normals = np.asarray(normals, dtype=np.float64)
        n_prev = np.roll(normals, 1, axis=0)
        n_next = np.roll(normals, -1, axis=0)
        lam = float(smooth_weight)

        def cost_and_grad(alpha):
            a_prev, a_next = np.roll(alpha, 1), np.roll(alpha, -1)
            p = c + alpha[:, None] * normals
            p_prev, p_next = np.roll(p, 1, axis=0), np.roll(p, -1, axis=0)

            e = p_next - p                              # e_i = p_{i+1} - p_i
            e_len = np.linalg.norm(e, axis=1)
            e_len = np.maximum(e_len, 1e-6)
            e_hat = e / e_len[:, None]
            e_len_prev = np.roll(e_len, 1)              # |e_{i-1}|
            e_hat_prev = np.roll(e_hat, 1, axis=0)
            s_i = 0.5 * (e_len + e_len_prev)

            d2 = p_next - 2.0 * p + p_prev
            d2_sq = np.sum(d2 ** 2, axis=1)
            inv_s2 = 1.0 / (s_i ** 2)
            kappa_sq = d2_sq * inv_s2 ** 2

            diff_alpha = a_next - alpha
            cost = np.sum(kappa_sq) + lam * np.sum(diff_alpha ** 2)

            # ---- gradiente: dJ/dalpha_j = sum_i d(kappa_i^2)/dalpha_j + suavizacao
            # kappa_i^2 = d2_sq_i / s_i^4  ->  d = (2 d2_i . dd2_i) / s_i^4 - 4 d2_sq_i / s_i^5 * ds_i
            w_d2 = 2.0 * inv_s2 ** 2                    # coeficiente de (d2_i . dd2_i/dalpha)
            w_s = -4.0 * d2_sq * inv_s2 ** 2 / s_i      # coeficiente de ds_i/dalpha

            # parte d2: alpha_j aparece em d2_{j-1} (+n_j), d2_j (-2 n_j), d2_{j+1} (+n_j)
            dot_curr = np.sum(d2 * normals, axis=1)                       # d2_j . n_j
            dot_next = np.sum(np.roll(d2, -1, axis=0) * normals, axis=1)  # d2_{j+1} . n_j
            dot_prev = np.sum(np.roll(d2, 1, axis=0) * normals, axis=1)   # d2_{j-1} . n_j
            grad_d2 = (w_d2 * (-2.0 * dot_curr)
                       + np.roll(w_d2, -1) * dot_next
                       + np.roll(w_d2, 1) * dot_prev)

            # parte s: s_i depende de |e_i| (alpha_i, alpha_{i+1}) e |e_{i-1}| (alpha_{i-1}, alpha_i)
            # d|e_i|/dalpha_{i+1} = e_hat_i . n_{i+1} ; d|e_i|/dalpha_i = -e_hat_i . n_i
            # d|e_{i-1}|/dalpha_i = e_hat_{i-1} . n_i ; d|e_{i-1}|/dalpha_{i-1} = -e_hat_{i-1} . n_{i-1}
            eh_n_next = np.sum(e_hat * n_next, axis=1)          # e_hat_i . n_{i+1}
            eh_n_curr = np.sum(e_hat * normals, axis=1)         # e_hat_i . n_i
            ehp_n_curr = np.sum(e_hat_prev * normals, axis=1)   # e_hat_{i-1} . n_i
            ehp_n_prev = np.sum(e_hat_prev * n_prev, axis=1)    # e_hat_{i-1} . n_{i-1}
            ds_dcurr = 0.5 * (-eh_n_curr + ehp_n_curr)          # ds_i/dalpha_i
            ds_dnext = 0.5 * eh_n_next                          # ds_i/dalpha_{i+1}
            ds_dprev = -0.5 * ehp_n_prev                        # ds_i/dalpha_{i-1}
            # contribuicao para alpha_j: de s_j (curr), s_{j-1} (onde j = i+1), s_{j+1} (onde j = i-1)
            grad_s = (w_s * ds_dcurr
                      + np.roll(w_s * ds_dnext, 1)
                      + np.roll(w_s * ds_dprev, -1))

            grad_smooth = 2.0 * lam * (2.0 * alpha - a_prev - a_next)
            return cost, grad_d2 + grad_s + grad_smooth

        return cost_and_grad

    def compute_curvatures(self, pts):
        """
        Calcula a curvatura discreta de Menger kappa = 1/R em cada ponto do traçado (circuito fechado).
        """
        n = len(pts)
        curvatures = np.zeros(n)
        for i in range(n):
            p_prev = pts[(i - 1) % n]
            p_curr = pts[i]
            p_next = pts[(i + 1) % n]

            d1 = np.linalg.norm(p_curr - p_prev)
            d2 = np.linalg.norm(p_next - p_curr)
            chord = np.linalg.norm(p_next - p_prev)

            v1 = p_curr - p_prev
            v2 = p_next - p_curr
            cross = abs(v1[0] * v2[1] - v1[1] * v2[0])

            if cross > 1e-4 and chord > 1e-4:
                kappa = (2.0 * cross) / (d1 * d2 * chord)     # Menger exato (ate v2.0: ~2/R)
                curvatures[i] = min(0.60, kappa)
            else:
                curvatures[i] = 0.0

        return curvatures

    def profile_velocities(self, pts, curvatures, v_min=None, v_max=None, a_brake=None, a_accel=None):
        """
        Perfilador de Velocidade FSD Baseado em Física (Círculo de Aderência G-G):
        1. Limite lateral dos pneus: v_lat = sqrt(a_lat_max / kappa)  (a_lat_max do FrictionEnvelope)
        2. Backward pass: ponto de frenagem retropropagado a partir dos ápices
        3. Forward pass: aceleração progressiva na saída das curvas
        """
        n = len(pts)
        a_lat_max = self.a_lat_max
        v_min = self.v_min if v_min is None else v_min
        v_max = self.v_max if v_max is None else v_max
        a_brake = self.a_brake if a_brake is None else a_brake
        a_accel = self.a_accel if a_accel is None else a_accel

        # 1. Velocidade limite em curva (limite de aderência estrito)
        v_corner_limit = np.zeros(n)
        for i in range(n):
            k = curvatures[i]
            if k > self.kappa_speed_threshold:
                v_limit = math.sqrt(a_lat_max / k)
                v_corner_limit[i] = max(v_min, min(v_max, v_limit))
            else:
                v_corner_limit[i] = v_max

        # Segmentos de distância entre waypoints
        ds = np.zeros(n)
        for i in range(n):
            ds[i] = np.linalg.norm(pts[(i + 1) % n] - pts[i])
            if ds[i] < 0.05:
                ds[i] = 0.50

        # 2. Backward Pass: Garante frenagem ANTES do ápice
        v_profile = np.copy(v_corner_limit)
        for _ in range(2):
            for i in range(n - 1, -1, -1):
                next_i = (i + 1) % n
                max_entry_v = math.sqrt(v_profile[next_i]**2 + 2.0 * a_brake * ds[i])
                if max_entry_v < v_profile[i]:
                    v_profile[i] = max_entry_v

        # 3. Forward Pass: Limite de aceleração do motor
        for _ in range(2):
            for i in range(n):
                prev_i = (i - 1) % n
                max_exit_v = math.sqrt(v_profile[prev_i]**2 + 2.0 * a_accel * ds[prev_i])
                if max_exit_v < v_profile[i]:
                    v_profile[i] = max_exit_v

        return v_profile

    def generate_optimal_racing_line(self, recorded_centerline):
        """
        Pipeline Completo de Otimização da Linha de Corrida:
        Retorna:
          - optimal_points: coordenadas (x, y) da Racing Line
          - target_velocities: velocidades físicas ótimas em m/s
          - curvatures: curvaturas ao longo da pista
          - offsets: deslocamento lateral de projeto de cada waypoint em relacao a centerline (m, + = esquerda)
        """
        resampled = self.resample_track(recorded_centerline, target_spacing=0.55)
        opt_points, opt_alpha = self.optimize_racing_line(resampled)
        curvatures = self.compute_curvatures(opt_points)
        velocities = self.profile_velocities(opt_points, curvatures)

        return opt_points, velocities, curvatures, np.asarray(opt_alpha, dtype=np.float64)
