"""
Módulo de Dinâmica Veicular e Consciência Física - Formula Student Driverless (FSD)
Implementa:
1. Modelo de Círculo de Atrito de Kamm (Envelope G-G).
2. Cálculo físico de Ponto de Frenagem Antecipado (Braking Point).
3. Modulação dinâmica de Trail Braking (alívio de freio proporcional ao esterço).
4. Proteção contra saturação de esterço (Anti-Understeer Guard).
5. [A] Compensação de Gradiente de Subesterço (K_us).
6. [B] Controle em Malha Fechada da Taxa de Guinada (Yaw Rate Feedback com IMU).
7. [C] Dinâmica do Atuador de Direção com Limitador de Slew Rate.
8. [D] Modelo de Transferência Lateral de Carga nas 4 Rodas.
9. [Método 1] Estimador RLS Online para Auto-Calibração do K_us.
"""

import math

class VehiclePhysics:
    def __init__(self,
                 mass=278.0,
                 wheelbase=1.60,
                 track_width=1.22,
                 cg_height=0.25,
                 weight_dist_front=0.45,
                 mu_base=1.35,
                 safety_margin=0.82):
        """
        :param mass: Massa total do veículo com sensores (kg)
        :param wheelbase: Distância entre-eixos L (m)
        :param track_width: Bitola do veículo (m)
        :param cg_height: Altura do centro de gravidade (m)
        :param weight_dist_front: Distribuição estática de peso dianteira (45% F / 55% R)
        :param mu_base: Coeficiente de atrito pneu-solo estimado (slick de corrida)
        :param safety_margin: Fator de segurança operacional (0.82 = 82% do limite)
        """
        self.m = float(mass)
        self.L = float(wheelbase)
        self.tw = float(track_width)
        self.h_cg = float(cg_height)
        self.g = 9.81

        self.lf = self.L * (1.0 - weight_dist_front)  # ~0.88m do CG ao eixo dianteiro
        self.lr = self.L * weight_dist_front         # ~0.72m do CG ao eixo traseiro

        # Cargas estáticas por eixo (N)
        self.Fzf_0 = self.m * self.g * (self.lr / self.L)  # ~1227 N dianteiro total
        self.Fzr_0 = self.m * self.g * (self.lf / self.L)  # ~1500 N traseiro total

        self.mu_base = float(mu_base)
        self.safety_margin = float(safety_margin)
        self.mu_current = float(mu_base)

        # Limite físico de aceleração combinada permitida (G-G)
        self.a_total_max = self.mu_current * self.g * self.safety_margin  # ~10.86 m/s^2 (~1.11 G)

        # Estado inercial instantâneo (via IMU)
        self.ax_imu = 0.0
        self.ay_imu = 0.0
        self.wz_imu = 0.0
        self.g_total_imu = 0.0
        self.friction_utilization = 0.0

        # =========================================================
        # [A] Gradiente de Subesterço (K_us)
        # Valor nominal inicial: 0.0032 rad/(m/s^2) ~= 1.8 deg/G
        # =========================================================
        self.K_us = 0.0032
        self.K_us_calibrated = False

        # =========================================================
        # [B] Controlador em Malha Fechada de Guinada (Yaw Rate PD)
        # =========================================================
        self.kp_yaw = 0.35   # rad de volante por rad/s de erro de guinada
        self.kd_yaw = 0.035  # amortecimento de derivada
        self.prev_yaw_error = 0.0
        self.last_yaw_error = 0.0

        # =========================================================
        # [C] Dinâmica do Atuador da Caixa de Direção (Slew Rate)
        # 450 deg/s ~= 7.85 rad/s
        # =========================================================
        self.steer_slew_rate = 7.85
        self.last_cmd_steer = 0.0
        # Compensacao de avanco (lead) do atuador: delta_cmd = delta_des + tau * d(delta_des)/dt.
        # Telemetria de 2026-09-16 mediu ~0.6 s de atraso entre comando e angulo medido no Gazebo.
        self.steer_lead_time = 0.0
        # Passa-baixa de 1a ordem na derivada do lead (s; 0 = sem filtro). Sem ele o termo amplifica o
        # ruido ciclo a ciclo do delta desejado (sobretudo do delta_fb via IMU): em 2026-10-21, lead 0.3 s
        # sem filtro piorou e_lat p95 de 0.48 para 0.61 m e triplicou a saturacao do feedback de guinada.
        self.steer_lead_filter_tau = 0.15
        self._prev_delta_desired = 0.0
        self._d_delta_filt = 0.0

        # =========================================================
        # [D] Cargas instantâneas nas 4 rodas
        # =========================================================
        self.wheel_loads = {
            'fl': self.Fzf_0 / 2.0,
            'fr': self.Fzf_0 / 2.0,
            'rl': self.Fzr_0 / 2.0,
            'rr': self.Fzr_0 / 2.0
        }

        # =========================================================
        # [Método 1] Estimador RLS Online de Calibração
        # =========================================================
        self.calib_sum_ay_sq = 0.0
        self.calib_sum_ay_delta = 0.0
        self.calib_samples_count = 0

    def update_imu(self, ax, ay, wz, current_v):
        """
        Atualiza o estado inercial a partir da telemetria da IMU.
        """
        self.ax_imu = float(ax)
        self.ay_imu = float(ay)
        self.wz_imu = float(wz)

        a_comb = math.hypot(self.ax_imu, self.ay_imu)
        self.g_total_imu = a_comb / self.g
        self.friction_utilization = min(1.0, a_comb / max(1.0, self.a_total_max))

        # Atualiza transferência de carga das 4 rodas com a aceleração medida
        self.compute_wheel_loads(self.ay_imu, self.ax_imu)

    # -------------------------------------------------------------------------
    # [D] Modelo de Transferência Lateral e Longitudinal de Carga
    # -------------------------------------------------------------------------
    def compute_wheel_loads(self, ay, ax=0.0):
        """
        Calcula as cargas verticais instantâneas (F_z em Newtons) nas 4 rodas:
        - Dianteira Esquerda (FL), Dianteira Direita (FR)
        - Traseira Esquerda (RL), Traseira Direita (RR)
        """
        ay_val = float(ay)
        ax_val = float(ax)

        # Transferência longitudinal de carga (frenagem joga peso para frente)
        delta_fzl = self.m * ax_val * (self.h_cg / self.L)
        fzf_dynamic = self.Fzf_0 - delta_fzl
        fzr_dynamic = self.Fzr_0 + delta_fzl

        # Transferência lateral de carga (curva joga peso para roda externa)
        delta_fzt = self.m * ay_val * (self.h_cg / self.tw)
        delta_fzt_front = delta_fzt * (self.lr / self.L)
        delta_fzt_rear = delta_fzt * (self.lf / self.L)

        # Cargas individuais (nunca negativas, mínimo 10N de contato residual)
        f_fl = max(10.0, (fzf_dynamic / 2.0) - delta_fzt_front)
        f_fr = max(10.0, (fzf_dynamic / 2.0) + delta_fzt_front)
        f_rl = max(10.0, (fzr_dynamic / 2.0) - delta_fzt_rear)
        f_rr = max(10.0, (fzr_dynamic / 2.0) + delta_fzt_rear)

        self.wheel_loads = {
            'fl': float(f_fl),
            'fr': float(f_fr),
            'rl': float(f_rl),
            'rr': float(f_rr)
        }
        return self.wheel_loads

    # -------------------------------------------------------------------------
    # [A, B, C] Pipeline de Esterçamento Dinâmico Completo
    # -------------------------------------------------------------------------
    def compute_dynamic_steering(self, target_curvature, current_v, steer_current, wz_imu, dt=0.033):
        """
        Executa a síntese de esterço integrando:
        [A] Feedforward com Gradiente de Subesterço: delta_ff = atan(L*kappa) + K_us * a_y
        [B] Feedback em Malha Fechada da Taxa de Guinada: delta_fb = Kp*e_w + Kd*de_w/dt
        [C] Limitador de Slew Rate do Atuador da Direção: d_delta/dt <= 450 deg/s
        :return: (steer_cmd, steer_ff, steer_fb, yaw_error)
        """
        vc = max(0.2, abs(float(current_v)))
        k = float(target_curvature)
        dt = max(0.005, min(0.1, float(dt)))

        # 1. Ângulo Cinemático Base (Ackermann de baixa velocidade)
        delta_kin = math.atan(self.L * k)

        # [A] Parcela Dinâmica de Subesterço:
        # a_y_teorico = v^2 * kappa
        ay_theoretical = (vc ** 2) * k
        delta_understeer = self.K_us * ay_theoretical

        # Feedforward Total (Geometria + Deformação Dinâmica dos Pneus)
        delta_ff = delta_kin + delta_understeer

        # [B] Malha Fechada de Guinada (Yaw Rate Tracking via IMU):
        # Taxa de rotação teórica do chassi: w_target = v * kappa
        w_target = vc * k
        w_actual = float(wz_imu)
        yaw_error = w_target - w_actual
        self.last_yaw_error = yaw_error

        # Derivada do erro de guinada
        d_yaw_error = (yaw_error - self.prev_yaw_error) / dt
        self.prev_yaw_error = yaw_error

        # Correção proporcional-derivativa no volante
        delta_fb = self.kp_yaw * yaw_error + self.kd_yaw * d_yaw_error
        # Limita a autoridade do feedback corretivo a +/- 0.12 rad (~7 graus) para manter estabilidade
        delta_fb = max(-0.12, min(0.12, delta_fb))

        # Soma Feedforward + Feedback
        delta_desired = delta_ff + delta_fb

        # Proteção Física Anti-Understeer (limita esterço antes da saturação do pneu)
        delta_limit = self.get_steering_saturation_limit(vc)
        delta_desired = max(-delta_limit, min(delta_limit, delta_desired))

        # [E] Compensacao de avanco do atuador (opcional): antecipa a variacao do esterco desejado
        if self.steer_lead_time > 0.0:
            d_delta = (delta_desired - self._prev_delta_desired) / dt
            d_delta = max(-self.steer_slew_rate, min(self.steer_slew_rate, d_delta))
            alpha = dt / (self.steer_lead_filter_tau + dt) if self.steer_lead_filter_tau > 0.0 else 1.0
            self._d_delta_filt += alpha * (d_delta - self._d_delta_filt)
            self._prev_delta_desired = delta_desired
            delta_desired = max(-delta_limit, min(delta_limit,
                                                  delta_desired + self.steer_lead_time * self._d_delta_filt))
        else:
            self._prev_delta_desired = delta_desired
            self._d_delta_filt = 0.0

        # [C] Limitador de Slew Rate do Atuador da Direção:
        # O motor do volante move no máximo self.steer_slew_rate rad/s
        max_delta_change = self.steer_slew_rate * dt
        steer_diff = delta_desired - self.last_cmd_steer
        steer_clamped_diff = max(-max_delta_change, min(max_delta_change, steer_diff))

        steer_cmd = self.last_cmd_steer + steer_clamped_diff
        self.last_cmd_steer = steer_cmd

        return float(steer_cmd), float(delta_ff), float(delta_fb), float(yaw_error)

    # -------------------------------------------------------------------------
    # [Método 1] Auto-Calibração Online de K_us (Identificação de Sistema)
    # -------------------------------------------------------------------------
    def update_calibration_sample(self, ay_imu, wz_imu, target_curvature, current_v, steer_applied,
                                  mode='tracking_trim'):
        """
        Alimenta o estimador de minimos quadrados do gradiente K_us (rad por m/s^2 de a_y).

        Modelo: delta_medido = atan(L * kappa_ref) + K_us * a_y, com delta_medido o angulo REAL das rodas.
        mode='tracking_trim' (padrao): kappa_ref = curvatura ALVO do Pure Pursuit. K_us passa a ser um
            "trim" de rastreamento: quanto volante extra, por a_y, o carro precisou para seguir o alvo.
            Absorve atrasos do atuador/plugin e escorregamento. E o que mantem o piloto na pista:
            A/B de 2026-09-16 -> 0 anti-stuck e melhor volta 46,8 s.
        mode='vehicle': kappa_ref = wz_imu / v (curvatura REALIZADA). Identifica o veiculo puro. No
            Gazebo/DART converge para ~0,3 graus/G e o rastreamento piora (12-16 anti-stuck por corrida) -
            mecanismo ainda nao explicado; mantido para estudo.
        """
        vc = abs(float(current_v))
        ay = float(ay_imu)
        wz = float(wz_imu)
        steer = float(steer_applied)

        # Criterios de amostra valida (curva estavel, sem manobra de re ou parada):
        # 1. Velocidade suficiente (> 5.4 km/h)
        # 2. Forca lateral mensuravel (|ay| > 1.2 m/s^2)
        # 3. Concordancia de sentido entre esterco, forca lateral e guinada
        if vc < 1.5 or abs(ay) < 1.2 or (ay * steer) < 0.0:
            return
        if mode == 'vehicle':
            if (wz * steer) < 0.0:
                return
            kappa_ref = wz / max(vc, 0.2)
        else:
            kappa_ref = float(target_curvature)
        delta_kin = math.atan(self.L * kappa_ref)
        # Diferenca que precisa ser explicada pelo subesterco: delta_dynamic = K_us * ay
        delta_dynamic = steer - delta_kin

        # Acumulador dos Minimos Quadrados
        self.calib_sum_ay_sq += ay ** 2
        self.calib_sum_ay_delta += ay * delta_dynamic
        self.calib_samples_count += 1

        # A partir de 15 amostras estaveis, atualiza a estimativa de K_us suavemente
        if self.calib_samples_count >= 15 and self.calib_sum_ay_sq > 1.0:
            estimated_kus = self.calib_sum_ay_delta / self.calib_sum_ay_sq
            # Faixa fisica aceitavel para carros Formula Student (0.3 a 6.9 deg/G)
            # 1 deg/G = 0.00178 rad/(m/s^2) -> faixa [0.0005, 0.0120]
            estimated_kus = max(0.0005, min(0.0120, estimated_kus))
            # Filtro passa-baixa de aprendizado
            self.K_us = 0.92 * self.K_us + 0.08 * estimated_kus

    def finalize_calibration(self):
        """
        Finaliza a calibração da Volta 1 e congela o K_us aprendido.
        Retorna: (K_us_rad, K_us_deg_G, num_amostras)
        """
        self.K_us_calibrated = True
        kus_deg_g = self.K_us * self.g * (180.0 / math.pi)
        return float(self.K_us), float(kus_deg_g), int(self.calib_samples_count)

    # -------------------------------------------------------------------------
    # Métodos de Aderência e Frenagem (Envelope G-G e Trail Braking)
    # -------------------------------------------------------------------------
    def get_corner_speed_limit(self, curvature):
        """
        Calcula a velocidade máxima que a aderência lateral dos pneus sustenta para uma dada curvatura.
        """
        k = abs(float(curvature))
        if k < 1e-4:
            return 25.0  # Reta livre

        v_limit = math.sqrt(self.a_total_max / k)
        return max(1.2, v_limit)

    def calculate_braking_distance(self, v_current, v_target, max_decel=None):
        """
        Calcula a distância em metros necessária para reduzir de v_current até v_target.
        """
        vc = max(0.0, float(v_current))
        vt = max(0.0, float(v_target))
        if vc <= vt:
            return 0.0

        if max_decel is None:
            a_b = self.a_total_max * 0.70
        else:
            a_b = max(1.0, float(max_decel))

        t_reaction = 0.08
        d_brake = (vc**2 - vt**2) / (2.0 * a_b)
        d_react = vc * t_reaction

        return float(d_brake + d_react)

    def compute_trail_braking(self, v_current, target_corner_v, distance_to_corner, steer_angle, dt=0.033):
        """
        Calcula a velocidade comandada aplicando Trail Braking e Círculo de Kamm.
        """
        vc = float(v_current)
        vt = float(target_corner_v)
        dist = max(0.05, float(distance_to_corner))
        steer = abs(float(steer_angle))

        kappa_current = math.tan(steer) / self.L
        ay_current = (vc**2) * kappa_current

        ay_clamped = min(self.a_total_max * 0.98, ay_current)
        ax_brake_available = math.sqrt(max(0.0, self.a_total_max**2 - ay_clamped**2))
        ax_brake_available = max(0.8, ax_brake_available)

        d_needed = self.calculate_braking_distance(vc, vt, max_decel=ax_brake_available)

        if vc <= vt:
            return vc, "TRAÇÃO / MANUTENÇÃO", 0.0

        if dist <= d_needed:
            a_req = (vc**2 - vt**2) / (2.0 * dist)
            a_applied = min(a_req, ax_brake_available)
            v_new = max(vt, vc - a_applied * dt)

            if steer > 0.08:
                status = f"TRAIL BRAKING ({a_applied/self.g:.2f}G freio | {ay_current/self.g:.2f}G lat)"
            else:
                status = f"FRENAGEM RETILÍNEA ({a_applied/self.g:.2f}G)"

            return float(v_new), status, float(a_applied)
        else:
            return vc, "ACELERAÇÃO EM RETA", 0.0

    def get_steering_saturation_limit(self, v_current):
        """
        Anti-Understeer Guard: Limita o esterço dianteiro antes da saturação do pneu.
        """
        vc = max(1.0, abs(float(v_current)))
        kappa_max = self.a_total_max / (vc**2)
        delta_kinematic_max = math.atan(self.L * kappa_max)
        delta_dynamic_max = delta_kinematic_max + 0.10
        return min(0.44, max(0.12, delta_dynamic_max))
