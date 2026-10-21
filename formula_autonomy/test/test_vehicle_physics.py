import math

from formula_autonomy.control import VehiclePhysics


def make():
    return VehiclePhysics(mass=278.0, wheelbase=1.60, track_width=1.22, mu_base=1.35, safety_margin=0.82)


def test_static_loads_and_envelope():
    ph = make()
    assert abs(ph.a_total_max - 1.35 * 9.81 * 0.82) < 1e-9
    assert abs(ph.Fzf_0 + ph.Fzr_0 - 278.0 * 9.81) < 1e-6
    assert ph.Fzr_0 > ph.Fzf_0                 # 55 % atras


def test_lateral_load_transfer_direction():
    ph = make()
    loads = ph.compute_wheel_loads(ay=5.0, ax=0.0)   # curva a esquerda carrega rodas direitas
    assert loads['fr'] > loads['fl'] and loads['rr'] > loads['rl']
    loads = ph.compute_wheel_loads(ay=0.0, ax=-5.0)  # frenagem carrega dianteira
    assert loads['fl'] + loads['fr'] > ph.Fzf_0


def test_corner_speed_limit_and_braking_distance():
    ph = make()
    assert ph.get_corner_speed_limit(0.0) == 25.0
    v = ph.get_corner_speed_limit(1.0 / 12.0)
    assert abs(v - math.sqrt(ph.a_total_max * 12.0)) < 1e-9
    assert ph.calculate_braking_distance(5.0, 5.0) == 0.0
    assert ph.calculate_braking_distance(5.0, 2.0) > 0.0


def test_dynamic_steering_respects_slew_rate():
    ph = make()
    dt = 0.033
    steer, ff, fb, err = ph.compute_dynamic_steering(target_curvature=0.4, current_v=3.0, steer_current=0.0,
                                                     wz_imu=0.0, dt=dt)
    assert abs(steer) <= ph.steer_slew_rate * dt + 1e-9
    assert ff > 0.0


def test_kus_calibration_learns_positive_gradient():
    """O veiculo executa kappa_real (medido via wz = v*kappa_real) com esterco
    delta = atan(L*kappa_real) + K_us*a_y. O estimador deve recuperar K_us mesmo que o alvo do
    controlador (target_curvature) seja diferente do realizado."""
    ph = make()
    true_kus = 0.004
    k_real, v = 0.2, 3.0
    ay = v * v * k_real                 # 1.8 m/s^2 > limiar de 1.2 da amostra valida
    wz = v * k_real
    delta = math.atan(ph.L * k_real) + true_kus * ay
    for _ in range(200):
        ph.update_calibration_sample(ay_imu=ay, wz_imu=wz, target_curvature=0.35, current_v=v, steer_applied=delta,
                                     mode='vehicle')
    kus, kus_deg_g, n = ph.finalize_calibration()
    assert n == 200
    assert abs(kus - true_kus) < 2e-4
    assert ph.K_us_calibrated


def test_kus_tracking_trim_uses_target_curvature():
    """Modo padrao: K_us explica a diferenca entre esterco medido e o cinematico do ALVO."""
    ph = make()
    k_target, v = 0.2, 3.0
    ay = v * v * k_target
    trim = 0.006
    delta = math.atan(ph.L * k_target) + trim * ay
    for _ in range(200):
        ph.update_calibration_sample(ay_imu=ay, wz_imu=0.0, target_curvature=k_target, current_v=v,
                                     steer_applied=delta)          # wz ignorado neste modo
    kus, _, n = ph.finalize_calibration()
    assert n == 200 and abs(kus - trim) < 2e-4


def test_kus_calibration_rejects_inconsistent_samples():
    ph = make()
    ph.update_calibration_sample(ay_imu=1.8, wz_imu=-0.6, target_curvature=0.2, current_v=3.0, steer_applied=0.3,
                                 mode='vehicle')                                                                # guinada oposta
    ph.update_calibration_sample(ay_imu=0.5, wz_imu=0.6, target_curvature=0.2, current_v=3.0, steer_applied=0.3)   # |ay| baixo
    ph.update_calibration_sample(ay_imu=1.8, wz_imu=0.6, target_curvature=0.2, current_v=1.0, steer_applied=0.3)   # lento
    assert ph.calib_samples_count == 0


def test_trail_braking_reduces_speed_when_close():
    ph = make()
    v_new, status, a = ph.compute_trail_braking(v_current=6.0, target_corner_v=2.0, distance_to_corner=1.0,
                                                steer_angle=0.0)
    assert v_new < 6.0 and a > 0.0 and 'FRENAGEM' in status
    v_same, status, a = ph.compute_trail_braking(6.0, 2.0, 100.0, 0.0)
    assert v_same == 6.0 and a == 0.0


def test_steer_lead_compensation_anticipates_ramp():
    ph_ref, ph_lead = make(), make()
    ph_lead.steer_lead_time = 0.3
    ph_ref.steer_slew_rate = ph_lead.steer_slew_rate = 100.0     # sem limite de slew para isolar o efeito
    out_ref, out_lead = [], []
    for i in range(20):
        k = 0.02 * i                                              # rampa de curvatura
        out_ref.append(ph_ref.compute_dynamic_steering(k, 3.0, 0.0, 3.0 * k, dt=0.033)[0])
        out_lead.append(ph_lead.compute_dynamic_steering(k, 3.0, 0.0, 3.0 * k, dt=0.033)[0])
    assert out_lead[5] > out_ref[5] and out_lead[15] >= out_ref[15]     # avanca durante a rampa (saturam em 0.44 no fim)
    ph0 = make()
    ph0.steer_lead_time = 0.0
    a = ph0.compute_dynamic_steering(0.1, 3.0, 0.0, 0.3, dt=0.033)[0]
    b = make().compute_dynamic_steering(0.1, 3.0, 0.0, 0.3, dt=0.033)[0]
    assert a == b                                                  # desligado = comportamento identico


def test_steer_lead_filter_attenuates_cycle_noise():
    def run(tau):
        ph = make()
        ph.steer_lead_time = 0.3
        ph.steer_lead_filter_tau = tau
        ph.steer_slew_rate = 100.0
        out = []
        for i in range(60):
            wz = 0.3 + (0.01 if i % 2 else -0.01)                   # ruido de IMU alternando a cada ciclo
            out.append(ph.compute_dynamic_steering(0.1, 3.0, 0.0, wz, dt=0.033)[0])
        tail = out[20:]
        return max(abs(b - a) for a, b in zip(tail, tail[1:]))      # pior salto ciclo a ciclo
    assert run(0.15) < 0.5 * run(0.0)                              # filtro corta o ruido amplificado pelo lead
