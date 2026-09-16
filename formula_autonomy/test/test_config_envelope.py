import math

from formula_autonomy.config import FrictionEnvelope, PilotConfig
from formula_autonomy.control import VehiclePhysics
from formula_autonomy.planning import RacingLineOptimizer


def test_single_envelope_feeds_physics_and_optimizer():
    cfg = PilotConfig()
    fr = cfg.friction
    ph = VehiclePhysics(mass=cfg.vehicle.mass, wheelbase=cfg.vehicle.wheelbase, track_width=cfg.vehicle.track_width,
                        mu_base=fr.mu, safety_margin=fr.lateral_margin)
    opt = RacingLineOptimizer(a_lat_max=fr.a_lat_max, a_brake=fr.a_brake_max, a_accel=fr.a_accel_max,
                              v_min=fr.v_profile_min, v_max=fr.v_profile_max)
    assert abs(ph.a_total_max - opt.a_lat_max) < 1e-9
    assert abs(fr.a_lat_max - 1.35 * 9.81 * 0.82) < 1e-9


def test_optimizer_default_keeps_historical_envelope():
    opt = RacingLineOptimizer()
    assert abs(opt.a_lat_max - 1.10 * 9.81 * 0.65) < 1e-9


def test_envelope_speed_limit_formula():
    fr = FrictionEnvelope(mu=1.0, lateral_margin=1.0)
    assert abs(math.sqrt(fr.a_lat_max / (1.0 / 10.0)) - math.sqrt(9.81 * 10.0)) < 1e-9
