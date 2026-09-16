"""Controle: dinamica veicular, planejamento de velocidade e FSM de recuperacao (anti-stuck)."""
from .recovery_fsm import RecoveryFSM, RecoveryStep
from .speed_planner import SpeedPlan, apply_proximity_braking, describe_driving_state, plan_speed
from .vehicle_physics import VehiclePhysics

__all__ = [
    'RecoveryFSM', 'RecoveryStep', 'SpeedPlan', 'apply_proximity_braking',
    'describe_driving_state', 'plan_speed', 'VehiclePhysics',
]
