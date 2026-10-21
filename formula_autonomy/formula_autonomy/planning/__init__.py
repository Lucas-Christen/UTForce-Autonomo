"""Planejamento: triangulacao de Delaunay, racing line, selecao de alvo (Pure Pursuit) e cronometro."""
from .fsd_path import FSD_AVAILABLE, FsdPathPlanner
from .lap_timer import LapEvent, LapTimer
from .mission import Mission, MissionStatus
from .racing_line_optimizer import RacingLineOptimizer
from .target_selector import (
    RacingLineFollower,
    clamp_lateral,
    constrain_to_corridor,
    estimate_upcoming_curvature,
    extrapolate_recorded_arc,
    hold_last_target,
    fallback_recorded_target,
    lookahead_cones,
    lookahead_racing,
    select_cone_target,
)
from .track_triangulator import TrackTriangulator

__all__ = [
    'FSD_AVAILABLE', 'FsdPathPlanner', 'LapEvent', 'LapTimer', 'Mission', 'MissionStatus', 'RacingLineOptimizer', 'RacingLineFollower',
    'clamp_lateral', 'constrain_to_corridor', 'estimate_upcoming_curvature', 'extrapolate_recorded_arc', 'hold_last_target', 'fallback_recorded_target', 'lookahead_cones',
    'lookahead_racing', 'select_cone_target', 'TrackTriangulator',
]
