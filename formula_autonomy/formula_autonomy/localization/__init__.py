"""Localizacao: mapa de landmarks (cones) e correcao de pose por alinhamento rigido.

O filtro odometria+IMU(+GNSS) e o `ekf_node` do robot_localization (formula_gazebo/config/ekf*.yaml).
No modo `landmark_output: ekf` (P9) a correcao por landmarks vira uma medida de pose fundida no ekf_global.
"""
from .landmark_map import Landmark, LandmarkMap
from .pose_correction import (
    Correction,
    adaptive_gate,
    apply_correction_to_pose,
    associate_and_correct,
    landmark_pose_measurement,
    umeyama_2d,
)

__all__ = ['Landmark', 'LandmarkMap', 'Correction', 'adaptive_gate', 'apply_correction_to_pose',
           'associate_and_correct', 'landmark_pose_measurement', 'umeyama_2d']
