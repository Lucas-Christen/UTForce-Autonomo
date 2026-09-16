"""Localizacao: mapa de landmarks (cones) e correcao de pose por alinhamento rigido.

O filtro odometria+IMU e o `ekf_node` do robot_localization (formula_gazebo/config/ekf.yaml).
"""
from .landmark_map import Landmark, LandmarkMap
from .pose_correction import associate_and_correct, umeyama_2d

__all__ = ['Landmark', 'LandmarkMap', 'associate_and_correct', 'umeyama_2d']
