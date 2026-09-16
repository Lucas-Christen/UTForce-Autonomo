"""Autonomia do monoposto Formula Student Driverless.

Sub-pacotes:
    perception  nuvem LiDAR -> cones; anel de proximidade; memoria espacial
    planning    triangulacao de Delaunay, racing line, selecao de alvo, cronometro
    control     dinamica veicular, planejamento de velocidade, FSM anti-stuck
    viz         construcao de markers/paths para o RViz
    nodes       nos ROS 2 (orquestracao)
"""
