"""Missoes Formula Student Driverless: maquina de estados por prova.

  trackdrive   : N voltas (padrao 10) e parada controlada ate 30 m apos a linha
  autocross    : 1 volta em pista desconhecida e parada
  skidpad      : 4 passagens (2 direita, 2 esquerda) e parada
  acceleration : reta de 75 m e parada
  endurance    : sem limite de voltas (comportamento historico do piloto)

O modulo e puro: recebe eventos (volta fechada, distancia percorrida apos a linha, velocidade) e devolve o
que o piloto deve fazer (RUN / STOPPING / FINISHED).
"""
from dataclasses import dataclass
from typing import Optional


@dataclass
class MissionStatus:
    state: str                 # RUN | STOPPING | FINISHED
    laps_done: int
    laps_target: Optional[int]
    speed_cap: Optional[float] # None = sem cap; 0.0 = parar


class Mission:
    LAPS = {'trackdrive': 10, 'autocross': 1, 'skidpad': 4, 'acceleration': 0, 'endurance': None}

    def __init__(self, name: str = 'endurance', laps: Optional[int] = None, stop_distance: float = 30.0,
                 stop_decel: float = 2.0):
        if name not in self.LAPS:
            raise ValueError(f'missao desconhecida: {name}')
        self.name = name
        self.laps_target = self.LAPS[name] if laps is None else laps
        self.stop_distance = stop_distance
        self.stop_decel = stop_decel
        self.state = 'RUN'
        self.laps_done = 0
        self._stop_start_dist = None

    def on_lap_completed(self, lap_count: int) -> None:
        self.laps_done = lap_count
        if self.laps_target is not None and self.laps_target > 0 and lap_count >= self.laps_target and self.state == 'RUN':
            self.state = 'STOPPING'

    def on_distance(self, distance_travelled: float) -> None:
        """Para a prova de aceleracao: dispara a parada apos 75 m."""
        if self.name == 'acceleration' and self.state == 'RUN' and distance_travelled >= 75.0:
            self.state = 'STOPPING'

    def update(self, distance_since_trigger: float, current_v: float) -> MissionStatus:
        """distance_since_trigger: metros percorridos desde que STOPPING foi acionado."""
        if self.state == 'RUN':
            return MissionStatus('RUN', self.laps_done, self.laps_target, None)
        if self.state == 'STOPPING':
            remaining = max(0.0, self.stop_distance - distance_since_trigger)
            # velocidade que permite parar dentro do que resta, com desaceleracao stop_decel
            v_allowed = (2.0 * self.stop_decel * max(0.0, remaining - 1.0)) ** 0.5
            if abs(current_v) < 0.1 and distance_since_trigger > 0.5:
                self.state = 'FINISHED'
                return MissionStatus('FINISHED', self.laps_done, self.laps_target, 0.0)
            return MissionStatus('STOPPING', self.laps_done, self.laps_target, float(v_allowed))
        return MissionStatus('FINISHED', self.laps_done, self.laps_target, 0.0)
