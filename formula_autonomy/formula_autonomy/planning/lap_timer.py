"""Cronometro de voltas: linha de chegada = disco ao redor da pose inicial do carro, com histerese.

Ate v2.0 o disco ficava fixo na origem do mundo (0, 0); agora e definido por start(now, x, y, yaw) e a
condicao "chegando pela frente" usa a projecao no eixo longitudinal inicial (x_local > min_x).
"""
from dataclasses import dataclass
from math import cos, hypot, sin
from typing import Optional


@dataclass
class LapEvent:
    lap_count: int
    lap_duration: float
    top_speed_kmh: float


class LapTimer:
    def __init__(self, finish_radius: float = 2.5, rearm_radius: float = 5.0, min_lap_time: float = 12.0,
                 min_x: float = -1.5):
        self.finish_radius = finish_radius
        self.rearm_radius = rearm_radius
        self.min_lap_time = min_lap_time
        self.min_x = min_x

        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.lap_count = 0
        self.lap_start_time: Optional[float] = None
        self.best_lap_time = float('inf')
        self.top_speed_lap = 0.0
        self.crossed_finish_recently = True   # nao contar a largada

    def start(self, now_sec: float, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        """Inicia o cronometro e fixa a linha de chegada na pose informada."""
        self.lap_start_time = now_sec
        self.start_x, self.start_y, self.start_yaw = float(x), float(y), float(yaw)

    def track_speed(self, speed_kmh: float) -> None:
        if speed_kmh > self.top_speed_lap:
            self.top_speed_lap = speed_kmh

    def update(self, x: float, y: float, now_sec: float) -> Optional[LapEvent]:
        """Devolve LapEvent quando uma volta valida e fechada; None caso contrario."""
        dx, dy = x - self.start_x, y - self.start_y
        dist_to_start = hypot(dx, dy)
        # avanco longitudinal no frame da largada (positivo = ja passou / esta chegando pela frente)
        x_local = dx * cos(self.start_yaw) + dy * sin(self.start_yaw)
        if dist_to_start < self.finish_radius and not self.crossed_finish_recently and x_local > self.min_x:
            if self.lap_start_time is not None:
                lap_duration = now_sec - self.lap_start_time
                if lap_duration > self.min_lap_time:
                    self.lap_count += 1
                    event = LapEvent(self.lap_count, lap_duration, self.top_speed_lap)
                    self.lap_start_time = now_sec
                    self.top_speed_lap = 0.0
                    self.crossed_finish_recently = True
                    return event
        elif dist_to_start > self.rearm_radius:
            self.crossed_finish_recently = False
        return None

    def consider_record(self, lap_duration: float) -> bool:
        """Atualiza a melhor volta; True se esta volta for recorde."""
        is_record = lap_duration < self.best_lap_time
        if is_record:
            self.best_lap_time = lap_duration
        return is_record
