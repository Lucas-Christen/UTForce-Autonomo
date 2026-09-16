"""Gravador de telemetria por ciclo de controle (CSV), para analise offline do rastreamento.

Ativado pelo parametro `telemetry_csv` (caminho). Escrita bufferizada (flush a cada N linhas)
para nao penalizar o laco de 30 Hz.
"""
import csv
from typing import Optional

FIELDS = [
    't', 'x', 'y', 'yaw', 'v', 'mode', 'recovery_state',
    'target_x', 'target_y', 'kappa_target', 'kappa_real',
    'delta_ff', 'delta_fb', 'delta_cmd', 'delta_meas', 'yaw_err',
    'ay', 'ax', 'wz', 'kus', 'final_speed', 'e_lat',
    'zone_front_min', 'n_left', 'n_right', 'n_hazards',
]


class TelemetryRecorder:
    def __init__(self, path: Optional[str], flush_every: int = 30):
        self.path = path or ''
        self.enabled = bool(self.path)
        self._file = None
        self._writer = None
        self._count = 0
        self._flush_every = flush_every
        if self.enabled:
            self._file = open(self.path, 'w', newline='', encoding='utf-8')
            self._writer = csv.DictWriter(self._file, fieldnames=FIELDS)
            self._writer.writeheader()

    def record(self, **row) -> None:
        if not self.enabled:
            return
        self._writer.writerow({k: row.get(k, '') for k in FIELDS})
        self._count += 1
        if self._count % self._flush_every == 0:
            self._file.flush()

    def close(self) -> None:
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None
            self.enabled = False
