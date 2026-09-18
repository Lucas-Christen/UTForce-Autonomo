"""Maquina de estados anti-stuck: NORMAL -> REVERSING -> SCANNING -> CRAWLING -> NORMAL, com SAFE_STOP.

Fase 1 REVERSING : marcha re com estercamento de fuga (K-turn) e protecao do para-choque traseiro
Fase 2 SCANNING  : parada de 0.8 s com volante pre-estercado; gap finding decide o lado
Fase 3 CRAWLING  : reaceleracao cautelosa (<= 1.1 m/s) com estercamento forcado nos primeiros 0.8 s
SAFE_STOP        : apos max_attempts bloqueios no mesmo local, para o carro (analogo ao EBS) por
                   safe_stop_duration s, zera as tentativas e volta a NORMAL (nao ha operador na simulacao)
"""
import math
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

Point2D = Tuple[float, float]


@dataclass
class RecoveryStep:
    """Resultado de um passo da FSM.

    command: (linear_x, angular_z) a publicar imediatamente, encerrando o ciclo de controle
             (equivale ao `return` antecipado do control_loop historico). None = seguir fluxo normal.
    final_speed / filtered_steer: valores possivelmente ajustados pelo estado CRAWLING.
    """
    command: Optional[Tuple[float, float]]
    final_speed: float
    filtered_steer: float


class RecoveryFSM:
    REVERSE_SPEED = -1.4
    KTURN_STEER_FACTOR = 0.85

    def __init__(self, max_steer: float = 0.44, max_attempts: int = 3, safe_stop_duration: float = 5.0,
                 safe_stop_latch: bool = False):
        self.max_steer = max_steer
        self.max_attempts = max_attempts
        self.safe_stop_duration = safe_stop_duration
        self.safe_stop_latch = safe_stop_latch     # True = EBS: permanece em SAFE_STOP ate reset()
        self.hazard_bumper_gate = 1.2              # m; perigo frontal da memoria exige bumper < isso para virar "colado"
        self.state = 'NORMAL'
        self.stuck_timer_start: Optional[float] = None
        self.state_timer_start: Optional[float] = None
        self.escape_steer = 0.0
        self.stuck_attempts = 0
        self.stuck_origin_pos: Optional[Point2D] = None

    # ------------------------------------------------------------------ util
    def reset_attempts_if_far(self, x: float, y: float, radius: float = 3.5) -> None:
        if self.stuck_origin_pos is not None:
            d = math.hypot(x - self.stuck_origin_pos[0], y - self.stuck_origin_pos[1])
            if d > radius:
                self.stuck_attempts = 0
                self.stuck_origin_pos = None

    def reset(self) -> None:
        """Rearme manual (servico ~/reset_ebs): volta a NORMAL e zera tentativas."""
        self.state = 'NORMAL'
        self.stuck_attempts = 0
        self.stuck_origin_pos = None
        self.stuck_timer_start = None

    def _reverse_cmd(self) -> Tuple[float, float]:
        return self.REVERSE_SPEED, float(-self.escape_steer * self.KTURN_STEER_FACTOR)

    def _choose_escape(self, zones: Dict[str, float], with_sides: bool) -> Tuple[float, float]:
        if with_sides:
            clear_left = min(zones['FRONT_LEFT'], zones['DIAG_FL'], zones['SIDE_LEFT'])
            clear_right = min(zones['FRONT_RIGHT'], zones['DIAG_FR'], zones['SIDE_RIGHT'])
        else:
            clear_left = min(zones['FRONT_LEFT'], zones['DIAG_FL'])
            clear_right = min(zones['FRONT_RIGHT'], zones['DIAG_FR'])
        self.escape_steer = self.max_steer if clear_left >= clear_right else -self.max_steer
        return clear_left, clear_right

    def _enter_reversing(self, now: float, x: float, y: float, zones: Dict[str, float]) -> bool:
        """Inicia uma nova tentativa; False se o limite foi atingido (entra em SAFE_STOP)."""
        self.stuck_attempts += 1
        self.stuck_origin_pos = (x, y)
        self.state_timer_start = now
        if self.stuck_attempts > self.max_attempts:
            self.state = 'SAFE_STOP'
            return False
        self.state = 'REVERSING'
        self._choose_escape(zones, with_sides=False)
        return True

    # ------------------------------------------------------------------ passo
    def step(self, now: float, zones: Dict[str, float], frontal_hazards: Sequence[Point2D], current_v: float,
             final_speed: float, filtered_steer: float, x: float, y: float, logger) -> RecoveryStep:
        # SAFE_STOP: parada segura apos esgotar as tentativas
        if self.state == 'SAFE_STOP':
            if self.safe_stop_latch:
                return RecoveryStep((0.0, 0.0), 0.0, filtered_steer)
            if now - self.state_timer_start >= self.safe_stop_duration:
                self.state = 'NORMAL'
                self.stuck_attempts = 0
                self.stuck_origin_pos = None
                self.stuck_timer_start = None
                logger.warn("🟡 [SAFE_STOP] Retomando tentativas de desvencilhamento.")
            else:
                return RecoveryStep((0.0, 0.0), 0.0, filtered_steer)

        # FASE 1
        if self.state == 'REVERSING':
            elapsed = now - self.state_timer_start
            reverse_limit = min(3.2, 1.8 + 0.5 * (self.stuck_attempts - 1))
            rear_clearance = min(zones['REAR_LEFT'], zones['REAR_RIGHT'])
            if rear_clearance < 0.65 or elapsed >= reverse_limit:
                self.state = 'SCANNING'
                self.state_timer_start = now
                clear_left, clear_right = self._choose_escape(zones, with_sides=True)
                logger.info(
                    f"🛑 [ANTI-STUCK] Fase 2: Parada (0.8s). Gap Finding escolheu {'ESQUERDA' if self.escape_steer > 0 else 'DIREITA'} "
                    f"(Folga Esq: {clear_left:.2f}m | Dir: {clear_right:.2f}m). Pré-esterçando volante parado!")
                return RecoveryStep((0.0, float(self.escape_steer)), final_speed, filtered_steer)
            return RecoveryStep(self._reverse_cmd(), final_speed, filtered_steer)

        # FASE 2
        if self.state == 'SCANNING':
            elapsed = now - self.state_timer_start
            if elapsed < 0.8:
                return RecoveryStep((0.0, float(self.escape_steer)), final_speed, filtered_steer)
            front_min = min(zones['FRONT_LEFT'], zones['FRONT_RIGHT'])
            rear_min = min(zones['REAR_LEFT'], zones['REAR_RIGHT'])
            if front_min < 0.60 and rear_min > 1.0 and self.stuck_attempts < self.max_attempts:
                self.state = 'REVERSING'
                self.state_timer_start = now
                logger.warn("⚠️ [ANTI-STUCK] Frente ainda obstruída. Estendendo ré com proteção traseira...")
                return RecoveryStep(self._reverse_cmd(), final_speed, filtered_steer)
            self.state = 'CRAWLING'
            self.state_timer_start = now
            logger.info("🟢 [ANTI-STUCK] Fase 3: Frente liberada com rodas já viradas! Arrancando a 4 km/h...")
            # cai direto na fase 3 neste mesmo ciclo (comportamento historico)

        # FASE 3
        if self.state == 'CRAWLING':
            elapsed = now - self.state_timer_start
            if elapsed < 2.2:
                final_speed = min(1.1, final_speed)
                if elapsed < 0.8:
                    filtered_steer = 0.85 * self.escape_steer + 0.15 * filtered_steer
            else:
                self.state = 'NORMAL'
                self.stuck_timer_start = None
                logger.info("🏁 [ANTI-STUCK] Desvencilhamento concluído! Ritmo normal restabelecido.")

        # Deteccao de bloqueio (apenas em NORMAL)
        if self.state == 'NORMAL':
            bumper_front = min(zones['FRONT_LEFT'], zones['FRONT_RIGHT'])
            # perigo "colado no bico" so conta se o anel de proximidade (verdade fisica) tambem ve algo perto:
            # com pose ruidosa a memoria espacial reprojeta cones da borda para a frente do carro (fantasmas)
            has_close_hazard = (len(frontal_hazards) > 0 and frontal_hazards[0][0] < 0.70
                                and abs(frontal_hazards[0][1]) < 0.50 and bumper_front < self.hazard_bumper_gate)
            is_stopped = abs(current_v) < 0.15

            if (bumper_front < 0.50 or has_close_hazard) and is_stopped:
                if not self._enter_reversing(now, x, y, zones):
                    logger.error(f"🛑 [SAFE_STOP] {self.max_attempts} tentativas sem sucesso. Veículo parado por {self.safe_stop_duration:.0f}s.")
                    return RecoveryStep((0.0, 0.0), 0.0, filtered_steer)
                logger.warn(f"⚠️ [ANTI-STUCK (Tentativa {self.stuck_attempts})] OBSTÁCULO COLADO NO BICO ({bumper_front:.2f}m) em ({x:.1f}, {y:.1f})! Ré iniciada...")
                return RecoveryStep(self._reverse_cmd(), final_speed, filtered_steer)
            if final_speed > 0.8 and is_stopped:
                if self.stuck_timer_start is None:
                    self.stuck_timer_start = now
                else:
                    stuck_duration = now - self.stuck_timer_start
                    if stuck_duration > 2.0:
                        if not self._enter_reversing(now, x, y, zones):
                            logger.error(f"🛑 [SAFE_STOP] {self.max_attempts} tentativas sem sucesso. Veículo parado por {self.safe_stop_duration:.0f}s.")
                            return RecoveryStep((0.0, 0.0), 0.0, filtered_steer)
                        logger.warn(f"⚠️ [ANTI-STUCK (Tentativa {self.stuck_attempts})] VEÍCULO PRESO em ({x:.1f}, {y:.1f})! Ré iniciada...")
                        return RecoveryStep(self._reverse_cmd(), final_speed, filtered_steer)
            else:
                self.stuck_timer_start = None

        return RecoveryStep(None, float(final_speed), float(filtered_steer))
