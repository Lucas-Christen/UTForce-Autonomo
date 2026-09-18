from formula_autonomy.control import RecoveryFSM
from formula_autonomy.perception import default_zones


class Log:
    def __init__(self):
        self.msgs = []

    def info(self, m):
        self.msgs.append(m)

    def warn(self, m):
        self.msgs.append(m)

    def error(self, m):
        self.msgs.append(m)


def test_full_cycle_normal_reversing_scanning_crawling():
    fsm = RecoveryFSM(max_steer=0.44)
    log = Log()
    zones = default_zones()
    zones['FRONT_LEFT'] = 0.3                     # cone colado no bico, esquerda obstruida
    t = 100.0
    step = fsm.step(t, zones, [], 0.0, 2.0, 0.0, 0.0, 0.0, log)
    assert fsm.state == 'REVERSING' and step.command == (-1.4, -(-0.44) * 0.85)   # fuga p/ direita
    assert fsm.stuck_attempts == 1

    zones['FRONT_LEFT'] = 4.5                     # apos a re, frente livre
    step = fsm.step(t + 1.9, zones, [], -1.0, 2.0, 0.0, -1.0, 0.0, log)
    assert fsm.state == 'SCANNING' and step.command[0] == 0.0

    step = fsm.step(t + 2.3, zones, [], 0.0, 2.0, 0.0, -1.0, 0.0, log)
    assert fsm.state == 'SCANNING' and step.command[0] == 0.0

    step = fsm.step(t + 2.8, zones, [], 0.0, 2.0, 0.0, -1.0, 0.0, log)   # 0.8 s -> CRAWLING no mesmo ciclo
    assert fsm.state == 'CRAWLING' and step.command is None
    assert step.final_speed <= 1.1
    assert abs(step.filtered_steer - 0.85 * fsm.escape_steer) < 1e-9

    step = fsm.step(t + 5.2, zones, [], 1.0, 2.0, 0.0, 1.0, 0.0, log)
    assert fsm.state == 'NORMAL' and step.command is None and step.final_speed == 2.0


def test_stuck_without_contact_needs_two_seconds():
    fsm = RecoveryFSM()
    log = Log()
    zones = default_zones()
    assert fsm.step(0.0, zones, [], 0.0, 2.0, 0.0, 0, 0, log).command is None
    assert fsm.step(1.5, zones, [], 0.0, 2.0, 0.0, 0, 0, log).command is None
    assert fsm.step(2.1, zones, [], 0.0, 2.0, 0.0, 0, 0, log).command is not None
    assert fsm.state == 'REVERSING'


def test_rear_protection_aborts_reverse():
    fsm = RecoveryFSM()
    log = Log()
    zones = default_zones()
    zones['FRONT_RIGHT'] = 0.4
    fsm.step(0.0, zones, [], 0.0, 2.0, 0.0, 0, 0, log)
    zones['REAR_LEFT'] = 0.5
    fsm.step(0.1, zones, [], -1.0, 2.0, 0.0, 0, 0, log)
    assert fsm.state == 'SCANNING'


def test_reset_attempts_when_far():
    fsm = RecoveryFSM()
    fsm.stuck_attempts = 2
    fsm.stuck_origin_pos = (0.0, 0.0)
    fsm.reset_attempts_if_far(1.0, 1.0)
    assert fsm.stuck_attempts == 2
    fsm.reset_attempts_if_far(4.0, 0.0)
    assert fsm.stuck_attempts == 0 and fsm.stuck_origin_pos is None


def test_safe_stop_after_max_attempts_then_resume():
    fsm = RecoveryFSM(max_steer=0.44, max_attempts=2, safe_stop_duration=5.0)
    log = Log()
    zones = default_zones()
    zones['FRONT_LEFT'] = 0.3
    t = 0.0
    for attempt in range(2):                               # duas tentativas completas sem sair do lugar
        step = fsm.step(t, zones, [], 0.0, 2.0, 0.0, 0.0, 0.0, log)
        assert fsm.state == 'REVERSING' and fsm.stuck_attempts == attempt + 1
        fsm.state = 'NORMAL'                               # simula ciclo concluido no mesmo local
        t += 10.0
    step = fsm.step(t, zones, [], 0.0, 2.0, 0.0, 0.0, 0.0, log)
    assert fsm.state == 'SAFE_STOP' and step.command == (0.0, 0.0) and step.final_speed == 0.0
    step = fsm.step(t + 2.0, zones, [], 0.0, 2.0, 0.0, 0.0, 0.0, log)
    assert fsm.state == 'SAFE_STOP' and step.command == (0.0, 0.0)
    zones['FRONT_LEFT'] = 4.5
    step = fsm.step(t + 5.5, zones, [], 0.0, 2.0, 0.0, 0.0, 0.0, log)
    assert fsm.state == 'NORMAL' and fsm.stuck_attempts == 0 and step.command is None


def test_phantom_memory_hazard_ignored_when_bumper_is_clear():
    """Perigo frontal vindo da memoria espacial (pose ruidosa) com anel de proximidade livre: NAO dispara re."""
    fsm = RecoveryFSM(max_steer=0.44)
    log = Log()
    zones = default_zones()                       # tudo livre (>= 4.5 m)
    t = 100.0
    for k in range(5):
        step = fsm.step(t + 0.1 * k, zones, [(0.4, 0.1)], 0.0, 2.0, 0.0, 0.0, 0.0, log)
    assert fsm.state == 'NORMAL' and not any('COLADO' in m for m in log.msgs)
    # mesmo perigo com o bumper confirmando (< 1.2 m): dispara
    zones['FRONT_RIGHT'] = 0.9
    fsm.step(t + 1.0, zones, [(0.4, 0.1)], 0.0, 2.0, 0.0, 0.0, 0.0, log)
    assert fsm.state == 'REVERSING' and any('COLADO' in m for m in log.msgs)
