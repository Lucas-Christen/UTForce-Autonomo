import pytest

from formula_autonomy.planning import Mission


def test_trackdrive_stops_after_target_laps():
    m = Mission('trackdrive', laps=3)
    for lap in (1, 2):
        m.on_lap_completed(lap)
        assert m.update(0.0, 3.0).state == 'RUN'
    m.on_lap_completed(3)
    st = m.update(0.0, 3.0)
    assert st.state == 'STOPPING' and st.speed_cap is not None and st.speed_cap < 12.0
    st = m.update(25.0, 2.0)                    # restam 5 m: cap baixo
    assert st.speed_cap < 4.1
    st = m.update(29.5, 0.05)                   # parado dentro de 30 m
    assert st.state == 'FINISHED' and st.speed_cap == 0.0


def test_endurance_never_stops_and_acceleration_uses_distance():
    m = Mission('endurance')
    for lap in range(1, 30):
        m.on_lap_completed(lap)
    assert m.update(0.0, 4.0).state == 'RUN'
    a = Mission('acceleration')
    a.on_distance(50.0)
    assert a.state == 'RUN'
    a.on_distance(75.0)
    assert a.state == 'STOPPING'
    with pytest.raises(ValueError):
        Mission('drift')
