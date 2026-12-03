from formula_autonomy.perception.cone_map import GlobalConeMap


def test_color_needs_enough_votes_and_majority():
    m = GlobalConeMap(color_min_votes=2.0, color_min_ratio=0.7)
    i = m.add(5.0, 1.5, 'left', 'blue')
    assert m.color_of_index(i) is None                  # 1 voto so: ainda indefinido
    m.add(5.1, 1.5, 'left', 'blue')
    assert m.color_at(m.cones[i][0], m.cones[i][1]) == 'blue'
    m.add(5.0, 1.5, 'left', 'yellow')                   # 2 x 1 = 67 % < 70 %: ambiguo
    assert m.color_of_index(i) is None
    m.add(5.0, 1.5, 'left', 'blue')
    assert m.color_of_index(i) == 'blue'                # 3 x 1 = 75 %


def test_no_color_vote_keeps_cone_uncolored_and_far_query_is_none():
    m = GlobalConeMap()
    for _ in range(5):
        m.add(0.0, 0.0, 'right')
    assert len(m) == 1 and m.color_of_index(0) is None
    m.add(0.0, 0.0, 'right', 'yellow', weight=3.0)
    assert m.color_at(0.0, 0.0) == 'yellow'
    assert m.color_at(2.0, 0.0) is None


def test_far_color_votes_wait_for_lidar_cone():
    m = GlobalConeMap()
    m.add_color_observation(10.3, 1.6, 'blue')               # camera ve longe: ainda nao ha cone no mapa
    m.add_color_observation(10.1, 1.4, 'blue')
    assert len(m) == 0 and len(m.pending_colors) == 2
    i = m.add(10.0, 1.5, 'left')                              # LiDAR detecta: herda os votos pendentes
    assert m.color_of_index(i) == 'blue' and not m.pending_colors
    m.add_color_observation(10.2, 1.5, 'yellow')              # ja mapeado: vota direto
    assert m.votes[i]['yellow'] == 1.0
