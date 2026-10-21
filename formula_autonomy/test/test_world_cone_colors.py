from formula_autonomy.perception.world_cone_colors import WorldConeColors, parse_world_cones

SDF = """
<world>
    <model name='cone_blue_0'>
      <static>true</static>
      <pose>0.077 1.598 0.15 0 0 0</pose>
    </model>
    <model name='cone_yellow_0'>
      <pose>0.0 -1.6 0.15 0 0 0</pose>
    </model>
    <model name='cone_orange_1'>
      <pose>-2.0 2.0 0.15 0 0 0</pose>
    </model>
    <model name='cone_bot_l_3'>
      <pose>-12.000 1.800 0.15 0 0 0</pose>
    </model>
    <model name='cone_top_r_3'>
      <pose>-12.000 -1.800 0.15 0 0 0</pose>
    </model>
    <model name='ground_plane'>
      <pose>0 0 0 0 0 0</pose>
    </model>
</world>
"""


def test_parse_world_cones_maps_names_to_colors():
    cones = parse_world_cones(SDF)
    assert sorted(c[2] for c in cones) == ['blue', 'blue', 'orange', 'yellow', 'yellow']
    assert (-12.0, 1.8, 'blue') in cones and (-12.0, -1.8, 'yellow') in cones


def test_color_at_matches_nearest_within_radius():
    colors = WorldConeColors(parse_world_cones(SDF), match_radius=0.8)
    assert colors.color_at(0.3, 1.2) == 'blue'          # cone mapeado com erro de ~0.5 m
    assert colors.color_at(-0.4, -1.3) == 'yellow'      # celula vizinha da grade
    assert colors.color_at(5.0, 0.0) is None            # nada perto
    assert colors.color_at(-1.0, 0.0) is None
