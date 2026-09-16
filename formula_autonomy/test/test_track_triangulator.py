from formula_autonomy.planning import TrackTriangulator


def test_straight_corridor_centerline_is_on_axis():
    tri = TrackTriangulator(min_track_width=1.9, max_track_width=5.5)
    left = [(x, 1.8) for x in (2.0, 4.5, 7.0, 9.5)]
    right = [(x, -1.8) for x in (3.0, 5.5, 8.0)]
    center, widths, cross, le, re = tri.triangulate(left, right)
    assert len(cross) >= 3 and len(le) >= 1 and len(re) >= 1
    assert all(abs(y) < 1e-6 for _x, y in center)
    assert all(3.5 < w < 4.5 for w in widths)
    xs = [x for x, _ in center]
    assert xs == sorted(xs)


def test_returns_empty_without_both_sides():
    tri = TrackTriangulator()
    assert tri.triangulate([(1, 1), (2, 1)], []) == ([], [], [], [], [])
    assert tri.triangulate([], [(1, -1)]) == ([], [], [], [], [])


def test_rejects_too_wide_cross_edges():
    tri = TrackTriangulator(min_track_width=1.9, max_track_width=5.5)
    left = [(0.0, 4.0), (3.0, 4.0), (6.0, 4.0)]
    right = [(0.0, -4.0), (3.0, -4.0), (6.0, -4.0)]      # largura 8 m > max
    center, widths, cross, _le, _re = tri.triangulate(left, right)
    assert cross == [] and center == []
