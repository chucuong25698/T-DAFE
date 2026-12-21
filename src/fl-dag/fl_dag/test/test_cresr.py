from fl_dag.core.cresr import choose_cresr, cross_rank


def test_cross_rank_uses_segments_not_only_received_endpoints():
    path = {'tb2': [(0.0, 0.0), (2.0, 0.0)]}
    assert cross_rank((1.0, 0.1), path, 0.5) == 1
    assert cross_rank((1.0, 0.6), path, 0.5) == 0


def test_cresr_minimizes_cross_rank_before_spread_rank():
    own = (0.0, 0.0)
    peers = {'tb2': [(2.0, 0.0)]}
    waypoints = {'near_peer': (2.1, 0.0), 'away': (0.0, 1.0)}
    selected = choose_cresr(waypoints, own, peers, radius=0.5)
    assert selected[0] == 'away'
    assert selected[1] == 0


def test_cresr_spread_rank_prefers_waypoint_far_from_peer():
    own = (0.0, 0.0)
    peers = {'tb2': [(2.0, 0.0)]}
    waypoints = {'toward_peer': (1.0, 0.6), 'away_peer': (-1.0, 0.6)}
    assert choose_cresr(waypoints, own, peers)[0] == 'away_peer'
