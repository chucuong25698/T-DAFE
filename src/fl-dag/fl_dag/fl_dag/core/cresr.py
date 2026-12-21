"""ROS 2/2D adaptation of Bayer--Faigl CRESR^p waypoint ranking."""

import math


def _segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return math.dist(point, start)
    fraction = max(0.0, min(1.0,
        ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length2
    ))
    return math.dist(point, (start[0] + fraction * dx, start[1] + fraction * dy))


def cross_rank(waypoint, peer_paths, radius=0.5):
    """Count received peer polylines whose corridor contains the waypoint."""
    rank = 0
    for path in peer_paths.values():
        if len(path) > 1:
            distance = min(
                _segment_distance(waypoint, start, end)
                for start, end in zip(path, path[1:])
            )
        elif path:
            distance = math.dist(waypoint, path[0])
        else:
            continue
        rank += distance < radius
    return rank


def spread_rank(waypoint, own_position, peer_paths):
    """Equation 9 of Bayer--Faigl with Euclidean C_own and C_peer."""
    own_distance = math.dist(waypoint, own_position)
    return sum(
        own_distance / max(math.dist(waypoint, path[-1]), 1e-6)
        for path in peer_paths.values() if path
    )


def choose_cresr(waypoints, own_position, peer_paths, radius=0.5):
    """Return waypoint ID and ranks; ties prefer shorter own travel distance."""
    if not waypoints:
        return None
    ranked = [
        (
            cross_rank(position, peer_paths, radius),
            spread_rank(position, own_position, peer_paths),
            math.dist(position, own_position),
            waypoint_id,
        )
        for waypoint_id, position in waypoints.items()
    ]
    best = min(ranked)
    return best[3], best[0], best[1]
