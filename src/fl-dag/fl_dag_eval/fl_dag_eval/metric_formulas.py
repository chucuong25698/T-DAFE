def safe_ratio(numerator: float, denominator: float) -> float:
    return float(numerator) / float(denominator) if denominator else 0.0


def silent_event_loss_rate(silent_missing: int, relevant_remote_events: int) -> float:
    return safe_ratio(silent_missing, relevant_remote_events)


def missing_parent_detection_rate(detected: int, true_missing: int) -> float:
    return safe_ratio(detected, true_missing)


def recovered_block_ratio(recovered: int, requested: int) -> float:
    return safe_ratio(recovered, requested)


def divergence_rate(disagree_snapshots: int, comparable_snapshots: int) -> float:
    return safe_ratio(disagree_snapshots, comparable_snapshots)


def coverage_ratio(known_cells: int, explorable_cells: int) -> float:
    return safe_ratio(known_cells, explorable_cells)
