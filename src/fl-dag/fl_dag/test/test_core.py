import copy

from builtin_interfaces.msg import Time
from explore_lite_msgs.msg import FrontierCandidate
from fl_dag.core import (
    BlockStore, FrontierStateReducer, FrontierTracker, RetryPolicy,
    build_territory_regions, estimate_growth_vectors, influence_at,
    is_disk_fully_known, region_penalty, score_frontier, make_block,
    validate_block,
)
from fl_dag_msgs.msg import FrontierEntity, FrontierEvent
from nav_msgs.msg import OccupancyGrid


def event(event_id='event-1', state=FrontierEntity.OBSERVED, sequence=1):
    msg = FrontierEvent()
    msg.event_id = event_id
    msg.event_type = state
    msg.frontier_id = 'frontier-1'
    msg.robot_id = 'tb1'
    msg.timestamp = Time(sec=sequence, nanosec=0)
    msg.confidence = 1.0
    msg.state_after_event = state
    msg.pose_x = 1.0
    msg.pose_y = 2.0
    msg.pose_frame_id = 'tb1/map'
    msg.local_sequence = sequence
    return msg


def occupancy_grid(width=25, height=25, value=0):
    grid = OccupancyGrid()
    grid.header.frame_id = 'tb1/map'
    grid.info.width = width
    grid.info.height = height
    grid.info.resolution = 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [value] * (width * height)
    return grid


def test_fully_known_disk_accepts_free_and_occupied_cells():
    grid = occupancy_grid()
    assert is_disk_fully_known(grid, 12.5, 12.5, 'tb1/map', 10)

    grid.data[12 * 25 + 20] = 100
    assert is_disk_fully_known(grid, 12.5, 12.5, 'tb1/map', 10)

    grid.data[12 * 25 + 20] = -1
    assert not is_disk_fully_known(grid, 12.5, 12.5, 'tb1/map', 10)


def test_fully_known_disk_rejects_map_edge_and_frame_mismatch():
    grid = occupancy_grid()
    assert not is_disk_fully_known(grid, 3.5, 3.5, 'tb1/map', 10)
    assert not is_disk_fully_known(grid, 12.5, 12.5, 'tb2/map', 10)


def test_block_hash_is_deterministic_and_payload_sensitive():
    stamp = Time(sec=100, nanosec=1)
    first = make_block('tb1', 1, ['b', 'a'], [event()], stamp)
    second = make_block('tb1', 1, ['a', 'b'], [copy.deepcopy(event())], stamp)
    assert first.block_id == second.block_id
    assert first.payload_hash == second.payload_hash
    assert validate_block(first) == (True, '')

    changed = copy.deepcopy(event())
    changed.pose_x = 9.0
    third = make_block('tb1', 1, ['a', 'b'], [changed], stamp)
    assert third.block_id != first.block_id


def test_store_waits_for_parent_and_emits_parent_before_child():
    parent = make_block('tb1', 1, [], [event('parent')], Time(sec=1))
    child = make_block(
        'tb1', 2, [parent.block_id], [event('child', sequence=2)], Time(sec=2)
    )
    store = BlockStore()
    result = store.insert(child)
    assert result.missing_parents == [parent.block_id]
    assert result.ready_blocks == []

    recovered = store.insert(parent)
    assert recovered.recovered
    assert [item.block_id for item in recovered.ready_blocks] == [
        parent.block_id, child.block_id,
    ]
    assert store.missing_parent_hashes() == []


def test_state_reducer_rejects_regression_after_terminal_state():
    reducer = FrontierStateReducer()
    observed = event('observed', FrontierEntity.OBSERVED, 1)
    candidate = event('candidate', FrontierEntity.CANDIDATE, 2)
    selected = event('selected', FrontierEntity.SELECTED, 3)
    started = event('started', FrontierEntity.IN_PROGRESS, 4)
    completed = event('completed', FrontierEntity.COMPLETED, 5)
    for item in [observed, candidate, selected, started, completed]:
        assert reducer.apply(item)[0]
    stale = event('stale-selected', FrontierEntity.SELECTED, 3)
    assert reducer.apply(stale) == (False, 'terminal_state_dominates')
    assert reducer.get('frontier-1').current_state == FrontierEntity.COMPLETED


def test_state_reducer_can_accept_goal_only_orphan_events():
    selected = event('selected', FrontierEntity.SELECTED, 1)

    strict = FrontierStateReducer()
    assert strict.apply(selected) == (False, 'frontier_must_start_observed')

    permissive = FrontierStateReducer(allow_orphan_events=True)
    assert permissive.apply(selected) == (True, '')
    record = permissive.get('frontier-1')
    assert record.current_state == FrontierEntity.SELECTED
    assert record.selected_by == 'tb1'


def test_state_reducer_allows_failed_frontier_to_be_filter_completed():
    reducer = FrontierStateReducer()
    states = [
        FrontierEntity.OBSERVED,
        FrontierEntity.CANDIDATE,
        FrontierEntity.SELECTED,
        FrontierEntity.FAILED,
        FrontierEntity.COMPLETED,
    ]
    for sequence, state in enumerate(states, start=1):
        assert reducer.apply(event(f'event-{sequence}', state, sequence))[0]
    assert reducer.get('frontier-1').is_terminal


def test_state_reducer_allows_invalidated_frontier_to_be_filter_completed():
    reducer = FrontierStateReducer()
    states = [
        FrontierEntity.OBSERVED,
        FrontierEntity.CANDIDATE,
        FrontierEntity.INVALIDATED,
        FrontierEntity.COMPLETED,
    ]
    for sequence, state in enumerate(states, start=1):
        assert reducer.apply(event(f'event-{sequence}', state, sequence))[0]
    record = reducer.get('frontier-1')
    assert record.current_state == FrontierEntity.COMPLETED
    assert record.completed_by == 'tb1'


def test_frontier_tracker_reuses_near_candidate_and_invalidates_missing():
    tracker = FrontierTracker(match_radius=0.5, missing_cycles=2)
    candidate = FrontierCandidate()
    candidate.detector_local_id = '0'
    candidate.centroid.x = 1.0
    candidate.centroid.y = 2.0
    candidate.confidence = 1.0
    first = tracker.update([candidate])
    assert len(first) == 1
    frontier_id = first[0].frontier_id

    candidate.detector_local_id = '7'
    candidate.centroid.x = 1.1
    assert tracker.update([candidate]) == []
    assert frontier_id in tracker.active_ids()
    assert tracker.update([]) == []
    invalidated = tracker.update([])
    assert len(invalidated) == 1
    assert invalidated[0].frontier_id == frontier_id
    assert invalidated[0].observation_type == 1


def test_retry_policy_is_bounded_and_deterministic():
    first = RetryPolicy(3, 0.5, 2.0, 0.1, seed=42)
    second = RetryPolicy(3, 0.5, 2.0, 0.1, seed=42)
    assert [first.delay(i) for i in range(3)] == [second.delay(i) for i in range(3)]
    assert first.can_retry(2)
    assert not first.can_retry(3)


def entity(frontier_id, x, y, state=FrontierEntity.CANDIDATE, completed_by=''):
    msg = FrontierEntity()
    msg.frontier_id = frontier_id
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.w = 1.0
    msg.confidence = 0.8
    msg.current_state = state
    msg.completed_by = completed_by
    msg.created_by = completed_by or 'tb1'
    msg.is_terminal = state == FrontierEntity.COMPLETED
    return msg


def test_t_dafe_region_growth_and_cost_penalties_are_deterministic():
    frontiers = [
        entity('a', 0.0, 0.0, FrontierEntity.COMPLETED, 'tb1'),
        entity('b', 1.0, 0.0, FrontierEntity.COMPLETED, 'tb1'),
        entity('c', 2.0, 0.0, FrontierEntity.COMPLETED, 'tb1'),
        entity('d', 2.2, 0.0, FrontierEntity.CANDIDATE, ''),
    ]
    regions = build_territory_regions(
        frontiers, ['tb1', 'tb2'], region_sigma=1.0,
        dbscan_epsilon_r=1.5, dbscan_min_pts=2,
    )
    assert len(regions['tb1'].centers) == 3
    assert regions['tb1'].cluster_count == 1
    assert influence_at((0.0, 0.0), regions['tb1']) > influence_at((5.0, 0.0), regions['tb1'])

    growth = estimate_growth_vectors(regions, growth_window_m=3)
    assert growth['tb1'].direction[0] > 0.99
    assert abs(growth['tb1'].direction[1]) < 1e-6

    candidate = frontiers[-1]
    penalty = region_penalty('tb2', (2.2, 0.0), regions)
    assert penalty > 0.9
    cost = score_frontier(
        'tb2', candidate, (0.0, 0.0), regions, growth,
        {
            'distance': 1.0, 'information_gain': 1.0, 'region': 1.0,
            'heading': 0.5,
        },
    )
    assert cost.region_penalty == penalty
    assert cost.score > 0.0
