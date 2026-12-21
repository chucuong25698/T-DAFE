import rclpy

from fl_dag_eval.network_impairment_relay_node import NetworkImpairmentRelayNode


def test_relay_decision_hash_is_reproducible():
    rclpy.init()
    first = NetworkImpairmentRelayNode()
    second = NetworkImpairmentRelayNode()
    try:
        value_a = first._unit('tb1', 'tb2', 'blocks', 'block-1', 'loss')
        value_b = second._unit('tb1', 'tb2', 'blocks', 'block-1', 'loss')
        assert value_a == value_b
        assert 0.0 <= value_a <= 1.0
        attempts_a = [
            first._next_attempt('tb1', 'tb2', 'blocks', 'block-1')
            for _ in range(3)
        ]
        attempts_b = [
            second._next_attempt('tb1', 'tb2', 'blocks', 'block-1')
            for _ in range(3)
        ]
        assert attempts_a == attempts_b == [0, 1, 2]
        assert len({
            first._unit(
                'tb1', 'tb2', 'blocks', 'block-1', attempt, 'loss'
            )
            for attempt in attempts_a
        }) == 3
    finally:
        first.destroy_node()
        second.destroy_node()
        rclpy.shutdown()
