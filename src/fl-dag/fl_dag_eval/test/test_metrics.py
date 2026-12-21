from fl_dag_eval.metric_formulas import (
    coverage_ratio, divergence_rate, missing_parent_detection_rate,
    recovered_block_ratio, silent_event_loss_rate,
)
from fl_dag_eval.synchronization_evaluator_node import (
    _bounded_detection_count, _requested_recovery_count,
)


def test_metric_formulas_use_expected_denominators():
    assert silent_event_loss_rate(2, 10) == 0.2
    assert missing_parent_detection_rate(8, 10) == 0.8
    assert recovered_block_ratio(6, 8) == 0.75
    assert divergence_rate(3, 12) == 0.25
    assert coverage_ratio(90, 100) == 0.9
    assert recovered_block_ratio(0, 0) == 0.0


def test_recovered_block_count_excludes_unrequested_recoveries():
    requested = {
        ('tb1', 'b1'),
        ('tb1', 'b2'),
        ('tb2', 'b3'),
    }
    recovered = {
        ('tb1', 'b1'),
        ('tb2', 'b3'),
        ('tb2', 'unsolicited'),
    }

    recovered_count = _requested_recovery_count(recovered, requested)

    assert recovered_count == 2
    assert recovered_block_ratio(recovered_count, len(requested)) == 2 / 3


def test_online_mpdr_diagnostic_is_bounded():
    detected = {('tb1', 'p1'), ('tb1', 'p2'), ('tb2', 'p3')}
    dropped = {('tb1', 'p1'), ('tb2', 'p4')}

    detected_count = _bounded_detection_count(detected, dropped)

    assert detected_count == 2
    assert missing_parent_detection_rate(detected_count, len(dropped)) == 1.0
