from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from fl_dag_msgs.msg import FrontierEntity, FrontierEvent


TERMINAL_STATES = {
    FrontierEntity.COMPLETED,
    FrontierEntity.INVALIDATED,
    FrontierEntity.EXPIRED,
    FrontierEntity.MERGED,
}

VALID_TRANSITIONS = {
    FrontierEntity.OBSERVED: {
        FrontierEntity.CANDIDATE, FrontierEntity.COMPLETED,
        FrontierEntity.INVALIDATED,
    },
    FrontierEntity.CANDIDATE: {
        FrontierEntity.SELECTED, FrontierEntity.RESERVED,
        FrontierEntity.COMPLETED, FrontierEntity.INVALIDATED,
        FrontierEntity.EXPIRED,
    },
    FrontierEntity.SELECTED: {
        FrontierEntity.IN_PROGRESS, FrontierEntity.RELEASED,
        FrontierEntity.COMPLETED, FrontierEntity.INVALIDATED,
        FrontierEntity.FAILED,
    },
    FrontierEntity.RESERVED: {
        FrontierEntity.IN_PROGRESS, FrontierEntity.RELEASED,
        FrontierEntity.COMPLETED, FrontierEntity.INVALIDATED,
    },
    FrontierEntity.IN_PROGRESS: {
        FrontierEntity.COMPLETED, FrontierEntity.FAILED,
        FrontierEntity.INVALIDATED, FrontierEntity.CANCELLED_STALE,
    },
    FrontierEntity.CANCELLED_STALE: {
        FrontierEntity.RELEASED, FrontierEntity.CANDIDATE,
        FrontierEntity.COMPLETED, FrontierEntity.INVALIDATED,
    },
    FrontierEntity.FAILED: {
        FrontierEntity.RELEASED, FrontierEntity.CANDIDATE,
        FrontierEntity.COMPLETED, FrontierEntity.INVALIDATED,
    },
    FrontierEntity.RELEASED: {
        FrontierEntity.CANDIDATE, FrontierEntity.COMPLETED,
        FrontierEntity.INVALIDATED,
    },
    FrontierEntity.SPLIT: {
        FrontierEntity.CANDIDATE, FrontierEntity.COMPLETED,
        FrontierEntity.INVALIDATED,
    },
    FrontierEntity.INVALIDATED: {
        FrontierEntity.COMPLETED,
    },
}


@dataclass
class FrontierRecord:
    frontier_id: str
    pose_x: float = 0.0
    pose_y: float = 0.0
    pose_frame_id: str = ''
    confidence: float = 0.0
    current_state: int = FrontierEntity.OBSERVED
    created_by: str = ''
    selected_by: str = ''
    released_by: str = ''
    completed_by: str = ''
    history_event_ids: List[str] = field(default_factory=list)
    last_event_id: str = ''
    last_block_id: str = ''
    last_order: Tuple = field(default_factory=tuple)

    @property
    def is_terminal(self) -> bool:
        return self.current_state in TERMINAL_STATES


class FrontierStateReducer:
    def __init__(self, allow_orphan_events: bool = False) -> None:
        self._records: Dict[str, FrontierRecord] = {}
        self._seen_events = set()
        self._allow_orphan_events = bool(allow_orphan_events)
        self.rejected_events = 0

    @staticmethod
    def event_order(event: FrontierEvent) -> Tuple:
        return (
            int(event.timestamp.sec), int(event.timestamp.nanosec),
            event.robot_id, int(event.local_sequence), event.event_id,
        )

    def apply(self, event: FrontierEvent) -> Tuple[bool, str]:
        if event.event_id in self._seen_events:
            return False, 'duplicate_event'
        self._seen_events.add(event.event_id)

        record = self._records.get(event.frontier_id)
        if record is None:
            if (
                int(event.state_after_event) != FrontierEntity.OBSERVED and
                not self._allow_orphan_events
            ):
                self.rejected_events += 1
                return False, 'frontier_must_start_observed'
            record = FrontierRecord(
                frontier_id=event.frontier_id,
                current_state=int(event.state_after_event),
            )
            self._records[event.frontier_id] = record
        else:
            new_state = int(event.state_after_event)
            if record.is_terminal and new_state not in TERMINAL_STATES:
                self.rejected_events += 1
                return False, 'terminal_state_dominates'
            allowed = VALID_TRANSITIONS.get(record.current_state, set())
            if new_state != record.current_state and new_state not in allowed:
                self.rejected_events += 1
                return False, 'invalid_transition'
            order = self.event_order(event)
            if (
                record.last_order and order < record.last_order and
                new_state not in TERMINAL_STATES
            ):
                self.rejected_events += 1
                return False, 'stale_event'

        record.current_state = int(event.state_after_event)
        record.pose_x = float(event.pose_x)
        record.pose_y = float(event.pose_y)
        record.pose_frame_id = event.pose_frame_id
        record.confidence = max(record.confidence, float(event.confidence))
        record.last_event_id = event.event_id
        record.last_block_id = event.source_block_id
        record.last_order = self.event_order(event)
        record.history_event_ids.append(event.event_id)
        if not record.created_by:
            record.created_by = event.robot_id
        if record.current_state in {
            FrontierEntity.SELECTED, FrontierEntity.RESERVED, FrontierEntity.IN_PROGRESS,
        }:
            record.selected_by = event.robot_id
        if record.current_state == FrontierEntity.RELEASED:
            record.released_by = event.robot_id
        if record.current_state == FrontierEntity.CANCELLED_STALE:
            record.released_by = event.robot_id
        if record.current_state == FrontierEntity.COMPLETED:
            record.completed_by = event.robot_id
        return True, ''

    def get(self, frontier_id: str) -> Optional[FrontierRecord]:
        return self._records.get(frontier_id)

    def records(self) -> List[FrontierRecord]:
        return [self._records[key] for key in sorted(self._records)]

    def event_count(self) -> int:
        return len(self._seen_events)
