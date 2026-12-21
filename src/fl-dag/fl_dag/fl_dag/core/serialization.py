import hashlib
import json
from typing import Iterable, List, Optional, Tuple

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose

from fl_dag_msgs.msg import DAGBlock, FrontierEvent


SCHEMA_VERSION = 1


def _event_key(event: FrontierEvent) -> tuple:
    return (
        int(event.timestamp.sec), int(event.timestamp.nanosec),
        str(event.robot_id), int(event.local_sequence), str(event.event_id),
    )


def _event_to_dict(event: FrontierEvent) -> dict:
    return {
        'event_id': event.event_id,
        'event_type': int(event.event_type),
        'frontier_id': event.frontier_id,
        'robot_id': event.robot_id,
        'timestamp': [int(event.timestamp.sec), int(event.timestamp.nanosec)],
        'parent_ids': sorted(event.parent_ids),
        'confidence': round(float(event.confidence), 9),
        'validity_horizon': [
            int(event.validity_horizon.sec),
            int(event.validity_horizon.nanosec),
        ],
        'state_after_event': int(event.state_after_event),
        'pose_x': round(float(event.pose_x), 9),
        'pose_y': round(float(event.pose_y), 9),
        'pose_frame_id': event.pose_frame_id,
        'local_sequence': int(event.local_sequence),
        'cause_event_id': event.cause_event_id,
    }


def canonical_payload(
    robot_id: str,
    round_id: int,
    timestamp: Time,
    parent_hashes: Iterable[str],
    events: Iterable[FrontierEvent],
) -> bytes:
    event_list = sorted(list(events), key=_event_key)
    payload = {
        'schema_version': SCHEMA_VERSION,
        'robot_id': str(robot_id),
        'round_id': int(round_id),
        'timestamp': [int(timestamp.sec), int(timestamp.nanosec)],
        'parent_hashes': sorted({str(parent) for parent in parent_hashes if parent}),
        'events': [_event_to_dict(event) for event in event_list],
    }
    return json.dumps(
        payload, sort_keys=True, separators=(',', ':'), ensure_ascii=True,
    ).encode('utf-8')


def make_block(
    robot_id: str,
    round_id: int,
    parent_hashes: Iterable[str],
    events: Iterable[FrontierEvent],
    timestamp: Optional[Time] = None,
) -> DAGBlock:
    stamp = timestamp if timestamp is not None else Time()
    event_list: List[FrontierEvent] = sorted(list(events), key=_event_key)
    parents = sorted({str(parent) for parent in parent_hashes if parent})
    payload = canonical_payload(robot_id, round_id, stamp, parents, event_list)
    payload_hash = hashlib.sha256(payload).hexdigest()
    block_id = hashlib.sha256(
        f'{SCHEMA_VERSION}:{robot_id}:{int(round_id)}:{payload_hash}'.encode('utf-8')
    ).hexdigest()

    block = DAGBlock()
    block.schema_version = SCHEMA_VERSION
    block.block_id = block_id
    block.robot_id = str(robot_id)
    block.round_id = int(round_id)
    block.timestamp = stamp
    block.parent_hashes = parents
    block.events = event_list
    block.robot_pose_summary = Pose()
    block.payload_hash = payload_hash
    block.payload_bytes = len(payload)
    return block


def validate_block(block: DAGBlock) -> Tuple[bool, str]:
    if int(block.schema_version) != SCHEMA_VERSION:
        return False, 'unsupported_schema_version'
    if not block.block_id:
        return False, 'empty_block_id'
    if block.block_id in block.parent_hashes:
        return False, 'self_parent'
    payload = canonical_payload(
        block.robot_id, block.round_id, block.timestamp,
        block.parent_hashes, block.events,
    )
    payload_hash = hashlib.sha256(payload).hexdigest()
    if payload_hash != block.payload_hash:
        return False, 'payload_hash_mismatch'
    block_id = hashlib.sha256(
        f'{SCHEMA_VERSION}:{block.robot_id}:{int(block.round_id)}:{payload_hash}'.encode('utf-8')
    ).hexdigest()
    if block_id != block.block_id:
        return False, 'block_id_mismatch'
    return True, ''
