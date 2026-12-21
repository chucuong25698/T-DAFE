import time
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Set

from fl_dag_msgs.msg import DAGBlock

from .serialization import validate_block


@dataclass
class BlockInsertResult:
    accepted: bool
    duplicate: bool = False
    recovered: bool = False
    missing_parents: List[str] = field(default_factory=list)
    ready_blocks: List[DAGBlock] = field(default_factory=list)
    reject_reason: str = ''


class BlockStore:
    """Authoritative in-memory DAG with deterministic causal-ready output."""

    def __init__(self) -> None:
        self._blocks: Dict[str, DAGBlock] = {}
        self._arrival_time: Dict[str, float] = {}
        self._children: Dict[str, Set[str]] = {}
        self._heads: Set[str] = set()
        self._ready_emitted: Set[str] = set()

    def has_block(self, block_id: str) -> bool:
        return block_id in self._blocks

    def get_block(self, block_id: str) -> Optional[DAGBlock]:
        return self._blocks.get(block_id)

    def iter_blocks(self) -> Iterable[DAGBlock]:
        return list(self._blocks.values())

    def heads(self, limit: int = 0) -> List[str]:
        values = sorted(self._heads)
        return values[-limit:] if limit > 0 else values

    def block_count(self) -> int:
        return len(self._blocks)

    def event_count(self) -> int:
        return sum(len(block.events) for block in self._blocks.values())

    def pending_block_count(self) -> int:
        return len(self._blocks) - len(self._ready_emitted)

    def missing_parent_hashes(self) -> List[str]:
        missing = set()
        for block in self._blocks.values():
            for parent in block.parent_hashes:
                if parent and parent not in self._blocks:
                    missing.add(parent)
        return sorted(missing)

    def insert(self, block: DAGBlock, validate: bool = True) -> BlockInsertResult:
        if validate:
            valid, reason = validate_block(block)
            if not valid:
                return BlockInsertResult(False, reject_reason=reason)
        if block.block_id in self._blocks:
            return BlockInsertResult(True, duplicate=True)

        missing_before = set(self.missing_parent_hashes())
        self._blocks[block.block_id] = block
        self._arrival_time[block.block_id] = time.monotonic()
        self._children.setdefault(block.block_id, set())
        self._heads.add(block.block_id)
        for parent in block.parent_hashes:
            if not parent:
                continue
            self._children.setdefault(parent, set()).add(block.block_id)
            self._heads.discard(parent)

        missing = [
            parent for parent in block.parent_hashes
            if parent and parent not in self._blocks
        ]
        recovered = block.block_id in missing_before
        return BlockInsertResult(
            True,
            recovered=recovered,
            missing_parents=sorted(set(missing)),
            ready_blocks=self._drain_ready(),
        )

    def _drain_ready(self) -> List[DAGBlock]:
        ready: List[DAGBlock] = []
        made_progress = True
        while made_progress:
            made_progress = False
            pending = sorted(
                (
                    block for block in self._blocks.values()
                    if block.block_id not in self._ready_emitted
                ),
                key=lambda block: (
                    int(block.timestamp.sec), int(block.timestamp.nanosec),
                    block.robot_id, int(block.round_id), block.block_id,
                ),
            )
            for block in pending:
                if not all(parent in self._ready_emitted for parent in block.parent_hashes):
                    continue
                self._ready_emitted.add(block.block_id)
                ready.append(block)
                made_progress = True
        return ready

    def prune_older_than(self, ttl_seconds: float) -> int:
        if ttl_seconds <= 0.0:
            return 0
        cutoff = time.monotonic() - ttl_seconds
        removable = [
            block_id for block_id, arrival in self._arrival_time.items()
            if arrival < cutoff and not self._children.get(block_id)
        ]
        for block_id in removable:
            self._blocks.pop(block_id, None)
            self._arrival_time.pop(block_id, None)
            self._ready_emitted.discard(block_id)
            self._heads.discard(block_id)
            self._children.pop(block_id, None)
        return len(removable)
