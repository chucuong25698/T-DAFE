import math
import uuid
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Set


@dataclass
class ObservationRecord:
    frontier_id: str
    detector_local_id: str
    observation_type: int
    x: float
    y: float
    boundary: list = field(default_factory=list)
    size_m: float = 0.0
    information_gain: float = 0.0
    detector_cost: float = 0.0
    confidence: float = 1.0
    ambiguous: bool = False


@dataclass
class _Tracked:
    frontier_id: str
    x: float
    y: float
    missed_cycles: int = 0


class FrontierTracker:
    def __init__(self, match_radius: float = 0.5, missing_cycles: int = 2) -> None:
        self.match_radius = float(match_radius)
        self.missing_cycles = max(1, int(missing_cycles))
        self._active: Dict[str, _Tracked] = {}

    def update(self, candidates: Iterable, protected: Set[str] = None) -> List[ObservationRecord]:
        protected = protected or set()
        output: List[ObservationRecord] = []
        matched: Set[str] = set()

        for candidate in candidates:
            distances = sorted(
                (
                    (math.hypot(track.x - candidate.centroid.x,
                                track.y - candidate.centroid.y), frontier_id)
                    for frontier_id, track in self._active.items()
                    if frontier_id not in matched
                ),
                key=lambda item: (item[0], item[1]),
            )
            within = [item for item in distances if item[0] <= self.match_radius]
            ambiguous = len(within) > 1 and abs(within[0][0] - within[1][0]) < 1e-6
            if within and not ambiguous:
                frontier_id = within[0][1]
                track = self._active[frontier_id]
                track.x = float(candidate.centroid.x)
                track.y = float(candidate.centroid.y)
                track.missed_cycles = 0
                matched.add(frontier_id)
                continue

            frontier_id = str(uuid.uuid4())
            self._active[frontier_id] = _Tracked(
                frontier_id, float(candidate.centroid.x), float(candidate.centroid.y)
            )
            matched.add(frontier_id)
            output.append(ObservationRecord(
                frontier_id=frontier_id,
                detector_local_id=str(candidate.detector_local_id),
                observation_type=0,
                x=float(candidate.centroid.x),
                y=float(candidate.centroid.y),
                boundary=list(candidate.boundary),
                size_m=float(candidate.size_m),
                information_gain=float(candidate.information_gain),
                detector_cost=float(candidate.detector_cost),
                confidence=float(candidate.confidence),
                ambiguous=ambiguous,
            ))

        for frontier_id, track in list(self._active.items()):
            if frontier_id in matched:
                continue
            track.missed_cycles += 1
            if track.missed_cycles < self.missing_cycles or frontier_id in protected:
                continue
            output.append(ObservationRecord(
                frontier_id=frontier_id,
                detector_local_id='',
                observation_type=1,
                x=track.x,
                y=track.y,
            ))
            del self._active[frontier_id]
        return output

    def active_ids(self) -> Set[str]:
        return set(self._active)
