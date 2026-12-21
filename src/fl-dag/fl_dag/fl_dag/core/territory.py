import math
from collections import defaultdict, deque
from dataclasses import dataclass, field
from typing import Deque, Dict, Iterable, List, Sequence, Tuple

from fl_dag_msgs.msg import FrontierEntity


Point2 = Tuple[float, float]


@dataclass
class CompletionPoint:
    frontier_id: str
    x: float
    y: float
    event_id: str = ''
    block_id: str = ''
    order: int = 0


@dataclass
class TerritoryRegion:
    robot_id: str
    centers: List[CompletionPoint] = field(default_factory=list)
    region_sigma: float = 2.0
    dbscan_epsilon_r: float = 2.0
    dbscan_min_pts: int = 3
    cluster_count: int = 0
    dbscan_noise_count: int = 0

    @property
    def area_m2(self) -> float:
        if not self.centers:
            return 0.0
        return len(self.centers) * math.pi * self.region_sigma * self.region_sigma

    @property
    def confidence(self) -> float:
        if not self.centers:
            return 0.0
        return min(1.0, len(self.centers) / max(float(self.dbscan_min_pts), 1.0))


@dataclass
class GrowthVector:
    robot_id: str
    origin: Point2 = (0.0, 0.0)
    direction: Point2 = (0.0, 0.0)
    confidence: float = 0.0
    last_frontier_id: str = ''
    supporting_frontier_ids: List[str] = field(default_factory=list)


@dataclass
class CandidateCost:
    frontier_id: str
    score: float
    travel_cost: float
    info_gain: float
    lifecycle_risk: float
    duplicate_penalty: float
    missing_uncertainty_penalty: float
    stale_penalty: float
    failure_history_penalty: float
    region_penalty: float
    heading_penalty: float
    path_overlap_penalty: float = 0.0
    path_overlap_available: bool = False
    path_overlap_ratio: float = 0.0


def clamp(value: float, lower: float = 0.0, upper: float = 1.0) -> float:
    return min(max(float(value), lower), upper)


def point_from_frontier(frontier: FrontierEntity) -> Point2:
    pose = frontier.pose.pose.position
    return float(pose.x), float(pose.y)


def frontier_owner(frontier: FrontierEntity) -> str:
    return (
        frontier.completed_by or frontier.selected_by or
        frontier.released_by or frontier.created_by or frontier.robot_id
    )


def completed_points_by_robot(
    frontiers: Iterable[FrontierEntity],
) -> Dict[str, List[CompletionPoint]]:
    groups: Dict[str, List[CompletionPoint]] = defaultdict(list)
    order = 0
    for frontier in frontiers:
        if int(frontier.current_state) != FrontierEntity.COMPLETED:
            continue
        robot_id = frontier.completed_by or frontier_owner(frontier)
        if not robot_id:
            continue
        x, y = point_from_frontier(frontier)
        groups[robot_id].append(CompletionPoint(
            frontier_id=frontier.frontier_id,
            x=x,
            y=y,
            event_id=frontier.last_event_id,
            block_id=frontier.last_block_id,
            order=order,
        ))
        order += 1
    return groups


def _neighbors(points: Sequence[CompletionPoint], index: int, epsilon: float) -> List[int]:
    center = points[index]
    return [
        other_index for other_index, other in enumerate(points)
        if math.hypot(center.x - other.x, center.y - other.y) <= epsilon
    ]


def dbscan_counts(
    points: Sequence[CompletionPoint],
    epsilon: float,
    min_pts: int,
) -> Tuple[int, int]:
    if not points:
        return 0, 0
    min_pts = max(1, int(min_pts))
    visited = set()
    clustered = set()
    clusters = 0
    for index in range(len(points)):
        if index in visited:
            continue
        visited.add(index)
        seeds = _neighbors(points, index, epsilon)
        if len(seeds) < min_pts:
            continue
        clusters += 1
        queue: Deque[int] = deque(seeds)
        clustered.add(index)
        while queue:
            current = queue.popleft()
            if current not in visited:
                visited.add(current)
                current_neighbors = _neighbors(points, current, epsilon)
                if len(current_neighbors) >= min_pts:
                    queue.extend(current_neighbors)
            clustered.add(current)
    return clusters, len(set(range(len(points))) - clustered)


def build_territory_regions(
    frontiers: Iterable[FrontierEntity],
    robot_ids: Iterable[str] = (),
    region_sigma: float = 2.0,
    dbscan_epsilon_r: float = 2.0,
    dbscan_min_pts: int = 3,
) -> Dict[str, TerritoryRegion]:
    grouped = completed_points_by_robot(frontiers)
    ids = sorted(set(robot_ids) | set(grouped))
    output: Dict[str, TerritoryRegion] = {}
    for robot_id in ids:
        centers = sorted(
            grouped.get(robot_id, []),
            key=lambda item: (item.order, item.frontier_id),
        )
        clusters, noise = dbscan_counts(centers, dbscan_epsilon_r, dbscan_min_pts)
        if centers and len(centers) < dbscan_min_pts:
            clusters = 1
            noise = 0
        output[robot_id] = TerritoryRegion(
            robot_id=robot_id,
            centers=centers,
            region_sigma=float(region_sigma),
            dbscan_epsilon_r=float(dbscan_epsilon_r),
            dbscan_min_pts=int(dbscan_min_pts),
            cluster_count=clusters,
            dbscan_noise_count=noise,
        )
    return output


def influence_at(point: Point2, region: TerritoryRegion) -> float:
    if not region.centers or region.region_sigma <= 0.0:
        return 0.0
    sigma2 = 2.0 * region.region_sigma * region.region_sigma
    return clamp(max(
        math.exp(-((point[0] - center.x) ** 2 + (point[1] - center.y) ** 2) / sigma2)
        for center in region.centers
    ))


def estimate_growth_vectors(
    regions: Dict[str, TerritoryRegion],
    growth_window_m: int = 4,
    growth_time_decay_tau: float = 60.0,
) -> Dict[str, GrowthVector]:
    output: Dict[str, GrowthVector] = {}
    window = max(2, int(growth_window_m))
    tau = max(float(growth_time_decay_tau), 1e-6)
    for robot_id, region in regions.items():
        points = region.centers[-window:]
        if len(points) < 2:
            origin = (points[-1].x, points[-1].y) if points else (0.0, 0.0)
            last_id = points[-1].frontier_id if points else ''
            output[robot_id] = GrowthVector(robot_id, origin, (0.0, 0.0), 0.0, last_id, [
                point.frontier_id for point in points
            ])
            continue
        last_order = points[-1].order
        sum_x = 0.0
        sum_y = 0.0
        weight_sum = 0.0
        for previous, current in zip(points[:-1], points[1:]):
            dx = current.x - previous.x
            dy = current.y - previous.y
            norm = math.hypot(dx, dy)
            if norm <= 1e-9:
                continue
            age = max(0, last_order - current.order)
            weight = math.exp(-age / tau)
            sum_x += weight * dx / norm
            sum_y += weight * dy / norm
            weight_sum += weight
        norm = math.hypot(sum_x, sum_y)
        direction = (sum_x / norm, sum_y / norm) if norm > 1e-9 else (0.0, 0.0)
        output[robot_id] = GrowthVector(
            robot_id=robot_id,
            origin=(points[-1].x, points[-1].y),
            direction=direction,
            confidence=clamp(weight_sum / max(len(points) - 1, 1)),
            last_frontier_id=points[-1].frontier_id,
            supporting_frontier_ids=[point.frontier_id for point in points],
        )
    return output


def region_penalty(
    robot_id: str,
    point: Point2,
    regions: Dict[str, TerritoryRegion],
) -> float:
    return clamp(max(
        (influence_at(point, region) for owner, region in regions.items() if owner != robot_id),
        default=0.0,
    ))


def heading_penalty(
    robot_id: str,
    point: Point2,
    growth_vectors: Dict[str, GrowthVector],
    heading_sigma: float = 3.0,
) -> float:
    if heading_sigma <= 0.0:
        return 0.0
    sigma2 = 2.0 * heading_sigma * heading_sigma
    penalties = []
    for owner, growth in growth_vectors.items():
        if owner == robot_id or growth.confidence <= 0.0:
            continue
        dx = point[0] - growth.origin[0]
        dy = point[1] - growth.origin[1]
        dist = math.hypot(dx, dy)
        if dist <= 1e-9:
            continue
        vx = dx / dist
        vy = dy / dist
        alignment = max(0.0, growth.direction[0] * vx + growth.direction[1] * vy)
        penalties.append(alignment * math.exp(-(dist * dist) / sigma2))
    return clamp(max(penalties, default=0.0))


def lifecycle_penalty(frontier: FrontierEntity) -> float:
    state = int(frontier.current_state)
    if frontier.is_terminal:
        return 1.0
    if state in {FrontierEntity.FAILED, FrontierEntity.RELEASED}:
        return 0.4
    if state in {FrontierEntity.SELECTED, FrontierEntity.RESERVED, FrontierEntity.IN_PROGRESS}:
        return 0.8
    return 0.0


def duplicate_penalty(robot_id: str, frontier: FrontierEntity) -> float:
    owner = frontier.selected_by
    if owner and owner != robot_id and int(frontier.current_state) in {
        FrontierEntity.SELECTED, FrontierEntity.RESERVED, FrontierEntity.IN_PROGRESS,
    }:
        return 1.0
    return 0.0


def score_frontier(
    robot_id: str,
    frontier: FrontierEntity,
    robot_pose: Point2,
    regions: Dict[str, TerritoryRegion],
    growth_vectors: Dict[str, GrowthVector],
    weights: Dict[str, float],
    heading_sigma: float = 3.0,
) -> CandidateCost:
    point = point_from_frontier(frontier)
    travel = math.hypot(point[0] - robot_pose[0], point[1] - robot_pose[1])
    info_gain = clamp(frontier.confidence)
    life = lifecycle_penalty(frontier)
    duplicate = duplicate_penalty(robot_id, frontier)
    missing = 0.0
    stale = 1.0 if frontier.is_stale else 0.0
    failure = 1.0 if int(frontier.current_state) == FrontierEntity.FAILED else 0.0
    region = region_penalty(robot_id, point, regions)
    heading = heading_penalty(robot_id, point, growth_vectors, heading_sigma)
    score = (
        weights.get('distance', 1.0) * travel -
        weights.get('information_gain', 1.0) * info_gain +
        weights.get('lifecycle', 1.0) * life +
        weights.get('assignment', 2.0) * duplicate +
        weights.get('missing', 1.0) * missing +
        weights.get('stale', 1.0) * stale +
        weights.get('failure', 1.0) * failure +
        weights.get('region', 1.0) * region +
        weights.get('heading', 0.5) * heading
    )
    return CandidateCost(
        frontier_id=frontier.frontier_id,
        score=score,
        travel_cost=travel,
        info_gain=info_gain,
        lifecycle_risk=life,
        duplicate_penalty=duplicate,
        missing_uncertainty_penalty=missing,
        stale_penalty=stale,
        failure_history_penalty=failure,
        region_penalty=region,
        heading_penalty=heading,
    )
