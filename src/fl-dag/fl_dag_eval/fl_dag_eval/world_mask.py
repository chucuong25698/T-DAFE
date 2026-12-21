import math
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Tuple


Point2 = Tuple[float, float]


@dataclass(frozen=True)
class Box2D:
    x: float
    y: float
    yaw: float
    size_x: float
    size_y: float


@dataclass
class WorldMask:
    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    reachable: set

    def index(self, x: float, y: float):
        ix = int(math.floor((x - self.origin_x) / self.resolution))
        iy = int(math.floor((y - self.origin_y) / self.resolution))
        if ix < 0 or iy < 0 or ix >= self.width or iy >= self.height:
            return None
        return iy * self.width + ix


def _pose(value: str) -> Tuple[float, float, float]:
    parts = [float(item) for item in (value or '').split()]
    parts.extend([0.0] * (6 - len(parts)))
    return parts[0], parts[1], parts[5]


def _boxes(path: Path) -> List[Box2D]:
    root = ET.parse(path).getroot()
    output = []
    for link in root.findall('.//link'):
        link_x, link_y, link_yaw = _pose(link.findtext('pose', default=''))
        for collision in link.findall('collision'):
            size_text = collision.findtext('geometry/box/size')
            if not size_text:
                continue
            size = [float(item) for item in size_text.split()]
            collision_x, collision_y, collision_yaw = _pose(
                collision.findtext('pose', default='')
            )
            cos_yaw = math.cos(link_yaw)
            sin_yaw = math.sin(link_yaw)
            output.append(Box2D(
                x=link_x + cos_yaw * collision_x - sin_yaw * collision_y,
                y=link_y + sin_yaw * collision_x + cos_yaw * collision_y,
                yaw=link_yaw + collision_yaw,
                size_x=size[0],
                size_y=size[1],
            ))
    if not output:
        raise ValueError(f'No collision boxes found in {path}')
    return output


def _aabb(box: Box2D) -> Tuple[float, float, float, float]:
    cos_yaw = abs(math.cos(box.yaw))
    sin_yaw = abs(math.sin(box.yaw))
    half_x = 0.5 * (cos_yaw * box.size_x + sin_yaw * box.size_y)
    half_y = 0.5 * (sin_yaw * box.size_x + cos_yaw * box.size_y)
    return box.x - half_x, box.x + half_x, box.y - half_y, box.y + half_y


def _inside(box: Box2D, x: float, y: float, inflation: float) -> bool:
    dx = x - box.x
    dy = y - box.y
    cos_yaw = math.cos(box.yaw)
    sin_yaw = math.sin(box.yaw)
    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    return (
        abs(local_x) <= 0.5 * box.size_x + inflation and
        abs(local_y) <= 0.5 * box.size_y + inflation
    )


def build_world_mask(
    sdf_path: Path,
    seed_points: Iterable[Point2],
    resolution: float = 0.05,
    inflation: float = 0.18,
) -> WorldMask:
    boxes = _boxes(Path(sdf_path))
    bounds = [_aabb(box) for box in boxes]
    min_x = min(item[0] for item in bounds)
    max_x = max(item[1] for item in bounds)
    min_y = min(item[2] for item in bounds)
    max_y = max(item[3] for item in bounds)
    width = max(1, int(math.ceil((max_x - min_x) / resolution)))
    height = max(1, int(math.ceil((max_y - min_y) / resolution)))

    free = set()
    for iy in range(height):
        y = min_y + (iy + 0.5) * resolution
        for ix in range(width):
            x = min_x + (ix + 0.5) * resolution
            if not any(_inside(box, x, y, inflation) for box in boxes):
                free.add(iy * width + ix)

    starts = []
    for x, y in seed_points:
        ix = int(math.floor((x - min_x) / resolution))
        iy = int(math.floor((y - min_y) / resolution))
        index = iy * width + ix
        if 0 <= ix < width and 0 <= iy < height and index in free:
            starts.append(index)
    if not starts:
        raise ValueError(f'No seed point is free in {sdf_path}')

    reachable = set(starts)
    queue = deque(starts)
    while queue:
        index = queue.popleft()
        ix = index % width
        iy = index // width
        for nx, ny in ((ix - 1, iy), (ix + 1, iy), (ix, iy - 1), (ix, iy + 1)):
            if nx < 0 or ny < 0 or nx >= width or ny >= height:
                continue
            neighbor = ny * width + nx
            if neighbor in free and neighbor not in reachable:
                reachable.add(neighbor)
                queue.append(neighbor)

    return WorldMask(min_x, min_y, resolution, width, height, reachable)
