import math

from nav_msgs.msg import OccupancyGrid


def normalized_frame(frame_id: str) -> str:
    return str(frame_id or '').lstrip('/')


def is_disk_fully_known(
    grid: OccupancyGrid,
    x: float,
    y: float,
    frame_id: str,
    radius_cells: int = 10,
) -> bool:
    """Return true when every cell in the disk is known, free or occupied."""
    if grid is None:
        return False
    if normalized_frame(frame_id) != normalized_frame(grid.header.frame_id):
        return False

    width = int(grid.info.width)
    height = int(grid.info.height)
    resolution = float(grid.info.resolution)
    radius = max(0, int(radius_cells))
    if (
        width <= 0 or height <= 0 or resolution <= 0.0 or
        len(grid.data) < width * height
    ):
        return False

    origin = grid.info.origin
    q = origin.orientation
    yaw = math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )
    dx = float(x) - float(origin.position.x)
    dy = float(y) - float(origin.position.y)
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    center_x = int(math.floor(local_x / resolution))
    center_y = int(math.floor(local_y / resolution))

    checked = 0
    radius_squared = radius * radius
    for offset_y in range(-radius, radius + 1):
        for offset_x in range(-radius, radius + 1):
            if offset_x * offset_x + offset_y * offset_y > radius_squared:
                continue
            cell_x = center_x + offset_x
            cell_y = center_y + offset_y
            if cell_x < 0 or cell_y < 0 or cell_x >= width or cell_y >= height:
                return False
            value = int(grid.data[cell_y * width + cell_x])
            if value < 0:
                return False
            checked += 1
    return checked > 0
