from pathlib import Path

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


STATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
)


def robot_list(value: str):
    return [item.strip() for item in str(value).split(',') if item.strip()]


def run_directory(output_dir: str, run_id: str) -> Path:
    path = Path(str(output_dir)) / str(run_id)
    path.mkdir(parents=True, exist_ok=True)
    return path


def stamp_to_float(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9
