import copy
from collections import defaultdict
import hashlib
import heapq
import itertools
from typing import Tuple

from fl_dag_msgs.msg import DAGAck, DAGBlock, MissingBlock, NetworkDecision, RobotPose
from rclpy.serialization import serialize_message
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


QOS = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)


class NetworkImpairmentRelayNode(Node):
    CHANNELS = {
        'blocks': DAGBlock,
        'missing_requests': MissingBlock,
        'retransmits': DAGBlock,
        'acks': DAGAck,
        'poses': RobotPose,
    }

    def __init__(self) -> None:
        super().__init__('network_impairment_relay')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('seed', 0)
        self.declare_parameter('loss_rate', 0.0)
        self.declare_parameter('delay_ms', 0.0)
        self.declare_parameter('jitter_ms', 0.0)
        self.declare_parameter('blackout_windows', '')
        self._run_id = str(self.get_parameter('run_id').value)
        self._robots = [
            item.strip() for item in str(self.get_parameter('robots').value).split(',')
            if item.strip()
        ]
        self._seed = int(self.get_parameter('seed').value)
        self._loss_rate = min(1.0, max(0.0, float(self.get_parameter('loss_rate').value)))
        self._delay_ms = max(0.0, float(self.get_parameter('delay_ms').value))
        self._jitter_ms = max(0.0, float(self.get_parameter('jitter_ms').value))
        self._blackouts = self._parse_blackouts(
            str(self.get_parameter('blackout_windows').value)
        )
        self._start_time = None
        self._queue = []
        self._sequence = itertools.count()
        self._attempts = defaultdict(int)
        self._input_subscriptions = []
        self._channel_publishers = {}
        self._decision_pub = self.create_publisher(
            NetworkDecision, '/evaluation/network_decisions', QOS
        )

        for receiver in self._robots:
            for channel, message_type in self.CHANNELS.items():
                topic = f'/{receiver}/fl_dag/rx/{channel}'
                self._channel_publishers[(receiver, channel)] = self.create_publisher(
                    message_type, topic, QOS
                )
        for sender in self._robots:
            for channel, message_type in self.CHANNELS.items():
                topic = f'/{sender}/fl_dag/tx/{channel}'
                self._input_subscriptions.append(self.create_subscription(
                    message_type,
                    topic,
                    lambda msg, s=sender, c=channel: self._on_message(s, c, msg),
                    QOS,
                ))
        self.create_timer(0.01, self._flush_queue)

    @staticmethod
    def _parse_blackouts(value: str):
        windows = []
        for item in value.split(','):
            if not item.strip():
                continue
            start, end = item.split('-', 1)
            windows.append((float(start), float(end)))
        return windows

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _message_identity(self, channel: str, msg) -> Tuple[str, int]:
        if isinstance(msg, DAGBlock):
            return msg.block_id, int(msg.payload_bytes)
        if isinstance(msg, MissingBlock):
            identity = f'{msg.requester_robot_id}:{msg.missing_block_hash}:{msg.retry_count}'
            return identity, len(identity.encode('utf-8'))
        if isinstance(msg, RobotPose):
            identity = (
                f'{msg.robot_id}:{msg.pose.header.stamp.sec}:'
                f'{msg.pose.header.stamp.nanosec}'
            )
            return identity, len(serialize_message(msg))
        identity = f'{msg.ack_robot_id}:{msg.block_id}:{int(msg.accepted)}'
        return identity, len(identity.encode('utf-8'))

    def _unit(self, *parts) -> float:
        raw = ':'.join(str(part) for part in (self._seed,) + parts)
        value = int(hashlib.sha256(raw.encode('utf-8')).hexdigest()[:16], 16)
        return value / float(0xFFFFFFFFFFFFFFFF)

    def _in_blackout(self, elapsed: float) -> bool:
        return any(start <= elapsed <= end for start, end in self._blackouts)

    def _next_attempt(
        self, sender: str, receiver: str, channel: str, message_id: str
    ) -> int:
        key = (sender, receiver, channel, message_id)
        attempt = self._attempts[key]
        self._attempts[key] += 1
        return attempt

    def _on_message(self, sender: str, channel: str, msg) -> None:
        if self._start_time is None:
            self._start_time = self._now()
        message_id, payload_bytes = self._message_identity(channel, msg)
        for receiver in self._robots:
            if receiver == sender:
                continue
            elapsed = self._now() - self._start_time
            blackout = self._in_blackout(elapsed)
            attempt = self._next_attempt(
                sender, receiver, channel, message_id
            )
            dropped = self._unit(
                sender, receiver, channel, message_id, attempt, 'loss'
            ) < self._loss_rate
            jitter = (
                2.0 * self._unit(
                    sender, receiver, channel, message_id, attempt, 'jitter'
                ) - 1.0
            )
            configured_delay = max(0.0, self._delay_ms + jitter * self._jitter_ms)
            if blackout or dropped:
                decision = NetworkDecision.BLACKOUT if blackout else NetworkDecision.DROP
                self._publish_decision(
                    sender, receiver, channel, message_id, payload_bytes,
                    decision, configured_delay, 0.0,
                )
                continue
            publisher = self._channel_publishers[(receiver, channel)]
            if configured_delay <= 0.0:
                publisher.publish(copy.deepcopy(msg))
                self._publish_decision(
                    sender, receiver, channel, message_id, payload_bytes,
                    NetworkDecision.FORWARD, 0.0, 0.0,
                )
                continue
            scheduled = self._now()
            heapq.heappush(
                self._queue,
                (
                    scheduled + configured_delay / 1000.0,
                    next(self._sequence), publisher, copy.deepcopy(msg),
                    sender, receiver, channel, message_id, payload_bytes,
                    configured_delay, scheduled,
                ),
            )

    def _flush_queue(self) -> None:
        now = self._now()
        while self._queue and self._queue[0][0] <= now:
            (
                _, _, publisher, msg, sender, receiver, channel, message_id,
                payload_bytes, configured_delay, scheduled,
            ) = heapq.heappop(self._queue)
            publisher.publish(msg)
            self._publish_decision(
                sender, receiver, channel, message_id, payload_bytes,
                NetworkDecision.DELAY, configured_delay,
                (now - scheduled) * 1000.0,
            )

    def _publish_decision(
        self, sender, receiver, channel, message_id, payload_bytes,
        decision, configured_delay, actual_delay,
    ) -> None:
        msg = NetworkDecision()
        msg.run_id = self._run_id
        msg.timestamp = self.get_clock().now().to_msg()
        msg.sender = sender
        msg.receiver = receiver
        msg.channel = channel
        msg.message_id = message_id
        msg.payload_bytes = int(payload_bytes)
        msg.decision = int(decision)
        msg.configured_delay_ms = float(configured_delay)
        msg.actual_delay_ms = float(actual_delay)
        msg.seed = self._seed
        self._decision_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NetworkImpairmentRelayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        if rclpy.ok() or 'Unable to convert call argument' not in str(exc):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
