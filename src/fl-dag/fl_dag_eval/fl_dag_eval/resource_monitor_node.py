import os
from pathlib import Path
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import run_directory
from .csv_writer import CsvWriter


class ResourceMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__('resource_monitor')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('pids', '')
        self.declare_parameter('sample_period', 1.0)
        self._run_id = str(self.get_parameter('run_id').value)
        configured = [
            int(item) for item in str(self.get_parameter('pids').value).split(',')
            if item.strip().isdigit()
        ]
        self._pids = configured
        self._session_id = os.getsid(0)
        self._clock_ticks = os.sysconf(os.sysconf_names['SC_CLK_TCK'])
        self._last_cpu = {}
        self._last_sample_time = time.monotonic()
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'resource_metrics.csv', [
            'run_id', 'sim_time', 'pid', 'process_name', 'rss_mb',
            'vms_mb', 'thread_count', 'cpu_percent', 'scope',
        ])
        self.create_timer(float(self.get_parameter('sample_period').value), self._sample)

    def _discover_pids(self):
        if self._pids:
            return list(self._pids)
        output = []
        for item in Path('/proc').iterdir():
            if not item.name.isdigit():
                continue
            try:
                if os.getsid(int(item.name)) == self._session_id:
                    output.append(int(item.name))
            except (OSError, ProcessLookupError, PermissionError):
                continue
        return sorted(output)

    @staticmethod
    def _read_status(pid: int):
        values = {'Name': '', 'VmRSS': '0 kB', 'VmSize': '0 kB', 'Threads': '0'}
        path = Path(f'/proc/{pid}/status')
        stat_path = Path(f'/proc/{pid}/stat')
        if not path.exists() or not stat_path.exists():
            return None
        for line in path.read_text(encoding='utf-8').splitlines():
            key, _, value = line.partition(':')
            if key in values:
                values[key] = value.strip()
        try:
            stat = stat_path.read_text(encoding='utf-8')
            fields = stat[stat.rfind(')') + 2:].split()
            cpu_ticks = int(fields[11]) + int(fields[12])
        except (OSError, ValueError, IndexError):
            return None
        kb = lambda value: float(value.split()[0]) / 1024.0
        return (
            values['Name'], kb(values['VmRSS']), kb(values['VmSize']),
            int(values['Threads']), cpu_ticks,
        )

    def _sample(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        monotonic_now = time.monotonic()
        interval = max(monotonic_now - self._last_sample_time, 1e-9)
        totals = {'rss': 0.0, 'vms': 0.0, 'threads': 0, 'cpu': 0.0}
        live_pids = set()
        for pid in self._discover_pids():
            values = self._read_status(pid)
            if values is None:
                continue
            live_pids.add(pid)
            name, rss, vms, threads, cpu_ticks = values
            previous = self._last_cpu.get(pid)
            cpu_percent = 0.0
            if previous is not None:
                cpu_percent = max(
                    0.0,
                    (cpu_ticks - previous) / self._clock_ticks / interval * 100.0,
                )
            self._last_cpu[pid] = cpu_ticks
            totals['rss'] += rss
            totals['vms'] += vms
            totals['threads'] += threads
            totals['cpu'] += cpu_percent
            self._writer.write({
                'run_id': self._run_id,
                'sim_time': now,
                'pid': pid,
                'process_name': name,
                'rss_mb': rss,
                'vms_mb': vms,
                'thread_count': threads,
                'cpu_percent': cpu_percent,
                'scope': 'process',
            })
        self._writer.write({
            'run_id': self._run_id,
            'sim_time': now,
            'pid': 0,
            'process_name': 'experiment_session_total',
            'rss_mb': totals['rss'],
            'vms_mb': totals['vms'],
            'thread_count': totals['threads'],
            'cpu_percent': totals['cpu'],
            'scope': 'session_total',
        })
        self._last_cpu = {
            pid: ticks for pid, ticks in self._last_cpu.items() if pid in live_pids
        }
        self._last_sample_time = monotonic_now

    def destroy_node(self):
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ResourceMonitorNode()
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
