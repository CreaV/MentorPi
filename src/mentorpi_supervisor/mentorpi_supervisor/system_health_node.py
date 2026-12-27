"""Lightweight Raspberry Pi system health publisher for MentorPi.

Publishes JSON snapshots on ``/system/health`` (``std_msgs/msg/String``,
RELIABLE + TRANSIENT_LOCAL, depth=1) at ``publish_rate_hz`` (default 1.0 Hz).

All sampling and parsing logic lives in pure functions and
:class:`SystemHealthCollector` so it can be unit-tested on non-ROS / non-Linux
hosts without ``rclpy`` installed.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import re
import socket
import subprocess
import time
from typing import Any, Callable, Sequence

try:
    import rclpy
    from rclpy.node import Node as _RosNode
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
except ImportError:  # pragma: no cover - allows pure-Python unit tests without ROS 2
    rclpy = None
    _RosNode = object
    DurabilityPolicy = None
    QoSProfile = None
    ReliabilityPolicy = None
    String = None


PROC_UPTIME_PATH = '/proc/uptime'
PROC_STAT_PATH = '/proc/stat'
PROC_MEMINFO_PATH = '/proc/meminfo'
PROC_NET_WIRELESS_PATH = '/proc/net/wireless'
THERMAL_ZONE0_PATH = '/sys/class/thermal/thermal_zone0/temp'

DEFAULT_PUBLISH_RATE_HZ = 1.0
DEFAULT_WIFI_INTERFACE = 'wlan0'
DEFAULT_COMMAND_TIMEOUT_S = 1.5
MAX_COMMAND_TIMEOUT_S = 2.0

# Exact bit decoding from scripts/monitor_power.py.
THROTTLED_FLAGS: dict[int, str] = {
    0: 'undervoltage',
    1: 'frequency_capped',
    2: 'throttled',
    3: 'soft_temperature_limit',
    16: 'undervoltage_occurred',
    17: 'frequency_capped_occurred',
    18: 'throttled_occurred',
    19: 'soft_temperature_limit_occurred',
}

_EXT5V_RE = re.compile(r'EXT5V_V\s+volt\(\d+\)=([\d.]+)V')
_THROTTLED_RE = re.compile(r'throttled=(0x[0-9a-fA-F]+)')
_VCGENCMD_TEMP_RE = re.compile(r"temp=([-+]?\d+(?:\.\d+)?)'?C")
_IW_SIGNAL_RE = re.compile(r'signal:\s*(-?\d+(?:\.\d+)?)\s*dBm')
_IP_ADDR_RE = re.compile(
    r'^\s*\d+:\s+([^\s:@]+)(?:@\S+)?\s+inet\s+(\d{1,3}(?:\.\d{1,3}){3})(?:/\d+)?\b'
)


def parse_uptime(text: str) -> float:
    """Parse ``/proc/uptime`` and return system uptime in seconds."""
    parts = text.split()
    if not parts:
        raise ValueError('empty /proc/uptime')
    uptime_s = float(parts[0])
    if not math.isfinite(uptime_s) or uptime_s < 0.0:
        raise ValueError(f'invalid uptime value: {parts[0]!r}')
    return round(uptime_s, 2)


def parse_proc_stat_cpu(text: str) -> tuple[int, int]:
    """Parse the aggregate ``cpu`` line from ``/proc/stat`` -> ``(idle_ticks, total_ticks)``."""
    for line in text.splitlines():
        parts = line.split()
        if parts and parts[0] == 'cpu':
            if len(parts) < 5:
                raise ValueError(f'malformed /proc/stat cpu line: {line!r}')
            values = [int(token) for token in parts[1:]]
            if any(v < 0 for v in values):
                raise ValueError(f'negative tick count in /proc/stat: {line!r}')
            # Fields: user, nice, system, idle, iowait, irq, softirq, steal.
            # Linux already counts guest/guest_nice inside user/nice.
            total_ticks = sum(values[:8])
            idle_ticks = values[3] + (values[4] if len(values) > 4 else 0)
            return idle_ticks, total_ticks
    raise ValueError('missing aggregate cpu line in /proc/stat')


def compute_cpu_percent(
    prev: tuple[int, int] | None,
    curr: tuple[int, int],
) -> float | None:
    """Compute CPU utilization percent from consecutive ``(idle, total)`` tick pairs."""
    if prev is None:
        return None
    prev_idle, prev_total = prev
    curr_idle, curr_total = curr
    delta_total = curr_total - prev_total
    delta_idle = curr_idle - prev_idle
    if delta_total <= 0:
        return None
    busy_pct = ((delta_total - delta_idle) / delta_total) * 100.0
    return round(max(0.0, min(100.0, busy_pct)), 1)


def parse_meminfo(text: str) -> tuple[int, int, float]:
    """Parse ``/proc/meminfo`` -> ``(mem_used_mb, mem_total_mb, mem_percent)``."""
    values: dict[str, int] = {}
    for line in text.splitlines():
        if ':' not in line:
            continue
        key, rest = line.split(':', 1)
        key = key.strip()
        if key not in ('MemTotal', 'MemAvailable'):
            continue
        tokens = rest.split()
        if not tokens:
            continue
        values[key] = int(tokens[0])

    if 'MemTotal' not in values or 'MemAvailable' not in values:
        raise ValueError('missing MemTotal or MemAvailable in /proc/meminfo')

    total_kb = values['MemTotal']
    avail_kb = values['MemAvailable']
    if total_kb <= 0 or avail_kb < 0:
        raise ValueError(f'invalid meminfo values: total={total_kb}, avail={avail_kb}')

    used_kb = max(0, total_kb - avail_kb)
    used_mb = round(used_kb / 1024)
    total_mb = round(total_kb / 1024)
    mem_percent = round((used_kb / total_kb) * 100.0, 1)
    return used_mb, total_mb, mem_percent


def parse_thermal_zone_temp(text: str) -> float:
    """Parse ``/sys/class/thermal/thermal_zone0/temp`` (millidegrees C -> C)."""
    raw = text.strip()
    if not raw:
        raise ValueError('empty thermal_zone0 temp reading')
    temp_c = int(raw) / 1000.0
    if not math.isfinite(temp_c):
        raise ValueError(f'non-finite thermal temp: {raw!r}')
    return round(temp_c, 2)


def parse_vcgencmd_temp(text: str) -> float:
    """Parse ``vcgencmd measure_temp`` output (e.g. ``temp=48.3'C``)."""
    match = _VCGENCMD_TEMP_RE.search(text)
    if match is None:
        raise ValueError(f'unexpected vcgencmd measure_temp output: {text.strip()!r}')
    temp_c = float(match.group(1))
    if not math.isfinite(temp_c):
        raise ValueError(f'non-finite vcgencmd temp: {text.strip()!r}')
    return round(temp_c, 2)


def parse_vcgencmd_ext5v(text: str) -> float:
    """Parse ``vcgencmd pmic_read_adc EXT5V_V`` output."""
    match = _EXT5V_RE.search(text)
    if match is None:
        raise ValueError(f'unexpected vcgencmd pmic_read_adc output: {text.strip()!r}')
    voltage = float(match.group(1))
    if not math.isfinite(voltage):
        raise ValueError(f'non-finite EXT5V_V reading: {text.strip()!r}')
    return voltage


def parse_vcgencmd_throttled(text: str) -> tuple[str, list[str]]:
    """Parse ``vcgencmd get_throttled`` -> ``(throttled_hex, throttled_flags)``."""
    match = _THROTTLED_RE.search(text)
    if match is None:
        raise ValueError(f'unexpected vcgencmd get_throttled output: {text.strip()!r}')
    raw = int(match.group(1), 16)
    flags = [name for bit, name in THROTTLED_FLAGS.items() if raw & (1 << bit)]
    return hex(raw), flags


def parse_proc_net_wireless(text: str, iface: str) -> int | None:
    """Parse signal level (dBm) for ``iface`` from ``/proc/net/wireless``."""
    target = iface.strip()
    if not target:
        return None
    for line in text.splitlines():
        if ':' not in line:
            continue
        name, rest = line.split(':', 1)
        if name.strip() != target:
            continue
        parts = rest.split()
        if len(parts) < 3:
            raise ValueError(f'malformed /proc/net/wireless line for {target}: {line!r}')
        level_str = parts[2].rstrip('.')
        level_val = float(level_str)
        if not math.isfinite(level_val):
            raise ValueError(f'non-finite wireless level: {level_str!r}')
        rssi = int(round(level_val))
        # Linux wext-proc emits 0 or -256 when unassociated / level unavailable;
        # positive values are non-dBm quality scales.
        if rssi >= 0 or rssi <= -200:
            return None
        return rssi
    return None


def parse_iw_link_rssi(text: str) -> int | None:
    """Parse signal strength (dBm) from ``iw dev <iface> link`` output."""
    match = _IW_SIGNAL_RE.search(text)
    if match is None:
        return None
    val = float(match.group(1))
    if not math.isfinite(val):
        raise ValueError(f'non-finite iw signal: {match.group(1)!r}')
    return int(round(val))


def parse_ip_addresses(text: str) -> dict[str, str]:
    """Parse ``ip -4 -o addr show scope global`` -> ``{iface: ipv4}`` excluding ``lo``."""
    addresses: dict[str, str] = {}
    for line in text.splitlines():
        match = _IP_ADDR_RE.match(line)
        if match is None:
            continue
        iface, ip_addr = match.group(1), match.group(2)
        if iface == 'lo':
            continue
        if iface not in addresses:
            addresses[iface] = ip_addr
    return addresses


def _default_read_file(path: str) -> str:
    return Path(path).read_text(encoding='utf-8')


def _make_command_runner(timeout_s: float) -> Callable[[Sequence[str]], str]:
    clamped_timeout = max(0.1, min(float(timeout_s), MAX_COMMAND_TIMEOUT_S))

    def _run(cmd: Sequence[str]) -> str:
        return subprocess.check_output(
            list(cmd),
            text=True,
            stderr=subprocess.STDOUT,
            timeout=clamped_timeout,
        )

    return _run


class SystemHealthCollector:
    """Collects Raspberry Pi system metrics with injectable I/O for unit testing."""

    def __init__(
        self,
        wifi_interface: str = DEFAULT_WIFI_INTERFACE,
        *,
        command_timeout_s: float = DEFAULT_COMMAND_TIMEOUT_S,
        read_file_fn: Callable[[str], str] | None = None,
        run_command_fn: Callable[[Sequence[str]], str] | None = None,
        time_fn: Callable[[], float] | None = None,
        hostname_fn: Callable[[], str] | None = None,
        loadavg_fn: Callable[[], tuple[float, float, float]] | None = None,
    ) -> None:
        self._wifi_interface = wifi_interface
        self._read_file = read_file_fn or _default_read_file
        self._run_command = run_command_fn or _make_command_runner(command_timeout_s)
        self._time_fn = time_fn or time.time
        self._hostname_fn = hostname_fn or socket.gethostname
        self._loadavg_fn = loadavg_fn or os.getloadavg
        self._prev_cpu: tuple[int, int] | None = None

    def sample(self) -> dict[str, Any]:
        """Collect one health snapshot; never raises on individual metric failures."""
        errors: list[str] = []

        timestamp_s = round(float(self._time_fn()), 2)

        try:
            hostname = str(self._hostname_fn())
        except OSError as exc:
            hostname = ''
            errors.append(f'hostname: {exc}')

        uptime_s: float | None = None
        try:
            uptime_s = parse_uptime(self._read_file(PROC_UPTIME_PATH))
        except (OSError, ValueError) as exc:
            errors.append(f'uptime: {exc}')

        cpu_percent: float | None = None
        try:
            curr_cpu = parse_proc_stat_cpu(self._read_file(PROC_STAT_PATH))
            cpu_percent = compute_cpu_percent(self._prev_cpu, curr_cpu)
            self._prev_cpu = curr_cpu
        except (OSError, ValueError) as exc:
            errors.append(f'cpu: {exc}')

        load_1m: float | None = None
        try:
            load_vals = self._loadavg_fn()
            val = float(load_vals[0])
            if not math.isfinite(val):
                raise ValueError(f'non-finite load_1m: {val!r}')
            load_1m = round(val, 2)
        except (OSError, ValueError, TypeError, IndexError) as exc:
            errors.append(f'load_1m: {exc}')

        mem_used_mb: int | None = None
        mem_total_mb: int | None = None
        mem_percent: float | None = None
        try:
            mem_used_mb, mem_total_mb, mem_percent = parse_meminfo(
                self._read_file(PROC_MEMINFO_PATH)
            )
        except (OSError, ValueError) as exc:
            errors.append(f'meminfo: {exc}')

        soc_temp_c = self._sample_soc_temp(errors)

        ext5v_v: float | None = None
        try:
            ext5v_v = parse_vcgencmd_ext5v(
                self._run_command(('vcgencmd', 'pmic_read_adc', 'EXT5V_V'))
            )
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            errors.append(f'ext5v_v: {exc}')

        throttled_hex: str | None = None
        throttled_flags: list[str] | None = None
        try:
            throttled_hex, throttled_flags = parse_vcgencmd_throttled(
                self._run_command(('vcgencmd', 'get_throttled'))
            )
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            errors.append(f'throttled: {exc}')

        wifi_iface = self._wifi_interface.strip() if self._wifi_interface else None
        wifi_rssi_dbm = self._sample_wifi_rssi(wifi_iface, errors)

        ip_addresses: dict[str, str] = {}
        try:
            ip_addresses = parse_ip_addresses(
                self._run_command(('ip', '-4', '-o', 'addr', 'show', 'scope', 'global'))
            )
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            errors.append(f'ip_addresses: {exc}')

        return {
            'timestamp_s': timestamp_s,
            'hostname': hostname,
            'uptime_s': uptime_s,
            'cpu_percent': cpu_percent,
            'load_1m': load_1m,
            'mem_used_mb': mem_used_mb,
            'mem_total_mb': mem_total_mb,
            'mem_percent': mem_percent,
            'soc_temp_c': soc_temp_c,
            'ext5v_v': ext5v_v,
            'throttled_hex': throttled_hex,
            'throttled_flags': throttled_flags,
            'wifi_iface': wifi_iface,
            'wifi_rssi_dbm': wifi_rssi_dbm,
            'ip_addresses': ip_addresses,
            'errors': errors,
        }

    def sample_json(self) -> str:
        """Collect one health snapshot and serialize it as compact JSON."""
        return json.dumps(self.sample(), ensure_ascii=False, separators=(',', ':'))

    def _sample_soc_temp(self, errors: list[str]) -> float | None:
        try:
            return parse_thermal_zone_temp(self._read_file(THERMAL_ZONE0_PATH))
        except (OSError, ValueError) as tz_exc:
            try:
                return parse_vcgencmd_temp(
                    self._run_command(('vcgencmd', 'measure_temp'))
                )
            except (OSError, subprocess.SubprocessError, ValueError) as vc_exc:
                errors.append(
                    f'soc_temp: thermal_zone0 ({tz_exc}); vcgencmd ({vc_exc})'
                )
                return None

    def _sample_wifi_rssi(
        self,
        wifi_iface: str | None,
        errors: list[str],
    ) -> int | None:
        if not wifi_iface:
            return None

        proc_exc: Exception | None = None
        try:
            rssi = parse_proc_net_wireless(
                self._read_file(PROC_NET_WIRELESS_PATH), wifi_iface
            )
            if rssi is not None:
                return rssi
        except (OSError, ValueError) as exc:
            proc_exc = exc

        try:
            return parse_iw_link_rssi(
                self._run_command(('iw', 'dev', wifi_iface, 'link'))
            )
        except (OSError, subprocess.SubprocessError, ValueError) as iw_exc:
            if proc_exc is not None:
                errors.append(
                    f'wifi_rssi: /proc/net/wireless ({proc_exc}); iw ({iw_exc})'
                )
            return None


class SystemHealthNode(_RosNode):
    """ROS 2 node publishing system health JSON on ``/system/health``."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError('rclpy is not installed; cannot instantiate SystemHealthNode')
        super().__init__('system_health_node')

        self.declare_parameter('publish_rate_hz', DEFAULT_PUBLISH_RATE_HZ)
        self.declare_parameter('wifi_interface', DEFAULT_WIFI_INTERFACE)
        self.declare_parameter('command_timeout_s', DEFAULT_COMMAND_TIMEOUT_S)

        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            self.get_logger().warn(
                f'invalid publish_rate_hz={rate_hz}; falling back to {DEFAULT_PUBLISH_RATE_HZ}'
            )
            rate_hz = DEFAULT_PUBLISH_RATE_HZ

        wifi_interface = str(self.get_parameter('wifi_interface').value)
        timeout_s = float(self.get_parameter('command_timeout_s').value)
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            timeout_s = DEFAULT_COMMAND_TIMEOUT_S
        timeout_s = min(timeout_s, MAX_COMMAND_TIMEOUT_S)

        self._collector = SystemHealthCollector(
            wifi_interface=wifi_interface,
            command_timeout_s=timeout_s,
        )

        health_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub = self.create_publisher(String, '/system/health', health_qos)
        self._timer = self.create_timer(1.0 / rate_hz, self._publish_health)

        # Publish immediately so late subscribers get a latched snapshot and
        # /proc/stat is primed before the first periodic tick.
        self._publish_health()
        self.get_logger().info(
            f'System health node ready (/system/health @ {rate_hz:g} Hz, wifi={wifi_interface!r})'
        )

    def _publish_health(self) -> None:
        try:
            msg = String()
            msg.data = self._collector.sample_json()
            self._pub.publish(msg)
        except Exception as exc:  # pragma: no cover - belt-and-suspenders guard
            self.get_logger().error(f'system health publish error: {exc}')


def main(args: list[str] | None = None) -> None:
    if rclpy is None:
        raise RuntimeError('rclpy is not installed; cannot run system_health_node')
    rclpy.init(args=args)
    node = SystemHealthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
