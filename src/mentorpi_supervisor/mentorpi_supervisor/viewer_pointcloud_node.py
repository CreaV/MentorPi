"""Lazy, rate-limited 3D PointCloud2 downsampler for remote mobile/web viewing.

Monitors subscriber count on ``/viewer/points_3d`` (``sensor_msgs/msg/PointCloud2``,
RELIABLE, depth=1). Only subscribes to ``/camera/depth/points`` while at least
one downstream subscriber is connected, and destroys the upstream subscription
as soon as subscriber count drops to zero (0% CPU and 0 bandwidth when nobody
is viewing 3D).

All point-cloud parsing, filtering, decimation, packing, and lazy-relay state
logic is implemented in pure Python (+ optional NumPy fast path) with ``rclpy``
guarded so unit tests run cleanly without ROS 2 installed.
"""
from __future__ import annotations

import array
from dataclasses import dataclass
import math
import struct
import time
from typing import Any, Callable, Sequence

try:
    import numpy as np
except ImportError:  # pragma: no cover - pure-Python fallback still works
    np = None

try:
    import rclpy
    from rclpy.node import Node as _RosNode
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField
except ImportError:  # pragma: no cover - allows unit tests without ROS 2
    rclpy = None
    _RosNode = object
    DurabilityPolicy = None
    QoSProfile = None
    ReliabilityPolicy = None
    PointCloud2 = None
    PointField = None


# sensor_msgs/msg/PointField datatype constants.
INT32 = 5
UINT32 = 6
FLOAT32 = 7

DEFAULT_INPUT_TOPIC = '/camera/depth/points'
DEFAULT_OUTPUT_TOPIC = '/viewer/points_3d'
DEFAULT_MAX_RATE_HZ = 2.5
DEFAULT_MAX_POINTS = 2400
DEFAULT_MIN_Z = 0.15
DEFAULT_MAX_Z = 5.0
DEFAULT_POLL_INTERVAL_S = 0.2


@dataclass(frozen=True)
class PointFieldSpec:
    """Lightweight mirror of ``sensor_msgs/msg/PointField``."""

    name: str
    offset: int
    datatype: int
    count: int = 1


@dataclass(frozen=True)
class CompactCloud:
    """Compact unorganized little-endian ``PointCloud2`` payload."""

    width: int
    height: int
    fields: tuple[PointFieldSpec, ...]
    is_bigendian: bool
    point_step: int
    row_step: int
    data: bytes
    is_dense: bool = True
    has_rgb: bool = False


def _read_field_spec(field: Any) -> PointFieldSpec:
    if isinstance(field, PointFieldSpec):
        return field
    if isinstance(field, dict):
        return PointFieldSpec(
            name=str(field['name']),
            offset=int(field['offset']),
            datatype=int(field['datatype']),
            count=int(field.get('count', 1)),
        )
    return PointFieldSpec(
        name=str(field.name),
        offset=int(field.offset),
        datatype=int(field.datatype),
        count=int(getattr(field, 'count', 1)),
    )


def _resolve_fields(
    fields: Sequence[Any],
    point_step: int,
) -> tuple[int, int, int, tuple[str, int, int] | None]:
    """Return ``(x_off, y_off, z_off, color_spec)`` or raise ``ValueError``."""
    by_name: dict[str, PointFieldSpec] = {}
    for raw_field in fields:
        spec = _read_field_spec(raw_field)
        by_name[spec.name] = spec

    xyz_offsets: list[int] = []
    for axis in ('x', 'y', 'z'):
        spec = by_name.get(axis)
        if spec is None:
            raise ValueError(f'PointCloud2 missing required field {axis!r}')
        if spec.datatype != FLOAT32:
            raise ValueError(
                f'PointCloud2 field {axis!r} must be FLOAT32 (7), got {spec.datatype}'
            )
        if spec.offset < 0 or spec.offset + 4 > point_step:
            raise ValueError(
                f'PointCloud2 field {axis!r} offset {spec.offset} out of bounds for '
                f'point_step={point_step}'
            )
        xyz_offsets.append(spec.offset)

    color_spec: tuple[str, int, int] | None = None
    for cname in ('rgb', 'rgba'):
        spec = by_name.get(cname)
        if spec is None:
            continue
        if (
            spec.datatype in (FLOAT32, UINT32, INT32)
            and spec.offset >= 0
            and spec.offset + 4 <= point_step
        ):
            color_spec = (spec.name, spec.offset, spec.datatype)
            break

    return xyz_offsets[0], xyz_offsets[1], xyz_offsets[2], color_spec


def _build_output_fields(
    color_spec: tuple[str, int, int] | None,
) -> tuple[tuple[PointFieldSpec, ...], int]:
    base = (
        PointFieldSpec('x', 0, FLOAT32, 1),
        PointFieldSpec('y', 4, FLOAT32, 1),
        PointFieldSpec('z', 8, FLOAT32, 1),
    )
    if color_spec is None:
        return base, 12
    cname, _, cdtype = color_spec
    return base + (PointFieldSpec(cname, 12, cdtype, 1),), 16


def _to_byte_view(data: bytes | bytearray | memoryview | Sequence[int]) -> memoryview:
    if isinstance(data, memoryview):
        return data if data.format == 'B' else data.cast('B')
    if isinstance(data, (bytes, bytearray, array.array)):
        mv = memoryview(data)
        return mv if mv.format == 'B' else mv.cast('B')
    return memoryview(bytes(data))


def _decimate_numpy(
    raw_view: memoryview,
    *,
    width: int,
    height: int,
    point_step: int,
    row_step: int,
    is_bigendian: bool,
    x_off: int,
    y_off: int,
    z_off: int,
    color_off: int | None,
    max_points: int,
    min_z: float,
    max_z: float,
) -> tuple[int, bytes]:
    buf = np.frombuffer(raw_view, dtype=np.uint8)
    row_bytes = width * point_step

    if height <= 1 or row_step <= 0 or row_step == row_bytes:
        n_pts = min(width * height, buf.size // point_step)
        if n_pts <= 0:
            return 0, b''
        flat_bytes = buf[: n_pts * point_step]
    elif row_step > row_bytes:
        n_rows = min(height, buf.size // row_step)
        if n_rows > 0:
            rows = buf[: n_rows * row_step].reshape(n_rows, row_step)
            flat_bytes = np.ascontiguousarray(rows[:, :row_bytes]).reshape(-1)
        elif buf.size >= row_bytes:
            flat_bytes = buf[:row_bytes]
        else:
            return 0, b''
    else:
        n_pts = min(width * height, buf.size // point_step)
        if n_pts <= 0:
            return 0, b''
        flat_bytes = buf[: n_pts * point_step]

    endian = '>' if is_bigendian else '<'
    names = ['x', 'y', 'z']
    formats = [f'{endian}f4', f'{endian}f4', f'{endian}f4']
    offsets = [x_off, y_off, z_off]
    if color_off is not None:
        names.append('c')
        formats.append(f'{endian}u4')
        offsets.append(color_off)

    in_dtype = np.dtype(
        {
            'names': names,
            'formats': formats,
            'offsets': offsets,
            'itemsize': point_step,
        }
    )
    pts = np.frombuffer(flat_bytes, dtype=in_dtype)

    x = pts['x']
    y = pts['y']
    z = pts['z']
    min_z_f32 = np.float32(min_z)
    max_z_f32 = np.float32(max_z)
    valid_mask = (
        np.isfinite(x)
        & np.isfinite(y)
        & np.isfinite(z)
        & (z > min_z_f32)
        & (z < max_z_f32)
    )
    valid_idx = np.flatnonzero(valid_mask)
    n_valid = int(valid_idx.size)
    if n_valid == 0:
        return 0, b''

    if n_valid > max_points:
        sel = (np.arange(max_points, dtype=np.int64) * n_valid) // max_points
        chosen = valid_idx[sel]
    else:
        chosen = valid_idx

    n_out = int(chosen.size)
    if color_off is not None:
        out_dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('c', '<u4')])
        out = np.empty(n_out, dtype=out_dtype)
        out['x'] = x[chosen]
        out['y'] = y[chosen]
        out['z'] = z[chosen]
        out['c'] = pts['c'][chosen]
    else:
        out_dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4')])
        out = np.empty(n_out, dtype=out_dtype)
        out['x'] = x[chosen]
        out['y'] = y[chosen]
        out['z'] = z[chosen]

    return n_out, out.tobytes()


def _decimate_python(
    raw_view: memoryview,
    *,
    width: int,
    height: int,
    point_step: int,
    row_step: int,
    is_bigendian: bool,
    x_off: int,
    y_off: int,
    z_off: int,
    color_off: int | None,
    max_points: int,
    min_z: float,
    max_z: float,
) -> tuple[int, bytes]:
    endian = '>' if is_bigendian else '<'
    f_unpack = struct.Struct(f'{endian}f').unpack_from
    u_unpack = struct.Struct(f'{endian}I').unpack_from
    xyz_contiguous = (y_off == x_off + 4) and (z_off == x_off + 8)
    xyz_unpack = struct.Struct(f'{endian}3f').unpack_from if xyz_contiguous else None

    buf_len = len(raw_view)
    row_bytes = width * point_step
    padded_rows = height > 1 and row_step > row_bytes

    valid: list[tuple[Any, ...]] = []
    isfinite = math.isfinite

    if padded_rows:
        n_rows = min(height, buf_len // row_step)
        if n_rows == 0 and buf_len >= row_bytes:
            n_rows = 1
        row_starts = [r * row_step for r in range(n_rows)]
        cols = width
    else:
        n_pts = min(width * height, buf_len // point_step)
        if n_pts <= 0:
            return 0, b''
        row_starts = [0]
        cols = n_pts

    min_z_f32 = struct.unpack('<f', struct.pack('<f', min_z))[0]
    max_z_f32 = struct.unpack('<f', struct.pack('<f', max_z))[0]

    for r_start in row_starts:
        for col in range(cols):
            base = r_start + col * point_step
            if base + point_step > buf_len:
                break
            if xyz_unpack is not None:
                x, y, z = xyz_unpack(raw_view, base + x_off)
            else:
                x = f_unpack(raw_view, base + x_off)[0]
                y = f_unpack(raw_view, base + y_off)[0]
                z = f_unpack(raw_view, base + z_off)[0]
            if not (isfinite(x) and isfinite(y) and isfinite(z)):
                continue
            if not (min_z_f32 < z < max_z_f32):
                continue
            if color_off is not None:
                c = u_unpack(raw_view, base + color_off)[0]
                valid.append((x, y, z, c))
            else:
                valid.append((x, y, z))

    n_valid = len(valid)
    if n_valid == 0:
        return 0, b''

    if n_valid > max_points:
        selected = [valid[(i * n_valid) // max_points] for i in range(max_points)]
    else:
        selected = valid

    n_out = len(selected)
    if color_off is not None:
        pack_into = struct.Struct('<3fI').pack_into
        out_buf = bytearray(n_out * 16)
        for i, (x, y, z, c) in enumerate(selected):
            pack_into(out_buf, i * 16, x, y, z, c)
    else:
        pack_into = struct.Struct('<3f').pack_into
        out_buf = bytearray(n_out * 12)
        for i, (x, y, z) in enumerate(selected):
            pack_into(out_buf, i * 12, x, y, z)

    return n_out, bytes(out_buf)


def decimate_pointcloud2(
    *,
    width: int,
    height: int,
    fields: Sequence[Any],
    is_bigendian: bool,
    point_step: int,
    row_step: int,
    data: bytes | bytearray | memoryview | Sequence[int],
    max_points: int = DEFAULT_MAX_POINTS,
    min_z: float = DEFAULT_MIN_Z,
    max_z: float = DEFAULT_MAX_Z,
    use_numpy: bool | None = None,
) -> CompactCloud:
    """Filter and stride-decimate a raw ``PointCloud2`` into a compact little-endian payload.

    Keeps only finite points with ``min_z < z < max_z``, uniformly stride-decimating
    to at most ``max_points`` points and packing 12-byte XYZ (or 16-byte XYZ+RGB/RGBA).
    """
    if point_step <= 0:
        raise ValueError(f'point_step must be positive, got {point_step}')

    x_off, y_off, z_off, color_spec = _resolve_fields(fields, point_step)
    out_fields, out_point_step = _build_output_fields(color_spec)
    has_rgb = color_spec is not None
    color_off = color_spec[1] if color_spec is not None else None

    if max_points <= 0 or width <= 0 or height <= 0:
        return CompactCloud(
            width=0,
            height=1,
            fields=out_fields,
            is_bigendian=False,
            point_step=out_point_step,
            row_step=0,
            data=b'',
            is_dense=True,
            has_rgb=has_rgb,
        )

    raw_view = _to_byte_view(data)
    if len(raw_view) < point_step:
        return CompactCloud(
            width=0,
            height=1,
            fields=out_fields,
            is_bigendian=False,
            point_step=out_point_step,
            row_step=0,
            data=b'',
            is_dense=True,
            has_rgb=has_rgb,
        )

    should_use_numpy = (np is not None) if use_numpy is None else bool(use_numpy)
    if should_use_numpy and np is None:
        raise RuntimeError('numpy is requested but not installed')

    fn = _decimate_numpy if should_use_numpy else _decimate_python
    n_out, out_bytes = fn(
        raw_view,
        width=width,
        height=height,
        point_step=point_step,
        row_step=row_step,
        is_bigendian=bool(is_bigendian),
        x_off=x_off,
        y_off=y_off,
        z_off=z_off,
        color_off=color_off,
        max_points=max_points,
        min_z=min_z,
        max_z=max_z,
    )

    return CompactCloud(
        width=n_out,
        height=1,
        fields=out_fields,
        is_bigendian=False,
        point_step=out_point_step,
        row_step=n_out * out_point_step,
        data=out_bytes,
        is_dense=True,
        has_rgb=has_rgb,
    )


class LazyPointCloudRelay:
    """Pure state machine for lazy upstream subscription + output rate throttling."""

    def __init__(
        self,
        *,
        max_rate_hz: float = DEFAULT_MAX_RATE_HZ,
        max_points: int = DEFAULT_MAX_POINTS,
        min_z: float = DEFAULT_MIN_Z,
        max_z: float = DEFAULT_MAX_Z,
        subscribe_fn: Callable[[], None],
        unsubscribe_fn: Callable[[], None],
        clock_fn: Callable[[], float] | None = None,
    ) -> None:
        if not math.isfinite(max_rate_hz) or max_rate_hz <= 0.0:
            raise ValueError(f'max_rate_hz must be positive, got {max_rate_hz}')
        if max_points <= 0:
            raise ValueError(f'max_points must be positive, got {max_points}')
        self._min_interval_s = 1.0 / float(max_rate_hz)
        self._max_points = int(max_points)
        self._min_z = float(min_z)
        self._max_z = float(max_z)
        self._subscribe_fn = subscribe_fn
        self._unsubscribe_fn = unsubscribe_fn
        self._clock_fn = clock_fn or time.monotonic
        self._subscribed = False
        self._last_publish_s: float | None = None

    @property
    def subscribed(self) -> bool:
        return self._subscribed

    def sync_subscription(self, subscriber_count: int) -> bool:
        """Align upstream subscription state with downstream ``subscriber_count``."""
        if subscriber_count > 0 and not self._subscribed:
            self._subscribe_fn()
            self._subscribed = True
            self._last_publish_s = None
        elif subscriber_count <= 0 and self._subscribed:
            self._unsubscribe_fn()
            self._subscribed = False
            self._last_publish_s = None
        return self._subscribed

    def should_process(self, subscriber_count: int, now_s: float | None = None) -> bool:
        """Return True iff downstream has subscribers and throttle interval elapsed."""
        if subscriber_count <= 0:
            return False
        now = self._clock_fn() if now_s is None else now_s
        if self._last_publish_s is not None and (now - self._last_publish_s) < self._min_interval_s:
            return False
        return True

    def process_frame(
        self,
        *,
        subscriber_count: int,
        width: int,
        height: int,
        fields: Sequence[Any],
        is_bigendian: bool,
        point_step: int,
        row_step: int,
        data: bytes | bytearray | memoryview | Sequence[int],
        now_s: float | None = None,
        use_numpy: bool | None = None,
    ) -> CompactCloud | None:
        """Rate-limit and decimate one incoming cloud; returns ``None`` when dropped."""
        now = self._clock_fn() if now_s is None else now_s
        if subscriber_count <= 0:
            self.sync_subscription(0)
            return None
        if not self.should_process(subscriber_count, now_s=now):
            return None

        compact = decimate_pointcloud2(
            width=width,
            height=height,
            fields=fields,
            is_bigendian=is_bigendian,
            point_step=point_step,
            row_step=row_step,
            data=data,
            max_points=self._max_points,
            min_z=self._min_z,
            max_z=self._max_z,
            use_numpy=use_numpy,
        )
        self._last_publish_s = now
        return compact


class ViewerPointCloudNode(_RosNode):
    """ROS 2 node lazily relaying compact 3D point clouds to ``/viewer/points_3d``."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError('rclpy is not installed; cannot instantiate ViewerPointCloudNode')
        super().__init__('viewer_pointcloud_node')

        self.declare_parameter('input_topic', DEFAULT_INPUT_TOPIC)
        self.declare_parameter('output_topic', DEFAULT_OUTPUT_TOPIC)
        self.declare_parameter('max_rate_hz', DEFAULT_MAX_RATE_HZ)
        self.declare_parameter('max_points', DEFAULT_MAX_POINTS)
        self.declare_parameter('min_z', DEFAULT_MIN_Z)
        self.declare_parameter('max_z', DEFAULT_MAX_Z)
        self.declare_parameter('poll_interval_s', DEFAULT_POLL_INTERVAL_S)

        self._input_topic = str(self.get_parameter('input_topic').value)
        self._output_topic = str(self.get_parameter('output_topic').value)

        max_rate_hz = float(self.get_parameter('max_rate_hz').value)
        if not math.isfinite(max_rate_hz) or max_rate_hz <= 0.0:
            self.get_logger().warn(
                f'invalid max_rate_hz={max_rate_hz}; falling back to {DEFAULT_MAX_RATE_HZ}'
            )
            max_rate_hz = DEFAULT_MAX_RATE_HZ

        max_points = int(self.get_parameter('max_points').value)
        if max_points <= 0:
            self.get_logger().warn(
                f'invalid max_points={max_points}; falling back to {DEFAULT_MAX_POINTS}'
            )
            max_points = DEFAULT_MAX_POINTS

        min_z = float(self.get_parameter('min_z').value)
        max_z = float(self.get_parameter('max_z').value)
        poll_interval_s = float(self.get_parameter('poll_interval_s').value)
        if not math.isfinite(poll_interval_s) or poll_interval_s <= 0.0:
            poll_interval_s = DEFAULT_POLL_INTERVAL_S

        # Output: RELIABLE + VOLATILE depth=1 for rosbridge / Foxglove compatibility.
        output_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        # Input: BEST_EFFORT + VOLATILE depth=1 matches both RELIABLE and BEST_EFFORT
        # upstream publishers without queueing multi-megabyte clouds.
        self._input_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._pub = self.create_publisher(PointCloud2, self._output_topic, output_qos)
        self._sub = None

        self._relay = LazyPointCloudRelay(
            max_rate_hz=max_rate_hz,
            max_points=max_points,
            min_z=min_z,
            max_z=max_z,
            subscribe_fn=self._subscribe_upstream,
            unsubscribe_fn=self._unsubscribe_upstream,
        )

        self._poll_timer = self.create_timer(poll_interval_s, self._poll_subscribers)
        self.get_logger().info(
            f'Viewer pointcloud node ready (lazy: {self._input_topic} -> {self._output_topic}, '
            f'max_rate={max_rate_hz:g}Hz, max_points={max_points}, z=({min_z:g},{max_z:g})m)'
        )

    def _subscribe_upstream(self) -> None:
        if self._sub is None:
            self._sub = self.create_subscription(
                PointCloud2,
                self._input_topic,
                self._on_cloud,
                self._input_qos,
            )
            self.get_logger().info(
                f'downstream subscriber active; subscribed to {self._input_topic}'
            )

    def _unsubscribe_upstream(self) -> None:
        if self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None
            self.get_logger().info(
                f'no downstream subscribers; unsubscribed from {self._input_topic}'
            )

    def _poll_subscribers(self) -> None:
        try:
            self._relay.sync_subscription(self._pub.get_subscription_count())
        except Exception as exc:  # pragma: no cover - defensive guard
            self.get_logger().error(f'subscriber poll error: {exc}')

    def _on_cloud(self, msg: Any) -> None:
        try:
            compact = self._relay.process_frame(
                subscriber_count=self._pub.get_subscription_count(),
                width=msg.width,
                height=msg.height,
                fields=msg.fields,
                is_bigendian=msg.is_bigendian,
                point_step=msg.point_step,
                row_step=msg.row_step,
                data=msg.data,
            )
            if compact is None:
                return

            out_msg = PointCloud2()
            out_msg.header = msg.header
            out_msg.height = compact.height
            out_msg.width = compact.width
            out_msg.fields = [
                PointField(
                    name=f.name,
                    offset=f.offset,
                    datatype=f.datatype,
                    count=f.count,
                )
                for f in compact.fields
            ]
            out_msg.is_bigendian = compact.is_bigendian
            out_msg.point_step = compact.point_step
            out_msg.row_step = compact.row_step
            out_msg.data = array.array('B', compact.data)
            out_msg.is_dense = compact.is_dense
            self._pub.publish(out_msg)
        except Exception as exc:  # pragma: no cover - never crash spin loop
            self.get_logger().error(f'pointcloud decimation error: {exc}')

    def shutdown(self) -> None:
        self._relay.sync_subscription(0)


def main(args: list[str] | None = None) -> None:
    if rclpy is None:
        raise RuntimeError('rclpy is not installed; cannot run viewer_pointcloud_node')
    rclpy.init(args=args)
    node = ViewerPointCloudNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
