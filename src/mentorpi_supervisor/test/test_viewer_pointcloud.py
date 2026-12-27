"""Unit tests for mentorpi_supervisor.viewer_pointcloud_node (no ROS required)."""
from __future__ import annotations

import array
import math
import struct
import sys
import unittest
from pathlib import Path

# Allow running directly via `python3 -m unittest` without colcon install.
PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from mentorpi_supervisor.viewer_pointcloud_node import (  # noqa: E402
    FLOAT32,
    UINT32,
    LazyPointCloudRelay,
    PointFieldSpec,
    decimate_pointcloud2,
)


def _pack_xyz_points(
    points: list[tuple[float, float, float]],
    *,
    endian: str = '<',
    extra_pad: int = 0,
) -> bytes:
    buf = bytearray()
    fmt = struct.Struct(f'{endian}3f')
    pad = b'\x00' * extra_pad
    for x, y, z in points:
        buf.extend(fmt.pack(x, y, z))
        if extra_pad:
            buf.extend(pad)
    return bytes(buf)


def _pack_xyzrgb_points(
    points: list[tuple[float, float, float, int]],
    *,
    endian: str = '<',
    rgb_offset: int = 12,
    point_step: int = 16,
) -> bytes:
    buf = bytearray(len(points) * point_step)
    xyz_fmt = struct.Struct(f'{endian}3f')
    c_fmt = struct.Struct(f'{endian}I')
    for i, (x, y, z, rgb) in enumerate(points):
        base = i * point_step
        xyz_fmt.pack_into(buf, base, x, y, z)
        c_fmt.pack_into(buf, base + rgb_offset, rgb)
    return bytes(buf)


def _unpack_compact_xyz(data: bytes) -> list[tuple[float, float, float]]:
    return list(struct.iter_unpack('<3f', data))


def _unpack_compact_xyzrgb(data: bytes) -> list[tuple[float, float, float, int]]:
    return list(struct.iter_unpack('<3fI', data))


class TestDecimatePointCloud2(unittest.TestCase):
    def test_xyz_filtering_and_compact_12_byte_packing(self):
        pts = [
            (0.1, 0.2, 0.0),            # z <= 0.15 -> drop
            (0.1, 0.2, 0.15),           # z == 0.15 -> drop (strict 0.15 < z < 5.0)
            (0.5, -0.25, 1.25),         # keep
            (float('nan'), 0.0, 1.0),   # NaN x -> drop
            (0.2, float('inf'), 1.5),   # Inf y -> drop
            (0.2, 0.3, float('-inf')),  # -Inf z -> drop
            (-0.4, 0.8, 3.5),           # keep
            (0.0, 0.0, 5.0),            # z == 5.0 -> drop (strict < 5.0)
            (0.0, 0.0, 6.2),            # z > 5.0 -> drop
            (1.0, -1.0, 4.99),          # keep
        ]
        # 16-byte input (like Orbbec / PCL padded XYZ) -> 12-byte compact output.
        raw = _pack_xyz_points(pts, extra_pad=4)
        fields = (
            PointFieldSpec('x', 0, FLOAT32, 1),
            PointFieldSpec('y', 4, FLOAT32, 1),
            PointFieldSpec('z', 8, FLOAT32, 1),
        )

        cloud_np = decimate_pointcloud2(
            width=len(pts),
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=16,
            row_step=len(raw),
            data=array.array('B', raw),
            max_points=2400,
            use_numpy=True,
        )
        cloud_py = decimate_pointcloud2(
            width=len(pts),
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=16,
            row_step=len(raw),
            data=raw,
            max_points=2400,
            use_numpy=False,
        )

        self.assertEqual(cloud_np.data, cloud_py.data)
        self.assertEqual(cloud_np.width, 3)
        self.assertEqual(cloud_np.height, 1)
        self.assertEqual(cloud_np.point_step, 12)
        self.assertEqual(cloud_np.row_step, 36)
        self.assertFalse(cloud_np.is_bigendian)
        self.assertTrue(cloud_np.is_dense)
        self.assertFalse(cloud_np.has_rgb)
        self.assertEqual([f.name for f in cloud_np.fields], ['x', 'y', 'z'])

        decoded = _unpack_compact_xyz(cloud_np.data)
        self.assertEqual(len(decoded), 3)
        self.assertAlmostEqual(decoded[0][0], 0.5, places=5)
        self.assertAlmostEqual(decoded[0][1], -0.25, places=5)
        self.assertAlmostEqual(decoded[0][2], 1.25, places=5)
        self.assertAlmostEqual(decoded[1][2], 3.5, places=5)
        self.assertAlmostEqual(decoded[2][2], 4.99, places=5)

    def test_xyzrgb_16_byte_packing_preserves_nan_bitpattern_rgb_and_padded_layout(self):
        # 0x7FC01234 and 0xFF80AABB would be NaN bit patterns if converted as float32;
        # treating packed rgb as raw uint32 bits must preserve them identically.
        pts = [
            (0.1, 0.2, 1.0, 0x00FF8040),
            (0.3, -0.1, 2.0, 0x7FC01234),
            (-0.2, 0.4, 3.0, 0xFF80AABB),
            (0.0, 0.0, 0.05, 0x00112233),  # out of z range -> dropped
        ]
        # 32-byte PCL-like layout with rgb at offset 16.
        raw = _pack_xyzrgb_points(pts, rgb_offset=16, point_step=32)
        fields = (
            PointFieldSpec('x', 0, FLOAT32, 1),
            PointFieldSpec('y', 4, FLOAT32, 1),
            PointFieldSpec('z', 8, FLOAT32, 1),
            PointFieldSpec('rgb', 16, FLOAT32, 1),
        )

        cloud_np = decimate_pointcloud2(
            width=len(pts),
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=32,
            row_step=len(raw),
            data=raw,
            use_numpy=True,
        )
        cloud_py = decimate_pointcloud2(
            width=len(pts),
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=32,
            row_step=len(raw),
            data=raw,
            use_numpy=False,
        )

        self.assertEqual(cloud_np.data, cloud_py.data)
        self.assertEqual(cloud_np.width, 3)
        self.assertEqual(cloud_np.point_step, 16)
        self.assertEqual(cloud_np.row_step, 48)
        self.assertTrue(cloud_np.has_rgb)
        self.assertEqual(
            [(f.name, f.offset, f.datatype) for f in cloud_np.fields],
            [('x', 0, FLOAT32), ('y', 4, FLOAT32), ('z', 8, FLOAT32), ('rgb', 12, FLOAT32)],
        )

        decoded = _unpack_compact_xyzrgb(cloud_np.data)
        self.assertEqual([p[3] for p in decoded], [0x00FF8040, 0x7FC01234, 0xFF80AABB])

    def test_rgba_big_endian_and_padded_rows(self):
        # 2 rows x 2 cols, point_step=16, row_step=40 (8 bytes trailing row padding).
        row0 = _pack_xyzrgb_points(
            [(0.1, 0.2, 1.0, 0xFFAABBCC), (0.2, 0.3, 0.1, 0x11223344)],
            endian='>',
        ) + (b'\xde\xad' * 4)
        row1 = _pack_xyzrgb_points(
            [(0.3, 0.4, 2.5, 0x80123456), (0.4, 0.5, 4.0, 0xFF00FF00)],
            endian='>',
        ) + (b'\xbe\xef' * 4)
        raw = row0 + row1
        fields = (
            {'name': 'x', 'offset': 0, 'datatype': FLOAT32, 'count': 1},
            {'name': 'y', 'offset': 4, 'datatype': FLOAT32, 'count': 1},
            {'name': 'z', 'offset': 8, 'datatype': FLOAT32, 'count': 1},
            {'name': 'rgba', 'offset': 12, 'datatype': UINT32, 'count': 1},
        )

        cloud_np = decimate_pointcloud2(
            width=2,
            height=2,
            fields=fields,
            is_bigendian=True,
            point_step=16,
            row_step=40,
            data=raw,
            use_numpy=True,
        )
        cloud_py = decimate_pointcloud2(
            width=2,
            height=2,
            fields=fields,
            is_bigendian=True,
            point_step=16,
            row_step=40,
            data=raw,
            use_numpy=False,
        )

        self.assertEqual(cloud_np.data, cloud_py.data)
        self.assertFalse(cloud_np.is_bigendian)
        self.assertEqual(cloud_np.width, 3)
        self.assertEqual(cloud_np.fields[3], PointFieldSpec('rgba', 12, UINT32, 1))
        decoded = _unpack_compact_xyzrgb(cloud_np.data)
        self.assertAlmostEqual(decoded[0][2], 1.0, places=5)
        self.assertEqual(decoded[0][3], 0xFFAABBCC)
        self.assertAlmostEqual(decoded[1][2], 2.5, places=5)
        self.assertEqual(decoded[1][3], 0x80123456)
        self.assertAlmostEqual(decoded[2][2], 4.0, places=5)
        self.assertEqual(decoded[2][3], 0xFF00FF00)

    def test_large_gemini_scale_cloud_decimates_to_budget_and_compact_bytes(self):
        # Simulate live Gemini 2 /camera/depth/points (~296,000 pts, 16B/pt = 4.74MB).
        import numpy as np

        n_pts = 296_000
        in_dtype = np.dtype(
            {'names': ['x', 'y', 'z'], 'formats': ['<f4', '<f4', '<f4'], 'offsets': [0, 4, 8], 'itemsize': 16}
        )
        arr = np.zeros(n_pts, dtype=in_dtype)
        arr['x'] = np.linspace(-2.0, 2.0, n_pts, dtype=np.float32)
        arr['y'] = np.linspace(-1.0, 1.0, n_pts, dtype=np.float32)
        z = np.linspace(0.0, 6.0, n_pts, dtype=np.float32)
        z[::5] = np.nan  # 20% NaN pixels
        arr['z'] = z

        fields = (
            PointFieldSpec('x', 0, FLOAT32, 1),
            PointFieldSpec('y', 4, FLOAT32, 1),
            PointFieldSpec('z', 8, FLOAT32, 1),
        )
        cloud = decimate_pointcloud2(
            width=n_pts,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=16,
            row_step=n_pts * 16,
            data=arr.tobytes(),
            max_points=2400,
            use_numpy=True,
        )

        self.assertEqual(cloud.width, 2400)
        self.assertEqual(cloud.point_step, 12)
        self.assertEqual(len(cloud.data), 2400 * 12)  # 28,800 bytes vs 4.74 MB!
        decoded = _unpack_compact_xyz(cloud.data)
        self.assertTrue(all(math.isfinite(p[0]) and math.isfinite(p[1]) and 0.15 < p[2] < 5.0 for p in decoded))
        # Uniform coverage across the valid depth span.
        self.assertLess(decoded[0][2], 0.20)
        self.assertGreater(decoded[-1][2], 4.95)

    def test_stride_parity_between_numpy_and_python_paths(self):
        pts = [(i * 0.01, -i * 0.005, 0.2 + (i % 40) * 0.1) for i in range(150)]
        raw = _pack_xyz_points(pts)
        fields = (
            PointFieldSpec('x', 0, FLOAT32, 1),
            PointFieldSpec('y', 4, FLOAT32, 1),
            PointFieldSpec('z', 8, FLOAT32, 1),
        )
        c_np = decimate_pointcloud2(
            width=len(pts),
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(raw),
            data=raw,
            max_points=37,
            use_numpy=True,
        )
        c_py = decimate_pointcloud2(
            width=len(pts),
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(raw),
            data=raw,
            max_points=37,
            use_numpy=False,
        )
        self.assertEqual(c_np.width, 37)
        self.assertEqual(c_np.data, c_py.data)

    def test_empty_all_invalid_and_missing_fields(self):
        fields = (
            PointFieldSpec('x', 0, FLOAT32, 1),
            PointFieldSpec('y', 4, FLOAT32, 1),
            PointFieldSpec('z', 8, FLOAT32, 1),
        )
        empty = decimate_pointcloud2(
            width=0,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=0,
            data=b'',
        )
        self.assertEqual(empty.width, 0)
        self.assertEqual(empty.data, b'')
        self.assertEqual(empty.point_step, 12)

        all_nan = _pack_xyz_points([(float('nan'), 0.0, 1.0), (0.0, 0.0, 10.0)])
        out = decimate_pointcloud2(
            width=2,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(all_nan),
            data=all_nan,
        )
        self.assertEqual(out.width, 0)
        self.assertEqual(out.data, b'')

        with self.assertRaises(ValueError):
            decimate_pointcloud2(
                width=1,
                height=1,
                fields=(PointFieldSpec('x', 0, FLOAT32, 1), PointFieldSpec('y', 4, FLOAT32, 1)),
                is_bigendian=False,
                point_step=12,
                row_step=12,
                data=b'\x00' * 12,
            )


class TestLazyPointCloudRelay(unittest.TestCase):
    def test_lazy_subscribe_unsubscribe_and_rate_throttling(self):
        events: list[str] = []
        clock = {'t': 100.0}

        relay = LazyPointCloudRelay(
            max_rate_hz=2.5,  # 0.4s minimum interval
            max_points=10,
            subscribe_fn=lambda: events.append('sub'),
            unsubscribe_fn=lambda: events.append('unsub'),
            clock_fn=lambda: clock['t'],
        )

        # Idle: stays unsubscribed with 0 subscribers.
        self.assertFalse(relay.sync_subscription(0))
        self.assertEqual(events, [])

        # First downstream subscriber connects -> subscribes upstream once.
        self.assertTrue(relay.sync_subscription(1))
        self.assertTrue(relay.sync_subscription(2))
        self.assertEqual(events, ['sub'])

        fields = (
            PointFieldSpec('x', 0, FLOAT32, 1),
            PointFieldSpec('y', 4, FLOAT32, 1),
            PointFieldSpec('z', 8, FLOAT32, 1),
        )
        raw = _pack_xyz_points([(0.1, 0.2, 1.5), (0.3, 0.4, 2.5)])

        # Frame 1 at t=100.0 passes immediately.
        out1 = relay.process_frame(
            subscriber_count=1,
            width=2,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(raw),
            data=raw,
        )
        self.assertIsNotNone(out1)
        self.assertEqual(out1.width, 2)

        # Frame 2 at t=100.2 (< 0.4s) is throttled -> None.
        clock['t'] = 100.2
        out2 = relay.process_frame(
            subscriber_count=1,
            width=2,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(raw),
            data=raw,
        )
        self.assertIsNone(out2)

        # Frame 3 at t=100.41 (>= 0.4s) passes.
        clock['t'] = 100.41
        out3 = relay.process_frame(
            subscriber_count=1,
            width=2,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(raw),
            data=raw,
        )
        self.assertIsNotNone(out3)

        # Downstream drops to 0 -> unsubscribes upstream immediately & resets throttle.
        self.assertFalse(relay.sync_subscription(0))
        self.assertFalse(relay.sync_subscription(0))
        self.assertEqual(events, ['sub', 'unsub'])

        # Re-subscribing 0.05s later publishes immediately without throttle stall.
        clock['t'] = 100.46
        self.assertTrue(relay.sync_subscription(1))
        self.assertEqual(events, ['sub', 'unsub', 'sub'])
        out4 = relay.process_frame(
            subscriber_count=1,
            width=2,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(raw),
            data=raw,
        )
        self.assertIsNotNone(out4)

        # If subscriber_count hits 0 during a frame callback, it auto-unsubscribes.
        out5 = relay.process_frame(
            subscriber_count=0,
            width=2,
            height=1,
            fields=fields,
            is_bigendian=False,
            point_step=12,
            row_step=len(raw),
            data=raw,
        )
        self.assertIsNone(out5)
        self.assertFalse(relay.subscribed)
        self.assertEqual(events, ['sub', 'unsub', 'sub', 'unsub'])


if __name__ == '__main__':
    unittest.main()
