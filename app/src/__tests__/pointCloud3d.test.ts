import { describe, expect, it } from 'vitest';

import type { PointCloud2Msg } from '../types/ros';
import { bytesToBase64 } from '../utils/occupancyPng';
import {
  CAMERA_EXTRINSIC,
  base64ToBytes,
  decodePointCloud2,
  projectPoint3D,
  transformCameraLinkToBaseLink,
  transformOpticalToBaseLink,
  turboColorHex,
} from '../utils/pointCloud3d';

interface RawPoint {
  x: number;
  y: number;
  z: number;
  r?: number;
  g?: number;
  b?: number;
}

function packPointCloud2(
  points: RawPoint[],
  opts: {
    frameId?: string;
    includeRgb?: boolean;
    asByteArray?: boolean;
    bigEndian?: boolean;
    width?: number;
    height?: number;
    rowPaddingBytes?: number;
  } = {},
): PointCloud2Msg {
  const includeRgb = opts.includeRgb ?? false;
  const bigEndian = opts.bigEndian ?? false;
  const littleEndian = !bigEndian;
  const pointStep = includeRgb ? 16 : 12;
  const width = opts.width ?? points.length;
  const height = opts.height ?? 1;
  const rowPadding = opts.rowPaddingBytes ?? 0;
  const rowStep = width * pointStep + rowPadding;

  const bytes = new Uint8Array(height * rowStep);
  const view = new DataView(bytes.buffer);

  for (let i = 0; i < points.length; i++) {
    const row = height > 1 && width > 0 ? Math.floor(i / width) : 0;
    const col = height > 1 && width > 0 ? i % width : i;
    const off = row * rowStep + col * pointStep;
    const p = points[i];
    view.setFloat32(off, p.x, littleEndian);
    view.setFloat32(off + 4, p.y, littleEndian);
    view.setFloat32(off + 8, p.z, littleEndian);
    if (includeRgb) {
      const r = (p.r ?? 0) & 0xff;
      const g = (p.g ?? 0) & 0xff;
      const b = (p.b ?? 0) & 0xff;
      const packed = ((0xff << 24) | (r << 16) | (g << 8) | b) >>> 0;
      view.setUint32(off + 12, packed, littleEndian);
    }
  }

  const fields = [
    { name: 'x', offset: 0, datatype: 7, count: 1 },
    { name: 'y', offset: 4, datatype: 7, count: 1 },
    { name: 'z', offset: 8, datatype: 7, count: 1 },
    ...(includeRgb ? [{ name: 'rgb', offset: 12, datatype: 7, count: 1 }] : []),
  ];

  return {
    header: { frame_id: opts.frameId ?? 'base_link' },
    height,
    width,
    fields,
    is_bigendian: bigEndian,
    point_step: pointStep,
    row_step: rowStep,
    data: opts.asByteArray ? Array.from(bytes) : bytesToBase64(bytes),
    is_dense: false,
  };
}

describe('pointCloud3d utilities', () => {
  it('round-trips pure-TS base64ToBytes cleanly across lengths and whitespace', () => {
    for (const len of [0, 1, 2, 3, 4, 15, 256, 4097]) {
      const src = new Uint8Array(len);
      for (let i = 0; i < len; i++) {
        src[i] = (i * 53 + 7) & 0xff;
      }
      const b64 = bytesToBase64(src);
      expect(base64ToBytes(b64)).toEqual(src);

      // Whitespace fallback path
      if (b64.length > 8) {
        const spaced = `${b64.slice(0, 4)}\n ${b64.slice(4)}`;
        expect(base64ToBytes(spaced)).toEqual(src);
      }
    }
  });

  it('decodes base64 and byte-array PointCloud2 payloads with XYZ + packed RGB', () => {
    const input: RawPoint[] = [
      { x: 1.0, y: 0.5, z: 0.25, r: 250, g: 128, b: 16 },
      { x: 2.0, y: -0.75, z: 0.5, r: 10, g: 200, b: 255 },
    ];

    const fromB64 = decodePointCloud2(
      packPointCloud2(input, { frameId: 'base_link', includeRgb: true, asByteArray: false }),
    );
    const fromArr = decodePointCloud2(
      packPointCloud2(input, { frameId: 'base_link', includeRgb: true, asByteArray: true }),
    );

    for (const res of [fromB64, fromArr]) {
      expect(res.totalPoints).toBe(2);
      expect(res.hasRgb).toBe(true);
      expect(res.frameId).toBe('base_link');
      expect(res.points).toHaveLength(2);
      expect(res.points[0]).toEqual({
        x: 1.0,
        y: 0.5,
        z: 0.25,
        r: 250,
        g: 128,
        b: 16,
      });
      expect(res.points[1]).toEqual({
        x: 2.0,
        y: -0.75,
        z: 0.5,
        r: 10,
        g: 200,
        b: 255,
      });
    }
  });

  it('transforms optical frame points into base_link using calibrated camera_joint extrinsic', () => {
    // Point 1.0m directly along camera optical axis (+z_opt) -> camera_link (1, 0, 0)
    const straight = transformOpticalToBaseLink(0, 0, 1.0);
    const [tx, ty, tz] = CAMERA_EXTRINSIC.xyz;
    const [, pitch, yaw] = CAMERA_EXTRINSIC.rpy;
    expect(straight.x).toBeCloseTo(tx + Math.cos(yaw) * Math.cos(pitch), 5);
    expect(straight.y).toBeCloseTo(ty + Math.sin(yaw) * Math.cos(pitch), 5);
    // Negative pitch (-0.1196 rad) tilts nose up -> +x_c gets positive +z component
    expect(straight.z).toBeCloseTo(tz - Math.sin(pitch), 5);
    expect(straight.z).toBeGreaterThan(tz + 0.1);

    // Point to the right in optical frame (+x_opt = +0.5) -> negative y in base_link
    const rightPt = transformOpticalToBaseLink(0.5, 0, 1.0);
    expect(rightPt.y).toBeLessThan(straight.y - 0.4);

    // Point below optical center (+y_opt = +0.5) -> lower z in base_link
    const downPt = transformOpticalToBaseLink(0, 0.5, 1.0);
    expect(downPt.z).toBeLessThan(straight.z - 0.4);

    // Verify decodePointCloud2 automatically applies transform when frame_id contains "optical"
    const msg = packPointCloud2([{ x: 0, y: 0, z: 1.0 }], {
      frameId: 'camera_depth_optical_frame',
    });
    const decoded = decodePointCloud2(msg);
    expect(decoded.points).toHaveLength(1);
    expect(decoded.points[0].x).toBeCloseTo(straight.x, 5);
    expect(decoded.points[0].y).toBeCloseTo(straight.y, 5);
    expect(decoded.points[0].z).toBeCloseTo(straight.z, 5);
  });

  it('filters out NaN, Infinity, behind-camera optical points, and points outside 0.12m..6.0m', () => {
    const msg = packPointCloud2(
      [
        { x: Number.NaN, y: 0, z: 1.0 },
        { x: 0, y: Number.POSITIVE_INFINITY, z: 1.0 },
        { x: 0, y: 0, z: -1.0 }, // behind optical camera
        { x: 0, y: 0, z: 0.08 }, // < 0.12m
        { x: 0, y: 0, z: 6.5 }, // > 6.0m
        { x: 0.1, y: -0.1, z: 1.5 }, // valid
      ],
      { frameId: 'camera_color_optical_frame' },
    );

    const decoded = decodePointCloud2(msg);
    expect(decoded.totalPoints).toBe(6);
    expect(decoded.points).toHaveLength(1);
    expect(decoded.points[0].x).toBeGreaterThan(1.4);
  });

  it('stride-decimates large base64 clouds (>256KB fast slice path) down to maxPoints', () => {
    // 20,000 points * 16 bytes = 320,000 raw bytes (> 262144 -> triggers zero-copy base64 slice path)
    const count = 20000;
    const pts: RawPoint[] = new Array(count);
    for (let i = 0; i < count; i++) {
      // Interleave 50% NaNs to ensure oversampling still fills maxPoints cleanly
      if (i % 2 === 0) {
        pts[i] = { x: Number.NaN, y: Number.NaN, z: Number.NaN };
      } else {
        const t = i / count;
        pts[i] = {
          x: (t - 0.5) * 1.2,
          y: 0.0,
          z: 0.8 + t * 2.5,
          r: Math.round(t * 255),
          g: 120,
          b: 200,
        };
      }
    }

    const msg = packPointCloud2(pts, {
      frameId: 'camera_depth_optical_frame',
      includeRgb: true,
    });
    expect(typeof msg.data).toBe('string');
    expect((msg.data as string).length).toBeGreaterThan(262144);

    const decoded = decodePointCloud2(msg, 1200);
    expect(decoded.totalPoints).toBe(count);
    expect(decoded.hasRgb).toBe(true);
    expect(decoded.points).toHaveLength(1200);
    expect(decoded.points.every((p) => Number.isFinite(p.x) && p.x > 0.5)).toBe(true);
    expect(decoded.points.every((p) => p.g === 120 && p.b === 200)).toBe(true);
  });

  it('generates valid Turbo hex colors and projects 3D points cleanly', () => {
    const c0 = turboColorHex(0);
    const cMid = turboColorHex(0.5);
    const c1 = turboColorHex(1);
    expect(c0).toMatch(/^#[0-9a-f]{6}$/);
    expect(cMid).toMatch(/^#[0-9a-f]{6}$/);
    expect(c1).toMatch(/^#[0-9a-f]{6}$/);
    expect(turboColorHex(-5)).toBe(c0);
    expect(turboColorHex(5)).toBe(c1);

    const projected = projectPoint3D(0, 0, 0, {
      yawRad: Math.PI,
      pitchRad: 0.5,
      distance: 4.0,
      width: 800,
      height: 400,
    });
    expect(projected).not.toBeNull();
    expect(projected!.sx).toBeCloseTo(400, 4);
    expect(projected!.sy).toBeCloseTo(200, 4);
    expect(projected!.depth).toBeCloseTo(4.0, 4);
  });

  it('transforms non-optical camera_* frames with camera_joint extrinsic and culls rx <= 0', () => {
    const expected = transformCameraLinkToBaseLink(1.2, 0.3, -0.1);
    const opticalEquiv = transformOpticalToBaseLink(-0.3, 0.1, 1.2);
    expect(expected.x).toBeCloseTo(opticalEquiv.x, 8);
    expect(expected.y).toBeCloseTo(opticalEquiv.y, 8);
    expect(expected.z).toBeCloseTo(opticalEquiv.z, 8);

    // Leading slash + mixed case camera_depth_frame
    const msg = packPointCloud2(
      [
        { x: -0.5, y: 0.0, z: 0.0 }, // behind camera_link (+x forward) -> culled
        { x: 1.2, y: 0.3, z: -0.1 }, // valid -> transformed via camera_joint
      ],
      { frameId: '/Camera_Depth_Frame' },
    );
    const decoded = decodePointCloud2(msg);
    expect(decoded.points).toHaveLength(1);
    expect(decoded.points[0].x).toBeCloseTo(expected.x, 5);
    expect(decoded.points[0].y).toBeCloseTo(expected.y, 5);
    expect(decoded.points[0].z).toBeCloseTo(expected.z, 5);

    // Non-camera frames (e.g. map / base_link) pass through unchanged including negative x
    const mapMsg = packPointCloud2([{ x: -1.5, y: 0.4, z: 0.2 }], { frameId: 'map' });
    const mapDecoded = decodePointCloud2(mapMsg);
    expect(mapDecoded.points).toHaveLength(1);
    expect(mapDecoded.points[0].x).toBeCloseTo(-1.5, 5);
    expect(mapDecoded.points[0].y).toBeCloseTo(0.4, 5);
    expect(mapDecoded.points[0].z).toBeCloseTo(0.2, 5);
  });
});
