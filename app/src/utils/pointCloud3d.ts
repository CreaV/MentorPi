import type { Point3D } from '../types/app';
import type { PointCloud2Msg, PointFieldMsg } from '../types/ros';

/**
 * Pure TypeScript ROS 2 PointCloud2 decoder + calibrated Gemini 2 optical->base_link
 * coordinate transform + Turbo colormap + 3D perspective projection helpers.
 * Zero Node.js / Buffer dependencies — Expo Go & Hermes safe.
 */

const POINT_FIELD_UINT8 = 2;
const POINT_FIELD_INT32 = 5;
const POINT_FIELD_UINT32 = 6;
const POINT_FIELD_FLOAT32 = 7;
const POINT_FIELD_FLOAT64 = 8;

export const DEFAULT_POINTCLOUD_MAX_POINTS = 2200;
export const DEFAULT_POINTCLOUD_MIN_RANGE_M = 0.12;
export const DEFAULT_POINTCLOUD_MAX_RANGE_M = 6.0;

/**
 * Calibrated base_link -> camera_link extrinsic from src/mentorpi_description/urdf/mecanum.xacro
 * (AprilTag hand-eye calibration 2026-07-24, position RMS 9.6mm).
 */
export const CAMERA_EXTRINSIC = {
  xyz: [0.1017, 0.0137, 0.0535] as readonly [number, number, number],
  rpy: [-0.0171, -0.1196, 0.0323] as readonly [number, number, number],
} as const;

// Precompute 3x3 rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll) for camera_link -> base_link.
const [CAM_TX, CAM_TY, CAM_TZ] = CAMERA_EXTRINSIC.xyz;
const [CAM_ROLL, CAM_PITCH, CAM_YAW] = CAMERA_EXTRINSIC.rpy;
const CR = Math.cos(CAM_ROLL);
const SR = Math.sin(CAM_ROLL);
const CP = Math.cos(CAM_PITCH);
const SP = Math.sin(CAM_PITCH);
const CY = Math.cos(CAM_YAW);
const SY = Math.sin(CAM_YAW);

const R00 = CY * CP;
const R01 = CY * SP * SR - SY * CR;
const R02 = CY * SP * CR + SY * SR;
const R10 = SY * CP;
const R11 = SY * SP * SR + CY * CR;
const R12 = SY * SP * CR - CY * SR;
const R20 = -SP;
const R21 = CP * SR;
const R22 = CP * CR;

// Base64 lookup table: -1 invalid, -2 padding '=', 0..63 valid sextets.
const B64_LOOKUP = new Int16Array(256);
B64_LOOKUP.fill(-1);
for (let i = 0; i < 26; i++) {
  B64_LOOKUP[65 + i] = i; // 'A'-'Z'
  B64_LOOKUP[97 + i] = i + 26; // 'a'-'z'
}
for (let i = 0; i < 10; i++) {
  B64_LOOKUP[48 + i] = i + 52; // '0'-'9'
}
B64_LOOKUP[43] = 62; // '+'
B64_LOOKUP[47] = 63; // '/'
B64_LOOKUP[45] = 62; // '-' (url-safe)
B64_LOOKUP[95] = 63; // '_' (url-safe)
B64_LOOKUP[61] = -2; // '='

/**
 * Pure TypeScript Base64 string -> Uint8Array decoder (no Node Buffer / atob).
 * Handles clean contiguous base64 via a fast path and gracefully ignores whitespace.
 */
export function base64ToBytes(b64: string): Uint8Array {
  const len = b64.length;
  if (len === 0) {
    return new Uint8Array(0);
  }

  // Fast path: contiguous standard base64 without whitespace
  if (
    (len & 3) === 0 &&
    b64.indexOf('\n') === -1 &&
    b64.indexOf('\r') === -1 &&
    b64.indexOf(' ') === -1 &&
    b64.indexOf('\t') === -1
  ) {
    let pad = 0;
    if (b64.charCodeAt(len - 1) === 61) pad += 1;
    if (len >= 2 && b64.charCodeAt(len - 2) === 61) pad += 1;
    const outLen = (len >>> 2) * 3 - pad;
    const out = new Uint8Array(outLen);

    let o = 0;
    const mainEnd = pad > 0 ? len - 4 : len;
    for (let i = 0; i < mainEnd; i += 4) {
      const a = B64_LOOKUP[b64.charCodeAt(i) & 0xff];
      const b = B64_LOOKUP[b64.charCodeAt(i + 1) & 0xff];
      const c = B64_LOOKUP[b64.charCodeAt(i + 2) & 0xff];
      const d = B64_LOOKUP[b64.charCodeAt(i + 3) & 0xff];
      const triple = (a << 18) | (b << 12) | (c << 6) | d;
      out[o++] = (triple >>> 16) & 0xff;
      out[o++] = (triple >>> 8) & 0xff;
      out[o++] = triple & 0xff;
    }

    if (pad > 0) {
      const i = mainEnd;
      const a = B64_LOOKUP[b64.charCodeAt(i) & 0xff];
      const b = B64_LOOKUP[b64.charCodeAt(i + 1) & 0xff];
      const c = pad === 1 ? B64_LOOKUP[b64.charCodeAt(i + 2) & 0xff] : 0;
      const triple = (a << 18) | (b << 12) | (c << 6);
      out[o++] = (triple >>> 16) & 0xff;
      if (pad === 1) {
        out[o++] = (triple >>> 8) & 0xff;
      }
    }

    return out;
  }

  // Fallback path: tolerate whitespace / unpadded input
  const maxOut = Math.ceil((len * 3) / 4);
  const tmp = new Uint8Array(maxOut);
  let outPos = 0;
  let acc = 0;
  let bits = 0;

  for (let i = 0; i < len; i++) {
    const code = b64.charCodeAt(i);
    if (code > 255) continue;
    const v = B64_LOOKUP[code];
    if (v === -2) break; // '=' padding ends stream
    if (v < 0) continue; // ignore whitespace/non-base64 chars
    acc = (acc << 6) | v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      tmp[outPos++] = (acc >>> bits) & 0xff;
    }
  }

  return tmp.subarray(0, outPos);
}

/**
 * Decode a small byte range [byteOffset, byteOffset + byteCount) directly from a clean
 * contiguous base64 string into dst without decoding the entire multi-megabyte payload.
 */
function decodeCleanBase64Slice(
  b64: string,
  byteOffset: number,
  byteCount: number,
  dst: Uint8Array,
): void {
  const startGroup = Math.floor(byteOffset / 3);
  const endByte = byteOffset + byteCount;
  const endGroup = Math.ceil(endByte / 3);

  let outIdx = 0;
  for (let g = startGroup; g < endGroup; g++) {
    const ci = g * 4;
    const a = B64_LOOKUP[b64.charCodeAt(ci) & 0xff];
    const b = B64_LOOKUP[b64.charCodeAt(ci + 1) & 0xff];
    const cRaw = B64_LOOKUP[b64.charCodeAt(ci + 2) & 0xff];
    const dRaw = B64_LOOKUP[b64.charCodeAt(ci + 3) & 0xff];
    const c = cRaw >= 0 ? cRaw : 0;
    const d = dRaw >= 0 ? dRaw : 0;
    const triple = (a << 18) | (b << 12) | (c << 6) | d;

    const baseByte = g * 3;
    if (baseByte >= byteOffset && baseByte < endByte) {
      dst[outIdx++] = (triple >>> 16) & 0xff;
    }
    if (baseByte + 1 >= byteOffset && baseByte + 1 < endByte) {
      dst[outIdx++] = (triple >>> 8) & 0xff;
    }
    if (baseByte + 2 >= byteOffset && baseByte + 2 < endByte) {
      dst[outIdx++] = triple & 0xff;
    }
  }
}

function isCleanContiguousBase64(b64: string): boolean {
  const len = b64.length;
  return (
    len > 0 &&
    (len & 3) === 0 &&
    b64.indexOf('\n') === -1 &&
    b64.indexOf('\r') === -1 &&
    b64.indexOf(' ') === -1 &&
    b64.indexOf('\t') === -1
  );
}

/**
 * Transform a 3D point from camera_link (REP-103: +x forward, +y left, +z up)
 * into base_link using the calibrated camera_joint extrinsic.
 */
export function transformCameraLinkToBaseLink(
  xc: number,
  yc: number,
  zc: number,
): { x: number; y: number; z: number } {
  return {
    x: CAM_TX + R00 * xc + R01 * yc + R02 * zc,
    y: CAM_TY + R10 * xc + R11 * yc + R12 * zc,
    z: CAM_TZ + R20 * xc + R21 * yc + R22 * zc,
  };
}

/**
 * Transform a 3D point from Gemini 2 optical frame (+x right, +y down, +z forward)
 * into REP-103 base_link (+x forward, +y left, +z up) via optical->camera_link axes
 * followed by the calibrated camera_joint extrinsic.
 */
export function transformOpticalToBaseLink(
  xOpt: number,
  yOpt: number,
  zOpt: number,
): { x: number; y: number; z: number } {
  // optical -> camera_link (REP-103) -> base_link
  return transformCameraLinkToBaseLink(zOpt, -xOpt, -yOpt);
}

export interface DecodePointCloudOptions {
  minRange?: number;
  maxRange?: number;
}

export interface DecodedPointCloud {
  points: Point3D[];
  totalPoints: number;
  frameId: string | null;
  hasRgb: boolean;
}

function gcd(a: number, b: number): number {
  let x = Math.abs(a);
  let y = Math.abs(b);
  while (y !== 0) {
    const t = x % y;
    x = y;
    y = t;
  }
  return x;
}

function chooseAntiAliasStride(totalPoints: number, budget: number, width: number, height: number): number {
  if (totalPoints <= budget) {
    return 1;
  }
  let stride = Math.max(1, Math.floor(totalPoints / budget));
  // Keep stride odd and (for organized 2D clouds) coprime with width so we never alias
  // onto even/odd invalid patterns or vertical column stripes.
  while (
    stride > 1 &&
    ((stride & 1) === 0 || (height > 1 && width > 1 && gcd(stride, width) > 1))
  ) {
    stride -= 1;
  }
  return stride;
}

function findField(fields: PointFieldMsg[], name: string): PointFieldMsg | undefined {
  return fields.find((f) => f.name === name);
}

function readCoord(
  view: DataView,
  baseOffset: number,
  field: PointFieldMsg,
  littleEndian: boolean,
): number {
  const off = baseOffset + field.offset;
  if (field.datatype === POINT_FIELD_FLOAT32) {
    return view.getFloat32(off, littleEndian);
  }
  if (field.datatype === POINT_FIELD_FLOAT64) {
    return view.getFloat64(off, littleEndian);
  }
  return Number.NaN;
}

/**
 * Decode a ROS 2 sensor_msgs/msg/PointCloud2 message (base64 string or byte array)
 * into decimated, filtered base_link Point3D entries.
 */
export function decodePointCloud2(
  msg: PointCloud2Msg,
  maxPoints: number = DEFAULT_POINTCLOUD_MAX_POINTS,
  options?: DecodePointCloudOptions,
): DecodedPointCloud {
  const frameId = msg?.header?.frame_id ? String(msg.header.frame_id) : null;
  const empty: DecodedPointCloud = {
    points: [],
    totalPoints: 0,
    frameId,
    hasRgb: false,
  };

  if (!msg || !Array.isArray(msg.fields) || !msg.point_step || msg.point_step <= 0) {
    return empty;
  }

  const xField = findField(msg.fields, 'x');
  const yField = findField(msg.fields, 'y');
  const zField = findField(msg.fields, 'z');
  if (!xField || !yField || !zField) {
    return empty;
  }
  if (
    (xField.datatype !== POINT_FIELD_FLOAT32 && xField.datatype !== POINT_FIELD_FLOAT64) ||
    (yField.datatype !== POINT_FIELD_FLOAT32 && yField.datatype !== POINT_FIELD_FLOAT64) ||
    (zField.datatype !== POINT_FIELD_FLOAT32 && zField.datatype !== POINT_FIELD_FLOAT64)
  ) {
    return empty;
  }

  const rgbField = findField(msg.fields, 'rgb') ?? findField(msg.fields, 'rgba');
  const rField = findField(msg.fields, 'r');
  const gField = findField(msg.fields, 'g');
  const bField = findField(msg.fields, 'b');

  const hasPackedRgb =
    rgbField !== undefined &&
    (rgbField.datatype === POINT_FIELD_FLOAT32 ||
      rgbField.datatype === POINT_FIELD_UINT32 ||
      rgbField.datatype === POINT_FIELD_INT32) &&
    rgbField.offset + 4 <= msg.point_step;

  const hasSeparateRgb =
    !hasPackedRgb &&
    rField?.datatype === POINT_FIELD_UINT8 &&
    gField?.datatype === POINT_FIELD_UINT8 &&
    bField?.datatype === POINT_FIELD_UINT8;

  const hasRgb = hasPackedRgb || hasSeparateRgb;

  const pointStep = Math.floor(msg.point_step);
  const width = Math.max(0, Math.floor(msg.width ?? 0));
  const height = Math.max(0, Math.floor(msg.height ?? 0));
  const rowStep = msg.row_step && msg.row_step > 0 ? Math.floor(msg.row_step) : width * pointStep;
  const hasRowPadding = height > 1 && width > 0 && rowStep > width * pointStep;

  const minRange = options?.minRange ?? DEFAULT_POINTCLOUD_MIN_RANGE_M;
  const maxRange = options?.maxRange ?? DEFAULT_POINTCLOUD_MAX_RANGE_M;
  const minRangeSq = minRange * minRange;
  const maxRangeSq = maxRange * maxRange;
  const normFrame = frameId ? frameId.replace(/^\/+/, '').toLowerCase() : '';
  const isOptical = normFrame.includes('optical');
  const isCameraLink = !isOptical && normFrame.startsWith('camera_');
  const littleEndian = !msg.is_bigendian;

  // Determine byte buffer or fast direct-slice base64 access for huge raw clouds
  let rawBytes: Uint8Array | null = null;
  let cleanB64: string | null = null;
  let totalBytes = 0;

  if (typeof msg.data === 'string') {
    if (msg.data.length === 0) {
      return empty;
    }
    if (msg.data.length > 262144 && isCleanContiguousBase64(msg.data)) {
      cleanB64 = msg.data;
      let pad = 0;
      if (cleanB64.charCodeAt(cleanB64.length - 1) === 61) pad += 1;
      if (cleanB64.length >= 2 && cleanB64.charCodeAt(cleanB64.length - 2) === 61) pad += 1;
      totalBytes = (cleanB64.length >>> 2) * 3 - pad;
    } else {
      rawBytes = base64ToBytes(msg.data);
      totalBytes = rawBytes.byteLength;
    }
  } else if (Array.isArray(msg.data)) {
    rawBytes = new Uint8Array(msg.data);
    totalBytes = rawBytes.byteLength;
  } else {
    return empty;
  }

  const declaredTotal = width * height;
  const byteCapacity = hasRowPadding
    ? Math.min(height, Math.floor(totalBytes / rowStep)) * width
    : Math.floor(totalBytes / pointStep);
  const totalPoints = declaredTotal > 0 ? Math.min(declaredTotal, byteCapacity) : byteCapacity;

  if (totalPoints <= 0 || maxPoints <= 0) {
    return { points: [], totalPoints, frameId, hasRgb };
  }

  // Oversample by 4x on huge clouds so sparse/NaN depth regions still yield up to maxPoints,
  // using an odd/width-coprime stride to avoid aliasing against structured invalid pixels.
  const candidateBudget = maxPoints * 4;
  const scanStride = chooseAntiAliasStride(totalPoints, candidateBudget, width, height);

  const fullView = rawBytes
    ? new DataView(rawBytes.buffer, rawBytes.byteOffset, rawBytes.byteLength)
    : null;
  const scratchBytes = cleanB64 ? new Uint8Array(pointStep) : null;
  const scratchView = scratchBytes ? new DataView(scratchBytes.buffer) : null;

  const validPoints: Point3D[] = [];

  for (let idx = 0; idx < totalPoints; idx += scanStride) {
    const byteOffset = hasRowPadding
      ? Math.floor(idx / width) * rowStep + (idx % width) * pointStep
      : idx * pointStep;

    if (byteOffset + pointStep > totalBytes) {
      break;
    }

    let view: DataView;
    let baseOffset: number;
    if (fullView) {
      view = fullView;
      baseOffset = byteOffset;
    } else {
      decodeCleanBase64Slice(cleanB64!, byteOffset, pointStep, scratchBytes!);
      view = scratchView!;
      baseOffset = 0;
    }

    const rx = readCoord(view, baseOffset, xField, littleEndian);
    const ry = readCoord(view, baseOffset, yField, littleEndian);
    const rz = readCoord(view, baseOffset, zField, littleEndian);

    if (!Number.isFinite(rx) || !Number.isFinite(ry) || !Number.isFinite(rz)) {
      continue;
    }
    if (isOptical && rz <= 0) {
      continue;
    }
    if (isCameraLink && rx <= 0) {
      continue;
    }

    const distSq = rx * rx + ry * ry + rz * rz;
    if (distSq < minRangeSq || distSq > maxRangeSq) {
      continue;
    }

    const pos = isOptical
      ? transformOpticalToBaseLink(rx, ry, rz)
      : isCameraLink
        ? transformCameraLinkToBaseLink(rx, ry, rz)
        : { x: rx, y: ry, z: rz };
    const pt: Point3D = { x: pos.x, y: pos.y, z: pos.z };

    if (hasPackedRgb && rgbField) {
      const packed = view.getUint32(baseOffset + rgbField.offset, littleEndian);
      pt.r = (packed >>> 16) & 0xff;
      pt.g = (packed >>> 8) & 0xff;
      pt.b = packed & 0xff;
    } else if (hasSeparateRgb && rField && gField && bField) {
      pt.r = view.getUint8(baseOffset + rField.offset);
      pt.g = view.getUint8(baseOffset + gField.offset);
      pt.b = view.getUint8(baseOffset + bField.offset);
    }

    validPoints.push(pt);
  }

  let points: Point3D[];
  if (validPoints.length <= maxPoints) {
    points = validPoints;
  } else {
    points = new Array<Point3D>(maxPoints);
    const n = validPoints.length;
    for (let i = 0; i < maxPoints; i++) {
      points[i] = validPoints[Math.floor((i * n) / maxPoints)];
    }
  }

  return {
    points,
    totalPoints,
    frameId,
    hasRgb,
  };
}

/**
 * Google Turbo perceptual colormap (0..1 clamped) -> `#rrggbb` hex string.
 */
export function turboColorHex(t: number): string {
  const x = Number.isFinite(t) ? Math.max(0, Math.min(1, t)) : 0;
  const x2 = x * x;
  const x3 = x2 * x;
  const x4 = x3 * x;
  const x5 = x4 * x;

  const r =
    0.13572138 +
    4.6153926 * x -
    42.66032258 * x2 +
    132.13108234 * x3 -
    152.94239396 * x4 +
    59.28637943 * x5;
  const g =
    0.09140261 +
    2.19418839 * x +
    4.84296658 * x2 -
    14.18503333 * x3 +
    4.27729857 * x4 +
    2.82956604 * x5;
  const b =
    0.1066733 +
    12.64194608 * x -
    60.58204836 * x2 +
    110.36276771 * x3 -
    89.90310912 * x4 +
    27.34824973 * x5;

  const toHex = (c: number) =>
    Math.round(Math.max(0, Math.min(1, c)) * 255)
      .toString(16)
      .padStart(2, '0');

  return `#${toHex(r)}${toHex(g)}${toHex(b)}`;
}

export interface OrbitCameraParams {
  yawRad: number;
  pitchRad: number;
  distance: number;
  targetX?: number;
  targetY?: number;
  targetZ?: number;
  width: number;
  height: number;
  fovRad?: number;
}

export interface ProjectedPoint2D {
  sx: number;
  sy: number;
  depth: number;
}

/**
 * Project a 3D world/base_link point onto a 2D viewport using a right-handed Z-up orbit camera.
 * Returns null if the point is behind the near plane.
 */
export function projectPoint3D(
  x: number,
  y: number,
  z: number,
  cam: OrbitCameraParams,
): ProjectedPoint2D | null {
  const tx = cam.targetX ?? 0;
  const ty = cam.targetY ?? 0;
  const tz = cam.targetZ ?? 0;
  const fovRad = cam.fovRad ?? (55 * Math.PI) / 180;

  const cosPitch = Math.cos(cam.pitchRad);
  const sinPitch = Math.sin(cam.pitchRad);
  const cosYaw = Math.cos(cam.yawRad);
  const sinYaw = Math.sin(cam.yawRad);

  const eyeX = tx + cam.distance * cosPitch * cosYaw;
  const eyeY = ty + cam.distance * cosPitch * sinYaw;
  const eyeZ = tz + cam.distance * sinPitch;

  // Forward unit vector from eye toward target
  const fx = -cosPitch * cosYaw;
  const fy = -cosPitch * sinYaw;
  const fz = -sinPitch;

  // Right = normalize(forward x worldUp(0, 0, 1)) = (fy, -fx, 0) / hypot(fx, fy)
  const rLen = Math.hypot(fx, fy);
  let rx: number;
  let ry: number;
  if (rLen > 1e-6) {
    rx = fy / rLen;
    ry = -fx / rLen;
  } else {
    rx = -sinYaw;
    ry = cosYaw;
  }

  // Up = right x forward
  const ux = ry * fz;
  const uy = -rx * fz;
  const uz = rx * fy - ry * fx;

  const dx = x - eyeX;
  const dy = y - eyeY;
  const dz = z - eyeZ;

  const depth = dx * fx + dy * fy + dz * fz;
  if (!Number.isFinite(depth) || depth <= 0.05) {
    return null;
  }

  const cx = dx * rx + dy * ry;
  const cy = dx * ux + dy * uy + dz * uz;
  const focal = (cam.height * 0.5) / Math.tan(fovRad * 0.5);

  return {
    sx: cam.width * 0.5 + (cx / depth) * focal,
    sy: cam.height * 0.5 - (cy / depth) * focal,
    depth,
  };
}
