import React, { useCallback, useContext, useEffect, useMemo, useRef, useState } from 'react';
import {
  LayoutChangeEvent,
  Platform,
  Pressable,
  StyleSheet,
  Text,
  View,
} from 'react-native';
import { Gesture, GestureDetector } from 'react-native-gesture-handler';
import { SafeAreaInsetsContext } from 'react-native-safe-area-context';
import { Ionicons } from '@expo/vector-icons';
import * as Haptics from 'expo-haptics';
import Svg, { Path, Text as SvgText } from 'react-native-svg';
import { THEME } from '../theme';
import type { PointCloudSourceMode } from '../types/app';
import type { PointCloud3DViewProps } from '../types/components';

const MONO_FONT = Platform.select({ ios: 'Menlo', android: 'monospace', default: 'monospace' });

const MIN_PITCH_DEG = 5;
const MAX_PITCH_DEG = 88;
const MIN_DIST_M = 1.2;
const MAX_DIST_M = 10.0;
const NEAR_CLIP_M = 0.15;
const NUM_COLOR_BUCKETS = 16;

// Google Turbo perceptual colormap sampled into 16 discrete bins
const TURBO_16: readonly string[] = [
  '#30123B',
  '#4145AB',
  '#4675ED',
  '#39A2FC',
  '#1AC7C2',
  '#24E291',
  '#56F667',
  '#94FE44',
  '#C9EF34',
  '#F1CE36',
  '#FDA330',
  '#F66E19',
  '#E03E08',
  '#C12202',
  '#9A0E01',
  '#7A0403',
];

type CameraPresetId = 'perspective' | 'top' | 'chase';

interface OrbitCameraState {
  yawDeg: number; // 0 = behind robot looking along +x
  pitchDeg: number; // 5..88 deg elevation above ground
  dist: number; // 1.2..10m orbit distance
  targetX: number;
  targetY: number;
  targetZ: number;
}

const CAMERA_PRESETS: Record<CameraPresetId, OrbitCameraState> = {
  perspective: {
    yawDeg: -34,
    pitchDeg: 28,
    dist: 3.4,
    targetX: 0.85,
    targetY: 0,
    targetZ: 0.12,
  },
  top: {
    yawDeg: 0,
    pitchDeg: 86,
    dist: 4.4,
    targetX: 1.0,
    targetY: 0,
    targetZ: 0,
  },
  chase: {
    yawDeg: 0,
    pitchDeg: 18,
    dist: 2.3,
    targetX: 0.95,
    targetY: 0,
    targetZ: 0.16,
  },
};

const SOURCE_CYCLE_ORDER: readonly PointCloudSourceMode[] = ['auto', 'raw_depth', 'rtabmap'];
const SOURCE_LABELS: Record<PointCloudSourceMode, string> = {
  auto: '自动',
  raw_depth: '深度',
  rtabmap: '3D建图',
};

interface Vec3 {
  x: number;
  y: number;
  z: number;
}

interface CameraBasis {
  camX: number;
  camY: number;
  camZ: number;
  fx: number;
  fy: number;
  fz: number;
  rx: number;
  ry: number;
  ux: number;
  uy: number;
  uz: number;
  focal: number;
  cx: number;
  cy: number;
}

function clamp(v: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, v));
}

function triggerLightHaptic() {
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light).catch(() => {});
  } catch {
    // Ignore on Web / unsupported platforms
  }
}

function buildCameraBasis(cam: OrbitCameraState, width: number, height: number): CameraBasis {
  const yaw = (cam.yawDeg * Math.PI) / 180;
  const pitch = (cam.pitchDeg * Math.PI) / 180;
  const cosP = Math.cos(pitch);
  const sinP = Math.sin(pitch);
  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);

  // Camera sits at -F * dist from target (yaw=0 -> behind robot looking +x)
  const fx = cosP * cosY;
  const fy = cosP * sinY;
  const fz = -sinP;

  const camX = cam.targetX - cam.dist * fx;
  const camY = cam.targetY - cam.dist * fy;
  const camZ = cam.targetZ - cam.dist * fz;

  // Right = normalize(F x (0, 0, 1)) = (sinY, -cosY, 0)
  const rx = sinY;
  const ry = -cosY;

  // Up = R x F
  const ux = sinP * cosY;
  const uy = sinP * sinY;
  const uz = cosP;

  const focal = Math.min(width, height) * 0.92;
  return {
    camX,
    camY,
    camZ,
    fx,
    fy,
    fz,
    rx,
    ry,
    ux,
    uy,
    uz,
    focal,
    cx: width * 0.5,
    cy: height * 0.52,
  };
}

function projectPoint(
  x: number,
  y: number,
  z: number,
  b: CameraBasis,
): { sx: number; sy: number; depth: number } | null {
  const dx = x - b.camX;
  const dy = y - b.camY;
  const dz = z - b.camZ;

  const depth = dx * b.fx + dy * b.fy + dz * b.fz;
  if (depth <= NEAR_CLIP_M) {
    return null;
  }

  const invD = b.focal / depth;
  const sx = b.cx + (dx * b.rx + dy * b.ry) * invD;
  const sy = b.cy - (dx * b.ux + dy * b.uy + dz * b.uz) * invD;
  return { sx, sy, depth };
}

function clipAndProjectSegment(a: Vec3, c: Vec3, b: CameraBasis): string | null {
  const adx = a.x - b.camX;
  const ady = a.y - b.camY;
  const adz = a.z - b.camZ;
  const cdx = c.x - b.camX;
  const cdy = c.y - b.camY;
  const cdz = c.z - b.camZ;

  let d0 = adx * b.fx + ady * b.fy + adz * b.fz;
  let d1 = cdx * b.fx + cdy * b.fy + cdz * b.fz;

  if (d0 <= NEAR_CLIP_M && d1 <= NEAR_CLIP_M) {
    return null;
  }

  let x0 = a.x;
  let y0 = a.y;
  let z0 = a.z;
  let x1 = c.x;
  let y1 = c.y;
  let z1 = c.z;

  if (d0 <= NEAR_CLIP_M) {
    const t = (NEAR_CLIP_M - d0) / (d1 - d0);
    x0 = x0 + (x1 - x0) * t;
    y0 = y0 + (y1 - y0) * t;
    z0 = z0 + (z1 - z0) * t;
    d0 = NEAR_CLIP_M;
  } else if (d1 <= NEAR_CLIP_M) {
    const t = (NEAR_CLIP_M - d1) / (d0 - d1);
    x1 = x1 + (x0 - x1) * t;
    y1 = y1 + (y0 - y1) * t;
    z1 = z1 + (z0 - z1) * t;
    d1 = NEAR_CLIP_M;
  }

  const inv0 = b.focal / d0;
  const sx0 = b.cx + ((x0 - b.camX) * b.rx + (y0 - b.camY) * b.ry) * inv0;
  const sy0 = b.cy - ((x0 - b.camX) * b.ux + (y0 - b.camY) * b.uy + (z0 - b.camZ) * b.uz) * inv0;

  const inv1 = b.focal / d1;
  const sx1 = b.cx + ((x1 - b.camX) * b.rx + (y1 - b.camY) * b.ry) * inv1;
  const sy1 = b.cy - ((x1 - b.camX) * b.ux + (y1 - b.camY) * b.uy + (z1 - b.camZ) * b.uz) * inv1;

  return `M${sx0.toFixed(1)},${sy0.toFixed(1)}L${sx1.toFixed(1)},${sy1.toFixed(1)}`;
}

// Quantize arbitrary RGB (0..255) into 16 perceptual buckets:
// 0..3 = neutral grayscale (dark -> bright), 4..15 = 6 hue sectors x 2 brightness levels
function quantizeRgbBucket(r: number, g: number, b: number): number {
  const max = r > g ? (r > b ? r : b) : g > b ? g : b;
  const min = r < g ? (r < b ? r : b) : g < b ? g : b;
  const delta = max - min;
  const luma = (r * 77 + g * 150 + b * 29) >> 8;

  if (delta < 28) {
    return luma < 64 ? 0 : luma < 128 ? 1 : luma < 192 ? 2 : 3;
  }

  let hueSector: number;
  if (max === r) {
    hueSector = g >= b ? 0 : 5;
  } else if (max === g) {
    hueSector = b >= r ? 2 : 1;
  } else {
    hueSector = r >= g ? 4 : 3;
  }

  const bright = luma >= 120 ? 1 : 0;
  return 4 + hueSector * 2 + bright;
}

function rgbToHex(r: number, g: number, b: number): string {
  const rr = clamp(Math.round(r), 0, 255).toString(16).padStart(2, '0');
  const gg = clamp(Math.round(g), 0, 255).toString(16).padStart(2, '0');
  const bb = clamp(Math.round(b), 0, 255).toString(16).padStart(2, '0');
  return `#${rr}${gg}${bb}`;
}

function formatTopicShort(topic: string | null): string {
  if (!topic) {
    return '等待数据源';
  }
  if (topic === '/viewer/points_3d') {
    return '压缩深度';
  }
  if (topic === '/camera/depth/points') {
    return '原始深度';
  }
  if (topic === '/rtabmap/cloud') {
    return 'RTAB-Map';
  }
  return topic;
}

// Static ground grid segments (x: -1..4m, y: -2.5..2.5m, z = 0)
const GRID_MAJOR_SEGMENTS: Array<[Vec3, Vec3]> = [];
const GRID_MINOR_SEGMENTS: Array<[Vec3, Vec3]> = [];

for (let ix = -2; ix <= 8; ix += 1) {
  const x = ix * 0.5;
  const seg: [Vec3, Vec3] = [
    { x, y: -2.5, z: 0 },
    { x, y: 2.5, z: 0 },
  ];
  if (ix % 2 === 0) {
    GRID_MAJOR_SEGMENTS.push(seg);
  } else {
    GRID_MINOR_SEGMENTS.push(seg);
  }
}
for (let iy = -5; iy <= 5; iy += 1) {
  const y = iy * 0.5;
  const seg: [Vec3, Vec3] = [
    { x: -1.0, y, z: 0 },
    { x: 4.0, y, z: 0 },
  ];
  if (iy % 2 === 0) {
    GRID_MAJOR_SEGMENTS.push(seg);
  } else {
    GRID_MINOR_SEGMENTS.push(seg);
  }
}

// MentorPi chassis wireframe in base_link (~0.20m L x 0.17m W x 0.09m H + heading arrow + lidar disc)
const CHASSIS_SEGMENTS: Array<[Vec3, Vec3]> = (() => {
  const x0 = -0.10;
  const x1 = 0.10;
  const y0 = -0.085;
  const y1 = 0.085;
  const z0 = 0.02;
  const z1 = 0.095;
  const b00: Vec3 = { x: x0, y: y0, z: z0 };
  const b10: Vec3 = { x: x1, y: y0, z: z0 };
  const b11: Vec3 = { x: x1, y: y1, z: z0 };
  const b01: Vec3 = { x: x0, y: y1, z: z0 };
  const t00: Vec3 = { x: x0, y: y0, z: z1 };
  const t10: Vec3 = { x: x1, y: y0, z: z1 };
  const t11: Vec3 = { x: x1, y: y1, z: z1 };
  const t01: Vec3 = { x: x0, y: y1, z: z1 };

  const segs: Array<[Vec3, Vec3]> = [
    // Bottom rectangle
    [b00, b10],
    [b10, b11],
    [b11, b01],
    [b01, b00],
    // Top rectangle
    [t00, t10],
    [t10, t11],
    [t11, t01],
    [t01, t00],
    // Vertical pillars
    [b00, t00],
    [b10, t10],
    [b11, t11],
    [b01, t01],
    // Forward heading chevron on top deck
    [
      { x: 0.02, y: 0.045, z: z1 + 0.004 },
      { x: 0.145, y: 0, z: z1 + 0.004 },
    ],
    [
      { x: 0.02, y: -0.045, z: z1 + 0.004 },
      { x: 0.145, y: 0, z: z1 + 0.004 },
    ],
  ];

  // MS200 lidar ring wireframe on top (x=-0.012, y=0, z=0.115, r=0.028)
  const lidarSides = 8;
  const lcx = -0.012;
  const lcz = 0.115;
  const lr = 0.028;
  for (let i = 0; i < lidarSides; i += 1) {
    const a0 = (i / lidarSides) * Math.PI * 2;
    const a1 = ((i + 1) / lidarSides) * Math.PI * 2;
    segs.push([
      { x: lcx + lr * Math.cos(a0), y: lr * Math.sin(a0), z: lcz },
      { x: lcx + lr * Math.cos(a1), y: lr * Math.sin(a1), z: lcz },
    ]);
  }
  return segs;
})();

export function PointCloud3DView({
  pointCloud,
  lidar,
  sourceMode,
  onChangeSourceMode,
  is3dSlamMode,
}: PointCloud3DViewProps) {
  const insets = useContext(SafeAreaInsetsContext) ?? { top: 0, bottom: 0, left: 0, right: 0 };
  const [size, setSize] = useState({ width: 0, height: 0 });
  const [camera, setCamera] = useState<OrbitCameraState>(CAMERA_PRESETS.perspective);
  const [activePreset, setActivePreset] = useState<CameraPresetId | null>('perspective');
  const [now, setNow] = useState<number>(() => Date.now());

  const cameraRef = useRef<OrbitCameraState>(camera);
  cameraRef.current = camera;

  const prevPanRef = useRef({ x: 0, y: 0 });
  const prevPinchScaleRef = useRef(1);

  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(timer);
  }, []);

  const handleLayout = (e: LayoutChangeEvent) => {
    const { width, height } = e.nativeEvent.layout;
    if (Math.abs(width - size.width) > 1 || Math.abs(height - size.height) > 1) {
      setSize({ width, height });
    }
  };

  const applyPreset = useCallback((presetId: CameraPresetId) => {
    triggerLightHaptic();
    const next = CAMERA_PRESETS[presetId];
    cameraRef.current = next;
    setCamera(next);
    setActivePreset(presetId);
  }, []);

  const handleCycleSource = useCallback(() => {
    triggerLightHaptic();
    const idx = SOURCE_CYCLE_ORDER.indexOf(sourceMode);
    const next = SOURCE_CYCLE_ORDER[(idx + 1) % SOURCE_CYCLE_ORDER.length];
    onChangeSourceMode(next);
  }, [sourceMode, onChangeSourceMode]);

  const composedGesture = useMemo(() => {
    const pan = Gesture.Pan()
      .maxPointers(1)
      .runOnJS(true)
      .onStart(() => {
        prevPanRef.current = { x: 0, y: 0 };
      })
      .onUpdate((e) => {
        const dx = e.translationX - prevPanRef.current.x;
        const dy = e.translationY - prevPanRef.current.y;
        prevPanRef.current = { x: e.translationX, y: e.translationY };

        const cur = cameraRef.current;
        const next: OrbitCameraState = {
          ...cur,
          yawDeg: ((cur.yawDeg - dx * 0.36) % 360 + 540) % 360 - 180,
          pitchDeg: clamp(cur.pitchDeg + dy * 0.30, MIN_PITCH_DEG, MAX_PITCH_DEG),
        };
        cameraRef.current = next;
        setCamera(next);
        setActivePreset(null);
      });

    const pinch = Gesture.Pinch()
      .runOnJS(true)
      .onStart(() => {
        prevPinchScaleRef.current = 1;
      })
      .onUpdate((e) => {
        if (!Number.isFinite(e.scale) || e.scale <= 0) {
          return;
        }
        const deltaScale = e.scale / prevPinchScaleRef.current;
        prevPinchScaleRef.current = e.scale;

        const cur = cameraRef.current;
        const next: OrbitCameraState = {
          ...cur,
          dist: clamp(cur.dist / deltaScale, MIN_DIST_M, MAX_DIST_M),
        };
        cameraRef.current = next;
        setCamera(next);
        setActivePreset(null);
      });

    return Gesture.Simultaneous(pan, pinch);
  }, []);

  // Project entire 3D scene (grid, axes, chassis, lidar ring, color-bucketed 3D cloud)
  const scene = useMemo(() => {
    if (size.width <= 0 || size.height <= 0) {
      return null;
    }

    const basis = buildCameraBasis(camera, size.width, size.height);
    const margin = 24;
    const minX = -margin;
    const maxX = size.width + margin;
    const minY = -margin;
    const maxY = size.height + margin;

    // 1. Perspective ground grid
    const minorParts: string[] = [];
    for (let i = 0; i < GRID_MINOR_SEGMENTS.length; i += 1) {
      const seg = clipAndProjectSegment(GRID_MINOR_SEGMENTS[i][0], GRID_MINOR_SEGMENTS[i][1], basis);
      if (seg) {
        minorParts.push(seg);
      }
    }
    const majorParts: string[] = [];
    for (let i = 0; i < GRID_MAJOR_SEGMENTS.length; i += 1) {
      const seg = clipAndProjectSegment(GRID_MAJOR_SEGMENTS[i][0], GRID_MAJOR_SEGMENTS[i][1], basis);
      if (seg) {
        majorParts.push(seg);
      }
    }

    // 2. Origin XYZ axes
    const origin: Vec3 = { x: 0, y: 0, z: 0.002 };
    const axisLen = 0.36;
    const xTipVec: Vec3 = { x: axisLen, y: 0, z: 0.002 };
    const yTipVec: Vec3 = { x: 0, y: axisLen, z: 0.002 };
    const zTipVec: Vec3 = { x: 0, y: 0, z: axisLen };
    const axisXPath = clipAndProjectSegment(origin, xTipVec, basis) ?? '';
    const axisYPath = clipAndProjectSegment(origin, yTipVec, basis) ?? '';
    const axisZPath = clipAndProjectSegment(origin, zTipVec, basis) ?? '';
    const xTip = projectPoint(xTipVec.x + 0.05, xTipVec.y, xTipVec.z, basis);
    const yTip = projectPoint(yTipVec.x, yTipVec.y + 0.05, yTipVec.z, basis);
    const zTip = projectPoint(zTipVec.x, zTipVec.y, zTipVec.z + 0.05, basis);

    // 3. MentorPi chassis wireframe
    const chassisParts: string[] = [];
    for (let i = 0; i < CHASSIS_SEGMENTS.length; i += 1) {
      const seg = clipAndProjectSegment(CHASSIS_SEGMENTS[i][0], CHASSIS_SEGMENTS[i][1], basis);
      if (seg) {
        chassisParts.push(seg);
      }
    }

    // 4. Live 360° /scan lidar ring at z = 0.092m (laser_frame xyz=-0.012, 0, 0.0925)
    const lidarParts: string[] = [];
    for (let i = 0; i < lidar.points.length; i += 1) {
      const lp = lidar.points[i];
      if (!Number.isFinite(lp.x) || !Number.isFinite(lp.y)) {
        continue;
      }
      const proj = projectPoint(lp.x - 0.012, lp.y, 0.092, basis);
      if (!proj) {
        continue;
      }
      if (proj.sx < minX || proj.sx > maxX || proj.sy < minY || proj.sy > maxY) {
        continue;
      }
      lidarParts.push(`M${(proj.sx + 0.5) | 0},${(proj.sy + 0.5) | 0}l0.1,0`);
    }

    // 5. Color-bucketed 3D point cloud (max 16 <Path> elements!)
    const buckets: string[][] = Array.from({ length: NUM_COLOR_BUCKETS }, () => []);
    const sumR = new Float64Array(NUM_COLOR_BUCKETS);
    const sumG = new Float64Array(NUM_COLOR_BUCKETS);
    const sumB = new Float64Array(NUM_COLOR_BUCKETS);
    const counts = new Int32Array(NUM_COLOR_BUCKETS);

    const pts = pointCloud.points;
    const useRgb = pointCloud.hasRgb;

    for (let i = 0; i < pts.length; i += 1) {
      const p = pts[i];
      if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || !Number.isFinite(p.z)) {
        continue;
      }
      const proj = projectPoint(p.x, p.y, p.z, basis);
      if (!proj) {
        continue;
      }
      if (proj.sx < minX || proj.sx > maxX || proj.sy < minY || proj.sy > maxY) {
        continue;
      }

      let bucketIdx: number;
      if (useRgb && p.r !== undefined && p.g !== undefined && p.b !== undefined) {
        bucketIdx = quantizeRgbBucket(p.r, p.g, p.b);
        sumR[bucketIdx] += p.r;
        sumG[bucketIdx] += p.g;
        sumB[bucketIdx] += p.b;
      } else {
        // Turbo colormap blending height (z: -0.05..1.3m) with subtle range cue
        const tHeight = clamp((p.z + 0.05) / 1.35, 0, 1);
        const range = Math.hypot(p.x, p.y);
        const tRange = clamp((range - 0.25) / 4.0, 0, 1);
        const t = clamp(tHeight * 0.72 + tRange * 0.28, 0, 1);
        bucketIdx = Math.min(NUM_COLOR_BUCKETS - 1, Math.floor(t * NUM_COLOR_BUCKETS));
      }

      counts[bucketIdx] += 1;
      buckets[bucketIdx].push(`M${(proj.sx + 0.5) | 0},${(proj.sy + 0.5) | 0}l0.1,0`);
    }

    const cloudLayers: Array<{ color: string; d: string }> = [];
    for (let bIdx = 0; bIdx < NUM_COLOR_BUCKETS; bIdx += 1) {
      if (counts[bIdx] === 0) {
        continue;
      }
      const color = useRgb
        ? rgbToHex(
            sumR[bIdx] / counts[bIdx],
            sumG[bIdx] / counts[bIdx],
            sumB[bIdx] / counts[bIdx],
          )
        : TURBO_16[bIdx];
      cloudLayers.push({
        color,
        d: buckets[bIdx].join(' '),
      });
    }

    return {
      gridMinorPath: minorParts.join(' '),
      gridMajorPath: majorParts.join(' '),
      axisXPath,
      axisYPath,
      axisZPath,
      xTip,
      yTip,
      zTip,
      chassisPath: chassisParts.join(' '),
      lidarPath: lidarParts.join(' '),
      cloudLayers,
      dotStroke: clamp(6.6 / Math.sqrt(camera.dist), 2.3, 4.8),
      lidarStroke: clamp(7.2 / Math.sqrt(camera.dist), 2.6, 5.2),
    };
  }, [size.width, size.height, camera, pointCloud.points, pointCloud.hasRgb, lidar.points]);

  const topClear = Math.max(insets.top, 6) + 58;
  const leftClear = Math.max(insets.left, 12) + 4;
  const rightClear = Math.max(insets.right, 12) + 4;

  const hasCloud = pointCloud.points.length > 0;
  const ageMs =
    pointCloud.updatedAt !== null ? Math.max(0, now - pointCloud.updatedAt) : Number.POSITIVE_INFINITY;
  const isFresh = hasCloud && ageMs <= 5000;
  const isStale = hasCloud && ageMs > 5000;

  return (
    <View style={styles.root} onLayout={handleLayout}>
      <GestureDetector gesture={composedGesture}>
        <View style={styles.viewport}>
          {scene && size.width > 0 && size.height > 0 ? (
            <Svg width={size.width} height={size.height}>
              {/* Perspective ground grid */}
              {scene.gridMinorPath ? (
                <Path
                  d={scene.gridMinorPath}
                  stroke="rgba(148, 163, 184, 0.08)"
                  strokeWidth={1}
                  fill="none"
                />
              ) : null}
              {scene.gridMajorPath ? (
                <Path
                  d={scene.gridMajorPath}
                  stroke="rgba(148, 163, 184, 0.18)"
                  strokeWidth={1.1}
                  fill="none"
                />
              ) : null}

              {/* XYZ origin axes */}
              {scene.axisXPath ? (
                <Path d={scene.axisXPath} stroke="#EF4444" strokeWidth={2} fill="none" />
              ) : null}
              {scene.axisYPath ? (
                <Path d={scene.axisYPath} stroke="#22C55E" strokeWidth={2} fill="none" />
              ) : null}
              {scene.axisZPath ? (
                <Path d={scene.axisZPath} stroke="#3B82F6" strokeWidth={2} fill="none" />
              ) : null}
              {scene.xTip ? (
                <SvgText
                  x={scene.xTip.sx}
                  y={scene.xTip.sy + 3}
                  fill="#FCA5A5"
                  fontSize={10}
                  fontWeight="700"
                  textAnchor="middle"
                >
                  X
                </SvgText>
              ) : null}
              {scene.yTip ? (
                <SvgText
                  x={scene.yTip.sx}
                  y={scene.yTip.sy + 3}
                  fill="#86EFAC"
                  fontSize={10}
                  fontWeight="700"
                  textAnchor="middle"
                >
                  Y
                </SvgText>
              ) : null}
              {scene.zTip ? (
                <SvgText
                  x={scene.zTip.sx}
                  y={scene.zTip.sy + 3}
                  fill="#93C5FD"
                  fontSize={10}
                  fontWeight="700"
                  textAnchor="middle"
                >
                  Z
                </SvgText>
              ) : null}

              {/* MentorPi chassis wireframe */}
              {scene.chassisPath ? (
                <Path
                  d={scene.chassisPath}
                  stroke={THEME.accent}
                  strokeOpacity={0.85}
                  strokeWidth={1.5}
                  fill="none"
                />
              ) : null}

              {/* Color-bucketed 3D point cloud (<=16 batched <Path> elements) */}
              {scene.cloudLayers.map((layer, idx) => (
                <Path
                  key={idx}
                  d={layer.d}
                  stroke={layer.color}
                  strokeWidth={scene.dotStroke}
                  strokeLinecap="round"
                  fill="none"
                />
              ))}

              {/* Live 360° /scan lidar ring at z=0.092m */}
              {scene.lidarPath ? (
                <Path
                  d={scene.lidarPath}
                  stroke={THEME.warn}
                  strokeOpacity={0.92}
                  strokeWidth={scene.lidarStroke}
                  strokeLinecap="round"
                  fill="none"
                />
              ) : null}
            </Svg>
          ) : null}
        </View>
      </GestureDetector>

      {/* Top-left telemetry pill */}
      <View
        style={[styles.telemetryPill, { top: topClear, left: leftClear }]}
        pointerEvents="none"
      >
        <View
          style={[
            styles.statusDot,
            isFresh ? styles.dotOk : isStale ? styles.dotWarn : styles.dotIdle,
          ]}
        />
        <Text style={styles.pillTitle}>3D 点云</Text>
        <Text style={styles.pillTopic}>{formatTopicShort(pointCloud.sourceTopic)}</Text>
        <Text style={styles.pillMono}>
          {pointCloud.points.length} 点
        </Text>
        <Text style={styles.pillMono}>
          {isFresh ? pointCloud.fps.toFixed(1) : '0.0'} FPS
        </Text>
      </View>

      {/* Top-right camera presets + source mode cycler */}
      <View style={[styles.controlsStack, { top: topClear, right: rightClear }]}>
        <View style={styles.presetGroup}>
          {(
            [
              { id: 'perspective', label: '透视' },
              { id: 'top', label: '俯视' },
              { id: 'chase', label: '车后' },
            ] as const
          ).map((item, idx) => {
            const selected = activePreset === item.id;
            return (
              <React.Fragment key={item.id}>
                {idx > 0 ? <View style={styles.segmentDivider} /> : null}
                <Pressable
                  onPress={() => applyPreset(item.id)}
                  style={({ pressed }) => [
                    styles.presetBtn,
                    selected && styles.presetBtnActive,
                    pressed && styles.pressed,
                  ]}
                >
                  <Text style={[styles.presetText, selected && styles.presetTextActive]}>
                    {item.label}
                  </Text>
                </Pressable>
              </React.Fragment>
            );
          })}
        </View>

        <Pressable
          onPress={handleCycleSource}
          hitSlop={6}
          style={({ pressed }) => [styles.sourceBtn, pressed && styles.pressed]}
        >
          <Ionicons name="layers-outline" size={13} color={THEME.accent} />
          <Text style={styles.sourceBtnLabel}>源: {SOURCE_LABELS[sourceMode]}</Text>
        </Pressable>
      </View>

      {/* Non-blocking empty / loading indicator (keeps 3D orbit & lidar ring interactive) */}
      {!hasCloud ? (
        <View style={styles.loadingWrap} pointerEvents="none">
          <View style={styles.loadingCard}>
            <Ionicons name="cube-outline" size={22} color={THEME.accent} />
            <Text style={styles.loadingTitle}>
              {sourceMode === 'rtabmap' && !is3dSlamMode
                ? '当前非 3D 建图/定位模式'
                : '正在等待 3D 点云数据…'}
            </Text>
            <Text style={styles.loadingSub}>
              {sourceMode === 'rtabmap' && !is3dSlamMode
                ? '请切换到 3D 建图/定位模式，或点右上角切至「深度」'
                : lidar.points.length > 0
                  ? '已叠加 360° 激光环 · 单指拖拽旋转 / 双指缩放'
                  : '单指拖拽旋转视角 · 双指捏合缩放'}
            </Text>
          </View>
        </View>
      ) : null}
    </View>
  );
}

const styles = StyleSheet.create({
  root: {
    flex: 1,
    backgroundColor: '#070B10',
    overflow: 'hidden',
  },
  viewport: {
    flex: 1,
  },
  telemetryPill: {
    position: 'absolute',
    zIndex: 10,
    flexDirection: 'row',
    alignItems: 'center',
    gap: 7,
    paddingHorizontal: 10,
    paddingVertical: 5,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgGlass,
    borderWidth: 1,
    borderColor: THEME.border,
  },
  statusDot: {
    width: 7,
    height: 7,
    borderRadius: 4,
  },
  dotOk: {
    backgroundColor: THEME.ok,
  },
  dotWarn: {
    backgroundColor: THEME.warn,
  },
  dotIdle: {
    backgroundColor: THEME.textMuted,
  },
  pillTitle: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '600',
  },
  pillTopic: {
    color: THEME.accent,
    fontSize: 11,
    fontWeight: '600',
  },
  pillMono: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  controlsStack: {
    position: 'absolute',
    zIndex: 10,
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  presetGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.border,
    overflow: 'hidden',
  },
  presetBtn: {
    paddingHorizontal: 10,
    paddingVertical: 5,
  },
  presetBtnActive: {
    backgroundColor: THEME.accentDim,
  },
  presetText: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '600',
  },
  presetTextActive: {
    color: THEME.accent,
  },
  segmentDivider: {
    width: 1,
    height: 14,
    backgroundColor: THEME.border,
  },
  sourceBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    paddingHorizontal: 10,
    paddingVertical: 5,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.borderStrong,
  },
  sourceBtnLabel: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '600',
  },
  pressed: {
    opacity: 0.72,
  },
  loadingWrap: {
    position: 'absolute',
    left: 0,
    right: 0,
    top: '38%',
    zIndex: 8,
    alignItems: 'center',
    paddingHorizontal: 20,
  },
  loadingCard: {
    alignItems: 'center',
    justifyContent: 'center',
    paddingHorizontal: 18,
    paddingVertical: 12,
    borderRadius: THEME.radiusMd,
    backgroundColor: 'rgba(13, 19, 28, 0.78)',
    borderWidth: 1,
    borderColor: THEME.border,
    gap: 4,
    maxWidth: 380,
  },
  loadingTitle: {
    color: THEME.text,
    fontSize: 13,
    fontWeight: '600',
  },
  loadingSub: {
    color: THEME.textSecondary,
    fontSize: 11,
    textAlign: 'center',
  },
});
