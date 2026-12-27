import React, { useCallback, useContext, useEffect, useMemo, useRef, useState } from 'react';
import {
  Animated,
  Easing,
  KeyboardAvoidingView,
  LayoutChangeEvent,
  Modal,
  Platform,
  Pressable,
  ScrollView,
  StyleSheet,
  Text,
  TextInput,
  View,
} from 'react-native';
import { Image } from 'expo-image';
import { Gesture, GestureDetector } from 'react-native-gesture-handler';
import { SafeAreaInsetsContext } from 'react-native-safe-area-context';
import { Ionicons } from '@expo/vector-icons';
import * as Haptics from 'expo-haptics';
import Svg, { Circle, G, Line, Path, Polygon, Polyline, Rect, Text as SvgText } from 'react-native-svg';
import { THEME } from '../theme';
import type { MapInteractionMode, Pose2D } from '../types/app';
import type { Map2DViewProps } from '../types/components';
import type { NavWaypoint, OccupancyGridInfo } from '../types/ros';
import { wrapPi, yawFromQuat } from '../utils/attitude';
import {
  angleFromDrag,
  mapMetersToPixel,
  poseDistance,
  screenToMapMeters,
  type MapViewportTransform,
} from '../utils/mapCoords';

const MIN_SCALE = 0.5;
const MAX_SCALE = 6.0;
const WAYPOINT_HIT_RADIUS_PX = 28;
const LASER_OFFSET_X_M = -0.012242;
const MONO_FONT = Platform.select({ ios: 'Menlo', android: 'monospace', default: 'monospace' });

const QUICK_WAYPOINT_NAMES = ['客厅', '充电点', '门口', '书房', '厨房', '阳台'] as const;

const MODE_OPTIONS: ReadonlyArray<{
  mode: MapInteractionMode;
  label: string;
  accent: string;
  accentBg: string;
}> = [
  { mode: 'browse', label: '浏览', accent: THEME.accent, accentBg: THEME.accentDim },
  { mode: 'goal', label: '导航', accent: THEME.ok, accentBg: THEME.okDim },
  { mode: 'waypoint', label: '设点', accent: THEME.warn, accentBg: THEME.warnDim },
  { mode: 'initial_pose', label: '初位', accent: THEME.gimbal, accentBg: THEME.gimbalDim },
];

const MODE_HINTS: Record<Exclude<MapInteractionMode, 'browse'>, string> = {
  goal: '点击地图设导航目标，拖出可指定车头朝向',
  waypoint: '点击地图设收藏点位，拖出可指定朝向',
  initial_pose: '点击机器人实际位置并拖出车头朝向',
};

function clamp(value: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, value));
}

function triggerLightHaptic() {
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light).catch(() => {});
  } catch {
    // Ignore on Web / unsupported platforms
  }
}

function formatYawDeg(yawRad: number): string {
  const deg = (yawRad * 180) / Math.PI;
  return `${Math.round(deg)}°`;
}

function formatMapSourceShort(topic: string | null): string | null {
  if (!topic) {
    return null;
  }
  if (topic === '/rtabmap/grid_map') {
    return '3D栅格';
  }
  if (topic === '/map') {
    return '2D栅格';
  }
  return topic;
}

function measureLabelUnits(text: string): number {
  let units = 0;
  for (let i = 0; i < text.length; i += 1) {
    units += text.charCodeAt(i) > 0x2eff ? 1.05 : 0.62;
  }
  return units;
}

export function Map2DView({
  map2d,
  robotPose,
  lidar,
  modeLabel,
  navStatus,
  navPath,
  waypoints,
  routeQueueIds,
  onSendGoal,
  onSaveWaypoint,
  onDeleteWaypoint,
  onAddToRoute,
  onPublishInitialPose,
  onCancelNav,
}: Map2DViewProps) {
  const insets = useContext(SafeAreaInsetsContext) ?? { top: 0, bottom: 0, left: 0, right: 0 };
  const [container, setContainer] = useState({ width: 0, height: 0 });
  const [transform, setTransform] = useState<MapViewportTransform>({ scale: 1, tx: 0, ty: 0 });
  const [interactionMode, setInteractionMode] = useState<MapInteractionMode>('browse');
  const [draftPose, setDraftPose] = useState<Pose2D | null>(null);
  const [isDraggingHeading, setIsDraggingHeading] = useState(false);
  const [selectedWaypointId, setSelectedWaypointId] = useState<string | null>(null);
  const [nameModalOpen, setNameModalOpen] = useState(false);
  const [waypointNameDraft, setWaypointNameDraft] = useState('');

  const info = map2d.info;
  const hasMap = Boolean(
    map2d.imageUri &&
      info &&
      info.width > 0 &&
      info.height > 0 &&
      info.resolution > 0,
  );

  // Fitted map canvas dimensions (1:1 aspect ratio with OccupancyGrid pixels)
  const { baseScale, displayW, displayH } = useMemo(() => {
    if (!info || info.width <= 0 || info.height <= 0 || container.width <= 0 || container.height <= 0) {
      return { baseScale: 1, displayW: 0, displayH: 0 };
    }
    const availW = Math.max(120, container.width - 40);
    const availH = Math.max(120, container.height - 108);
    const scale = Math.min(availW / info.width, availH / info.height);
    return {
      baseScale: scale,
      displayW: info.width * scale,
      displayH: info.height * scale,
    };
  }, [info, container.width, container.height]);

  // Mirror refs so RNGH gestures stay stable across 20-50Hz telemetry updates
  const transformRef = useRef<MapViewportTransform>(transform);
  transformRef.current = transform;

  const containerRef = useRef(container);
  containerRef.current = container;

  const displaySizeRef = useRef({ displayW, displayH });
  displaySizeRef.current = { displayW, displayH };

  const infoRef = useRef<OccupancyGridInfo | null>(info);
  infoRef.current = info;

  const originYaw = useMemo(
    () => (info?.origin?.orientation ? yawFromQuat(info.origin.orientation) : 0),
    [info],
  );
  const originYawRef = useRef<number>(originYaw);
  originYawRef.current = originYaw;

  const modeRef = useRef<MapInteractionMode>(interactionMode);
  modeRef.current = interactionMode;

  const robotPoseRef = useRef<Pose2D | null>(robotPose);
  robotPoseRef.current = robotPose;

  const waypointsRef = useRef<NavWaypoint[]>(waypoints);
  waypointsRef.current = waypoints;

  const prevPanRef = useRef({ x: 0, y: 0 });
  const prevPinchScaleRef = useRef(1);
  const pinchingRef = useRef(false);
  const lastPinchEndMsRef = useRef(0);
  const placeAnchorScreenRef = useRef<{ x: number; y: number } | null>(null);
  const placeAnchorMapRef = useRef<{ x: number; y: number } | null>(null);
  const placeActiveRef = useRef(false);

  // Pulsing emerald animation for active navigation goal ring (native UI thread)
  const goalPulse = useRef(new Animated.Value(0)).current;
  const isNavActive = Boolean(
    navStatus &&
      (navStatus.state === 'planning' ||
        navStatus.state === 'navigating' ||
        navStatus.state === 'replanning' ||
        navStatus.state === 'paused'),
  );
  const activeGoalPose = isNavActive ? navStatus?.goal_pose ?? null : null;

  useEffect(() => {
    if (!activeGoalPose) {
      goalPulse.stopAnimation();
      goalPulse.setValue(0);
      return;
    }

    goalPulse.setValue(0);
    const loop = Animated.loop(
      Animated.timing(goalPulse, {
        toValue: 1,
        duration: 1400,
        easing: Easing.out(Easing.quad),
        useNativeDriver: true,
      }),
    );
    loop.start();
    return () => loop.stop();
  }, [activeGoalPose, goalPulse]);

  // Clear selection if selected waypoint was deleted externally
  useEffect(() => {
    if (selectedWaypointId && !waypoints.some((w) => w.id === selectedWaypointId)) {
      setSelectedWaypointId(null);
    }
  }, [selectedWaypointId, waypoints]);

  const handleLayout = (e: LayoutChangeEvent) => {
    const { width, height } = e.nativeEvent.layout;
    if (Math.abs(width - container.width) > 1 || Math.abs(height - container.height) > 1) {
      setContainer({ width, height });
    }
  };

  const applyTransform = useCallback((next: MapViewportTransform) => {
    transformRef.current = next;
    setTransform(next);
  }, []);

  const handleSelectMode = useCallback((nextMode: MapInteractionMode) => {
    triggerLightHaptic();
    setInteractionMode(nextMode);
    setDraftPose(null);
    setIsDraggingHeading(false);
    setSelectedWaypointId(null);
    setNameModalOpen(false);
  }, []);

  const computeDefaultYaw = useCallback((target: { x: number; y: number }): number => {
    const rp = robotPoseRef.current;
    if (rp && poseDistance(rp, target) > 0.05) {
      return Math.atan2(target.y - rp.y, target.x - rp.x);
    }
    return rp?.yaw ?? 0;
  }, []);

  const hitTestWaypoint = useCallback((sx: number, sy: number): NavWaypoint | null => {
    const curInfo = infoRef.current;
    const { width: cw, height: ch } = containerRef.current;
    const { displayW: dw, displayH: dh } = displaySizeRef.current;
    const curTransform = transformRef.current;
    const list = waypointsRef.current;

    if (!curInfo || dw <= 0 || dh <= 0 || list.length === 0) {
      return null;
    }

    let best: NavWaypoint | null = null;
    let bestDist = WAYPOINT_HIT_RADIUS_PX;

    for (let i = 0; i < list.length; i += 1) {
      const wp = list[i];
      const { px, py } = mapMetersToPixel(wp.x, wp.y, curInfo);
      const localX = (px / curInfo.width) * dw;
      const localY = (py / curInfo.height) * dh;
      const wpScreenX = cw / 2 + curTransform.tx + (localX - dw / 2) * curTransform.scale;
      const wpScreenY = ch / 2 + curTransform.ty + (localY - dh / 2) * curTransform.scale;
      const d = Math.hypot(sx - wpScreenX, sy - wpScreenY);
      if (d <= bestDist) {
        bestDist = d;
        best = wp;
      }
    }
    return best;
  }, []);

  // Compute robot pixel coordinates on the Y-flipped OccupancyGrid PNG
  const robotMapCoords = useMemo(() => {
    if (!robotPose || !info || info.resolution <= 0) {
      return null;
    }
    const { px, py } = mapMetersToPixel(robotPose.x, robotPose.y, info);
    if (!Number.isFinite(px) || !Number.isFinite(py)) {
      return null;
    }
    const svgAngleDeg = (-(robotPose.yaw - originYaw) * 180) / Math.PI;
    return { px, py, svgAngleDeg };
  }, [robotPose, info, originYaw]);

  // Transform live lidar points from laser_frame -> base_link -> map pixel coordinates
  const lidarMapPath = useMemo(() => {
    if (!robotPose || !info || info.resolution <= 0 || lidar.points.length === 0) {
      return '';
    }
    const cosY = Math.cos(robotPose.yaw);
    const sinY = Math.sin(robotPose.yaw);
    const parts: string[] = [];

    for (let i = 0; i < lidar.points.length; i += 1) {
      const pt = lidar.points[i];
      if (!Number.isFinite(pt.x) || !Number.isFinite(pt.y)) {
        continue;
      }
      const bx = pt.x + LASER_OFFSET_X_M;
      const by = pt.y;
      const mx = robotPose.x + bx * cosY - by * sinY;
      const my = robotPose.y + bx * sinY + by * cosY;
      const { px, py } = mapMetersToPixel(mx, my, info);
      if (!Number.isFinite(px) || !Number.isFinite(py)) {
        continue;
      }
      parts.push(`M${px.toFixed(1)},${py.toFixed(1)}l0.1,0`);
    }
    return parts.join(' ');
  }, [robotPose, info, lidar.points]);

  // Global planned path polyline string in map pixel coordinates
  const navPathPoints = useMemo(() => {
    if (!info || navPath.length < 2) {
      return '';
    }
    const coords: string[] = [];
    for (let i = 0; i < navPath.length; i += 1) {
      const p = navPath[i];
      const { px, py } = mapMetersToPixel(p.x, p.y, info);
      if (Number.isFinite(px) && Number.isFinite(py)) {
        coords.push(`${px.toFixed(1)},${py.toFixed(1)}`);
      }
    }
    return coords.length >= 2 ? coords.join(' ') : '';
  }, [info, navPath]);

  // Saved waypoints + route queue geometry in map pixel coordinates
  const { waypointPins, routePolylinePoints, routeBadges } = useMemo(() => {
    if (!info) {
      return {
        waypointPins: [] as Array<{ wp: NavWaypoint; px: number; py: number; angleDeg: number }>,
        routePolylinePoints: '',
        routeBadges: [] as Array<{ id: string; px: number; py: number; label: string }>,
      };
    }

    const byId = new Map<string, { wp: NavWaypoint; px: number; py: number; angleDeg: number }>();
    const pins: Array<{ wp: NavWaypoint; px: number; py: number; angleDeg: number }> = [];

    for (let i = 0; i < waypoints.length; i += 1) {
      const wp = waypoints[i];
      const { px, py } = mapMetersToPixel(wp.x, wp.y, info);
      if (!Number.isFinite(px) || !Number.isFinite(py)) {
        continue;
      }
      const entry = { wp, px, py, angleDeg: (-(wp.yaw - originYaw) * 180) / Math.PI };
      pins.push(entry);
      byId.set(wp.id, entry);
    }

    const routeCoords: string[] = [];
    const queueOrderByWp = new Map<string, number[]>();

    for (let i = 0; i < routeQueueIds.length; i += 1) {
      const entry = byId.get(routeQueueIds[i]);
      if (!entry) {
        continue;
      }
      routeCoords.push(`${entry.px.toFixed(1)},${entry.py.toFixed(1)}`);
      const arr = queueOrderByWp.get(entry.wp.id);
      if (arr) {
        arr.push(i + 1);
      } else {
        queueOrderByWp.set(entry.wp.id, [i + 1]);
      }
    }

    const badges: Array<{ id: string; px: number; py: number; label: string }> = [];
    queueOrderByWp.forEach((indices, id) => {
      const entry = byId.get(id);
      if (entry) {
        badges.push({
          id,
          px: entry.px,
          py: entry.py,
          label: indices.length <= 2 ? indices.join(',') : `${indices[0]}…`,
        });
      }
    });

    return {
      waypointPins: pins,
      routePolylinePoints: routeCoords.length >= 2 ? routeCoords.join(' ') : '',
      routeBadges: badges,
    };
  }, [info, waypoints, routeQueueIds, originYaw]);

  const activeGoalPixel = useMemo(() => {
    if (!info || !activeGoalPose) {
      return null;
    }
    const { px, py } = mapMetersToPixel(activeGoalPose.x, activeGoalPose.y, info);
    if (!Number.isFinite(px) || !Number.isFinite(py)) {
      return null;
    }
    return {
      px,
      py,
      angleDeg: (-(activeGoalPose.yaw - originYaw) * 180) / Math.PI,
      label: navStatus?.goal_name ?? '导航目标',
    };
  }, [info, activeGoalPose, navStatus?.goal_name, originYaw]);

  const draftPixel = useMemo(() => {
    if (!info || !draftPose) {
      return null;
    }
    const { px, py } = mapMetersToPixel(draftPose.x, draftPose.y, info);
    if (!Number.isFinite(px) || !Number.isFinite(py)) {
      return null;
    }
    return {
      px,
      py,
      angleDeg: (-(draftPose.yaw - originYaw) * 180) / Math.PI,
    };
  }, [info, draftPose, originYaw]);

  const handleRecenter = useCallback(() => {
    if (!info || !robotMapCoords) {
      applyTransform({ scale: 1, tx: 0, ty: 0 });
      return;
    }

    const withinBounds =
      robotMapCoords.px >= -info.width * 0.5 &&
      robotMapCoords.px <= info.width * 1.5 &&
      robotMapCoords.py >= -info.height * 0.5 &&
      robotMapCoords.py <= info.height * 1.5;

    if (!withinBounds) {
      applyTransform({ scale: 1, tx: 0, ty: 0 });
      return;
    }

    const targetScale = clamp(Math.max(1.2, transformRef.current.scale), MIN_SCALE, 3.0);
    const rxDisplay = (robotMapCoords.px - info.width / 2) * baseScale;
    const ryDisplay = (robotMapCoords.py - info.height / 2) * baseScale;

    applyTransform({
      scale: targetScale,
      tx: -rxDisplay * targetScale,
      ty: -ryDisplay * targetScale,
    });
  }, [info, robotMapCoords, baseScale, applyTransform]);

  const handleZoomStep = useCallback(
    (factor: number) => {
      const cur = transformRef.current;
      const nextScale = clamp(cur.scale * factor, MIN_SCALE, MAX_SCALE);
      const ratio = nextScale / cur.scale;
      applyTransform({
        scale: nextScale,
        tx: cur.tx * ratio,
        ty: cur.ty * ratio,
      });
    },
    [applyTransform],
  );

  const handleResetView = useCallback(() => {
    applyTransform({ scale: 1, tx: 0, ty: 0 });
  }, [applyTransform]);

  const isPlacing = interactionMode !== 'browse';

  const composedGesture = useMemo(() => {
    const pinch = Gesture.Pinch()
      .runOnJS(true)
      .onStart(() => {
        pinchingRef.current = true;
        placeActiveRef.current = false;
        prevPinchScaleRef.current = 1;
      })
      .onUpdate((e) => {
        if (!Number.isFinite(e.scale) || e.scale <= 0) {
          return;
        }
        const deltaScale = e.scale / prevPinchScaleRef.current;
        prevPinchScaleRef.current = e.scale;

        const cur = transformRef.current;
        const nextScale = clamp(cur.scale * deltaScale, MIN_SCALE, MAX_SCALE);
        const actualRatio = nextScale / cur.scale;

        const cx = containerRef.current.width / 2;
        const cy = containerRef.current.height / 2;
        const fx = Number.isFinite(e.focalX) ? e.focalX - cx : 0;
        const fy = Number.isFinite(e.focalY) ? e.focalY - cy : 0;

        applyTransform({
          scale: nextScale,
          tx: fx - (fx - cur.tx) * actualRatio,
          ty: fy - (fy - cur.ty) * actualRatio,
        });
      })
      .onFinalize(() => {
        if (pinchingRef.current) {
          lastPinchEndMsRef.current = Date.now();
        }
        pinchingRef.current = false;
      });

    if (!isPlacing) {
      const browsePan = Gesture.Pan()
        .minDistance(4)
        .runOnJS(true)
        .onStart(() => {
          prevPanRef.current = { x: 0, y: 0 };
        })
        .onUpdate((e) => {
          const dx = e.translationX - prevPanRef.current.x;
          const dy = e.translationY - prevPanRef.current.y;
          prevPanRef.current = { x: e.translationX, y: e.translationY };

          const cur = transformRef.current;
          applyTransform({
            scale: cur.scale,
            tx: cur.tx + dx,
            ty: cur.ty + dy,
          });
        });

      const browseTap = Gesture.Tap()
        .maxDistance(10)
        .runOnJS(true)
        .onEnd((e, success) => {
          if (!success || pinchingRef.current) {
            return;
          }
          const hit = hitTestWaypoint(e.x, e.y);
          if (hit) {
            triggerLightHaptic();
            setSelectedWaypointId(hit.id);
          } else {
            setSelectedWaypointId(null);
          }
        });

      return Gesture.Simultaneous(browsePan, pinch, browseTap);
    }

    // Placement modes: single-finger tap sets point; single-finger drag sets point + heading arrow;
    // two-finger pinch continues zooming cleanly.
    const placePan = Gesture.Pan()
      .maxPointers(1)
      .minDistance(8)
      .runOnJS(true)
      .onBegin((e) => {
        placeAnchorScreenRef.current = { x: e.x, y: e.y };
        placeActiveRef.current = false;
        const curInfo = infoRef.current;
        if (!curInfo) {
          placeAnchorMapRef.current = null;
          return;
        }
        const pt = screenToMapMeters(
          e.x,
          e.y,
          containerRef.current.width,
          containerRef.current.height,
          displaySizeRef.current.displayW,
          displaySizeRef.current.displayH,
          transformRef.current,
          curInfo,
        );
        placeAnchorMapRef.current = pt;
      })
      .onStart((e) => {
        if (
          pinchingRef.current ||
          Date.now() - lastPinchEndMsRef.current < 220 ||
          !placeAnchorMapRef.current ||
          !placeAnchorScreenRef.current
        ) {
          return;
        }
        placeActiveRef.current = true;
        setIsDraggingHeading(true);
        const dx = e.x - placeAnchorScreenRef.current.x;
        const dy = e.y - placeAnchorScreenRef.current.y;
        const yaw =
          Math.hypot(dx, dy) >= 8
            ? wrapPi(angleFromDrag(dx, dy) + originYawRef.current)
            : computeDefaultYaw(placeAnchorMapRef.current);
        setDraftPose({
          x: placeAnchorMapRef.current.x,
          y: placeAnchorMapRef.current.y,
          yaw,
        });
      })
      .onUpdate((e) => {
        if (
          !placeActiveRef.current ||
          pinchingRef.current ||
          !placeAnchorMapRef.current ||
          !placeAnchorScreenRef.current
        ) {
          return;
        }
        const dx = e.x - placeAnchorScreenRef.current.x;
        const dy = e.y - placeAnchorScreenRef.current.y;
        if (Math.hypot(dx, dy) >= 6) {
          setDraftPose({
            x: placeAnchorMapRef.current.x,
            y: placeAnchorMapRef.current.y,
            yaw: wrapPi(angleFromDrag(dx, dy) + originYawRef.current),
          });
        }
      })
      .onEnd(() => {
        if (!placeActiveRef.current) {
          return;
        }
        placeActiveRef.current = false;
        setIsDraggingHeading(false);
        triggerLightHaptic();
        if (modeRef.current === 'waypoint') {
          setWaypointNameDraft('');
          setNameModalOpen(true);
        }
      })
      .onFinalize(() => {
        placeActiveRef.current = false;
        setIsDraggingHeading(false);
      });

    const placeTap = Gesture.Tap()
      .maxDistance(10)
      .runOnJS(true)
      .onEnd((e, success) => {
        if (!success || pinchingRef.current || Date.now() - lastPinchEndMsRef.current < 220) {
          return;
        }
        const curInfo = infoRef.current;
        if (!curInfo) {
          return;
        }
        const pt = screenToMapMeters(
          e.x,
          e.y,
          containerRef.current.width,
          containerRef.current.height,
          displaySizeRef.current.displayW,
          displaySizeRef.current.displayH,
          transformRef.current,
          curInfo,
        );
        if (!pt) {
          return;
        }
        triggerLightHaptic();
        setDraftPose({
          x: pt.x,
          y: pt.y,
          yaw: computeDefaultYaw(pt),
        });
        if (modeRef.current === 'waypoint') {
          setWaypointNameDraft('');
          setNameModalOpen(true);
        }
      });

    return Gesture.Simultaneous(pinch, Gesture.Race(placePan, placeTap));
  }, [isPlacing, applyTransform, hitTestWaypoint, computeDefaultYaw]);

  // Confirm bar / modal action handlers
  const handleConfirmGoal = useCallback(() => {
    if (!draftPose) {
      return;
    }
    triggerLightHaptic();
    onSendGoal(draftPose);
    setDraftPose(null);
    setInteractionMode('browse');
  }, [draftPose, onSendGoal]);

  const handleOpenSavePrompt = useCallback(() => {
    if (!draftPose) {
      return;
    }
    triggerLightHaptic();
    setWaypointNameDraft('');
    setNameModalOpen(true);
  }, [draftPose]);

  const handleConfirmSaveWaypoint = useCallback(() => {
    if (!draftPose) {
      return;
    }
    const trimmed = waypointNameDraft.trim();
    const fallbackName = `点位 ${waypoints.length + 1}`;
    triggerLightHaptic();
    onSaveWaypoint(trimmed || fallbackName, draftPose);
    setNameModalOpen(false);
    setWaypointNameDraft('');
    setDraftPose(null);
    setInteractionMode('browse');
  }, [draftPose, waypointNameDraft, waypoints.length, onSaveWaypoint]);

  const handleConfirmInitialPose = useCallback(() => {
    if (!draftPose) {
      return;
    }
    triggerLightHaptic();
    onPublishInitialPose(draftPose);
    setDraftPose(null);
    setInteractionMode('browse');
  }, [draftPose, onPublishInitialPose]);

  const handleCancelDraft = useCallback(() => {
    setDraftPose(null);
    setNameModalOpen(false);
    setWaypointNameDraft('');
  }, []);

  const handleCloseNameModal = useCallback(() => {
    setNameModalOpen(false);
    setWaypointNameDraft('');
    if (interactionMode === 'waypoint') {
      setDraftPose(null);
    }
  }, [interactionMode]);

  const selectedWaypoint = useMemo(
    () => (selectedWaypointId ? waypoints.find((w) => w.id === selectedWaypointId) ?? null : null),
    [selectedWaypointId, waypoints],
  );

  const mapImageSource = useMemo(
    () => (map2d.imageUri ? { uri: map2d.imageUri } : null),
    [map2d.imageUri],
  );

  const topClear = Math.max(insets.top, 6) + 58;
  const leftClear = Math.max(insets.left, 12) + 4;
  const rightClear = Math.max(insets.right, 12) + 4;
  const bottomConfirmOffset = Math.max(insets.bottom, 8) + 116;

  // Keep SVG markers screen-consistent across any map resolution & zoom level
  const screenPxPerMapPx = Math.max(0.05, baseScale * transform.scale);
  const u = 1 / screenPxPerMapPx; // 1 screen pixel expressed in OccupancyGrid pixels
  const robotRadiusMapPx = info
    ? Math.max(0.13 / info.resolution, 9 * u)
    : 4;
  const lidarStrokeMapPx = 2.8 * u;
  const pathCoreWidth = 2.8 * u;
  const pathGlowWidth = 7.5 * u;
  const routeStrokeWidth = 2.0 * u;
  const pinRadius = 6.5 * u;
  const goalRadius = 8.5 * u;
  const labelFontSize = 10.5 * u;

  const draftColor =
    interactionMode === 'goal'
      ? THEME.ok
      : interactionMode === 'waypoint'
        ? THEME.warn
        : THEME.gimbal;

  const mapSourceShort = formatMapSourceShort(map2d.sourceTopic);

  if (!hasMap || !info || !mapImageSource) {
    return (
      <View style={styles.root} onLayout={handleLayout}>
        {/* Subtle tactical grid background */}
        <Svg style={StyleSheet.absoluteFill} pointerEvents="none">
          {Array.from({ length: 12 }).map((_, idx) => (
            <Line
              key={`v-${idx}`}
              x1={`${(idx + 1) * 8.33}%`}
              y1="0%"
              x2={`${(idx + 1) * 8.33}%`}
              y2="100%"
              stroke="rgba(148, 163, 184, 0.06)"
              strokeWidth={1}
            />
          ))}
          {Array.from({ length: 8 }).map((_, idx) => (
            <Line
              key={`h-${idx}`}
              x1="0%"
              y1={`${(idx + 1) * 12.5}%`}
              x2="100%"
              y2={`${(idx + 1) * 12.5}%`}
              stroke="rgba(148, 163, 184, 0.06)"
              strokeWidth={1}
            />
          ))}
        </Svg>

        <View style={[styles.topLeftStack, { top: topClear, left: leftClear }]}>
          <View style={styles.topBadge}>
            <Ionicons name="map-outline" size={14} color={THEME.accent} />
            <Text style={styles.badgeTitle}>2D 栅格地图</Text>
            <Text style={styles.badgeSub}>{modeLabel}</Text>
          </View>
        </View>

        <View style={styles.emptyCenter} pointerEvents="none">
          <View style={styles.emptyCard}>
            <Ionicons name="map-outline" size={38} color={THEME.textMuted} />
            <Text style={styles.emptyTitle}>
              暂无 2D 栅格地图 — 请切换到 2D/3D 建图或定位模式
            </Text>
            <Text style={styles.emptySubtitle}>
              2D SLAM (/map) 或 3D 建图定位 (/rtabmap/grid_map) 就绪后可直接在地图点选导航
            </Text>
          </View>
        </View>
      </View>
    );
  }

  const mapWidthM = info.width * info.resolution;
  const mapHeightM = info.height * info.resolution;

  // Pulsing ring size compensated for canvas scale so it stays ~30px on screen
  const pulseBaseSize = 26 / Math.max(0.5, transform.scale);
  const pulseScale = goalPulse.interpolate({
    inputRange: [0, 1],
    outputRange: [0.85, 2.2],
  });
  const pulseOpacity = goalPulse.interpolate({
    inputRange: [0, 0.25, 1],
    outputRange: [0.85, 0.7, 0],
  });

  return (
    <View style={styles.root} onLayout={handleLayout}>
      <GestureDetector gesture={composedGesture}>
        <View style={styles.viewport}>
          {displayW > 0 && displayH > 0 ? (
            <View
              style={[
                styles.mapCanvas,
                {
                  width: displayW,
                  height: displayH,
                  transform: [
                    { translateX: transform.tx },
                    { translateY: transform.ty },
                    { scale: transform.scale },
                  ],
                },
              ]}
            >
              <Image
                source={mapImageSource}
                style={{ width: displayW, height: displayH }}
                contentFit="fill"
                cachePolicy="none"
                transition={0}
              />

              {/* Pulsing emerald target ring for active navigation goal (UI-thread Animated) */}
              {activeGoalPixel ? (
                <Animated.View
                  pointerEvents="none"
                  style={[
                    styles.goalPulseRing,
                    {
                      width: pulseBaseSize,
                      height: pulseBaseSize,
                      borderRadius: pulseBaseSize / 2,
                      borderWidth: 2 / Math.max(0.5, transform.scale),
                      left: activeGoalPixel.px * baseScale - pulseBaseSize / 2,
                      top: activeGoalPixel.py * baseScale - pulseBaseSize / 2,
                      opacity: pulseOpacity,
                      transform: [{ scale: pulseScale }],
                    },
                  ]}
                />
              ) : null}

              <Svg
                width={displayW}
                height={displayH}
                viewBox={`0 0 ${info.width} ${info.height}`}
                style={StyleSheet.absoluteFill}
                pointerEvents="none"
              >
                {/* 1. Multi-waypoint route queue connecting dashed line */}
                {routePolylinePoints ? (
                  <Polyline
                    points={routePolylinePoints}
                    fill="none"
                    stroke={THEME.warn}
                    strokeOpacity={0.85}
                    strokeWidth={routeStrokeWidth}
                    strokeDasharray={`${(6 * u).toFixed(2)},${(4 * u).toFixed(2)}`}
                    strokeLinecap="round"
                    strokeLinejoin="round"
                  />
                ) : null}

                {/* 2. Global planned navigation path (glowing cyan) */}
                {navPathPoints ? (
                  <G>
                    <Polyline
                      points={navPathPoints}
                      fill="none"
                      stroke="rgba(56, 189, 248, 0.28)"
                      strokeWidth={pathGlowWidth}
                      strokeLinecap="round"
                      strokeLinejoin="round"
                    />
                    <Polyline
                      points={navPathPoints}
                      fill="none"
                      stroke={THEME.accent}
                      strokeWidth={pathCoreWidth}
                      strokeLinecap="round"
                      strokeLinejoin="round"
                    />
                  </G>
                ) : null}

                {/* 3. Live lidar scan points projected into map frame */}
                {lidarMapPath ? (
                  <Path
                    d={lidarMapPath}
                    stroke="rgba(56, 189, 248, 0.78)"
                    strokeWidth={lidarStrokeMapPx}
                    strokeLinecap="round"
                    fill="none"
                  />
                ) : null}

                {/* 4. Saved waypoints: pin + heading arrow tick + name label pill */}
                {waypointPins.map(({ wp, px, py, angleDeg }) => {
                  const isSelected = wp.id === selectedWaypointId;
                  const visualUnits = measureLabelUnits(wp.name);
                  const labelW = Math.max(2.6, visualUnits + 1.2) * labelFontSize;
                  const labelH = labelFontSize * 1.55;
                  const labelY = -(pinRadius + labelH + 2.5 * u);
                  return (
                    <G key={wp.id} transform={`translate(${px.toFixed(2)}, ${py.toFixed(2)})`}>
                      {/* Selection halo */}
                      {isSelected ? (
                        <Circle
                          cx={0}
                          cy={0}
                          r={pinRadius * 1.9}
                          fill="rgba(245, 158, 11, 0.22)"
                          stroke={THEME.warn}
                          strokeWidth={1.5 * u}
                        />
                      ) : null}

                      {/* Heading arrow tick */}
                      <G transform={`rotate(${angleDeg.toFixed(1)})`}>
                        <Line
                          x1={0}
                          y1={0}
                          x2={pinRadius * 2.1}
                          y2={0}
                          stroke={isSelected ? '#FFFFFF' : THEME.warn}
                          strokeWidth={1.8 * u}
                          strokeLinecap="round"
                        />
                        <Polygon
                          points={`${(pinRadius * 2.55).toFixed(2)},0 ${(pinRadius * 1.75).toFixed(2)},${(-pinRadius * 0.55).toFixed(2)} ${(pinRadius * 1.75).toFixed(2)},${(pinRadius * 0.55).toFixed(2)}`}
                          fill={isSelected ? '#FFFFFF' : THEME.warn}
                        />
                      </G>

                      {/* Pin core */}
                      <Circle
                        cx={0}
                        cy={0}
                        r={pinRadius}
                        fill={isSelected ? THEME.warn : '#D97706'}
                        stroke="#FFFFFF"
                        strokeWidth={1.4 * u}
                      />
                      <Circle cx={0} cy={0} r={pinRadius * 0.34} fill="#090D12" />

                      {/* Compact name label pill */}
                      <Rect
                        x={-labelW / 2}
                        y={labelY}
                        width={labelW}
                        height={labelH}
                        rx={labelH * 0.45}
                        fill={isSelected ? 'rgba(245, 158, 11, 0.94)' : 'rgba(9, 13, 18, 0.84)'}
                        stroke={THEME.warn}
                        strokeWidth={0.9 * u}
                      />
                      <SvgText
                        x={0}
                        y={labelY + labelH * 0.72}
                        fill={isSelected ? '#090D12' : '#F8FAFC'}
                        fontSize={labelFontSize}
                        fontWeight="700"
                        textAnchor="middle"
                      >
                        {wp.name}
                      </SvgText>
                    </G>
                  );
                })}

                {/* 5. Route queue numbered badges (1, 2, 3...) */}
                {routeBadges.map((badge) => {
                  const badgeR = 7.2 * u;
                  const bx = badge.px + pinRadius * 1.25;
                  const by = badge.py + pinRadius * 1.05;
                  return (
                    <G key={`route-${badge.id}`} transform={`translate(${bx.toFixed(2)}, ${by.toFixed(2)})`}>
                      <Circle
                        cx={0}
                        cy={0}
                        r={badgeR}
                        fill={THEME.warn}
                        stroke="#090D12"
                        strokeWidth={1.3 * u}
                      />
                      <SvgText
                        x={0}
                        y={badgeR * 0.38}
                        fill="#090D12"
                        fontSize={badgeR * 1.15}
                        fontWeight="800"
                        textAnchor="middle"
                      >
                        {badge.label}
                      </SvgText>
                    </G>
                  );
                })}

                {/* 6. Active navigation goal ring + heading arrow + label */}
                {activeGoalPixel ? (
                  <G
                    transform={`translate(${activeGoalPixel.px.toFixed(2)}, ${activeGoalPixel.py.toFixed(2)})`}
                  >
                    <Circle
                      cx={0}
                      cy={0}
                      r={goalRadius * 1.45}
                      fill="rgba(34, 197, 94, 0.18)"
                      stroke={THEME.ok}
                      strokeWidth={1.6 * u}
                    />
                    <G transform={`rotate(${activeGoalPixel.angleDeg.toFixed(1)})`}>
                      <Line
                        x1={0}
                        y1={0}
                        x2={goalRadius * 2.25}
                        y2={0}
                        stroke={THEME.ok}
                        strokeWidth={2.2 * u}
                        strokeLinecap="round"
                      />
                      <Polygon
                        points={`${(goalRadius * 2.85).toFixed(2)},0 ${(goalRadius * 1.85).toFixed(2)},${(-goalRadius * 0.65).toFixed(2)} ${(goalRadius * 1.85).toFixed(2)},${(goalRadius * 0.65).toFixed(2)}`}
                        fill={THEME.ok}
                      />
                    </G>
                    <Circle
                      cx={0}
                      cy={0}
                      r={goalRadius * 0.55}
                      fill={THEME.ok}
                      stroke="#FFFFFF"
                      strokeWidth={1.3 * u}
                    />
                    <SvgText
                      x={0}
                      y={goalRadius * 2.6}
                      fill="#86EFAC"
                      fontSize={labelFontSize}
                      fontWeight="700"
                      textAnchor="middle"
                    >
                      {activeGoalPixel.label}
                    </SvgText>
                  </G>
                ) : null}

                {/* 7. Robot position & heading marker */}
                {robotMapCoords ? (
                  <G
                    transform={`translate(${robotMapCoords.px.toFixed(2)}, ${robotMapCoords.py.toFixed(2)}) rotate(${robotMapCoords.svgAngleDeg.toFixed(2)})`}
                  >
                    <Circle
                      cx={0}
                      cy={0}
                      r={robotRadiusMapPx * 1.45}
                      fill="rgba(56, 189, 248, 0.22)"
                      stroke="rgba(56, 189, 248, 0.55)"
                      strokeWidth={robotRadiusMapPx * 0.14}
                    />
                    <Polygon
                      points={`${(robotRadiusMapPx * 1.25).toFixed(2)},0 ${(-robotRadiusMapPx * 0.78).toFixed(2)},${(-robotRadiusMapPx * 0.72).toFixed(2)} ${(-robotRadiusMapPx * 0.4).toFixed(2)},0 ${(-robotRadiusMapPx * 0.78).toFixed(2)},${(robotRadiusMapPx * 0.72).toFixed(2)}`}
                      fill={THEME.accent}
                      stroke={THEME.bg}
                      strokeWidth={robotRadiusMapPx * 0.18}
                    />
                    <Circle cx={0} cy={0} r={robotRadiusMapPx * 0.26} fill="#FFFFFF" />
                  </G>
                ) : null}

                {/* 8. Draft placement target / waypoint / initial-pose preview marker */}
                {draftPixel && draftPose ? (
                  <G transform={`translate(${draftPixel.px.toFixed(2)}, ${draftPixel.py.toFixed(2)})`}>
                    <Circle
                      cx={0}
                      cy={0}
                      r={goalRadius * 1.6}
                      fill="rgba(9, 13, 18, 0.24)"
                      stroke={draftColor}
                      strokeWidth={1.8 * u}
                      strokeDasharray={`${(4 * u).toFixed(2)},${(3 * u).toFixed(2)}`}
                    />
                    <G transform={`rotate(${draftPixel.angleDeg.toFixed(1)})`}>
                      <Line
                        x1={0}
                        y1={0}
                        x2={goalRadius * 3.1}
                        y2={0}
                        stroke={draftColor}
                        strokeWidth={2.6 * u}
                        strokeLinecap="round"
                      />
                      <Polygon
                        points={`${(goalRadius * 3.85).toFixed(2)},0 ${(goalRadius * 2.55).toFixed(2)},${(-goalRadius * 0.85).toFixed(2)} ${(goalRadius * 2.55).toFixed(2)},${(goalRadius * 0.85).toFixed(2)}`}
                        fill={draftColor}
                        stroke="#090D12"
                        strokeWidth={0.9 * u}
                      />
                    </G>
                    <Circle
                      cx={0}
                      cy={0}
                      r={goalRadius * 0.48}
                      fill="#FFFFFF"
                      stroke={draftColor}
                      strokeWidth={1.5 * u}
                    />
                    {isDraggingHeading ? (
                      <SvgText
                        x={0}
                        y={-goalRadius * 2.1}
                        fill="#FFFFFF"
                        fontSize={labelFontSize * 1.05}
                        fontWeight="700"
                        textAnchor="middle"
                      >
                        {formatYawDeg(draftPose.yaw)}
                      </SvgText>
                    ) : null}
                  </G>
                ) : null}
              </Svg>
            </View>
          ) : null}
        </View>
      </GestureDetector>

      {/* Top-left stack: telemetry pill + interactive map mode toolbar */}
      <View style={[styles.topLeftStack, { top: topClear, left: leftClear }]}>
        <View style={styles.topBadge} pointerEvents="none">
          <Ionicons name="map" size={13} color={THEME.accent} />
          <Text style={styles.badgeTitle}>{modeLabel}</Text>
          {mapSourceShort ? <Text style={styles.badgeSource}>{mapSourceShort}</Text> : null}
          {!isNavActive ? (
            <Text style={styles.badgeMono}>
              {mapWidthM.toFixed(1)}×{mapHeightM.toFixed(1)}m
            </Text>
          ) : null}
          <Text style={styles.badgeMono}>{transform.scale.toFixed(1)}×</Text>
          {robotPose && !isNavActive ? (
            <Text style={styles.badgePose}>
              X {robotPose.x.toFixed(2)} Y {robotPose.y.toFixed(2)} {formatYawDeg(robotPose.yaw)}
            </Text>
          ) : null}
        </View>

        <View style={styles.modeToolbar}>
          {MODE_OPTIONS.map((opt, idx) => {
            const active = interactionMode === opt.mode;
            return (
              <React.Fragment key={opt.mode}>
                {idx > 0 ? <View style={styles.toolbarDivider} /> : null}
                <Pressable
                  onPress={() => handleSelectMode(opt.mode)}
                  hitSlop={4}
                  style={({ pressed }) => [
                    styles.modeBtn,
                    active && { backgroundColor: opt.accentBg },
                    pressed && styles.pressed,
                  ]}
                >
                  <Text style={[styles.modeBtnText, active && { color: opt.accent }]}>
                    {opt.label}
                  </Text>
                </Pressable>
              </React.Fragment>
            );
          })}
        </View>
      </View>

      {/* Top-right floating zoom, re-center, and quick cancel controls */}
      <View style={[styles.controlsStack, { top: topClear, right: rightClear }]}>
        <View style={styles.controlsRow}>
          {isNavActive ? (
            <Pressable
              onPress={() => {
                triggerLightHaptic();
                onCancelNav();
              }}
              style={({ pressed }) => [styles.controlBtn, styles.cancelNavBtn, pressed && styles.pressed]}
            >
              <Ionicons name="close-circle-outline" size={14} color="#FCA5A5" />
              <Text style={styles.cancelNavText}>取消导航</Text>
            </Pressable>
          ) : null}

          <Pressable
            onPress={handleRecenter}
            style={({ pressed }) => [styles.controlBtn, styles.recenterBtn, pressed && styles.pressed]}
          >
            <Ionicons name="locate" size={14} color={THEME.accent} />
            <Text style={styles.recenterText}>居中</Text>
          </Pressable>
        </View>

        <View style={styles.zoomGroup}>
          <Pressable
            onPress={() => handleZoomStep(1.35)}
            style={({ pressed }) => [styles.zoomBtn, pressed && styles.pressed]}
          >
            <Ionicons name="add" size={15} color={THEME.text} />
          </Pressable>
          <View style={styles.zoomDivider} />
          <Pressable
            onPress={() => handleZoomStep(1 / 1.35)}
            style={({ pressed }) => [styles.zoomBtn, pressed && styles.pressed]}
          >
            <Ionicons name="remove" size={15} color={THEME.text} />
          </Pressable>
          <View style={styles.zoomDivider} />
          <Pressable
            onPress={handleResetView}
            style={({ pressed }) => [styles.zoomBtn, pressed && styles.pressed]}
          >
            <Text style={styles.resetText}>全图</Text>
          </Pressable>
        </View>
      </View>

      {/* Instruction hint pill when in placement mode without draft yet */}
      {interactionMode !== 'browse' && !draftPose ? (
        <View
          style={[styles.floatingCenterBarWrap, { bottom: bottomConfirmOffset }]}
          pointerEvents="none"
        >
          <View style={[styles.hintPill, { borderColor: draftColor }]}>
            <Ionicons name="hand-left-outline" size={13} color={draftColor} />
            <Text style={styles.hintText}>{MODE_HINTS[interactionMode]}</Text>
          </View>
        </View>
      ) : null}

      {/* Floating confirm bar for goal / initial_pose draft */}
      {draftPose && !nameModalOpen && (interactionMode === 'goal' || interactionMode === 'initial_pose') ? (
        <View style={[styles.floatingCenterBarWrap, { bottom: bottomConfirmOffset }]}>
          <View style={[styles.confirmCard, { borderColor: draftColor }]}>
            <Text style={styles.confirmCoords}>
              X {draftPose.x.toFixed(2)}m · Y {draftPose.y.toFixed(2)}m · {formatYawDeg(draftPose.yaw)}
            </Text>
            <View style={styles.confirmActions}>
              {interactionMode === 'goal' ? (
                <>
                  <Pressable
                    onPress={handleConfirmGoal}
                    style={({ pressed }) => [styles.actionBtnPrimaryOk, pressed && styles.pressed]}
                  >
                    <Ionicons name="navigate" size={13} color="#052E16" />
                    <Text style={styles.actionBtnPrimaryTextDark}>出发导航</Text>
                  </Pressable>
                  <Pressable
                    onPress={handleOpenSavePrompt}
                    style={({ pressed }) => [styles.actionBtnSecondary, pressed && styles.pressed]}
                  >
                    <Ionicons name="bookmark-outline" size={13} color={THEME.warn} />
                    <Text style={styles.actionBtnSecondaryText}>存为点位</Text>
                  </Pressable>
                </>
              ) : (
                <Pressable
                  onPress={handleConfirmInitialPose}
                  style={({ pressed }) => [styles.actionBtnPrimaryViolet, pressed && styles.pressed]}
                >
                  <Ionicons name="compass-outline" size={13} color="#1E1038" />
                  <Text style={styles.actionBtnPrimaryTextDark}>设为初始位姿</Text>
                </Pressable>
              )}
              <Pressable
                onPress={handleCancelDraft}
                style={({ pressed }) => [styles.actionBtnGhost, pressed && styles.pressed]}
              >
                <Text style={styles.actionBtnGhostText}>取消</Text>
              </Pressable>
            </View>
          </View>
        </View>
      ) : null}

      {/* Floating action card for tapped saved waypoint (browse mode) */}
      {selectedWaypoint && interactionMode === 'browse' ? (
        <View style={[styles.floatingCenterBarWrap, { bottom: bottomConfirmOffset }]}>
          <View style={[styles.confirmCard, styles.waypointCard]}>
            <View style={styles.waypointCardHeader}>
              <Ionicons name="location" size={14} color={THEME.warn} />
              <Text style={styles.waypointCardName}>{selectedWaypoint.name}</Text>
              <Text style={styles.confirmCoords}>
                ({selectedWaypoint.x.toFixed(2)}, {selectedWaypoint.y.toFixed(2)}, {formatYawDeg(selectedWaypoint.yaw)})
              </Text>
            </View>
            <View style={styles.confirmActions}>
              <Pressable
                onPress={() => {
                  triggerLightHaptic();
                  onSendGoal(
                    {
                      x: selectedWaypoint.x,
                      y: selectedWaypoint.y,
                      yaw: selectedWaypoint.yaw,
                    },
                    selectedWaypoint.name,
                  );
                  setSelectedWaypointId(null);
                }}
                style={({ pressed }) => [styles.actionBtnPrimaryOk, pressed && styles.pressed]}
              >
                <Ionicons name="navigate" size={13} color="#052E16" />
                <Text style={styles.actionBtnPrimaryTextDark}>导航到此点</Text>
              </Pressable>

              <Pressable
                onPress={() => {
                  triggerLightHaptic();
                  onAddToRoute(selectedWaypoint.id);
                }}
                style={({ pressed }) => [styles.actionBtnSecondary, pressed && styles.pressed]}
              >
                <Ionicons name="add-circle-outline" size={13} color={THEME.warn} />
                <Text style={styles.actionBtnSecondaryText}>+ 巡航队列</Text>
              </Pressable>

              <Pressable
                onPress={() => {
                  triggerLightHaptic();
                  onDeleteWaypoint(selectedWaypoint.id);
                  setSelectedWaypointId(null);
                }}
                style={({ pressed }) => [styles.actionBtnDanger, pressed && styles.pressed]}
              >
                <Ionicons name="trash-outline" size={13} color="#FCA5A5" />
                <Text style={styles.actionBtnDangerText}>删除</Text>
              </Pressable>

              <Pressable
                onPress={() => setSelectedWaypointId(null)}
                style={({ pressed }) => [styles.actionBtnGhost, pressed && styles.pressed]}
              >
                <Text style={styles.actionBtnGhostText}>关闭</Text>
              </Pressable>
            </View>
          </View>
        </View>
      ) : null}

      {/* Native Modal for waypoint naming so it renders above TopHudBar, joysticks, and PiP */}
      <Modal
        visible={nameModalOpen && Boolean(draftPose)}
        transparent
        animationType="fade"
        statusBarTranslucent
        supportedOrientations={['landscape', 'landscape-left', 'landscape-right']}
        onRequestClose={handleCloseNameModal}
      >
        {draftPose ? (
          <KeyboardAvoidingView
            behavior={Platform.OS === 'ios' ? 'padding' : undefined}
            style={styles.modalBackdrop}
          >
            <ScrollView
              contentContainerStyle={[
                styles.modalScrollContent,
                { paddingTop: Math.max(insets.top, 8) + 18 },
              ]}
              keyboardShouldPersistTaps="handled"
            >
              <View style={styles.modalCard}>
                <View style={styles.modalHeader}>
                  <View style={styles.modalTitleRow}>
                    <Ionicons name="bookmark" size={15} color={THEME.warn} />
                    <Text style={styles.modalTitle}>保存地图点位</Text>
                  </View>
                  <Text style={styles.confirmCoords}>
                    X {draftPose.x.toFixed(2)}m · Y {draftPose.y.toFixed(2)}m · {formatYawDeg(draftPose.yaw)}
                  </Text>
                </View>

                <TextInput
                  value={waypointNameDraft}
                  onChangeText={setWaypointNameDraft}
                  placeholder="输入名称（如 客厅 / 充电点 / 门口）"
                  placeholderTextColor={THEME.textMuted}
                  autoFocus
                  maxLength={24}
                  returnKeyType="done"
                  onSubmitEditing={handleConfirmSaveWaypoint}
                  style={styles.modalInput}
                />

                <View style={styles.presetChipsRow}>
                  {QUICK_WAYPOINT_NAMES.map((presetName) => (
                    <Pressable
                      key={presetName}
                      onPress={() => {
                        triggerLightHaptic();
                        setWaypointNameDraft(presetName);
                      }}
                      style={({ pressed }) => [
                        styles.presetChip,
                        waypointNameDraft.trim() === presetName && styles.presetChipActive,
                        pressed && styles.pressed,
                      ]}
                    >
                      <Text
                        style={[
                          styles.presetChipText,
                          waypointNameDraft.trim() === presetName && styles.presetChipTextActive,
                        ]}
                      >
                        {presetName}
                      </Text>
                    </Pressable>
                  ))}
                </View>

                <View style={styles.modalActions}>
                  <Pressable
                    onPress={handleCloseNameModal}
                    style={({ pressed }) => [styles.actionBtnGhost, pressed && styles.pressed]}
                  >
                    <Text style={styles.actionBtnGhostText}>取消</Text>
                  </Pressable>
                  <Pressable
                    onPress={handleConfirmSaveWaypoint}
                    style={({ pressed }) => [styles.actionBtnPrimaryWarn, pressed && styles.pressed]}
                  >
                    <Ionicons name="checkmark" size={14} color="#271402" />
                    <Text style={styles.actionBtnPrimaryTextDark}>保存点位</Text>
                  </Pressable>
                </View>
              </View>
            </ScrollView>
          </KeyboardAvoidingView>
        ) : null}
      </Modal>
    </View>
  );
}

const styles = StyleSheet.create({
  root: {
    flex: 1,
    backgroundColor: '#0A0F16',
    overflow: 'hidden',
  },
  viewport: {
    flex: 1,
    alignItems: 'center',
    justifyContent: 'center',
  },
  mapCanvas: {
    position: 'relative',
    borderWidth: 1,
    borderColor: 'rgba(148, 163, 184, 0.2)',
    backgroundColor: '#111822',
  },
  goalPulseRing: {
    position: 'absolute',
    borderColor: THEME.ok,
    backgroundColor: 'rgba(34, 197, 94, 0.14)',
  },
  topLeftStack: {
    position: 'absolute',
    zIndex: 10,
    alignItems: 'flex-start',
    gap: 6,
  },
  topBadge: {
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
  badgeTitle: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '600',
  },
  badgeSource: {
    color: THEME.ok,
    fontSize: 10.5,
    fontWeight: '600',
  },
  badgeSub: {
    color: THEME.textSecondary,
    fontSize: 11,
  },
  badgeMono: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  badgePose: {
    color: THEME.accent,
    fontSize: 11,
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  modeToolbar: {
    flexDirection: 'row',
    alignItems: 'center',
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.borderStrong,
    overflow: 'hidden',
  },
  modeBtn: {
    paddingHorizontal: 11,
    paddingVertical: 5,
    alignItems: 'center',
    justifyContent: 'center',
  },
  modeBtnText: {
    color: THEME.textSecondary,
    fontSize: 11.5,
    fontWeight: '700',
  },
  toolbarDivider: {
    width: 1,
    height: 14,
    backgroundColor: THEME.border,
  },
  controlsStack: {
    position: 'absolute',
    zIndex: 10,
    alignItems: 'flex-end',
    gap: 6,
  },
  controlsRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  controlBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 10,
    paddingVertical: 5,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.borderStrong,
  },
  recenterBtn: {
    borderColor: THEME.accent,
  },
  recenterText: {
    color: THEME.text,
    fontSize: 11.5,
    fontWeight: '600',
  },
  cancelNavBtn: {
    backgroundColor: THEME.dangerDim,
    borderColor: THEME.danger,
  },
  cancelNavText: {
    color: '#FCA5A5',
    fontSize: 11.5,
    fontWeight: '700',
  },
  zoomGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.border,
    overflow: 'hidden',
  },
  zoomBtn: {
    paddingHorizontal: 9,
    paddingVertical: 5,
    alignItems: 'center',
    justifyContent: 'center',
  },
  zoomDivider: {
    width: 1,
    height: 15,
    backgroundColor: THEME.border,
  },
  resetText: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '600',
  },
  floatingCenterBarWrap: {
    position: 'absolute',
    left: 0,
    right: 0,
    zIndex: 14,
    alignItems: 'center',
    paddingHorizontal: 16,
  },
  hintPill: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    paddingHorizontal: 12,
    paddingVertical: 5,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
  },
  hintText: {
    color: THEME.text,
    fontSize: 11.5,
    fontWeight: '600',
  },
  confirmCard: {
    alignItems: 'center',
    gap: 7,
    paddingHorizontal: 12,
    paddingVertical: 8,
    borderRadius: THEME.radiusMd,
    backgroundColor: THEME.bgDrawer,
    borderWidth: 1.2,
    borderColor: THEME.borderStrong,
    maxWidth: 460,
  },
  waypointCard: {
    borderColor: THEME.warn,
  },
  waypointCardHeader: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  waypointCardName: {
    color: THEME.text,
    fontSize: 13,
    fontWeight: '700',
  },
  confirmCoords: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  confirmActions: {
    flexDirection: 'row',
    alignItems: 'center',
    flexWrap: 'wrap',
    justifyContent: 'center',
    gap: 7,
  },
  actionBtnPrimaryOk: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 11,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.ok,
  },
  actionBtnPrimaryWarn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 12,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.warn,
  },
  actionBtnPrimaryViolet: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 12,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.gimbal,
  },
  actionBtnPrimaryTextDark: {
    color: '#090D12',
    fontSize: 12,
    fontWeight: '700',
  },
  actionBtnSecondary: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 10,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.warnDim,
    borderWidth: 1,
    borderColor: THEME.warn,
  },
  actionBtnSecondaryText: {
    color: '#FDE68A',
    fontSize: 11.5,
    fontWeight: '700',
  },
  actionBtnDanger: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 10,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.dangerDim,
    borderWidth: 1,
    borderColor: THEME.danger,
  },
  actionBtnDangerText: {
    color: '#FCA5A5',
    fontSize: 11.5,
    fontWeight: '700',
  },
  actionBtnGhost: {
    paddingHorizontal: 10,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    backgroundColor: 'rgba(148, 163, 184, 0.14)',
    borderWidth: 1,
    borderColor: THEME.border,
  },
  actionBtnGhostText: {
    color: THEME.textSecondary,
    fontSize: 11.5,
    fontWeight: '600',
  },
  modalBackdrop: {
    flex: 1,
    backgroundColor: 'rgba(5, 8, 14, 0.72)',
  },
  modalScrollContent: {
    flexGrow: 1,
    alignItems: 'center',
    justifyContent: 'flex-start',
    paddingHorizontal: 20,
    paddingBottom: 24,
  },
  modalCard: {
    width: '100%',
    maxWidth: 380,
    padding: 14,
    borderRadius: THEME.radiusLg,
    backgroundColor: THEME.bgDrawer,
    borderWidth: 1.2,
    borderColor: THEME.warn,
    gap: 10,
  },
  modalHeader: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    gap: 8,
  },
  modalTitleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  modalTitle: {
    color: THEME.text,
    fontSize: 14,
    fontWeight: '700',
  },
  modalInput: {
    backgroundColor: '#090D12',
    borderWidth: 1,
    borderColor: THEME.borderStrong,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 11,
    paddingVertical: 8,
    color: THEME.text,
    fontSize: 13,
  },
  presetChipsRow: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 6,
  },
  presetChip: {
    paddingHorizontal: 10,
    paddingVertical: 4,
    borderRadius: THEME.radiusPill,
    backgroundColor: 'rgba(148, 163, 184, 0.12)',
    borderWidth: 1,
    borderColor: THEME.border,
  },
  presetChipActive: {
    backgroundColor: THEME.warnDim,
    borderColor: THEME.warn,
  },
  presetChipText: {
    color: THEME.textSecondary,
    fontSize: 11.5,
    fontWeight: '600',
  },
  presetChipTextActive: {
    color: '#FDE68A',
  },
  modalActions: {
    flexDirection: 'row',
    justifyContent: 'flex-end',
    gap: 8,
    marginTop: 2,
  },
  pressed: {
    opacity: 0.72,
  },
  emptyCenter: {
    position: 'absolute',
    top: 0,
    right: 0,
    bottom: 0,
    left: 0,
    alignItems: 'center',
    justifyContent: 'center',
    padding: 20,
  },
  emptyCard: {
    alignItems: 'center',
    justifyContent: 'center',
    paddingHorizontal: 24,
    paddingVertical: 18,
    borderRadius: THEME.radiusLg,
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    gap: 8,
    maxWidth: 440,
  },
  emptyTitle: {
    color: THEME.text,
    fontSize: 14,
    fontWeight: '600',
    textAlign: 'center',
  },
  emptySubtitle: {
    color: THEME.textSecondary,
    fontSize: 12,
    textAlign: 'center',
  },
});
