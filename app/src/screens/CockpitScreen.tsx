import React, { useCallback, useEffect, useMemo, useRef } from 'react';
import {
  AppState,
  Platform,
  Pressable,
  StyleSheet,
  Text,
  useWindowDimensions,
  View,
} from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import * as ScreenOrientation from 'expo-screen-orientation';
import { useKeepAwake } from 'expo-keep-awake';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';

import { useRobotStore } from '../store/useRobotStore';
import { composePose2D } from '../utils/attitude';
import type { RobotMode } from '../types/ros';
import type { ToastMessage } from '../types/app';
import { THEME } from '../theme';

import { CameraViewport } from '../components/CameraViewport';
import { LidarView } from '../components/LidarView';
import { Map2DView } from '../components/Map2DView';
import { PointCloud3DView } from '../components/PointCloud3DView';
import { PipWindow } from '../components/PipWindow';
import { ObstacleOverlay } from '../components/ObstacleOverlay';
import { TopHudBar } from '../components/TopHudBar';
import { FollowBanner } from '../components/FollowBanner';
import { NavStatusBanner } from '../components/NavStatusBanner';
import { VirtualJoystick } from '../components/VirtualJoystick';
import { GimbalControls } from '../components/GimbalControls';
import { SideDrawer } from '../components/SideDrawer';

const MODE_LABELS: Record<RobotMode, string> = {
  idle: '待机 IDLE',
  slam_2d: '2D 建图',
  slam_3d: '3D 建图',
  loc_2d: '2D 定位',
  loc_3d: '3D 定位',
  follow: '人体跟随',
  unknown: '未知模式',
};

const GIMBAL_STICK_RATE_DEG_PER_SEC = 62;

function getToastStyle(level: ToastMessage['level']): {
  bg: string;
  border: string;
  text: string;
  icon: keyof typeof Ionicons.glyphMap;
} {
  switch (level) {
    case 'success':
      return { bg: 'rgba(20, 83, 45, 0.92)', border: THEME.ok, text: '#DCFCE7', icon: 'checkmark-circle' };
    case 'warn':
      return { bg: 'rgba(120, 53, 15, 0.92)', border: THEME.warn, text: '#FEF3C7', icon: 'warning' };
    case 'error':
      return { bg: 'rgba(127, 29, 29, 0.94)', border: THEME.danger, text: '#FEE2E2', icon: 'alert-circle' };
    default:
      return { bg: 'rgba(15, 23, 42, 0.92)', border: THEME.accent, text: THEME.text, icon: 'information-circle' };
  }
}

function triggerMediumHaptic(): void {
  if (Platform.OS === 'web') return;
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Medium);
  } catch {
    // Ignore unsupported devices
  }
}

export const CockpitScreen: React.FC = () => {
  useKeepAwake();

  const insets = useSafeAreaInsets();
  const { height: screenHeight } = useWindowDimensions();
  const joystickSize = screenHeight < 375 ? 122 : 136;

  // Store selectors
  const mainViewport = useRobotStore((s) => s.mainViewport);
  const pipMode = useRobotStore((s) => s.pipMode);
  const videoQuality = useRobotStore((s) => s.videoQuality);
  const rightStickGimbal = useRobotStore((s) => s.rightStickGimbal);
  const eStopLocked = useRobotStore((s) => s.eStopLocked);
  const currentMode = useRobotStore((s) => s.currentMode);
  const blockedDirections = useRobotStore((s) => s.blockedDirections);
  const geminiFrame = useRobotStore((s) => s.geminiFrame);
  const monoFrame = useRobotStore((s) => s.monoFrame);
  const lidar = useRobotStore((s) => s.lidar);
  const map2d = useRobotStore((s) => s.map2d);
  const pointCloud3d = useRobotStore((s) => s.pointCloud3d);
  const pointCloudSource = useRobotStore((s) => s.pointCloudSource);
  const attitude = useRobotStore((s) => s.attitude);
  const velocityPose = useRobotStore((s) => s.velocity.pose);
  const velocityUpdatedAt = useRobotStore((s) => s.velocity.updatedAt);
  const mapToOdom = useRobotStore((s) => s.mapToOdom);
  const navStatus = useRobotStore((s) => s.navStatus);
  const navPath = useRobotStore((s) => s.navPath);
  const waypoints = useRobotStore((s) => s.waypoints);
  const routeQueueIds = useRobotStore((s) => s.routeQueueIds);
  const toast = useRobotStore((s) => s.toast);

  const setVideoQuality = useRobotStore((s) => s.setVideoQuality);
  const setPointCloudSource = useRobotStore((s) => s.setPointCloudSource);
  const swapPipWithMain = useRobotStore((s) => s.swapPipWithMain);
  const cyclePipMode = useRobotStore((s) => s.cyclePipMode);
  const setChassisInput = useRobotStore((s) => s.setChassisInput);
  const releaseChassisLeft = useRobotStore((s) => s.releaseChassisLeft);
  const releaseChassisRight = useRobotStore((s) => s.releaseChassisRight);
  const nudgeGimbal = useRobotStore((s) => s.nudgeGimbal);
  const unlockEStop = useRobotStore((s) => s.unlockEStop);
  const clearToast = useRobotStore((s) => s.clearToast);
  const sendNavGoal = useRobotStore((s) => s.sendNavGoal);
  const saveWaypoint = useRobotStore((s) => s.saveWaypoint);
  const deleteWaypoint = useRobotStore((s) => s.deleteWaypoint);
  const addToRouteQueue = useRobotStore((s) => s.addToRouteQueue);
  const publishInitialPose = useRobotStore((s) => s.publishInitialPose);
  const cancelNav = useRobotStore((s) => s.cancelNav);

  // Dual-stick independent normalized axis state so simultaneous multi-touch never clobbers the other stick
  const leftInputRef = useRef<{ vx: number; vy: number }>({ vx: 0, vy: 0 });
  const rightInputRef = useRef<{ wz: number }>({ wz: 0 });
  const lastGimbalTickMsRef = useRef<number | null>(null);

  // Lock landscape orientation on mount (safe no-op on web)
  useEffect(() => {
    const lockLandscape = async () => {
      if (Platform.OS === 'web') return;
      try {
        await ScreenOrientation.lockAsync(ScreenOrientation.OrientationLock.LANDSCAPE);
      } catch {
        // Ignore on unsupported environments
      }
    };
    void lockLandscape();
  }, []);

  // Hydrate presets & auto-connect to last active preset on mount
  useEffect(() => {
    let cancelled = false;
    const init = async () => {
      await useRobotStore.getState().hydratePresets();
      if (!cancelled) {
        useRobotStore.getState().connectToPreset();
      }
    };
    void init();
    return () => {
      cancelled = true;
    };
  }, []);

  // Immediately fire stop-burst when app backgrounds or becomes inactive
  useEffect(() => {
    const sub = AppState.addEventListener('change', (nextState) => {
      if (nextState === 'background' || nextState === 'inactive') {
        leftInputRef.current = { vx: 0, vy: 0 };
        rightInputRef.current = { wz: 0 };
        lastGimbalTickMsRef.current = null;
        useRobotStore.getState().handleAppBackground();
      }
    });
    return () => sub.remove();
  }, []);

  // Reset cached stick refs on E-Stop lock
  useEffect(() => {
    if (eStopLocked) {
      leftInputRef.current = { vx: 0, vy: 0 };
      rightInputRef.current = { wz: 0 };
      lastGimbalTickMsRef.current = null;
    }
  }, [eStopLocked]);

  // Reset right chassis axis when switching right stick into Gimbal mode
  useEffect(() => {
    if (rightStickGimbal) {
      rightInputRef.current = { wz: 0 };
      lastGimbalTickMsRef.current = null;
    }
  }, [rightStickGimbal]);

  // Safety fallback auto-dismiss for floating toast
  useEffect(() => {
    if (!toast) return undefined;
    const currentId = toast.id;
    const timer = setTimeout(() => {
      if (useRobotStore.getState().toast?.id === currentId) {
        useRobotStore.getState().clearToast();
      }
    }, 3500);
    return () => clearTimeout(timer);
  }, [toast]);

  const effectiveRobotPose = useMemo(() => {
    if (velocityUpdatedAt === null && mapToOdom === null) {
      return null;
    }
    return composePose2D(mapToOdom, velocityPose);
  }, [mapToOdom, velocityPose, velocityUpdatedAt]);

  const handleToggleVideoQuality = useCallback(() => {
    setVideoQuality(videoQuality === 'eco' ? 'smooth' : 'eco');
  }, [videoQuality, setVideoQuality]);

  const handleCameraGimbalDrag = useCallback(
    (deltaPitchDeg: number, deltaYawDeg: number) => {
      if (eStopLocked) return;
      nudgeGimbal(deltaPitchDeg, deltaYawDeg);
    },
    [eStopLocked, nudgeGimbal],
  );

  // Left stick: push up (+ny) -> +vx (forward), push left (-nx) -> +vy (strafe left, REP-103)
  const handleLeftStickChange = useCallback(
    (nx: number, ny: number) => {
      leftInputRef.current = { vx: ny, vy: -nx };
      setChassisInput(ny, -nx, rightInputRef.current.wz);
    },
    [setChassisInput],
  );

  const handleLeftStickRelease = useCallback(() => {
    leftInputRef.current = { vx: 0, vy: 0 };
    releaseChassisLeft();
  }, [releaseChassisLeft]);

  // Right stick: chassis yaw (push left -> +wz) OR gimbal pitch/yaw when rightStickGimbal=true
  const handleRightStickChange = useCallback(
    (nx: number, ny: number) => {
      if (rightStickGimbal) {
        const now = Date.now();
        const prev = lastGimbalTickMsRef.current;
        lastGimbalTickMsRef.current = now;
        if (Math.abs(nx) < 1e-4 && Math.abs(ny) < 1e-4) {
          return;
        }
        const dtSec = prev === null ? 0.05 : Math.max(0.012, Math.min(0.08, (now - prev) / 1000));
        const step = dtSec * GIMBAL_STICK_RATE_DEG_PER_SEC;
        // +pitch tilts down -> push up (+ny) gives negative deltaPitch
        // +yaw turns left -> push left (-nx) gives positive deltaYaw
        nudgeGimbal(-ny * step, -nx * step);
        return;
      }

      const wz = -nx;
      rightInputRef.current = { wz };
      setChassisInput(leftInputRef.current.vx, leftInputRef.current.vy, wz);
    },
    [rightStickGimbal, nudgeGimbal, setChassisInput],
  );

  const handleRightStickRelease = useCallback(() => {
    lastGimbalTickMsRef.current = null;
    if (rightStickGimbal) {
      return;
    }
    rightInputRef.current = { wz: 0 };
    releaseChassisRight();
  }, [rightStickGimbal, releaseChassisRight]);

  const handleUnlockEStop = useCallback(() => {
    triggerMediumHaptic();
    unlockEStop();
  }, [unlockEStop]);

  const handleCancelNav = useCallback(() => {
    void cancelNav();
  }, [cancelNav]);

  const isNavBannerVisible =
    navStatus !== null &&
    (navStatus.state === 'planning' ||
      navStatus.state === 'navigating' ||
      navStatus.state === 'replanning' ||
      navStatus.state === 'paused');

  const topBannerOffset =
    56 + (currentMode === 'follow' ? 38 : 0) + (isNavBannerVisible ? 38 : 0);

  const toastStyle = toast ? getToastStyle(toast.level) : null;

  return (
    <View style={styles.root}>
      {/* Layer 1: Full-bleed Main Viewport */}
      <View style={StyleSheet.absoluteFill}>
        {mainViewport === 'gemini' ? (
          <CameraViewport
            source="gemini"
            frame={geminiFrame}
            quality={videoQuality}
            onToggleQuality={handleToggleVideoQuality}
            onGimbalDrag={handleCameraGimbalDrag}
            dragEnabled={!eStopLocked}
          />
        ) : mainViewport === 'mono' ? (
          <CameraViewport
            source="mono"
            frame={monoFrame}
            quality={videoQuality}
            onToggleQuality={handleToggleVideoQuality}
            onGimbalDrag={handleCameraGimbalDrag}
            dragEnabled={!eStopLocked}
          />
        ) : mainViewport === 'lidar' ? (
          <LidarView lidar={lidar} blockedDirections={blockedDirections} />
        ) : mainViewport === 'pointcloud3d' ? (
          <PointCloud3DView
            pointCloud={pointCloud3d}
            lidar={lidar}
            sourceMode={pointCloudSource}
            onChangeSourceMode={setPointCloudSource}
            is3dSlamMode={currentMode === 'slam_3d' || currentMode === 'loc_3d'}
          />
        ) : (
          <Map2DView
            map2d={map2d}
            robotPose={effectiveRobotPose}
            lidar={lidar}
            modeLabel={MODE_LABELS[currentMode] ?? currentMode}
            navStatus={navStatus}
            navPath={navPath}
            waypoints={waypoints}
            routeQueueIds={routeQueueIds}
            onSendGoal={sendNavGoal}
            onSaveWaypoint={saveWaypoint}
            onDeleteWaypoint={deleteWaypoint}
            onAddToRoute={addToRouteQueue}
            onPublishInitialPose={publishInitialPose}
            onCancelNav={handleCancelNav}
          />
        )}
      </View>

      {/* Layer 2: Obstacle Warning Edge Overlay (pointerEvents="none" inside) */}
      <ObstacleOverlay blockedDirections={blockedDirections} />

      {/* Layer 3: Top HUD Bar + Floating Follow / Navigation Banners */}
      <View style={styles.topStack} pointerEvents="box-none">
        <TopHudBar />
        <FollowBanner />
        <NavStatusBanner />
      </View>

      {/* Layer 4: Bottom Dual-Stick Controls + Center PiP + Right Gimbal Controls */}
      <View
        pointerEvents="box-none"
        style={[
          styles.bottomDeck,
          {
            paddingLeft: Math.max(insets.left, 14),
            paddingRight: Math.max(insets.right, 14),
            paddingBottom: Math.max(insets.bottom, 10),
          },
        ]}
      >
        {/* Bottom-left: Linear X/Y Translation Joystick */}
        <View style={styles.leftZone} pointerEvents="box-none">
          <VirtualJoystick
            size={joystickSize}
            accentColor={THEME.accent}
            disabled={eStopLocked}
            labels={{ top: '前', bottom: '后', left: '左移', right: '右移', center: '平移' }}
            onChange={handleLeftStickChange}
            onRelease={handleLeftStickRelease}
          />
        </View>

        {/* Bottom-center: Tactical PiP Window */}
        <View style={styles.centerPipZone} pointerEvents="box-none">
          <PipWindow
            mainViewport={mainViewport}
            pipMode={pipMode}
            geminiFrame={geminiFrame}
            monoFrame={monoFrame}
            lidar={lidar}
            blockedDirections={blockedDirections}
            attitude={attitude}
            onSwapWithMain={swapPipWithMain}
            onCycleMode={cyclePipMode}
          />
        </View>

        {/* Bottom-right: Gimbal Controls + Yaw / Gimbal Joystick */}
        <View style={styles.rightZone} pointerEvents="box-none">
          <GimbalControls />
          <VirtualJoystick
            size={joystickSize}
            accentColor={rightStickGimbal ? THEME.gimbal : THEME.accent}
            disabled={eStopLocked}
            labels={
              rightStickGimbal
                ? { top: '抬头', bottom: '低头', left: '左偏', right: '右偏', center: '云台' }
                : { left: '左转', right: '右转', center: '航向' }
            }
            onChange={handleRightStickChange}
            onRelease={handleRightStickRelease}
          />
        </View>
      </View>

      {/* Layer 5: Centered E-Stop Lock Banner */}
      {eStopLocked ? (
        <View style={styles.estopOverlay} pointerEvents="box-none">
          <View style={styles.estopBanner}>
            <View style={styles.estopHeader}>
              <Ionicons name="warning" size={20} color="#FCA5A5" />
              <Text style={styles.estopTitle}>急停已锁定 (E-STOP)</Text>
            </View>
            <Text style={styles.estopSubtitle}>
              底盘速度指令已切断，定距动作与跟随控制已暂停
            </Text>
            <Pressable
              onPress={handleUnlockEStop}
              style={({ pressed }) => [styles.unlockBtn, pressed && styles.pressed]}
            >
              <Ionicons name="lock-open" size={16} color="#FFFFFF" />
              <Text style={styles.unlockBtnText}>解除急停锁定</Text>
            </Pressable>
          </View>
        </View>
      ) : null}

      {/* Layer 6: Slide-out Right Control Drawer */}
      <SideDrawer />

      {/* Layer 7: Floating Toast Banner (above drawer so drawer actions show feedback) */}
      {toast && toastStyle ? (
        <View
          pointerEvents="box-none"
          style={[
            styles.toastWrap,
            { top: Math.max(insets.top, 6) + topBannerOffset },
          ]}
        >
          <Pressable
            onPress={clearToast}
            style={[
              styles.toastPill,
              { backgroundColor: toastStyle.bg, borderColor: toastStyle.border },
            ]}
          >
            <Ionicons name={toastStyle.icon} size={15} color={toastStyle.text} />
            <Text style={[styles.toastText, { color: toastStyle.text }]} numberOfLines={2}>
              {toast.text}
            </Text>
          </Pressable>
        </View>
      ) : null}
    </View>
  );
};

const styles = StyleSheet.create({
  root: {
    flex: 1,
    backgroundColor: THEME.bg,
  },
  topStack: {
    position: 'absolute',
    top: 0,
    left: 0,
    right: 0,
    zIndex: 20,
  },
  bottomDeck: {
    position: 'absolute',
    left: 0,
    right: 0,
    bottom: 0,
    zIndex: 18,
    flexDirection: 'row',
    alignItems: 'flex-end',
    justifyContent: 'space-between',
  },
  leftZone: {
    alignItems: 'flex-start',
    justifyContent: 'flex-end',
  },
  centerPipZone: {
    flex: 1,
    alignItems: 'center',
    justifyContent: 'flex-end',
    paddingHorizontal: 8,
  },
  rightZone: {
    flexDirection: 'row',
    alignItems: 'flex-end',
    gap: 10,
  },
  estopOverlay: {
    ...StyleSheet.absoluteFill,
    zIndex: 28,
    alignItems: 'center',
    justifyContent: 'center',
    paddingHorizontal: 20,
  },
  estopBanner: {
    maxWidth: 360,
    width: '100%',
    backgroundColor: 'rgba(69, 10, 10, 0.94)',
    borderWidth: 2,
    borderColor: THEME.danger,
    borderRadius: THEME.radiusLg,
    paddingVertical: 16,
    paddingHorizontal: 18,
    alignItems: 'center',
    gap: 8,
    shadowColor: THEME.danger,
    shadowOffset: { width: 0, height: 4 },
    shadowOpacity: 0.45,
    shadowRadius: 16,
    elevation: 14,
  },
  estopHeader: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  estopTitle: {
    color: '#FFFFFF',
    fontSize: 16,
    fontWeight: '900',
    letterSpacing: 0.6,
  },
  estopSubtitle: {
    color: '#FECACA',
    fontSize: 12,
    textAlign: 'center',
    lineHeight: 17,
  },
  unlockBtn: {
    marginTop: 4,
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 7,
    backgroundColor: THEME.danger,
    borderWidth: 1,
    borderColor: '#FCA5A5',
    borderRadius: THEME.radiusMd,
    paddingVertical: 11,
    paddingHorizontal: 22,
    width: '100%',
  },
  unlockBtnText: {
    color: '#FFFFFF',
    fontSize: 14,
    fontWeight: '800',
    letterSpacing: 0.5,
  },
  toastWrap: {
    position: 'absolute',
    left: 24,
    right: 24,
    zIndex: 50,
    alignItems: 'center',
  },
  toastPill: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 7,
    borderWidth: 1,
    borderRadius: THEME.radiusPill,
    paddingHorizontal: 14,
    paddingVertical: 7,
    maxWidth: 460,
  },
  toastText: {
    fontSize: 12,
    fontWeight: '700',
    flexShrink: 1,
  },
  pressed: {
    opacity: 0.78,
  },
});
