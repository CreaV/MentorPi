import React, { useEffect, useRef } from 'react';
import {
  ActivityIndicator,
  Animated,
  Platform,
  Pressable,
  ScrollView,
  StyleSheet,
  Text,
  useWindowDimensions,
  View,
} from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../store/useRobotStore';
import type { MainViewportMode, SpeedGear } from '../types/app';
import type { RobotMode } from '../types/ros';
import { THEME } from '../theme';

const VIEWPORT_ITEMS: Array<{ key: MainViewportMode; label: string }> = [
  { key: 'gemini', label: '主摄' },
  { key: 'mono', label: '单目' },
  { key: 'lidar', label: '雷达' },
  { key: 'map2d', label: '地图' },
  { key: 'pointcloud3d', label: '3D' },
];

const MODE_LABELS: Record<RobotMode, string> = {
  idle: '待机 IDLE',
  slam_2d: '2D 建图',
  slam_3d: '3D 建图',
  loc_2d: '2D 定位',
  loc_3d: '3D 定位',
  follow: '人体跟随',
  unknown: '未知模式',
};

const GEAR_SHORT: Record<SpeedGear, { label: string; color: string; bg: string }> = {
  low: { label: '低', color: THEME.ok, bg: THEME.okDim },
  mid: { label: '中', color: THEME.accent, bg: THEME.accentDim },
  high: { label: '高', color: THEME.warn, bg: THEME.warnDim },
};

const NEXT_GEAR: Record<SpeedGear, SpeedGear> = {
  low: 'mid',
  mid: 'high',
  high: 'low',
};

function triggerHaptic(kind: 'light' | 'medium' | 'heavy' | 'selection'): void {
  if (Platform.OS === 'web') return;
  try {
    if (kind === 'selection') {
      void Haptics.selectionAsync();
    } else if (kind === 'light') {
      void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
    } else if (kind === 'medium') {
      void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Medium);
    } else {
      void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Heavy);
    }
  } catch {
    // Ignore unsupported devices
  }
}

export const TopHudBar: React.FC = () => {
  const insets = useSafeAreaInsets();
  const { width } = useWindowDimensions();
  const isCompactWidth = width < 760;

  const connectionState = useRobotStore((s) => s.connectionState);
  const rttMs = useRobotStore((s) => s.rttMs);
  const presets = useRobotStore((s) => s.presets);
  const activePresetId = useRobotStore((s) => s.activePresetId);
  const currentMode = useRobotStore((s) => s.currentMode);
  const modeSwitching = useRobotStore((s) => s.modeSwitching);
  const vx = useRobotStore((s) => s.velocity.vx);
  const wz = useRobotStore((s) => s.velocity.wz);
  const mainViewport = useRobotStore((s) => s.mainViewport);
  const battery = useRobotStore((s) => s.battery);
  const systemHealth = useRobotStore((s) => s.systemHealth);
  const speedGear = useRobotStore((s) => s.speedGear);
  const eStopLocked = useRobotStore((s) => s.eStopLocked);

  const openDrawer = useRobotStore((s) => s.openDrawer);
  const setMainViewport = useRobotStore((s) => s.setMainViewport);
  const setSpeedGear = useRobotStore((s) => s.setSpeedGear);
  const ringBuzzer = useRobotStore((s) => s.ringBuzzer);
  const triggerEStop = useRobotStore((s) => s.triggerEStop);
  const unlockEStop = useRobotStore((s) => s.unlockEStop);

  // Flashing animation for critical battery (<= 6.6V)
  const criticalFlash = useRef(new Animated.Value(1)).current;
  useEffect(() => {
    if (battery.state === 'critical') {
      const anim = Animated.loop(
        Animated.sequence([
          Animated.timing(criticalFlash, { toValue: 0.35, duration: 380, useNativeDriver: true }),
          Animated.timing(criticalFlash, { toValue: 1, duration: 380, useNativeDriver: true }),
        ]),
      );
      anim.start();
      return () => anim.stop();
    }
    criticalFlash.setValue(1);
    return undefined;
  }, [battery.state, criticalFlash]);

  const activePreset = presets.find((p) => p.id === activePresetId);
  const presetName = activePreset?.name ?? '未选节点';

  const connDotColor =
    connectionState === 'connected'
      ? THEME.ok
      : connectionState === 'connecting' || connectionState === 'reconnecting'
        ? THEME.warn
        : connectionState === 'error'
          ? THEME.danger
          : THEME.textMuted;

  const connSubLabel =
    connectionState === 'connected'
      ? rttMs !== null
        ? `${Math.round(rttMs)}ms`
        : '在线'
      : connectionState === 'connecting'
        ? '连接中'
        : connectionState === 'reconnecting'
          ? '重连中'
          : connectionState === 'error'
            ? '异常'
            : '离线';

  const isModeActive = currentMode !== 'idle' && currentMode !== 'unknown';
  const gearMeta = GEAR_SHORT[speedGear];

  const throttledFlags = systemHealth?.throttled_flags ?? [];
  const hasThrottled = throttledFlags.length > 0;
  const hasActiveThrottle = throttledFlags.some((f) => !f.endsWith('_occurred'));

  const handleCycleGear = () => {
    setSpeedGear(NEXT_GEAR[speedGear]);
    triggerHaptic('selection');
  };

  const handleBuzzer = () => {
    ringBuzzer();
    triggerHaptic('light');
  };

  const handleEStopPress = () => {
    if (eStopLocked) {
      unlockEStop();
      triggerHaptic('medium');
    } else {
      void triggerEStop();
      triggerHaptic('heavy');
    }
  };

  const renderBatteryPill = () => {
    if (battery.state === 'switch_off') {
      return (
        <Pressable
          onPress={() => openDrawer('health')}
          style={[styles.chip, styles.batterySwitchOff]}
        >
          <Ionicons name="power-outline" size={12} color={THEME.warn} />
          <Text style={[styles.chipText, { color: THEME.warn }]}>开关未开</Text>
        </Pressable>
      );
    }

    const voltageText =
      battery.voltage !== null && Number.isFinite(battery.voltage)
        ? `${battery.voltage.toFixed(2)}V`
        : '--V';
    const pct = Math.max(0, Math.min(100, battery.percentage ?? 0));
    const batColor =
      battery.state === 'critical'
        ? THEME.danger
        : battery.state === 'low'
          ? THEME.warn
          : battery.state === 'ok'
            ? THEME.ok
            : THEME.textMuted;

    const pillContent = (
      <Pressable
        onPress={() => openDrawer('health')}
        style={[
          styles.chip,
          battery.state === 'critical' && { backgroundColor: THEME.dangerDim, borderColor: THEME.danger },
          battery.state === 'low' && { backgroundColor: THEME.warnDim, borderColor: `${THEME.warn}88` },
        ]}
      >
        <View style={[styles.batBarOuter, { borderColor: batColor }]}>
          <View style={[styles.batBarFill, { width: `${pct}%`, backgroundColor: batColor }]} />
        </View>
        <Text
          style={[
            styles.chipMonoText,
            { color: battery.state === 'critical' ? '#FCA5A5' : battery.state === 'low' ? THEME.warn : THEME.text },
          ]}
        >
          {voltageText}
        </Text>
      </Pressable>
    );

    if (battery.state === 'critical') {
      return <Animated.View style={{ opacity: criticalFlash }}>{pillContent}</Animated.View>;
    }
    return pillContent;
  };

  return (
    <View
      pointerEvents="box-none"
      style={[
        styles.outer,
        {
          paddingTop: Math.max(insets.top, 6),
          paddingLeft: Math.max(insets.left, 10),
          paddingRight: Math.max(insets.right, 10),
        },
      ]}
    >
      <View style={styles.bar}>
        {/* Left + Center scrollable strip so E-Stop & Menu are always pinned on right */}
        <ScrollView
          horizontal
          showsHorizontalScrollIndicator={false}
          contentContainerStyle={styles.scrollContent}
          style={styles.scrollArea}
        >
          {/* Left cluster: Connection + Mode + Speed */}
          <View style={styles.cluster}>
            <Pressable
              onPress={() => openDrawer('connection')}
              style={({ pressed }) => [styles.chip, pressed && styles.pressed]}
            >
              <View style={[styles.connDot, { backgroundColor: connDotColor }]} />
              <Text numberOfLines={1} style={styles.presetText}>
                {presetName}
              </Text>
              <Text style={[styles.rttText, { color: connectionState === 'connected' ? THEME.ok : THEME.textSecondary }]}>
                {connSubLabel}
              </Text>
            </Pressable>

            <Pressable
              onPress={() => openDrawer('modes')}
              style={({ pressed }) => [
                styles.chip,
                isModeActive && styles.modeChipActive,
                pressed && styles.pressed,
              ]}
            >
              {modeSwitching ? (
                <ActivityIndicator size="small" color={THEME.accent} style={styles.miniSpinner} />
              ) : null}
              <Text style={[styles.chipText, isModeActive && { color: THEME.accent }]}>
                {MODE_LABELS[currentMode] ?? currentMode}
              </Text>
            </Pressable>

            <View style={styles.speedPill}>
              <Text style={styles.speedText}>
                {vx.toFixed(2)}m/s · {wz.toFixed(2)}r/s
              </Text>
            </View>
          </View>

          {/* Center cluster: Main viewport switcher */}
          <View style={styles.segmentGroup}>
            {VIEWPORT_ITEMS.map((item) => {
              const selected = mainViewport === item.key;
              return (
                <Pressable
                  key={item.key}
                  onPress={() => {
                    if (!selected) {
                      setMainViewport(item.key);
                      triggerHaptic('selection');
                    }
                  }}
                  style={[styles.segmentPill, selected && styles.segmentPillActive]}
                >
                  <Text style={[styles.segmentText, selected && styles.segmentTextActive]}>
                    {item.label}
                  </Text>
                </Pressable>
              );
            })}
          </View>

          {/* Telemetry chips inside scrollable region: Battery + Pi Health + Gear + Buzzer */}
          <View style={styles.cluster}>
            {renderBatteryPill()}

            {systemHealth !== null ? (
              <Pressable
                onPress={() => openDrawer('health')}
                style={({ pressed }) => [
                  styles.chip,
                  hasThrottled &&
                    (hasActiveThrottle
                      ? { backgroundColor: THEME.dangerDim, borderColor: THEME.danger }
                      : { backgroundColor: THEME.warnDim, borderColor: THEME.warn }),
                  pressed && styles.pressed,
                ]}
              >
                {hasThrottled ? (
                  <Ionicons
                    name="warning"
                    size={12}
                    color={hasActiveThrottle ? THEME.danger : THEME.warn}
                  />
                ) : (
                  <Ionicons name="hardware-chip-outline" size={12} color={THEME.textSecondary} />
                )}
                <Text
                  style={[
                    styles.chipMonoText,
                    hasThrottled && { color: hasActiveThrottle ? '#FCA5A5' : THEME.warn },
                  ]}
                >
                  {systemHealth.ext5v_v !== null ? `${systemHealth.ext5v_v.toFixed(2)}V` : '--V'} ·{' '}
                  {systemHealth.soc_temp_c !== null ? `${Math.round(systemHealth.soc_temp_c)}°C` : '--°C'}
                </Text>
              </Pressable>
            ) : null}

            <Pressable
              onPress={handleCycleGear}
              style={({ pressed }) => [
                styles.gearPill,
                { backgroundColor: gearMeta.bg, borderColor: `${gearMeta.color}88` },
                pressed && styles.pressed,
              ]}
            >
              <Text style={[styles.gearText, { color: gearMeta.color }]}>{gearMeta.label}</Text>
            </Pressable>

            <Pressable
              onPress={handleBuzzer}
              accessibilityLabel="蜂鸣器提示音"
              style={({ pressed }) => [styles.iconBtn, pressed && styles.pressed]}
            >
              <Ionicons name="volume-high-outline" size={15} color={THEME.text} />
            </Pressable>
          </View>
        </ScrollView>

        {/* Pinned Right Safety & Drawer Actions (never clipped) */}
        <View style={styles.pinnedRight}>
          <Pressable
            onPress={handleEStopPress}
            style={({ pressed }) => [
              styles.estopBtn,
              eStopLocked ? styles.estopBtnLocked : styles.estopBtnArmed,
              pressed && styles.pressed,
            ]}
          >
            <Ionicons
              name={eStopLocked ? 'lock-open-outline' : 'hand-left'}
              size={13}
              color="#FFFFFF"
            />
            <Text style={styles.estopText}>
              {eStopLocked ? '已锁定 · 解锁' : '急停'}
            </Text>
          </Pressable>

          <Pressable
            onPress={() => openDrawer()}
            style={({ pressed }) => [styles.menuBtn, pressed && styles.pressed]}
          >
            <Ionicons name="menu" size={16} color={THEME.text} />
            <Text style={styles.menuText}>{isCompactWidth ? '面板' : '控制面板'}</Text>
          </Pressable>
        </View>
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  outer: {
    width: '100%',
  },
  bar: {
    flexDirection: 'row',
    alignItems: 'center',
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    paddingHorizontal: 7,
    paddingVertical: 5,
    gap: 6,
    minHeight: 44,
  },
  scrollArea: {
    flex: 1,
  },
  scrollContent: {
    flexGrow: 1,
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    gap: 6,
    paddingRight: 4,
  },
  cluster: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
  },
  chip: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    backgroundColor: 'rgba(15, 23, 42, 0.72)',
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 7,
    paddingVertical: 5,
  },
  modeChipActive: {
    backgroundColor: THEME.accentDim,
    borderColor: `${THEME.accent}88`,
  },
  batterySwitchOff: {
    backgroundColor: THEME.warnDim,
    borderColor: THEME.warn,
  },
  connDot: {
    width: 7,
    height: 7,
    borderRadius: 4,
  },
  presetText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '600',
    maxWidth: 88,
  },
  rttText: {
    fontSize: 10,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  miniSpinner: {
    transform: [{ scale: 0.7 }],
  },
  chipText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
  },
  chipMonoText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  speedPill: {
    backgroundColor: 'rgba(9, 13, 18, 0.5)',
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 7,
    paddingVertical: 5,
  },
  speedText: {
    color: THEME.textSecondary,
    fontSize: 10,
    fontWeight: '600',
    fontVariant: ['tabular-nums'],
  },
  segmentGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    backgroundColor: 'rgba(9, 13, 18, 0.72)',
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    padding: 2,
    gap: 2,
  },
  segmentPill: {
    paddingHorizontal: 8,
    paddingVertical: 4,
    borderRadius: 6,
  },
  segmentPillActive: {
    backgroundColor: THEME.accentDim,
    borderWidth: 1,
    borderColor: `${THEME.accent}99`,
  },
  segmentText: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '600',
  },
  segmentTextActive: {
    color: THEME.accent,
    fontWeight: '700',
  },
  batBarOuter: {
    width: 20,
    height: 9,
    borderRadius: 2,
    borderWidth: 1,
    padding: 1,
    justifyContent: 'center',
  },
  batBarFill: {
    height: '100%',
    borderRadius: 1,
  },
  gearPill: {
    borderWidth: 1,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 8,
    paddingVertical: 5,
    minWidth: 28,
    alignItems: 'center',
  },
  gearText: {
    fontSize: 11,
    fontWeight: '800',
  },
  iconBtn: {
    backgroundColor: 'rgba(15, 23, 42, 0.72)',
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 7,
    paddingVertical: 5,
    alignItems: 'center',
    justifyContent: 'center',
  },
  pinnedRight: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    paddingLeft: 4,
    borderLeftWidth: 1,
    borderLeftColor: THEME.border,
  },
  estopBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 6,
    borderWidth: 1,
  },
  estopBtnArmed: {
    backgroundColor: THEME.danger,
    borderColor: '#FCA5A5',
  },
  estopBtnLocked: {
    backgroundColor: '#B91C1C',
    borderColor: THEME.warn,
  },
  estopText: {
    color: '#FFFFFF',
    fontSize: 11,
    fontWeight: '800',
    letterSpacing: 0.3,
  },
  menuBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    backgroundColor: 'rgba(30, 41, 59, 0.85)',
    borderWidth: 1,
    borderColor: THEME.borderStrong,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 9,
    paddingVertical: 5,
  },
  menuText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
  },
  pressed: {
    opacity: 0.72,
  },
});
