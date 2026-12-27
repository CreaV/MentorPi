import React, { useCallback } from 'react';
import { Pressable, StyleSheet, Text, View } from 'react-native';
import { Ionicons } from '@expo/vector-icons';
import * as Haptics from 'expo-haptics';
import { THEME } from '../theme';
import type { PipWindowProps } from '../types/components';
import { AttitudeHorizon } from './AttitudeHorizon';
import { CameraViewport } from './CameraViewport';
import { LidarView } from './LidarView';

const NOOP = () => {};

function triggerLightHaptic() {
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light).catch(() => {});
  } catch {
    // Ignore unsupported platform/web
  }
}

export function PipWindow({
  mainViewport,
  pipMode,
  geminiFrame,
  monoFrame,
  lidar,
  blockedDirections,
  attitude,
  onSwapWithMain,
  onCycleMode,
}: PipWindowProps) {
  const handleBodyPress = useCallback(() => {
    triggerLightHaptic();
    if (pipMode === 'attitude') {
      onCycleMode();
    } else {
      onSwapWithMain();
    }
  }, [pipMode, onCycleMode, onSwapWithMain]);

  const handleCyclePress = useCallback(() => {
    triggerLightHaptic();
    onCycleMode();
  }, [onCycleMode]);

  if (pipMode === 'hidden') {
    return (
      <Pressable
        onPress={handleCyclePress}
        hitSlop={8}
        accessibilityRole="button"
        accessibilityLabel="显示画中画"
        style={({ pressed }) => [styles.restorePill, pressed && styles.pressed]}
      >
        <Ionicons name="browsers-outline" size={13} color={THEME.accent} />
        <Text style={styles.restoreText}>画中画</Text>
      </Pressable>
    );
  }

  const secondaryCamSource: 'gemini' | 'mono' = mainViewport !== 'mono' ? 'mono' : 'gemini';
  const secondaryCamFrame = secondaryCamSource === 'mono' ? monoFrame : geminiFrame;

  const badgeLabel =
    pipMode === 'secondary_cam'
      ? secondaryCamSource === 'mono'
        ? '单目'
        : '主摄'
      : pipMode === 'lidar'
        ? '雷达'
        : '姿态';

  const canSwap = pipMode === 'secondary_cam' || pipMode === 'lidar';
  const lidarDangerBorder = pipMode === 'lidar' && blockedDirections.length > 0;

  return (
    <View
      style={[
        styles.card,
        lidarDangerBorder && styles.cardDangerBorder,
      ]}
    >
      {/* Tappable body area -> swap with main (or cycle for attitude) */}
      <Pressable
        onPress={handleBodyPress}
        accessibilityRole="button"
        accessibilityLabel={canSwap ? `将${badgeLabel}切换为主视图` : '切换画中画模式'}
        style={({ pressed }) => [styles.bodyPressable, pressed && styles.bodyPressed]}
      >
        <View style={styles.contentLayer} pointerEvents="none">
          {pipMode === 'secondary_cam' ? (
            <CameraViewport
              source={secondaryCamSource}
              frame={secondaryCamFrame}
              quality="eco"
              onToggleQuality={NOOP}
              dragEnabled={false}
              compact
            />
          ) : pipMode === 'lidar' ? (
            <LidarView
              lidar={lidar}
              blockedDirections={blockedDirections}
              compact
            />
          ) : (
            <AttitudeHorizon attitude={attitude} compact />
          )}
        </View>
      </Pressable>

      {/* Top-left compact title & swap indicator */}
      <View style={styles.labelBadge} pointerEvents="none">
        <Text style={styles.labelText}>{badgeLabel}</Text>
        {canSwap ? (
          <Ionicons name="expand-outline" size={10} color={THEME.textSecondary} />
        ) : null}
      </View>

      {/* Top-right corner cycle button: 副摄 -> 雷达 -> 姿态 -> 隐藏 */}
      <Pressable
        onPress={handleCyclePress}
        hitSlop={6}
        accessibilityRole="button"
        accessibilityLabel="切换画中画内容"
        style={({ pressed }) => [styles.cycleBtn, pressed && styles.pressed]}
      >
        <Ionicons name="swap-horizontal" size={12} color={THEME.text} />
      </Pressable>
    </View>
  );
}

const styles = StyleSheet.create({
  restorePill: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    paddingHorizontal: 11,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.borderStrong,
  },
  restoreText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '600',
  },
  card: {
    width: 160,
    height: 104,
    borderRadius: THEME.radiusMd,
    backgroundColor: THEME.bgElevated,
    borderWidth: 1.2,
    borderColor: THEME.borderStrong,
    overflow: 'hidden',
    shadowColor: '#000000',
    shadowOffset: { width: 0, height: 4 },
    shadowOpacity: 0.45,
    shadowRadius: 8,
    elevation: 6,
  },
  cardDangerBorder: {
    borderColor: THEME.danger,
  },
  bodyPressable: {
    flex: 1,
  },
  bodyPressed: {
    opacity: 0.85,
  },
  contentLayer: {
    flex: 1,
  },
  labelBadge: {
    position: 'absolute',
    top: 5,
    left: 5,
    zIndex: 5,
    flexDirection: 'row',
    alignItems: 'center',
    gap: 3,
    paddingHorizontal: 6,
    paddingVertical: 2,
    borderRadius: THEME.radiusPill,
    backgroundColor: 'rgba(9, 13, 18, 0.76)',
    borderWidth: 1,
    borderColor: 'rgba(148, 163, 184, 0.25)',
  },
  labelText: {
    color: THEME.text,
    fontSize: 10,
    fontWeight: '600',
  },
  cycleBtn: {
    position: 'absolute',
    top: 4,
    right: 4,
    zIndex: 6,
    width: 22,
    height: 22,
    borderRadius: 11,
    backgroundColor: 'rgba(9, 13, 18, 0.8)',
    borderWidth: 1,
    borderColor: THEME.borderStrong,
    alignItems: 'center',
    justifyContent: 'center',
  },
  pressed: {
    opacity: 0.72,
  },
});
