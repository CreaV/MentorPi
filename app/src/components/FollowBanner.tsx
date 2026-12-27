import React, { useState } from 'react';
import { ActivityIndicator, Platform, Pressable, StyleSheet, Text, View } from 'react-native';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../store/useRobotStore';
import { THEME } from '../theme';

interface StateMeta {
  label: string;
  color: string;
  bg: string;
}

function getFollowStateMeta(rawState: string | undefined, paused: boolean): StateMeta {
  if (paused) {
    return { label: '已暂停', color: THEME.warn, bg: THEME.warnDim };
  }
  const normalized = (rawState ?? '').toLowerCase();
  switch (normalized) {
    case 'tracking':
      return { label: '锁定追踪', color: THEME.ok, bg: THEME.okDim };
    case 'acquiring':
      return { label: '捕获目标', color: THEME.accent, bg: THEME.accentDim };
    case 'searching':
      return { label: '搜寻中', color: THEME.accent, bg: THEME.accentDim };
    case 'coasting':
      return { label: '惯性保持', color: THEME.warn, bg: THEME.warnDim };
    case 'manual_override':
      return { label: '人工接管', color: THEME.gimbal, bg: THEME.gimbalDim };
    case 'paused':
      return { label: '已暂停', color: THEME.warn, bg: THEME.warnDim };
    case 'lost':
    case 'idle':
      return { label: '搜寻中', color: THEME.textSecondary, bg: 'rgba(100, 116, 139, 0.22)' };
    default:
      return {
        label: rawState ? rawState : '等待状态',
        color: THEME.textSecondary,
        bg: 'rgba(100, 116, 139, 0.22)',
      };
  }
}

function triggerLightHaptic(): void {
  if (Platform.OS === 'web') return;
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
  } catch {
    // Ignore unsupported devices
  }
}

export const FollowBanner: React.FC = () => {
  const currentMode = useRobotStore((s) => s.currentMode);
  const followStatus = useRobotStore((s) => s.followStatus);
  const followPaused = useRobotStore((s) => s.followPaused);
  const setFollowEnabled = useRobotStore((s) => s.setFollowEnabled);
  const resetFollowTarget = useRobotStore((s) => s.resetFollowTarget);

  const [busyAction, setBusyAction] = useState<'toggle' | 'reset' | null>(null);

  if (currentMode !== 'follow') {
    return null;
  }

  const stateMeta = getFollowStateMeta(followStatus?.state, followPaused);
  const distText =
    typeof followStatus?.distance_m === 'number' && Number.isFinite(followStatus.distance_m)
      ? `${followStatus.distance_m.toFixed(2)}m`
      : '--';
  const bearingText =
    typeof followStatus?.bearing_deg === 'number' && Number.isFinite(followStatus.bearing_deg)
      ? `${followStatus.bearing_deg >= 0 ? '+' : ''}${followStatus.bearing_deg.toFixed(1)}°`
      : '--';
  const rangeSource = followStatus?.range_source ?? '--';

  const handleTogglePause = async () => {
    if (busyAction !== null) return;
    triggerLightHaptic();
    setBusyAction('toggle');
    try {
      await setFollowEnabled(followPaused);
    } finally {
      setBusyAction(null);
    }
  };

  const handleReset = async () => {
    if (busyAction !== null) return;
    triggerLightHaptic();
    setBusyAction('reset');
    try {
      await resetFollowTarget();
    } finally {
      setBusyAction(null);
    }
  };

  return (
    <View style={styles.wrapper} pointerEvents="box-none">
      <View style={styles.card}>
        {/* State badge */}
        <View style={[styles.stateBadge, { backgroundColor: stateMeta.bg, borderColor: `${stateMeta.color}66` }]}>
          <View style={[styles.stateDot, { backgroundColor: stateMeta.color }]} />
          <Text style={[styles.stateText, { color: stateMeta.color }]}>{stateMeta.label}</Text>
        </View>

        {/* Telemetry chips */}
        <View style={styles.telemetryGroup}>
          <View style={styles.metricItem}>
            <Text style={styles.metricLabel}>距离</Text>
            <Text style={styles.metricValue}>{distText}</Text>
          </View>
          <View style={styles.divider} />
          <View style={styles.metricItem}>
            <Text style={styles.metricLabel}>方位</Text>
            <Text style={styles.metricValue}>{bearingText}</Text>
          </View>
          <View style={styles.divider} />
          <View style={styles.metricItem}>
            <Text style={styles.metricLabel}>测距源</Text>
            <Text style={[styles.metricValue, styles.sourceBadge]}>{rangeSource}</Text>
          </View>
        </View>

        {/* Actions */}
        <View style={styles.actions}>
          <Pressable
            onPress={() => void handleTogglePause()}
            disabled={busyAction !== null}
            style={({ pressed }) => [
              styles.actionBtn,
              followPaused ? styles.resumeBtn : styles.pauseBtn,
              pressed && styles.pressed,
            ]}
          >
            {busyAction === 'toggle' ? (
              <ActivityIndicator size="small" color={THEME.text} />
            ) : (
              <>
                <Ionicons
                  name={followPaused ? 'play' : 'pause'}
                  size={12}
                  color={followPaused ? THEME.ok : THEME.warn}
                />
                <Text style={[styles.actionText, { color: followPaused ? THEME.ok : THEME.warn }]}>
                  {followPaused ? '恢复跟随' : '暂停跟随'}
                </Text>
              </>
            )}
          </Pressable>

          <Pressable
            onPress={() => void handleReset()}
            disabled={busyAction !== null}
            style={({ pressed }) => [styles.actionBtn, styles.resetBtn, pressed && styles.pressed]}
          >
            {busyAction === 'reset' ? (
              <ActivityIndicator size="small" color={THEME.text} />
            ) : (
              <>
                <Ionicons name="refresh" size={12} color={THEME.accent} />
                <Text style={[styles.actionText, { color: THEME.accent }]}>重置目标</Text>
              </>
            )}
          </Pressable>
        </View>
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  wrapper: {
    alignItems: 'center',
    marginTop: 6,
  },
  card: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 10,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.borderStrong,
    borderRadius: THEME.radiusPill,
    paddingHorizontal: 10,
    paddingVertical: 5,
  },
  stateBadge: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    paddingHorizontal: 8,
    paddingVertical: 3,
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
  },
  stateDot: {
    width: 6,
    height: 6,
    borderRadius: 3,
  },
  stateText: {
    fontSize: 11,
    fontWeight: '700',
  },
  telemetryGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  metricItem: {
    flexDirection: 'row',
    alignItems: 'baseline',
    gap: 4,
  },
  metricLabel: {
    color: THEME.textMuted,
    fontSize: 10,
    fontWeight: '600',
  },
  metricValue: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  sourceBadge: {
    color: THEME.accent,
    textTransform: 'lowercase',
  },
  divider: {
    width: 1,
    height: 12,
    backgroundColor: THEME.border,
  },
  actions: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  actionBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 9,
    paddingVertical: 4,
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
    minHeight: 24,
  },
  pauseBtn: {
    backgroundColor: THEME.warnDim,
    borderColor: `${THEME.warn}66`,
  },
  resumeBtn: {
    backgroundColor: THEME.okDim,
    borderColor: `${THEME.ok}66`,
  },
  resetBtn: {
    backgroundColor: THEME.accentDim,
    borderColor: `${THEME.accent}66`,
  },
  pressed: {
    opacity: 0.72,
  },
  actionText: {
    fontSize: 11,
    fontWeight: '700',
  },
});
