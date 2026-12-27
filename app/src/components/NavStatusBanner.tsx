import React, { useState } from 'react';
import { ActivityIndicator, Platform, Pressable, StyleSheet, Text, View } from 'react-native';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../store/useRobotStore';
import type { NavState } from '../types/ros';
import { THEME } from '../theme';

const ACTIVE_NAV_STATES = new Set<NavState>(['planning', 'navigating', 'replanning', 'paused']);

interface NavStateMeta {
  label: string;
  color: string;
  bg: string;
}

function getNavStateMeta(state: NavState, replanCount: number): NavStateMeta {
  switch (state) {
    case 'planning':
      return { label: '规划路径', color: THEME.accent, bg: THEME.accentDim };
    case 'navigating':
      return { label: '导航中', color: THEME.ok, bg: THEME.okDim };
    case 'replanning':
      return {
        label: replanCount > 0 ? `绕障重规划 #${replanCount}` : '绕障重规划',
        color: THEME.warn,
        bg: THEME.warnDim,
      };
    case 'paused':
      return { label: '已暂停', color: THEME.warn, bg: THEME.warnDim };
    default:
      return { label: state, color: THEME.textSecondary, bg: 'rgba(100, 116, 139, 0.22)' };
  }
}

function formatEta(etaSec: number | null): string {
  if (etaSec === null || !Number.isFinite(etaSec) || etaSec < 0) return '--';
  const rounded = Math.ceil(etaSec);
  if (rounded < 60) return `${rounded}s`;
  const mins = Math.floor(rounded / 60);
  const secs = rounded % 60;
  return `${mins}m${secs}s`;
}

function triggerHaptic(kind: 'light' | 'medium'): void {
  if (Platform.OS === 'web') return;
  try {
    void Haptics.impactAsync(
      kind === 'medium' ? Haptics.ImpactFeedbackStyle.Medium : Haptics.ImpactFeedbackStyle.Light,
    );
  } catch {
    // Ignore unsupported devices
  }
}

export const NavStatusBanner: React.FC = () => {
  const navStatus = useRobotStore((s) => s.navStatus);
  const setNavPaused = useRobotStore((s) => s.setNavPaused);
  const skipNavWaypoint = useRobotStore((s) => s.skipNavWaypoint);
  const cancelNav = useRobotStore((s) => s.cancelNav);

  const [busyAction, setBusyAction] = useState<'pause' | 'cancel' | null>(null);

  if (!navStatus || !ACTIVE_NAV_STATES.has(navStatus.state)) {
    return null;
  }

  const isPaused = navStatus.state === 'paused';
  const stateMeta = getNavStateMeta(navStatus.state, navStatus.replan_count);
  const hasMultiWaypoints = navStatus.total_waypoints > 1;
  const currentWpNum = Math.min(
    Math.max(1, navStatus.current_waypoint_index + 1),
    Math.max(1, navStatus.total_waypoints),
  );

  const goalLabel = navStatus.goal_name?.trim()
    ? `前往 ${navStatus.goal_name.trim()}`
    : navStatus.goal_pose
      ? `前往 (${navStatus.goal_pose.x.toFixed(1)}, ${navStatus.goal_pose.y.toFixed(1)})`
      : '自主导航';

  const distText =
    navStatus.distance_remaining_m !== null && Number.isFinite(navStatus.distance_remaining_m)
      ? `${navStatus.distance_remaining_m.toFixed(2)}m`
      : '--';
  const etaText = formatEta(navStatus.eta_s);

  const handleTogglePause = async () => {
    if (busyAction !== null) return;
    triggerHaptic('light');
    setBusyAction('pause');
    try {
      await setNavPaused(!isPaused);
    } finally {
      setBusyAction(null);
    }
  };

  const handleSkip = () => {
    triggerHaptic('light');
    skipNavWaypoint();
  };

  const handleCancel = async () => {
    if (busyAction !== null) return;
    triggerHaptic('medium');
    setBusyAction('cancel');
    try {
      await cancelNav();
    } finally {
      setBusyAction(null);
    }
  };

  return (
    <View style={styles.wrapper} pointerEvents="box-none">
      <View style={styles.card}>
        {/* State badge */}
        <View
          style={[
            styles.stateBadge,
            { backgroundColor: stateMeta.bg, borderColor: `${stateMeta.color}66` },
          ]}
        >
          <View style={[styles.stateDot, { backgroundColor: stateMeta.color }]} />
          <Text style={[styles.stateText, { color: stateMeta.color }]}>{stateMeta.label}</Text>
        </View>

        {/* Goal name + multi-waypoint progress */}
        <View style={styles.goalGroup}>
          <Text numberOfLines={1} style={styles.goalText}>
            {goalLabel}
          </Text>
          {hasMultiWaypoints ? (
            <View style={styles.progressPill}>
              <Text style={styles.progressText}>
                {currentWpNum}/{navStatus.total_waypoints}
              </Text>
              {navStatus.loop ? (
                <Ionicons name="repeat" size={11} color={THEME.accent} />
              ) : null}
            </View>
          ) : null}
        </View>

        {/* Remaining distance + ETA */}
        <View style={styles.telemetryGroup}>
          <View style={styles.divider} />
          <Text style={styles.metricValue}>{distText}</Text>
          <View style={styles.divider} />
          <Text style={styles.metricValue}>ETA {etaText}</Text>
        </View>

        {/* Actions */}
        <View style={styles.actions}>
          <Pressable
            onPress={() => void handleTogglePause()}
            disabled={busyAction !== null}
            style={({ pressed }) => [
              styles.actionBtn,
              isPaused ? styles.resumeBtn : styles.pauseBtn,
              pressed && styles.pressed,
            ]}
          >
            {busyAction === 'pause' ? (
              <ActivityIndicator size="small" color={THEME.text} />
            ) : (
              <>
                <Ionicons
                  name={isPaused ? 'play' : 'pause'}
                  size={12}
                  color={isPaused ? THEME.ok : THEME.warn}
                />
                <Text style={[styles.actionText, { color: isPaused ? THEME.ok : THEME.warn }]}>
                  {isPaused ? '继续' : '暂停'}
                </Text>
              </>
            )}
          </Pressable>

          {hasMultiWaypoints ? (
            <Pressable
              onPress={handleSkip}
              disabled={busyAction !== null}
              style={({ pressed }) => [styles.actionBtn, styles.skipBtn, pressed && styles.pressed]}
            >
              <Ionicons name="play-skip-forward" size={11} color={THEME.accent} />
              <Text style={[styles.actionText, { color: THEME.accent }]}>跳过</Text>
            </Pressable>
          ) : null}

          <Pressable
            onPress={() => void handleCancel()}
            disabled={busyAction !== null}
            style={({ pressed }) => [styles.actionBtn, styles.cancelBtn, pressed && styles.pressed]}
          >
            {busyAction === 'cancel' ? (
              <ActivityIndicator size="small" color="#FFFFFF" />
            ) : (
              <>
                <Ionicons name="close" size={12} color="#FCA5A5" />
                <Text style={[styles.actionText, { color: '#FCA5A5' }]}>取消</Text>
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
    paddingHorizontal: 12,
  },
  card: {
    flexDirection: 'row',
    alignItems: 'center',
    flexWrap: 'wrap',
    justifyContent: 'center',
    gap: 8,
    maxWidth: '100%',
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
  goalGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    maxWidth: 180,
  },
  goalText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
    flexShrink: 1,
  },
  progressPill: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 3,
    backgroundColor: THEME.accentDim,
    borderRadius: THEME.radiusPill,
    paddingHorizontal: 6,
    paddingVertical: 2,
  },
  progressText: {
    color: THEME.accent,
    fontSize: 10,
    fontWeight: '800',
    fontVariant: ['tabular-nums'],
  },
  telemetryGroup: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 7,
  },
  divider: {
    width: 1,
    height: 12,
    backgroundColor: THEME.border,
  },
  metricValue: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  actions: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
  },
  actionBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 3,
    paddingHorizontal: 8,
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
  skipBtn: {
    backgroundColor: THEME.accentDim,
    borderColor: `${THEME.accent}66`,
  },
  cancelBtn: {
    backgroundColor: THEME.dangerDim,
    borderColor: `${THEME.danger}88`,
  },
  pressed: {
    opacity: 0.72,
  },
  actionText: {
    fontSize: 11,
    fontWeight: '700',
  },
});
