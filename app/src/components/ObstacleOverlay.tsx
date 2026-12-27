import React, { useContext, useEffect, useMemo, useRef } from 'react';
import { Animated, Easing, StyleSheet, Text, View } from 'react-native';
import { SafeAreaInsetsContext } from 'react-native-safe-area-context';
import { Ionicons } from '@expo/vector-icons';
import * as Haptics from 'expo-haptics';
import { THEME } from '../theme';
import type { ObstacleOverlayProps } from '../types/components';
import type { BlockedDirection } from '../types/ros';

const SINGLE_DIRECTION_LABELS: Record<BlockedDirection, string> = {
  front_low: '前向低障拦截',
  front: '前方避障拦截',
  back: '后方避障拦截',
  left: '左侧避障拦截',
  right: '右侧避障拦截',
};

const SHORT_DIRECTION_LABELS: Record<BlockedDirection, string> = {
  front_low: '前向低障',
  front: '前方',
  back: '后方',
  left: '左侧',
  right: '右侧',
};

function buildWarningText(directions: BlockedDirection[]): string {
  const unique = Array.from(new Set(directions));
  if (unique.length === 0) {
    return '';
  }
  if (unique.length === 1) {
    return SINGLE_DIRECTION_LABELS[unique[0]];
  }
  const parts = unique.map((d) => SHORT_DIRECTION_LABELS[d]);
  return `避障拦截 · ${parts.join(' / ')}`;
}

export function ObstacleOverlay({ blockedDirections }: ObstacleOverlayProps) {
  const insets = useContext(SafeAreaInsetsContext) ?? { top: 0, bottom: 0, left: 0, right: 0 };
  const pulse = useRef(new Animated.Value(0.85)).current;
  const prevBlockedRef = useRef<Set<BlockedDirection>>(new Set());

  const active = blockedDirections.length > 0;
  const hasFront =
    blockedDirections.includes('front') || blockedDirections.includes('front_low');
  const hasFrontLowOnly =
    blockedDirections.includes('front_low') && !blockedDirections.includes('front');
  const hasBack = blockedDirections.includes('back');
  const hasLeft = blockedDirections.includes('left');
  const hasRight = blockedDirections.includes('right');

  // Trigger a warning haptic whenever a NEW blocked direction appears
  useEffect(() => {
    const prev = prevBlockedRef.current;
    let hasNewDirection = false;
    for (let i = 0; i < blockedDirections.length; i += 1) {
      if (!prev.has(blockedDirections[i])) {
        hasNewDirection = true;
        break;
      }
    }
    prevBlockedRef.current = new Set(blockedDirections);

    if (hasNewDirection) {
      try {
        void Haptics.notificationAsync(Haptics.NotificationFeedbackType.Warning).catch(() => {
          // Ignore unsupported platform/web rejection
        });
      } catch {
        // Ignore synchronous error on unsupported platforms
      }
    }
  }, [blockedDirections]);

  // Smooth pulsing edge warning animation while blocked
  useEffect(() => {
    if (!active) {
      pulse.stopAnimation();
      pulse.setValue(0);
      return;
    }

    pulse.setValue(0.45);
    const loop = Animated.loop(
      Animated.sequence([
        Animated.timing(pulse, {
          toValue: 1,
          duration: 420,
          easing: Easing.inOut(Easing.ease),
          useNativeDriver: true,
        }),
        Animated.timing(pulse, {
          toValue: 0.42,
          duration: 420,
          easing: Easing.inOut(Easing.ease),
          useNativeDriver: true,
        }),
      ]),
    );
    loop.start();
    return () => {
      loop.stop();
    };
  }, [active, pulse]);

  const warningText = useMemo(
    () => buildWarningText(blockedDirections),
    [blockedDirections],
  );

  if (!active) {
    return null;
  }

  const frontAccentColor = hasFrontLowOnly ? THEME.warn : THEME.danger;
  const frontGlowColor = hasFrontLowOnly
    ? 'rgba(245, 158, 11, 0.34)'
    : 'rgba(239, 68, 68, 0.34)';

  return (
    <View style={styles.root} pointerEvents="none">
      {/* Top edge bar (front / front_low) */}
      {hasFront ? (
        <Animated.View style={[styles.edgeTop, { opacity: pulse }]}>
          <View style={[styles.edgeBarHorizontal, { backgroundColor: frontAccentColor }]} />
          <View style={[styles.edgeGlowHorizontal, { backgroundColor: frontGlowColor }]} />
        </Animated.View>
      ) : null}

      {/* Bottom edge bar (back) */}
      {hasBack ? (
        <Animated.View style={[styles.edgeBottom, { opacity: pulse }]}>
          <View style={[styles.edgeGlowHorizontal, styles.dangerGlow]} />
          <View style={[styles.edgeBarHorizontal, styles.dangerBar]} />
        </Animated.View>
      ) : null}

      {/* Left edge bar (left) */}
      {hasLeft ? (
        <Animated.View style={[styles.edgeLeft, { opacity: pulse }]}>
          <View style={[styles.edgeBarVertical, styles.dangerBar]} />
          <View style={[styles.edgeGlowVertical, styles.dangerGlow]} />
        </Animated.View>
      ) : null}

      {/* Right edge bar (right) */}
      {hasRight ? (
        <Animated.View style={[styles.edgeRight, { opacity: pulse }]}>
          <View style={[styles.edgeGlowVertical, styles.dangerGlow]} />
          <View style={[styles.edgeBarVertical, styles.dangerBar]} />
        </Animated.View>
      ) : null}

      {/* Crisp centered warning pill */}
      <Animated.View
        style={[
          styles.warningPillWrap,
          { top: Math.max(insets.top, 6) + 58, opacity: pulse },
        ]}
      >
        <View
          style={[
            styles.warningPill,
            hasFrontLowOnly && blockedDirections.length === 1
              ? styles.warningPillAmber
              : styles.warningPillDanger,
          ]}
        >
          <Ionicons
            name="warning"
            size={15}
            color={hasFrontLowOnly && blockedDirections.length === 1 ? THEME.warn : '#FCA5A5'}
          />
          <Text style={styles.warningText}>{warningText}</Text>
        </View>
      </Animated.View>
    </View>
  );
}

const styles = StyleSheet.create({
  root: {
    position: 'absolute',
    top: 0,
    right: 0,
    bottom: 0,
    left: 0,
    zIndex: 25,
  },
  edgeTop: {
    position: 'absolute',
    top: 0,
    left: 0,
    right: 0,
  },
  edgeBottom: {
    position: 'absolute',
    bottom: 0,
    left: 0,
    right: 0,
  },
  edgeLeft: {
    position: 'absolute',
    top: 0,
    bottom: 0,
    left: 0,
    flexDirection: 'row',
  },
  edgeRight: {
    position: 'absolute',
    top: 0,
    bottom: 0,
    right: 0,
    flexDirection: 'row',
  },
  edgeBarHorizontal: {
    height: 5,
    width: '100%',
  },
  edgeGlowHorizontal: {
    height: 16,
    width: '100%',
  },
  edgeBarVertical: {
    width: 5,
    height: '100%',
  },
  edgeGlowVertical: {
    width: 16,
    height: '100%',
  },
  dangerBar: {
    backgroundColor: THEME.danger,
  },
  dangerGlow: {
    backgroundColor: 'rgba(239, 68, 68, 0.34)',
  },
  warningPillWrap: {
    position: 'absolute',
    left: 0,
    right: 0,
    alignItems: 'center',
  },
  warningPill: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    paddingHorizontal: 14,
    paddingVertical: 6,
    borderRadius: THEME.radiusPill,
    borderWidth: 1.5,
  },
  warningPillDanger: {
    backgroundColor: 'rgba(127, 29, 29, 0.9)',
    borderColor: THEME.danger,
  },
  warningPillAmber: {
    backgroundColor: 'rgba(120, 53, 15, 0.9)',
    borderColor: THEME.warn,
  },
  warningText: {
    color: '#FFFFFF',
    fontSize: 12,
    fontWeight: '700',
    letterSpacing: 0.4,
  },
});
