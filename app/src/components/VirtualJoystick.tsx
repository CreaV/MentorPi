import React, { useEffect, useMemo, useRef, useState } from 'react';
import { Platform, StyleSheet, Text, View } from 'react-native';
import { Gesture, GestureDetector } from 'react-native-gesture-handler';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { THEME } from '../theme';

export interface VirtualJoystickLabels {
  top?: string;
  bottom?: string;
  left?: string;
  right?: string;
  center?: string;
}

export interface VirtualJoystickProps {
  size?: number;
  accentColor?: string;
  disabled?: boolean;
  deadzone?: number;
  labels?: VirtualJoystickLabels;
  onChange: (nx: number, ny: number) => void;
  onRelease: () => void;
}

const KEEP_ALIVE_MS = 50; // 20Hz keep-alive tick while thumb is held stationary

function triggerLightHaptic(): void {
  if (Platform.OS === 'web') return;
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
  } catch {
    // Ignore unsupported devices
  }
}

export const VirtualJoystick: React.FC<VirtualJoystickProps> = ({
  size = 136,
  accentColor = THEME.accent,
  disabled = false,
  deadzone = 0.08,
  labels,
  onChange,
  onRelease,
}) => {
  const puckSize = Math.round(size * 0.4);
  const center = size / 2;
  const maxRadius = Math.max(12, center - puckSize / 2 - 4);
  const innerRingSize = Math.round(size * 0.56);

  const [puckPos, setPuckPos] = useState<{ x: number; y: number }>({ x: 0, y: 0 });
  const [active, setActive] = useState(false);

  const isActiveRef = useRef(false);
  const latestNormRef = useRef<{ x: number; y: number }>({ x: 0, y: 0 });
  const keepAliveTimerRef = useRef<ReturnType<typeof setInterval> | null>(null);
  const onChangeRef = useRef(onChange);
  const onReleaseRef = useRef(onRelease);

  onChangeRef.current = onChange;
  onReleaseRef.current = onRelease;

  const clearKeepAlive = () => {
    if (keepAliveTimerRef.current !== null) {
      clearInterval(keepAliveTimerRef.current);
      keepAliveTimerRef.current = null;
    }
  };

  const finishInteraction = (withHaptic: boolean) => {
    clearKeepAlive();
    const wasActive = isActiveRef.current;
    isActiveRef.current = false;
    latestNormRef.current = { x: 0, y: 0 };
    setActive(false);
    setPuckPos({ x: 0, y: 0 });

    if (wasActive) {
      onReleaseRef.current();
      if (withHaptic) {
        triggerLightHaptic();
      }
    }
  };

  const startOrUpdate = (localX: number, localY: number) => {
    if (disabled) return;

    const dx = localX - center;
    const dy = localY - center;
    const dist = Math.hypot(dx, dy);
    const clampedDist = Math.min(dist, maxRadius);

    const puckX = dist > 0.0001 ? (dx / dist) * clampedDist : 0;
    const puckY = dist > 0.0001 ? (dy / dist) * clampedDist : 0;
    const mag = maxRadius > 0 ? clampedDist / maxRadius : 0;

    let nx = 0;
    let ny = 0;
    if (mag > deadzone && dist > 0.0001) {
      const scaled = Math.min(1, (mag - deadzone) / (1 - deadzone));
      nx = Math.max(-1, Math.min(1, (dx / dist) * scaled));
      ny = Math.max(-1, Math.min(1, -(dy / dist) * scaled)); // Screen up (-dy) -> +1
    }

    setPuckPos({ x: puckX, y: puckY });
    latestNormRef.current = { x: nx, y: ny };

    if (!isActiveRef.current) {
      isActiveRef.current = true;
      setActive(true);
      clearKeepAlive();
      keepAliveTimerRef.current = setInterval(() => {
        if (!isActiveRef.current) return;
        const { x, y } = latestNormRef.current;
        onChangeRef.current(x, y);
      }, KEEP_ALIVE_MS);
    }

    onChangeRef.current(nx, ny);
  };

  useEffect(() => {
    if (disabled && isActiveRef.current) {
      finishInteraction(false);
    }
  }, [disabled]);

  useEffect(() => {
    return () => {
      clearKeepAlive();
      if (isActiveRef.current) {
        isActiveRef.current = false;
        onReleaseRef.current();
      }
    };
  }, []);

  const panGesture = useMemo(
    () =>
      Gesture.Pan()
        .runOnJS(true)
        .enabled(!disabled)
        .minDistance(0)
        .maxPointers(1)
        .shouldCancelWhenOutside(false)
        .onBegin((event) => {
          startOrUpdate(event.x, event.y);
        })
        .onUpdate((event) => {
          startOrUpdate(event.x, event.y);
        })
        .onEnd(() => {
          finishInteraction(true);
        })
        .onFinalize(() => {
          finishInteraction(true);
        }),
    [disabled, size, deadzone],
  );

  const ringBorderColor = disabled
    ? THEME.border
    : active
      ? accentColor
      : `${accentColor}66`;

  const puckFillColor = disabled
    ? 'rgba(100, 116, 139, 0.35)'
    : active
      ? `${accentColor}44`
      : 'rgba(15, 23, 42, 0.84)';

  return (
    <GestureDetector gesture={panGesture}>
      <View
        collapsable={false}
        style={[
          styles.outerRing,
          {
            width: size,
            height: size,
            borderRadius: size / 2,
            borderColor: ringBorderColor,
            opacity: disabled ? 0.36 : 1,
          },
          active && {
            backgroundColor: 'rgba(13, 19, 28, 0.72)',
            shadowColor: accentColor,
            shadowOpacity: 0.35,
            shadowRadius: 12,
          },
        ]}
      >
        {/* Crosshair guides */}
        <View pointerEvents="none" style={styles.crosshairH} />
        <View pointerEvents="none" style={styles.crosshairV} />

        {/* Inner tactical reticle ring */}
        <View
          pointerEvents="none"
          style={[
            styles.innerRing,
            {
              width: innerRingSize,
              height: innerRingSize,
              borderRadius: innerRingSize / 2,
              borderColor: active ? `${accentColor}55` : 'rgba(148, 163, 184, 0.18)',
            },
          ]}
        />

        {/* Cardinal tick marks */}
        <View pointerEvents="none" style={[styles.tickV, styles.tickTop, { backgroundColor: `${accentColor}AA` }]} />
        <View pointerEvents="none" style={[styles.tickV, styles.tickBottom, { backgroundColor: `${accentColor}AA` }]} />
        <View pointerEvents="none" style={[styles.tickH, styles.tickLeft, { backgroundColor: `${accentColor}AA` }]} />
        <View pointerEvents="none" style={[styles.tickH, styles.tickRight, { backgroundColor: `${accentColor}AA` }]} />

        {/* Directional labels */}
        {labels?.top ? (
          <Text pointerEvents="none" style={[styles.dirLabel, styles.labelTop]}>
            {labels.top}
          </Text>
        ) : null}
        {labels?.bottom ? (
          <Text pointerEvents="none" style={[styles.dirLabel, styles.labelBottom]}>
            {labels.bottom}
          </Text>
        ) : null}
        {labels?.left ? (
          <Text pointerEvents="none" style={[styles.dirLabel, styles.labelLeft]}>
            {labels.left}
          </Text>
        ) : null}
        {labels?.right ? (
          <Text pointerEvents="none" style={[styles.dirLabel, styles.labelRight]}>
            {labels.right}
          </Text>
        ) : null}

        {/* Movable glowing thumb puck */}
        <View
          pointerEvents="none"
          style={[
            styles.puck,
            {
              width: puckSize,
              height: puckSize,
              borderRadius: puckSize / 2,
              borderColor: disabled ? THEME.textMuted : accentColor,
              backgroundColor: puckFillColor,
              shadowColor: accentColor,
              shadowOpacity: active ? 0.8 : 0.35,
              shadowRadius: active ? 10 : 5,
              transform: [{ translateX: puckPos.x }, { translateY: puckPos.y }],
            },
          ]}
        >
          <View
            style={[
              styles.puckCore,
              {
                backgroundColor: disabled ? THEME.textMuted : accentColor,
                opacity: active ? 0.95 : 0.65,
              },
            ]}
          />
          {disabled ? (
            <Ionicons name="lock-closed" size={14} color={THEME.textSecondary} style={styles.puckIcon} />
          ) : labels?.center ? (
            <Text style={[styles.puckLabel, { color: active ? THEME.text : THEME.textSecondary }]}>
              {labels.center}
            </Text>
          ) : null}
        </View>
      </View>
    </GestureDetector>
  );
};

const styles = StyleSheet.create({
  outerRing: {
    backgroundColor: 'rgba(9, 13, 18, 0.56)',
    borderWidth: 1.5,
    alignItems: 'center',
    justifyContent: 'center',
    overflow: 'visible',
  },
  innerRing: {
    position: 'absolute',
    borderWidth: 1,
    borderStyle: 'dashed',
  },
  crosshairH: {
    position: 'absolute',
    left: 16,
    right: 16,
    height: 1,
    backgroundColor: 'rgba(148, 163, 184, 0.14)',
  },
  crosshairV: {
    position: 'absolute',
    top: 16,
    bottom: 16,
    width: 1,
    backgroundColor: 'rgba(148, 163, 184, 0.14)',
  },
  tickV: {
    position: 'absolute',
    width: 2,
    height: 6,
    borderRadius: 1,
  },
  tickH: {
    position: 'absolute',
    width: 6,
    height: 2,
    borderRadius: 1,
  },
  tickTop: {
    top: 3,
  },
  tickBottom: {
    bottom: 3,
  },
  tickLeft: {
    left: 3,
  },
  tickRight: {
    right: 3,
  },
  dirLabel: {
    position: 'absolute',
    fontSize: 9,
    fontWeight: '600',
    color: 'rgba(203, 213, 225, 0.68)',
    letterSpacing: 0.4,
  },
  labelTop: {
    top: 11,
  },
  labelBottom: {
    bottom: 11,
  },
  labelLeft: {
    left: 11,
  },
  labelRight: {
    right: 11,
  },
  puck: {
    borderWidth: 2,
    alignItems: 'center',
    justifyContent: 'center',
    shadowOffset: { width: 0, height: 0 },
    elevation: 6,
  },
  puckCore: {
    width: 10,
    height: 10,
    borderRadius: 5,
  },
  puckIcon: {
    position: 'absolute',
  },
  puckLabel: {
    marginTop: 2,
    fontSize: 9,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
});
