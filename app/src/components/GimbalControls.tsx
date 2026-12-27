import React from 'react';
import { Platform, Pressable, StyleSheet, Text, View } from 'react-native';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../store/useRobotStore';
import { THEME } from '../theme';

function triggerHaptic(type: 'selection' | 'light'): void {
  if (Platform.OS === 'web') return;
  try {
    if (type === 'selection') {
      void Haptics.selectionAsync();
    } else {
      void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
    }
  } catch {
    // Ignore unsupported platforms
  }
}

export const GimbalControls: React.FC = () => {
  const pitchDeg = useRobotStore((s) => s.gimbal.pitchDeg);
  const yawDeg = useRobotStore((s) => s.gimbal.yawDeg);
  const rightStickGimbal = useRobotStore((s) => s.rightStickGimbal);
  const eStopLocked = useRobotStore((s) => s.eStopLocked);
  const setRightStickGimbal = useRobotStore((s) => s.setRightStickGimbal);
  const releaseChassisRight = useRobotStore((s) => s.releaseChassisRight);
  const centerGimbal = useRobotStore((s) => s.centerGimbal);

  const handleToggleGimbal = () => {
    const next = !rightStickGimbal;
    if (next) {
      releaseChassisRight();
    }
    setRightStickGimbal(next);
    triggerHaptic('selection');
  };

  const handleCenter = () => {
    centerGimbal();
    triggerHaptic('light');
  };

  return (
    <View style={styles.container}>
      {/* Live pitch / yaw angle readout */}
      <View style={styles.readoutPill}>
        <Text style={styles.readoutText}>
          P {Math.round(pitchDeg)}° · Y {Math.round(yawDeg)}°
        </Text>
      </View>

      {/* Right stick Gimbal toggle (RB) */}
      <Pressable
        onPress={handleToggleGimbal}
        disabled={eStopLocked}
        style={({ pressed }) => [
          styles.button,
          rightStickGimbal && styles.buttonGimbalActive,
          pressed && styles.buttonPressed,
          eStopLocked && styles.buttonDisabled,
        ]}
      >
        <Ionicons
          name={rightStickGimbal ? 'videocam' : 'videocam-outline'}
          size={14}
          color={rightStickGimbal ? THEME.gimbal : THEME.textSecondary}
        />
        <Text
          style={[
            styles.buttonText,
            rightStickGimbal && styles.buttonTextGimbalActive,
          ]}
        >
          云台 (RB)
        </Text>
      </Pressable>

      {/* Center gimbal to (90, 90) */}
      <Pressable
        onPress={handleCenter}
        disabled={eStopLocked}
        style={({ pressed }) => [
          styles.button,
          pressed && styles.buttonPressed,
          eStopLocked && styles.buttonDisabled,
        ]}
      >
        <Ionicons name="locate-outline" size={14} color={THEME.textSecondary} />
        <Text style={styles.buttonText}>回中</Text>
      </Pressable>
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    width: 96,
    gap: 6,
    alignItems: 'stretch',
  },
  readoutPill: {
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingVertical: 5,
    paddingHorizontal: 6,
    alignItems: 'center',
  },
  readoutText: {
    color: THEME.text,
    fontSize: 10,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
    letterSpacing: 0.2,
  },
  button: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 5,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingVertical: 8,
    paddingHorizontal: 8,
  },
  buttonGimbalActive: {
    backgroundColor: THEME.gimbalDim,
    borderColor: THEME.gimbal,
  },
  buttonPressed: {
    opacity: 0.78,
  },
  buttonDisabled: {
    opacity: 0.4,
  },
  buttonText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '600',
  },
  buttonTextGimbalActive: {
    color: '#EDE9FE',
    fontWeight: '700',
  },
});
