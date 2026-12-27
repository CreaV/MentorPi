import React, { useState } from 'react';
import { Platform, Pressable, StyleSheet, Text, TextInput, View } from 'react-native';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../../store/useRobotStore';
import type { MotionPrimitiveGoal, MotionPrimitiveType } from '../../types/ros';
import { THEME } from '../../theme';

interface QuickActionDef {
  label: string;
  icon: keyof typeof Ionicons.glyphMap;
  goal: MotionPrimitiveGoal;
}

const QUICK_ACTIONS: QuickActionDef[] = [
  { label: '前进 0.5m', icon: 'arrow-up', goal: { type: 'forward', distance: 0.5, max_speed: 0, timeout: 0 } },
  { label: '后退 0.5m', icon: 'arrow-down', goal: { type: 'forward', distance: -0.5, max_speed: 0, timeout: 0 } },
  { label: '左移 0.3m', icon: 'arrow-back', goal: { type: 'strafe', distance: 0.3, max_speed: 0, timeout: 0 } },
  { label: '右移 0.3m', icon: 'arrow-forward', goal: { type: 'strafe', distance: -0.3, max_speed: 0, timeout: 0 } },
  { label: '左转 90°', icon: 'return-up-back', goal: { type: 'rotate', distance: Math.PI / 2, max_speed: 0, timeout: 0 } },
  { label: '右转 90°', icon: 'return-up-forward', goal: { type: 'rotate', distance: -Math.PI / 2, max_speed: 0, timeout: 0 } },
  { label: '掉头 180°', icon: 'refresh', goal: { type: 'rotate', distance: Math.PI, max_speed: 0, timeout: 0 } },
];

const TYPE_OPTIONS: Array<{ type: MotionPrimitiveType; label: string; unit: string; hint: string }> = [
  { type: 'forward', label: '前进', unit: 'm', hint: '+前 / -后' },
  { type: 'strafe', label: '横移', unit: 'm', hint: '+左 / -右' },
  { type: 'rotate', label: '旋转', unit: '°', hint: '+左转 / -右转' },
];

const TYPE_LABELS: Record<MotionPrimitiveType, string> = {
  forward: '直行',
  strafe: '横移',
  rotate: '旋转',
};

const STATUS_META = {
  running: { label: '执行中', color: THEME.accent, bg: THEME.accentDim },
  succeeded: { label: '已完成', color: THEME.ok, bg: THEME.okDim },
  failed: { label: '失败', color: THEME.danger, bg: THEME.dangerDim },
  canceled: { label: '已取消', color: THEME.warn, bg: THEME.warnDim },
} as const;

function formatDistanceValue(type: MotionPrimitiveType, raw: number): string {
  if (type === 'rotate') {
    const deg = (raw * 180) / Math.PI;
    return `${deg.toFixed(1)}°`;
  }
  return `${raw.toFixed(2)}m`;
}

function triggerHaptic(kind: 'light' | 'medium'): void {
  if (Platform.OS === 'web') return;
  try {
    void Haptics.impactAsync(
      kind === 'medium' ? Haptics.ImpactFeedbackStyle.Medium : Haptics.ImpactFeedbackStyle.Light,
    );
  } catch {
    // Ignore
  }
}

export const PrimitivesTab: React.FC = () => {
  const connectionState = useRobotStore((s) => s.connectionState);
  const eStopLocked = useRobotStore((s) => s.eStopLocked);
  const activePrimitive = useRobotStore((s) => s.activePrimitive);
  const sendMotionPrimitive = useRobotStore((s) => s.sendMotionPrimitive);
  const cancelMotionPrimitive = useRobotStore((s) => s.cancelMotionPrimitive);
  const showToast = useRobotStore((s) => s.showToast);

  const [selectedType, setSelectedType] = useState<MotionPrimitiveType>('forward');
  const [distanceInput, setDistanceInput] = useState<string>('0.5');
  const [speedInput, setSpeedInput] = useState<string>('');

  const canSend = connectionState === 'connected' && !eStopLocked;
  const activeTypeOption = TYPE_OPTIONS.find((o) => o.type === selectedType) ?? TYPE_OPTIONS[0];

  const handleQuickAction = (goal: MotionPrimitiveGoal) => {
    if (!canSend) {
      showToast(eStopLocked ? '急停锁定中，请先解除急停' : '请先连接机器人', 'warn');
      return;
    }
    triggerHaptic('light');
    void sendMotionPrimitive(goal);
  };

  const handleCustomSubmit = () => {
    if (!canSend) {
      showToast(eStopLocked ? '急停锁定中，请先解除急停' : '请先连接机器人', 'warn');
      return;
    }
    const parsedDist = Number.parseFloat(distanceInput);
    if (!Number.isFinite(parsedDist) || Math.abs(parsedDist) < 1e-4) {
      showToast('请输入非零的有效距离或角度', 'warn');
      return;
    }
    const parsedSpeed = speedInput.trim() === '' ? 0 : Number.parseFloat(speedInput);
    if (!Number.isFinite(parsedSpeed) || parsedSpeed < 0) {
      showToast('速度上限必须是非负数字（留空或 0 为默认）', 'warn');
      return;
    }

    const distance = selectedType === 'rotate' ? (parsedDist * Math.PI) / 180 : parsedDist;
    triggerHaptic('light');
    void sendMotionPrimitive({
      type: selectedType,
      distance,
      max_speed: parsedSpeed,
      timeout: 0,
    });
  };

  const handleCancel = () => {
    triggerHaptic('medium');
    void cancelMotionPrimitive();
  };

  return (
    <View style={styles.container}>
      {eStopLocked ? (
        <View style={styles.warnBanner}>
          <Ionicons name="lock-closed" size={14} color={THEME.danger} />
          <Text style={[styles.warnText, { color: '#FCA5A5' }]}>急停已锁定，定距动作不可执行</Text>
        </View>
      ) : null}

      {/* Active Goal Progress Card */}
      {activePrimitive !== null ? (
        <View style={styles.goalCard}>
          <View style={styles.goalTopRow}>
            <View style={styles.goalTitleRow}>
              <Ionicons name="pulse" size={15} color={THEME.accent} />
              <Text style={styles.goalTitle}>
                {TYPE_LABELS[activePrimitive.type]} {formatDistanceValue(activePrimitive.type, activePrimitive.targetDistance)}
              </Text>
            </View>
            <View
              style={[
                styles.statusBadge,
                {
                  backgroundColor: STATUS_META[activePrimitive.status].bg,
                  borderColor: `${STATUS_META[activePrimitive.status].color}77`,
                },
              ]}
            >
              <Text style={[styles.statusText, { color: STATUS_META[activePrimitive.status].color }]}>
                {STATUS_META[activePrimitive.status].label}
              </Text>
            </View>
          </View>

          <View style={styles.progressTrack}>
            <View
              style={[
                styles.progressFill,
                {
                  width: `${Math.round(Math.max(0, Math.min(1, activePrimitive.progress)) * 100)}%`,
                  backgroundColor: STATUS_META[activePrimitive.status].color,
                },
              ]}
            />
          </View>

          <View style={styles.goalStatsRow}>
            <Text style={styles.goalStatText}>
              已走 {formatDistanceValue(activePrimitive.type, Math.abs(activePrimitive.traveled))} / 目标{' '}
              {formatDistanceValue(activePrimitive.type, Math.abs(activePrimitive.targetDistance))}
            </Text>
            <Text style={styles.goalPercentText}>
              {Math.round(Math.max(0, Math.min(1, activePrimitive.progress)) * 100)}%
            </Text>
          </View>

          {activePrimitive.message ? (
            <Text style={styles.goalMsgText}>{activePrimitive.message}</Text>
          ) : null}

          {activePrimitive.status === 'running' ? (
            <Pressable
              onPress={handleCancel}
              style={({ pressed }) => [styles.cancelBtn, pressed && styles.pressed]}
            >
              <Ionicons name="stop-circle-outline" size={15} color="#FFFFFF" />
              <Text style={styles.cancelBtnText}>取消动作</Text>
            </Pressable>
          ) : null}
        </View>
      ) : null}

      {/* Quick Action Buttons */}
      <Text style={styles.sectionTitle}>快捷定距动作</Text>
      <View style={styles.quickGrid}>
        {QUICK_ACTIONS.map((item) => (
          <Pressable
            key={item.label}
            onPress={() => handleQuickAction(item.goal)}
            disabled={!canSend}
            style={({ pressed }) => [
              styles.quickBtn,
              pressed && styles.pressed,
              !canSend && styles.disabled,
            ]}
          >
            <Ionicons name={item.icon} size={14} color={THEME.accent} />
            <Text style={styles.quickBtnText}>{item.label}</Text>
          </Pressable>
        ))}
      </View>

      {/* Custom Primitive Form */}
      <Text style={styles.sectionTitle}>自定义原语指令</Text>
      <View style={styles.formCard}>
        <View style={styles.segmentRow}>
          {TYPE_OPTIONS.map((opt) => {
            const active = selectedType === opt.type;
            return (
              <Pressable
                key={opt.type}
                onPress={() => {
                  setSelectedType(opt.type);
                  setDistanceInput(opt.type === 'rotate' ? '90' : '0.5');
                }}
                style={[styles.segmentBtn, active && styles.segmentBtnActive]}
              >
                <Text style={[styles.segmentText, active && styles.segmentTextActive]}>{opt.label}</Text>
              </Pressable>
            );
          })}
        </View>

        <View style={styles.fieldRow}>
          <View style={styles.fieldCol}>
            <Text style={styles.fieldLabel}>
              目标值 ({activeTypeOption.unit} · {activeTypeOption.hint})
            </Text>
            <TextInput
              value={distanceInput}
              onChangeText={setDistanceInput}
              keyboardType="numbers-and-punctuation"
              placeholder={selectedType === 'rotate' ? '90' : '0.5'}
              placeholderTextColor={THEME.textMuted}
              style={styles.input}
            />
          </View>
          <View style={styles.fieldCol}>
            <Text style={styles.fieldLabel}>
              限速 ({selectedType === 'rotate' ? 'rad/s' : 'm/s'})
            </Text>
            <TextInput
              value={speedInput}
              onChangeText={setSpeedInput}
              keyboardType="decimal-pad"
              placeholder="0 = 默认"
              placeholderTextColor={THEME.textMuted}
              style={styles.input}
            />
          </View>
        </View>

        <Pressable
          onPress={handleCustomSubmit}
          disabled={!canSend}
          style={({ pressed }) => [
            styles.submitBtn,
            pressed && styles.pressed,
            !canSend && styles.disabled,
          ]}
        >
          <Ionicons name="play" size={14} color="#06121A" />
          <Text style={styles.submitBtnText}>执行定距动作</Text>
        </Pressable>
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    gap: 12,
    paddingBottom: 16,
  },
  warnBanner: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    backgroundColor: THEME.dangerDim,
    borderWidth: 1,
    borderColor: `${THEME.danger}88`,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 7,
  },
  warnText: {
    fontSize: 11,
    fontWeight: '700',
  },
  sectionTitle: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '700',
    letterSpacing: 0.6,
  },
  goalCard: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.accent,
    borderRadius: THEME.radiusMd,
    padding: 11,
    gap: 8,
  },
  goalTopRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  goalTitleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  goalTitle: {
    color: THEME.text,
    fontSize: 13,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  statusBadge: {
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
    paddingHorizontal: 8,
    paddingVertical: 2,
  },
  statusText: {
    fontSize: 10,
    fontWeight: '700',
  },
  progressTrack: {
    height: 7,
    borderRadius: 4,
    backgroundColor: 'rgba(148, 163, 184, 0.18)',
    overflow: 'hidden',
  },
  progressFill: {
    height: '100%',
    borderRadius: 4,
  },
  goalStatsRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  goalStatText: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontVariant: ['tabular-nums'],
  },
  goalPercentText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  goalMsgText: {
    color: THEME.textMuted,
    fontSize: 10,
  },
  cancelBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    backgroundColor: THEME.danger,
    borderRadius: THEME.radiusSm,
    paddingVertical: 8,
  },
  cancelBtnText: {
    color: '#FFFFFF',
    fontSize: 12,
    fontWeight: '800',
  },
  quickGrid: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 7,
  },
  quickBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 8,
  },
  quickBtnText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
  },
  formCard: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    padding: 11,
    gap: 10,
  },
  segmentRow: {
    flexDirection: 'row',
    gap: 6,
  },
  segmentBtn: {
    flex: 1,
    alignItems: 'center',
    paddingVertical: 7,
    borderRadius: THEME.radiusSm,
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
  },
  segmentBtnActive: {
    backgroundColor: THEME.accentDim,
    borderColor: THEME.accent,
  },
  segmentText: {
    color: THEME.textSecondary,
    fontSize: 12,
    fontWeight: '600',
  },
  segmentTextActive: {
    color: THEME.accent,
    fontWeight: '700',
  },
  fieldRow: {
    flexDirection: 'row',
    gap: 8,
  },
  fieldCol: {
    flex: 1,
    gap: 4,
  },
  fieldLabel: {
    color: THEME.textSecondary,
    fontSize: 10,
    fontWeight: '600',
  },
  input: {
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 8,
    color: THEME.text,
    fontSize: 12,
    fontVariant: ['tabular-nums'],
  },
  submitBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    backgroundColor: THEME.accent,
    borderRadius: THEME.radiusSm,
    paddingVertical: 9,
  },
  submitBtnText: {
    color: '#06121A',
    fontSize: 12,
    fontWeight: '800',
  },
  disabled: {
    opacity: 0.45,
  },
  pressed: {
    opacity: 0.72,
  },
});
