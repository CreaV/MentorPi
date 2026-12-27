import React, { useState } from 'react';
import { Platform, Pressable, StyleSheet, Text, TextInput, View } from 'react-native';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../../store/useRobotStore';
import type { ConnectionPreset, ConnectionState } from '../../types/app';
import { THEME } from '../../theme';

const BUILTIN_HOSTS = new Set(['192.168.8.117', '192.168.8.118', 'raspberrypi5.local']);

function isBuiltinPreset(preset: ConnectionPreset): boolean {
  return BUILTIN_HOSTS.has(preset.host) && preset.port === 9090;
}

function getConnMeta(state: ConnectionState): { label: string; color: string; bg: string } {
  switch (state) {
    case 'connected':
      return { label: '已连接', color: THEME.ok, bg: THEME.okDim };
    case 'connecting':
      return { label: '连接中...', color: THEME.warn, bg: THEME.warnDim };
    case 'reconnecting':
      return { label: '自动重连中...', color: THEME.warn, bg: THEME.warnDim };
    case 'error':
      return { label: '连接失败', color: THEME.danger, bg: THEME.dangerDim };
    default:
      return { label: '未连接', color: THEME.textSecondary, bg: 'rgba(100, 116, 139, 0.2)' };
  }
}

function triggerLightHaptic(): void {
  if (Platform.OS === 'web') return;
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
  } catch {
    // Ignore
  }
}

export const ConnectionTab: React.FC = () => {
  const connectionState = useRobotStore((s) => s.connectionState);
  const lastError = useRobotStore((s) => s.lastError);
  const rttMs = useRobotStore((s) => s.rttMs);
  const presets = useRobotStore((s) => s.presets);
  const activePresetId = useRobotStore((s) => s.activePresetId);
  const videoQuality = useRobotStore((s) => s.videoQuality);

  const connectToPreset = useRobotStore((s) => s.connectToPreset);
  const disconnect = useRobotStore((s) => s.disconnect);
  const addPreset = useRobotStore((s) => s.addPreset);
  const deletePreset = useRobotStore((s) => s.deletePreset);
  const setVideoQuality = useRobotStore((s) => s.setVideoQuality);
  const showToast = useRobotStore((s) => s.showToast);

  const [newName, setNewName] = useState('');
  const [newHost, setNewHost] = useState('');
  const [newPort, setNewPort] = useState('9090');

  const activePreset = presets.find((p) => p.id === activePresetId);
  const connMeta = getConnMeta(connectionState);
  const isActiveOrConnecting =
    connectionState === 'connected' ||
    connectionState === 'connecting' ||
    connectionState === 'reconnecting';

  const handleToggleConnection = () => {
    triggerLightHaptic();
    if (isActiveOrConnecting) {
      disconnect();
    } else {
      connectToPreset(activePresetId);
    }
  };

  const handleAddPreset = () => {
    const trimmedHost = newHost.trim();
    const trimmedName = newName.trim() || trimmedHost;
    const parsedPort = Number.parseInt(newPort.trim() || '9090', 10);

    if (!trimmedHost) {
      showToast('请输入机器人 IP 或主机名', 'warn');
      return;
    }
    if (!Number.isFinite(parsedPort) || parsedPort <= 0 || parsedPort > 65535) {
      showToast('端口号必须在 1–65535 之间', 'warn');
      return;
    }

    triggerLightHaptic();
    addPreset({
      name: trimmedName,
      host: trimmedHost,
      port: parsedPort,
    });
    setNewName('');
    setNewHost('');
    setNewPort('9090');
  };

  return (
    <View style={styles.container}>
      {/* Connection Status Banner */}
      <View style={styles.statusCard}>
        <View style={styles.statusTop}>
          <View style={[styles.statusBadge, { backgroundColor: connMeta.bg, borderColor: `${connMeta.color}77` }]}>
            <View style={[styles.statusDot, { backgroundColor: connMeta.color }]} />
            <Text style={[styles.statusBadgeText, { color: connMeta.color }]}>{connMeta.label}</Text>
          </View>
          {rttMs !== null && connectionState === 'connected' ? (
            <Text style={styles.rttText}>RTT {Math.round(rttMs)} ms</Text>
          ) : null}
        </View>

        <Text style={styles.endpointText}>
          {activePreset ? `ws://${activePreset.host}:${activePreset.port}` : '未选择连接地址'}
        </Text>

        {lastError ? (
          <View style={styles.errorBox}>
            <Ionicons name="alert-circle-outline" size={14} color={THEME.danger} />
            <Text style={styles.errorText}>{lastError}</Text>
          </View>
        ) : null}

        <Pressable
          onPress={handleToggleConnection}
          style={({ pressed }) => [
            styles.primaryBtn,
            isActiveOrConnecting ? styles.disconnectBtn : styles.connectBtn,
            pressed && styles.pressed,
          ]}
        >
          <Ionicons
            name={isActiveOrConnecting ? 'close-circle-outline' : 'link-outline'}
            size={15}
            color={isActiveOrConnecting ? '#FFFFFF' : '#06121A'}
          />
          <Text style={[styles.primaryBtnText, isActiveOrConnecting && { color: '#FFFFFF' }]}>
            {isActiveOrConnecting ? '断开连接' : '连接机器人'}
          </Text>
        </Pressable>
      </View>

      {/* Video Quality Selector */}
      <View style={styles.card}>
        <View style={styles.cardHeader}>
          <Ionicons name="videocam-outline" size={15} color={THEME.accent} />
          <Text style={styles.cardTitle}>图传画质模式</Text>
        </View>
        <View style={styles.segmentRow}>
          <Pressable
            onPress={() => {
              triggerLightHaptic();
              setVideoQuality('eco');
            }}
            style={[styles.segmentBtn, videoQuality === 'eco' && styles.segmentBtnActive]}
          >
            <Text style={[styles.segmentTitle, videoQuality === 'eco' && styles.segmentTitleActive]}>
              省流 2Hz
            </Text>
            <Text style={styles.segmentSub}>/viewer/* 低带宽预览</Text>
          </Pressable>
          <Pressable
            onPress={() => {
              triggerLightHaptic();
              setVideoQuality('smooth');
            }}
            style={[styles.segmentBtn, videoQuality === 'smooth' && styles.segmentBtnActive]}
          >
            <Text style={[styles.segmentTitle, videoQuality === 'smooth' && styles.segmentTitleActive]}>
              流畅模式
            </Text>
            <Text style={styles.segmentSub}>高帧率压缩图传</Text>
          </Pressable>
        </View>
      </View>

      {/* Saved Presets List */}
      <Text style={styles.sectionTitle}>已保存连接预设（点击切换并连接）</Text>
      <View style={styles.presetList}>
        {presets.map((preset) => {
          const isSelected = preset.id === activePresetId;
          const builtin = isBuiltinPreset(preset);
          return (
            <Pressable
              key={preset.id}
              onPress={() => {
                triggerLightHaptic();
                connectToPreset(preset.id);
              }}
              style={({ pressed }) => [
                styles.presetRow,
                isSelected && styles.presetRowActive,
                pressed && styles.pressed,
              ]}
            >
              <Ionicons
                name={isSelected ? 'radio-button-on' : 'radio-button-off'}
                size={16}
                color={isSelected ? THEME.accent : THEME.textMuted}
              />
              <View style={styles.presetInfo}>
                <View style={styles.presetNameRow}>
                  <Text style={[styles.presetName, isSelected && { color: THEME.accent }]}>
                    {preset.name}
                  </Text>
                  {builtin ? (
                    <View style={styles.builtinTag}>
                      <Text style={styles.builtinTagText}>内置</Text>
                    </View>
                  ) : null}
                </View>
                <Text style={styles.presetAddr}>
                  {preset.host}:{preset.port}
                </Text>
              </View>

              {!builtin ? (
                <Pressable
                  onPress={() => {
                    triggerLightHaptic();
                    deletePreset(preset.id);
                  }}
                  hitSlop={8}
                  style={({ pressed }) => [styles.deleteBtn, pressed && styles.pressed]}
                >
                  <Ionicons name="trash-outline" size={15} color={THEME.danger} />
                </Pressable>
              ) : null}
            </Pressable>
          );
        })}
      </View>

      {/* Add New Preset Form */}
      <Text style={styles.sectionTitle}>添加自定义预设</Text>
      <View style={styles.card}>
        <TextInput
          value={newName}
          onChangeText={setNewName}
          placeholder="名称 (如 实验室 Wi-Fi)"
          placeholderTextColor={THEME.textMuted}
          style={styles.input}
        />
        <View style={styles.hostPortRow}>
          <TextInput
            value={newHost}
            onChangeText={setNewHost}
            placeholder="IP 或主机名 (如 192.168.1.50)"
            placeholderTextColor={THEME.textMuted}
            autoCapitalize="none"
            autoCorrect={false}
            style={[styles.input, styles.hostInput]}
          />
          <TextInput
            value={newPort}
            onChangeText={setNewPort}
            placeholder="9090"
            placeholderTextColor={THEME.textMuted}
            keyboardType="number-pad"
            style={[styles.input, styles.portInput]}
          />
        </View>
        <Pressable
          onPress={handleAddPreset}
          style={({ pressed }) => [styles.addBtn, pressed && styles.pressed]}
        >
          <Ionicons name="add-circle-outline" size={15} color={THEME.accent} />
          <Text style={styles.addBtnText}>添加预设</Text>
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
  statusCard: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.borderStrong,
    borderRadius: THEME.radiusMd,
    padding: 11,
    gap: 8,
  },
  statusTop: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  statusBadge: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
    paddingHorizontal: 9,
    paddingVertical: 3,
  },
  statusDot: {
    width: 7,
    height: 7,
    borderRadius: 4,
  },
  statusBadgeText: {
    fontSize: 11,
    fontWeight: '700',
  },
  rttText: {
    color: THEME.ok,
    fontSize: 11,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  endpointText: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '600',
    fontVariant: ['tabular-nums'],
  },
  errorBox: {
    flexDirection: 'row',
    alignItems: 'flex-start',
    gap: 6,
    backgroundColor: THEME.dangerDim,
    borderRadius: THEME.radiusSm,
    padding: 8,
  },
  errorText: {
    flex: 1,
    color: '#FCA5A5',
    fontSize: 11,
    lineHeight: 15,
  },
  primaryBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    borderRadius: THEME.radiusSm,
    paddingVertical: 9,
  },
  connectBtn: {
    backgroundColor: THEME.accent,
  },
  disconnectBtn: {
    backgroundColor: '#991B1B',
    borderWidth: 1,
    borderColor: THEME.danger,
  },
  primaryBtnText: {
    color: '#06121A',
    fontSize: 12,
    fontWeight: '800',
  },
  card: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    padding: 11,
    gap: 8,
  },
  cardHeader: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  cardTitle: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '700',
  },
  segmentRow: {
    flexDirection: 'row',
    gap: 8,
  },
  segmentBtn: {
    flex: 1,
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    padding: 8,
    alignItems: 'center',
    gap: 2,
  },
  segmentBtnActive: {
    backgroundColor: THEME.accentDim,
    borderColor: THEME.accent,
  },
  segmentTitle: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '700',
  },
  segmentTitleActive: {
    color: THEME.accent,
  },
  segmentSub: {
    color: THEME.textMuted,
    fontSize: 10,
  },
  sectionTitle: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  presetList: {
    gap: 7,
  },
  presetRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 9,
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    paddingHorizontal: 10,
    paddingVertical: 9,
  },
  presetRowActive: {
    backgroundColor: THEME.accentDim,
    borderColor: THEME.accent,
  },
  presetInfo: {
    flex: 1,
    gap: 2,
  },
  presetNameRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  presetName: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '700',
  },
  builtinTag: {
    backgroundColor: 'rgba(148, 163, 184, 0.16)',
    borderRadius: 4,
    paddingHorizontal: 5,
    paddingVertical: 1,
  },
  builtinTagText: {
    color: THEME.textSecondary,
    fontSize: 9,
    fontWeight: '600',
  },
  presetAddr: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontVariant: ['tabular-nums'],
  },
  deleteBtn: {
    padding: 6,
    borderRadius: THEME.radiusSm,
    backgroundColor: THEME.dangerDim,
  },
  hostPortRow: {
    flexDirection: 'row',
    gap: 8,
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
  },
  hostInput: {
    flex: 1,
  },
  portInput: {
    width: 72,
    textAlign: 'center',
    fontVariant: ['tabular-nums'],
  },
  addBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    backgroundColor: THEME.accentDim,
    borderWidth: 1,
    borderColor: `${THEME.accent}88`,
    borderRadius: THEME.radiusSm,
    paddingVertical: 9,
  },
  addBtnText: {
    color: THEME.accent,
    fontSize: 12,
    fontWeight: '700',
  },
  pressed: {
    opacity: 0.72,
  },
});
