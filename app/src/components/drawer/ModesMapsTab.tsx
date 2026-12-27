import React, { useEffect, useState } from 'react';
import {
  ActivityIndicator,
  Platform,
  Pressable,
  StyleSheet,
  Switch,
  Text,
  TextInput,
  View,
} from 'react-native';
import * as Haptics from 'expo-haptics';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../../store/useRobotStore';
import type { ActiveRobotMode } from '../../types/ros';
import { THEME } from '../../theme';

interface ModeCardDef {
  mode: ActiveRobotMode;
  title: string;
  desc: string;
  icon: keyof typeof Ionicons.glyphMap;
  needsConfig?: boolean;
}

const MODE_CARDS: ModeCardDef[] = [
  { mode: 'idle', title: '待机 IDLE', desc: '仅保留底盘遥控与实时图传', icon: 'pause-circle-outline' },
  { mode: 'slam_2d', title: '2D 建图', desc: '激光雷达 slam_toolbox 构图', icon: 'scan-outline' },
  { mode: 'slam_3d', title: '3D 建图', desc: 'RTAB-Map + Gemini 2 构图', icon: 'cube-outline', needsConfig: true },
  { mode: 'loc_2d', title: '2D 定位', desc: '载入 2D 栅格地图重定位', icon: 'navigate-circle-outline', needsConfig: true },
  { mode: 'loc_3d', title: '3D 定位', desc: '只读 .db 地图 3D 重定位', icon: 'prism-outline', needsConfig: true },
  { mode: 'follow', title: '人体跟随', desc: '视觉 + 深度 + 雷达融合跟随', icon: 'walk-outline' },
];

type ConfigMode = 'loc_2d' | 'loc_3d' | 'slam_3d';

function getDisplayMapName(raw: string): string {
  const parts = raw.split('/');
  return parts[parts.length - 1] || raw;
}

function normalizeCustomDbPath(raw: string): string {
  const trimmed = raw.trim();
  if (!trimmed) return '';
  if (trimmed.startsWith('/')) {
    return trimmed.endsWith('.db') ? trimmed : `${trimmed}.db`;
  }
  const withExt = trimmed.endsWith('.db') ? trimmed : `${trimmed}.db`;
  return `/home/pi/rtabmap_maps/${withExt}`;
}

function triggerLightHaptic(): void {
  if (Platform.OS === 'web') return;
  try {
    void Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
  } catch {
    // Ignore
  }
}

export const ModesMapsTab: React.FC = () => {
  const connectionState = useRobotStore((s) => s.connectionState);
  const currentMode = useRobotStore((s) => s.currentMode);
  const modeSwitching = useRobotStore((s) => s.modeSwitching);
  const maps2d = useRobotStore((s) => s.maps2d);
  const maps3d = useRobotStore((s) => s.maps3d);
  const mapsLoading = useRobotStore((s) => s.mapsLoading);
  const slam3dLoadAllNodes = useRobotStore((s) => s.slam3dLoadAllNodes);

  const switchMode = useRobotStore((s) => s.switchMode);
  const fetchMaps = useRobotStore((s) => s.fetchMaps);
  const saveMap2D = useRobotStore((s) => s.saveMap2D);
  const setSlam3dLoadAllNodes = useRobotStore((s) => s.setSlam3dLoadAllNodes);
  const showToast = useRobotStore((s) => s.showToast);

  const [configMode, setConfigMode] = useState<ConfigMode | null>(() => {
    if (currentMode === 'loc_2d' || currentMode === 'loc_3d' || currentMode === 'slam_3d') {
      return currentMode;
    }
    return null;
  });
  const [selectedMap2d, setSelectedMap2d] = useState<string>('');
  const [selectedMap3d, setSelectedMap3d] = useState<string>('');
  const [slam3dSource, setSlam3dSource] = useState<'default' | 'existing' | 'custom'>('default');
  const [customDbName, setCustomDbName] = useState<string>('');
  const [saveMapName, setSaveMapName] = useState<string>('');
  const [savingMap, setSavingMap] = useState<boolean>(false);

  const isConnected = connectionState === 'connected';

  useEffect(() => {
    if (configMode !== null && isConnected) {
      void fetchMaps(configMode);
    }
  }, [configMode, isConnected, fetchMaps]);

  useEffect(() => {
    if (!selectedMap2d && maps2d.length > 0) {
      setSelectedMap2d(maps2d[0]);
    }
  }, [maps2d, selectedMap2d]);

  useEffect(() => {
    if (!selectedMap3d && maps3d.length > 0) {
      setSelectedMap3d(maps3d[0]);
    }
  }, [maps3d, selectedMap3d]);

  const handleCardPress = (card: ModeCardDef) => {
    triggerLightHaptic();
    if (card.needsConfig) {
      const target = card.mode as ConfigMode;
      setConfigMode(target);
      return;
    }
    setConfigMode(null);
    void switchMode(card.mode);
  };

  const handleStartConfiguredMode = async () => {
    if (!configMode || modeSwitching) return;
    triggerLightHaptic();
    if (configMode === 'loc_2d') {
      if (!selectedMap2d) {
        showToast('请先选择一张 2D 地图', 'warn');
        return;
      }
      await switchMode('loc_2d', { mapFile: selectedMap2d });
      return;
    }
    if (configMode === 'loc_3d') {
      if (!selectedMap3d) {
        showToast('请先选择一个 3D .db 地图', 'warn');
        return;
      }
      await switchMode('loc_3d', { databasePath: selectedMap3d });
      return;
    }
    if (configMode === 'slam_3d') {
      let databasePath = '';
      if (slam3dSource === 'existing') {
        if (!selectedMap3d) {
          showToast('请先选择一个已有 3D .db 地图', 'warn');
          return;
        }
        databasePath = selectedMap3d;
      } else if (slam3dSource === 'custom') {
        databasePath = normalizeCustomDbPath(customDbName);
        if (!databasePath) {
          showToast('请输入自定义 .db 地图文件名', 'warn');
          return;
        }
      }
      await switchMode('slam_3d', {
        databasePath,
        loadAllNodes: slam3dLoadAllNodes,
      });
    }
  };

  const handleSaveMap2D = async () => {
    const trimmed = saveMapName.trim();
    if (!trimmed) {
      showToast('请输入要保存的 2D 地图名称', 'warn');
      return;
    }
    triggerLightHaptic();
    setSavingMap(true);
    try {
      const ok = await saveMap2D(trimmed);
      if (ok) {
        setSaveMapName('');
      }
    } finally {
      setSavingMap(false);
    }
  };

  const activeMapList = configMode === 'loc_2d' ? maps2d : maps3d;
  const activeSelectedMap = configMode === 'loc_2d' ? selectedMap2d : selectedMap3d;

  return (
    <View style={styles.container}>
      {!isConnected ? (
        <View style={styles.offlineBanner}>
          <Ionicons name="cloud-offline-outline" size={14} color={THEME.warn} />
          <Text style={styles.offlineText}>当前未连接机器人，连接后可切换模式与读取地图列表</Text>
        </View>
      ) : null}

      <View style={styles.sectionHeader}>
        <Text style={styles.sectionTitle}>运行模式</Text>
        {modeSwitching ? (
          <View style={styles.switchingChip}>
            <ActivityIndicator size="small" color={THEME.accent} />
            <Text style={styles.switchingText}>切换中...</Text>
          </View>
        ) : null}
      </View>

      {/* 6 Mode Cards in 2-column grid */}
      <View style={styles.modeGrid}>
        {MODE_CARDS.map((card) => {
          const isActive = currentMode === card.mode;
          const isConfiguring = configMode === card.mode;
          return (
            <Pressable
              key={card.mode}
              onPress={() => handleCardPress(card)}
              disabled={modeSwitching}
              style={({ pressed }) => [
                styles.modeCard,
                isActive && styles.modeCardActive,
                isConfiguring && !isActive && styles.modeCardConfiguring,
                pressed && styles.pressed,
                modeSwitching && styles.disabledCard,
              ]}
            >
              <View style={styles.modeCardTop}>
                <Ionicons
                  name={card.icon}
                  size={17}
                  color={isActive ? THEME.accent : isConfiguring ? THEME.text : THEME.textSecondary}
                />
                {isActive ? (
                  <View style={styles.activePill}>
                    <Text style={styles.activePillText}>运行中</Text>
                  </View>
                ) : card.needsConfig ? (
                  <Ionicons name="chevron-down" size={14} color={THEME.textMuted} />
                ) : null}
              </View>
              <Text style={[styles.modeTitle, isActive && { color: THEME.accent }]}>{card.title}</Text>
              <Text style={styles.modeDesc} numberOfLines={2}>
                {card.desc}
              </Text>
            </Pressable>
          );
        })}
      </View>

      {/* Inline Save 2D Map panel when in slam_2d */}
      {currentMode === 'slam_2d' ? (
        <View style={styles.panelCard}>
          <View style={styles.panelHeader}>
            <View style={styles.panelHeaderLeft}>
              <Ionicons name="save-outline" size={15} color={THEME.ok} />
              <Text style={styles.panelTitle}>保存 2D 地图</Text>
            </View>
            <Text style={styles.panelHint}>/home/pi/maps/</Text>
          </View>
          <View style={styles.inlineRow}>
            <TextInput
              value={saveMapName}
              onChangeText={setSaveMapName}
              placeholder="输入地图名 (如 my_room)"
              placeholderTextColor={THEME.textMuted}
              autoCapitalize="none"
              autoCorrect={false}
              style={styles.textInput}
            />
            <Pressable
              onPress={() => void handleSaveMap2D()}
              disabled={savingMap || !isConnected}
              style={({ pressed }) => [
                styles.primaryBtn,
                styles.saveBtn,
                pressed && styles.pressed,
                (savingMap || !isConnected) && styles.disabledBtn,
              ]}
            >
              {savingMap ? (
                <ActivityIndicator size="small" color="#06121A" />
              ) : (
                <Text style={styles.primaryBtnText}>保存</Text>
              )}
            </Pressable>
          </View>
        </View>
      ) : null}

      {/* Inline Map Picker & Options for loc_2d / loc_3d / slam_3d */}
      {configMode !== null ? (
        <View style={styles.panelCard}>
          <View style={styles.panelHeader}>
            <View style={styles.panelHeaderLeft}>
              <Ionicons name="folder-open-outline" size={15} color={THEME.accent} />
              <Text style={styles.panelTitle}>
                {configMode === 'loc_2d'
                  ? '选择 2D 定位地图'
                  : configMode === 'loc_3d'
                    ? '选择 3D 定位 .db 地图'
                    : '3D 建图数据库配置'}
              </Text>
            </View>
            <Pressable
              onPress={() => void fetchMaps(configMode)}
              disabled={mapsLoading || !isConnected}
              style={({ pressed }) => [styles.refreshBtn, pressed && styles.pressed]}
            >
              {mapsLoading ? (
                <ActivityIndicator size="small" color={THEME.accent} />
              ) : (
                <>
                  <Ionicons name="refresh" size={13} color={THEME.accent} />
                  <Text style={styles.refreshText}>刷新</Text>
                </>
              )}
            </Pressable>
          </View>

          {configMode === 'slam_3d' ? (
            <>
              <View style={styles.switchRow}>
                <View style={styles.switchLabelWrap}>
                  <Text style={styles.switchLabel}>增量续图 (load_all_nodes)</Text>
                  <Text style={styles.switchSub}>载入旧库全部节点以快速回环合并</Text>
                </View>
                <Switch
                  value={slam3dLoadAllNodes}
                  onValueChange={setSlam3dLoadAllNodes}
                  trackColor={{ false: '#334155', true: THEME.accentDim }}
                  thumbColor={slam3dLoadAllNodes ? THEME.accent : '#94A3B8'}
                />
              </View>

              <View style={styles.sourceSelector}>
                {(
                  [
                    { key: 'default', label: '默认库' },
                    { key: 'existing', label: '已有 .db' },
                    { key: 'custom', label: '自定义新库' },
                  ] as const
                ).map((opt) => {
                  const selected = slam3dSource === opt.key;
                  return (
                    <Pressable
                      key={opt.key}
                      onPress={() => setSlam3dSource(opt.key)}
                      style={[styles.sourceChip, selected && styles.sourceChipActive]}
                    >
                      <Text style={[styles.sourceChipText, selected && styles.sourceChipTextActive]}>
                        {opt.label}
                      </Text>
                    </Pressable>
                  );
                })}
              </View>

              {slam3dSource === 'default' ? (
                <Text style={styles.infoNote}>将使用默认数据库 ~/rtabmap_maps/rtabmap.db</Text>
              ) : null}

              {slam3dSource === 'custom' ? (
                <TextInput
                  value={customDbName}
                  onChangeText={setCustomDbName}
                  placeholder="输入新库名 (如 room2.db)"
                  placeholderTextColor={THEME.textMuted}
                  autoCapitalize="none"
                  autoCorrect={false}
                  style={styles.textInput}
                />
              ) : null}
            </>
          ) : null}

          {/* Map list for loc_2d, loc_3d, or slam_3d(existing) */}
          {configMode !== 'slam_3d' || slam3dSource === 'existing' ? (
            <View style={styles.mapList}>
              {activeMapList.length === 0 ? (
                <Text style={styles.emptyText}>
                  {mapsLoading ? '正在读取地图列表...' : '暂无可用地图，点击右上角刷新或先执行建图'}
                </Text>
              ) : (
                activeMapList.map((mapPath) => {
                  const selected = activeSelectedMap === mapPath;
                  return (
                    <Pressable
                      key={mapPath}
                      onPress={() => {
                        if (configMode === 'loc_2d') {
                          setSelectedMap2d(mapPath);
                        } else {
                          setSelectedMap3d(mapPath);
                        }
                      }}
                      style={[styles.mapRow, selected && styles.mapRowSelected]}
                    >
                      <Ionicons
                        name={selected ? 'radio-button-on' : 'radio-button-off'}
                        size={15}
                        color={selected ? THEME.accent : THEME.textMuted}
                      />
                      <View style={styles.mapTextWrap}>
                        <Text numberOfLines={1} style={[styles.mapName, selected && { color: THEME.accent }]}>
                          {getDisplayMapName(mapPath)}
                        </Text>
                        <Text numberOfLines={1} style={styles.mapPath}>
                          {mapPath}
                        </Text>
                      </View>
                    </Pressable>
                  );
                })
              )}
            </View>
          ) : null}

          <Pressable
            onPress={() => void handleStartConfiguredMode()}
            disabled={modeSwitching || !isConnected}
            style={({ pressed }) => [
              styles.primaryBtn,
              styles.launchBtn,
              pressed && styles.pressed,
              (modeSwitching || !isConnected) && styles.disabledBtn,
            ]}
          >
            {modeSwitching ? (
              <ActivityIndicator size="small" color="#06121A" />
            ) : (
              <Text style={styles.primaryBtnText}>
                {configMode === 'loc_2d'
                  ? '启动 2D 定位'
                  : configMode === 'loc_3d'
                    ? '启动 3D 定位'
                    : '启动 3D 建图'}
              </Text>
            )}
          </Pressable>
        </View>
      ) : null}
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    gap: 12,
    paddingBottom: 16,
  },
  offlineBanner: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    backgroundColor: THEME.warnDim,
    borderWidth: 1,
    borderColor: `${THEME.warn}66`,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 7,
  },
  offlineText: {
    flex: 1,
    color: THEME.warn,
    fontSize: 11,
    fontWeight: '600',
  },
  sectionHeader: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  sectionTitle: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '700',
    letterSpacing: 0.6,
  },
  switchingChip: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  switchingText: {
    color: THEME.accent,
    fontSize: 11,
    fontWeight: '600',
  },
  modeGrid: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 8,
  },
  modeCard: {
    width: '48.5%',
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    padding: 10,
    gap: 4,
  },
  modeCardActive: {
    backgroundColor: THEME.accentDim,
    borderColor: THEME.accent,
  },
  modeCardConfiguring: {
    borderColor: THEME.borderStrong,
    backgroundColor: 'rgba(30, 41, 59, 0.72)',
  },
  disabledCard: {
    opacity: 0.6,
  },
  modeCardTop: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    marginBottom: 2,
  },
  activePill: {
    backgroundColor: THEME.okDim,
    borderRadius: THEME.radiusPill,
    paddingHorizontal: 6,
    paddingVertical: 1,
    borderWidth: 1,
    borderColor: `${THEME.ok}88`,
  },
  activePillText: {
    color: THEME.ok,
    fontSize: 9,
    fontWeight: '700',
  },
  modeTitle: {
    color: THEME.text,
    fontSize: 13,
    fontWeight: '700',
  },
  modeDesc: {
    color: THEME.textSecondary,
    fontSize: 10,
    lineHeight: 14,
  },
  panelCard: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.borderStrong,
    borderRadius: THEME.radiusMd,
    padding: 11,
    gap: 10,
  },
  panelHeader: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  panelHeaderLeft: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  panelTitle: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '700',
  },
  panelHint: {
    color: THEME.textMuted,
    fontSize: 10,
    fontVariant: ['tabular-nums'],
  },
  refreshBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    paddingHorizontal: 8,
    paddingVertical: 4,
    borderRadius: THEME.radiusSm,
    backgroundColor: THEME.accentDim,
  },
  refreshText: {
    color: THEME.accent,
    fontSize: 11,
    fontWeight: '700',
  },
  inlineRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  textInput: {
    flex: 1,
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 8,
    color: THEME.text,
    fontSize: 12,
  },
  switchRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    gap: 10,
    paddingVertical: 2,
  },
  switchLabelWrap: {
    flex: 1,
  },
  switchLabel: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '600',
  },
  switchSub: {
    color: THEME.textMuted,
    fontSize: 10,
    marginTop: 2,
  },
  sourceSelector: {
    flexDirection: 'row',
    gap: 6,
  },
  sourceChip: {
    flex: 1,
    alignItems: 'center',
    paddingVertical: 6,
    borderRadius: THEME.radiusSm,
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
  },
  sourceChipActive: {
    backgroundColor: THEME.accentDim,
    borderColor: THEME.accent,
  },
  sourceChipText: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '600',
  },
  sourceChipTextActive: {
    color: THEME.accent,
    fontWeight: '700',
  },
  infoNote: {
    color: THEME.textSecondary,
    fontSize: 11,
  },
  mapList: {
    gap: 6,
  },
  emptyText: {
    color: THEME.textMuted,
    fontSize: 11,
    textAlign: 'center',
    paddingVertical: 10,
  },
  mapRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 8,
  },
  mapRowSelected: {
    backgroundColor: THEME.accentDim,
    borderColor: THEME.accent,
  },
  mapTextWrap: {
    flex: 1,
  },
  mapName: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '700',
  },
  mapPath: {
    color: THEME.textMuted,
    fontSize: 10,
    marginTop: 1,
  },
  primaryBtn: {
    backgroundColor: THEME.accent,
    borderRadius: THEME.radiusSm,
    alignItems: 'center',
    justifyContent: 'center',
    paddingVertical: 9,
    paddingHorizontal: 14,
  },
  saveBtn: {
    backgroundColor: THEME.ok,
  },
  launchBtn: {
    marginTop: 2,
  },
  primaryBtnText: {
    color: '#06121A',
    fontSize: 12,
    fontWeight: '800',
  },
  disabledBtn: {
    opacity: 0.45,
  },
  pressed: {
    opacity: 0.72,
  },
});
