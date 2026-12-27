import React, { useMemo, useState } from 'react';
import {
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
import { composePose2D } from '../../utils/attitude';
import type { NavState, NavWaypoint } from '../../types/ros';
import { THEME } from '../../theme';

const ACTIVE_NAV_STATES = new Set<NavState>(['planning', 'navigating', 'replanning', 'paused']);

const NAV_STATE_LABELS: Record<NavState, string> = {
  idle: '空闲',
  planning: '规划路径',
  navigating: '导航中',
  replanning: '绕障重规划',
  paused: '已暂停',
  succeeded: '已到达',
  failed: '导航失败',
  canceled: '已取消',
};

function radToDeg(rad: number): number {
  return (rad * 180) / Math.PI;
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

export const NavWaypointsTab: React.FC = () => {
  const connectionState = useRobotStore((s) => s.connectionState);
  const eStopLocked = useRobotStore((s) => s.eStopLocked);
  const map2d = useRobotStore((s) => s.map2d);
  const mapToOdom = useRobotStore((s) => s.mapToOdom);
  const velocityPose = useRobotStore((s) => s.velocity.pose);
  const navStatus = useRobotStore((s) => s.navStatus);
  const waypoints = useRobotStore((s) => s.waypoints);
  const waypointsSyncedFromRobot = useRobotStore((s) => s.waypointsSyncedFromRobot);
  const routeQueueIds = useRobotStore((s) => s.routeQueueIds);
  const routeLoop = useRobotStore((s) => s.routeLoop);

  const setMainViewport = useRobotStore((s) => s.setMainViewport);
  const closeDrawer = useRobotStore((s) => s.closeDrawer);
  const sendNavGoal = useRobotStore((s) => s.sendNavGoal);
  const sendNavRoute = useRobotStore((s) => s.sendNavRoute);
  const cancelNav = useRobotStore((s) => s.cancelNav);
  const saveWaypoint = useRobotStore((s) => s.saveWaypoint);
  const deleteWaypoint = useRobotStore((s) => s.deleteWaypoint);
  const renameWaypoint = useRobotStore((s) => s.renameWaypoint);
  const addToRouteQueue = useRobotStore((s) => s.addToRouteQueue);
  const removeFromRouteQueue = useRobotStore((s) => s.removeFromRouteQueue);
  const clearRouteQueue = useRobotStore((s) => s.clearRouteQueue);
  const setRouteLoop = useRobotStore((s) => s.setRouteLoop);
  const showToast = useRobotStore((s) => s.showToast);

  const [markName, setMarkName] = useState('');
  const [editingId, setEditingId] = useState<string | null>(null);
  const [editingName, setEditingName] = useState('');

  const isConnected = connectionState === 'connected';
  const canNavigate = isConnected && !eStopLocked;
  const isNavActive = navStatus !== null && ACTIVE_NAV_STATES.has(navStatus.state);

  const mapReady = Boolean(navStatus?.map_ready || map2d.imageUri);
  const mapTopicLabel = navStatus?.map_topic || map2d.sourceTopic || null;
  const tfReady = Boolean(navStatus?.tf_ready || mapToOdom !== null);

  const canSaveCurrentPose = mapToOdom !== null;
  const currentPose = useMemo(
    () => composePose2D(mapToOdom, velocityPose),
    [mapToOdom, velocityPose],
  );

  const waypointById = useMemo(() => {
    const m = new Map<string, NavWaypoint>();
    for (const wp of waypoints) {
      m.set(wp.id, wp);
    }
    return m;
  }, [waypoints]);

  const resolvedQueue = useMemo(
    () =>
      routeQueueIds
        .map((id, queueIndex) => {
          const wp = waypointById.get(id);
          return wp ? { wp, queueIndex } : null;
        })
        .filter((item): item is { wp: NavWaypoint; queueIndex: number } => item !== null),
    [routeQueueIds, waypointById],
  );

  const handleOpenMapViewport = () => {
    triggerHaptic('light');
    setMainViewport('map2d');
    closeDrawer();
  };

  const handleMarkCurrentPose = () => {
    if (!canSaveCurrentPose) {
      showToast('等待 map→odom 定位就绪后可标记当前位置', 'warn');
      return;
    }
    const trimmed = markName.trim();
    if (!trimmed) {
      showToast('请输入当前点位名称', 'warn');
      return;
    }
    triggerHaptic('light');
    saveWaypoint(trimmed, currentPose);
    setMarkName('');
  };

  const handleSendSingleGoal = (wp: NavWaypoint) => {
    if (!canNavigate) {
      showToast(eStopLocked ? '急停锁定中，请先解除急停' : '请先连接机器人', 'warn');
      return;
    }
    triggerHaptic('light');
    sendNavGoal({ x: wp.x, y: wp.y, yaw: wp.yaw }, wp.name);
  };

  const handleStartRename = (wp: NavWaypoint) => {
    setEditingId(wp.id);
    setEditingName(wp.name);
  };

  const handleCommitRename = () => {
    if (!editingId) return;
    const trimmed = editingName.trim();
    if (!trimmed) {
      showToast('点位名称不能为空', 'warn');
      return;
    }
    triggerHaptic('light');
    renameWaypoint(editingId, trimmed);
    setEditingId(null);
    setEditingName('');
  };

  const handleStartTour = () => {
    if (!canNavigate) {
      showToast(eStopLocked ? '急停锁定中，请先解除急停' : '请先连接机器人', 'warn');
      return;
    }
    if (resolvedQueue.length === 0) {
      showToast('请先向巡航队列添加点位', 'warn');
      return;
    }
    triggerHaptic('light');
    sendNavRoute(
      resolvedQueue.map((item) => item.wp),
      routeLoop,
    );
  };

  const handleCancelNav = () => {
    triggerHaptic('medium');
    void cancelNav();
  };

  return (
    <View style={styles.container}>
      {eStopLocked ? (
        <View style={styles.estopWarn}>
          <Ionicons name="lock-closed" size={14} color={THEME.danger} />
          <Text style={styles.estopWarnText}>急停已锁定，自主导航指令不可发送</Text>
        </View>
      ) : null}

      {/* Section 1: Navigation Readiness & Quick Map Jump */}
      <View style={styles.card}>
        <View style={styles.cardHeaderRow}>
          <View style={styles.cardHeader}>
            <Ionicons name="compass-outline" size={15} color={THEME.accent} />
            <Text style={styles.cardTitle}>导航就绪状态</Text>
          </View>
          {navStatus ? (
            <View
              style={[
                styles.stateChip,
                isNavActive
                  ? { backgroundColor: THEME.okDim, borderColor: `${THEME.ok}77` }
                  : navStatus.state === 'failed'
                    ? { backgroundColor: THEME.dangerDim, borderColor: `${THEME.danger}77` }
                    : { backgroundColor: 'rgba(100, 116, 139, 0.2)', borderColor: THEME.border },
              ]}
            >
              <Text
                style={[
                  styles.stateChipText,
                  {
                    color: isNavActive
                      ? THEME.ok
                      : navStatus.state === 'failed'
                        ? '#FCA5A5'
                        : THEME.textSecondary,
                  },
                ]}
              >
                {NAV_STATE_LABELS[navStatus.state] ?? navStatus.state}
              </Text>
            </View>
          ) : null}
        </View>

        <View style={styles.readinessRow}>
          <View
            style={[
              styles.readyChip,
              mapReady
                ? { backgroundColor: THEME.okDim, borderColor: `${THEME.ok}66` }
                : { backgroundColor: THEME.warnDim, borderColor: `${THEME.warn}66` },
            ]}
          >
            <Ionicons
              name={mapReady ? 'checkmark-circle' : 'alert-circle'}
              size={13}
              color={mapReady ? THEME.ok : THEME.warn}
            />
            <Text style={[styles.readyText, { color: mapReady ? THEME.ok : THEME.warn }]}>
              {mapReady ? '地图就绪' : '未加载地图'}
            </Text>
            {mapTopicLabel ? (
              <Text style={styles.topicTag} numberOfLines={1}>
                {mapTopicLabel}
              </Text>
            ) : null}
          </View>

          <View
            style={[
              styles.readyChip,
              tfReady
                ? { backgroundColor: THEME.okDim, borderColor: `${THEME.ok}66` }
                : { backgroundColor: THEME.warnDim, borderColor: `${THEME.warn}66` },
            ]}
          >
            <Ionicons
              name={tfReady ? 'locate' : 'time-outline'}
              size={13}
              color={tfReady ? THEME.ok : THEME.warn}
            />
            <Text style={[styles.readyText, { color: tfReady ? THEME.ok : THEME.warn }]}>
              {tfReady ? 'TF 定位就绪' : '等待 map→odom'}
            </Text>
          </View>
        </View>

        {navStatus?.message ? (
          <Text style={styles.statusMsg} numberOfLines={2}>
            {navStatus.message}
          </Text>
        ) : null}

        <Pressable
          onPress={handleOpenMapViewport}
          style={({ pressed }) => [styles.mapJumpBtn, pressed && styles.pressed]}
        >
          <Ionicons name="map-outline" size={14} color={THEME.accent} />
          <Text style={styles.mapJumpText}>切换到地图视图 · 交互选点</Text>
          <Ionicons name="chevron-forward" size={14} color={THEME.accent} />
        </Pressable>
      </View>

      {/* Section 2: Quick Mark Current Position */}
      <View style={styles.card}>
        <View style={styles.cardHeaderRow}>
          <View style={styles.cardHeader}>
            <Ionicons name="pin-outline" size={15} color={THEME.ok} />
            <Text style={styles.cardTitle}>标记当前位置</Text>
          </View>
          <Text style={styles.poseHint}>
            {canSaveCurrentPose
              ? `(${currentPose.x.toFixed(2)}, ${currentPose.y.toFixed(2)}, ${Math.round(radToDeg(currentPose.yaw))}°)`
              : '等待 map→odom'}
          </Text>
        </View>

        <View style={styles.inlineRow}>
          <TextInput
            value={markName}
            onChangeText={setMarkName}
            placeholder="输入点位名称 (如 客厅 / 充电点)"
            placeholderTextColor={THEME.textMuted}
            style={styles.textInput}
          />
          <Pressable
            onPress={handleMarkCurrentPose}
            disabled={!canSaveCurrentPose}
            style={({ pressed }) => [
              styles.saveHereBtn,
              pressed && styles.pressed,
              !canSaveCurrentPose && styles.disabled,
            ]}
          >
            <Text style={styles.saveHereText}>保存当前点</Text>
          </Pressable>
        </View>
        {!canSaveCurrentPose ? (
          <Text style={styles.tfWaitHint}>等待 map→odom 定位就绪后可标记当前位置</Text>
        ) : null}
      </View>

      {/* Section 3: Saved Waypoints List */}
      <View style={styles.sectionHeaderRow}>
        <Text style={styles.sectionTitle}>已保存点位 ({waypoints.length})</Text>
        <View
          style={[
            styles.syncBadge,
            waypointsSyncedFromRobot
              ? { backgroundColor: THEME.okDim, borderColor: `${THEME.ok}66` }
              : { backgroundColor: 'rgba(100, 116, 139, 0.2)', borderColor: THEME.border },
          ]}
        >
          <Ionicons
            name={waypointsSyncedFromRobot ? 'cloud-done-outline' : 'phone-portrait-outline'}
            size={11}
            color={waypointsSyncedFromRobot ? THEME.ok : THEME.textSecondary}
          />
          <Text
            style={[
              styles.syncBadgeText,
              { color: waypointsSyncedFromRobot ? THEME.ok : THEME.textSecondary },
            ]}
          >
            {waypointsSyncedFromRobot ? '机器人同步' : '本地缓存'}
          </Text>
        </View>
      </View>

      <View style={styles.waypointList}>
        {waypoints.length === 0 ? (
          <View style={styles.emptyCard}>
            <Text style={styles.emptyText}>
              暂无点位。可点击上方「保存当前点」，或在地图视图切换至「设点」模式点击地图添加。
            </Text>
          </View>
        ) : (
          waypoints.map((wp) => {
            const isEditing = editingId === wp.id;
            return (
              <View key={wp.id} style={styles.wpCard}>
                {isEditing ? (
                  <View style={styles.inlineRow}>
                    <TextInput
                      value={editingName}
                      onChangeText={setEditingName}
                      placeholder="新名称"
                      placeholderTextColor={THEME.textMuted}
                      autoFocus
                      style={styles.textInput}
                    />
                    <Pressable
                      onPress={handleCommitRename}
                      style={({ pressed }) => [styles.smallPrimaryBtn, pressed && styles.pressed]}
                    >
                      <Text style={styles.smallPrimaryText}>保存</Text>
                    </Pressable>
                    <Pressable
                      onPress={() => {
                        setEditingId(null);
                        setEditingName('');
                      }}
                      style={({ pressed }) => [styles.smallGhostBtn, pressed && styles.pressed]}
                    >
                      <Text style={styles.smallGhostText}>取消</Text>
                    </Pressable>
                  </View>
                ) : (
                  <>
                    <View style={styles.wpTopRow}>
                      <View style={styles.wpNameWrap}>
                        <Ionicons name="location" size={14} color={THEME.accent} />
                        <Text numberOfLines={1} style={styles.wpName}>
                          {wp.name}
                        </Text>
                      </View>
                      <Text style={styles.wpCoords}>
                        ({wp.x.toFixed(2)}, {wp.y.toFixed(2)}, {Math.round(radToDeg(wp.yaw))}°)
                      </Text>
                    </View>

                    <View style={styles.wpActions}>
                      <Pressable
                        onPress={() => handleSendSingleGoal(wp)}
                        disabled={!canNavigate}
                        style={({ pressed }) => [
                          styles.wpGoBtn,
                          pressed && styles.pressed,
                          !canNavigate && styles.disabled,
                        ]}
                      >
                        <Ionicons name="navigate" size={12} color="#06121A" />
                        <Text style={styles.wpGoText}>出发</Text>
                      </Pressable>

                      <Pressable
                        onPress={() => {
                          triggerHaptic('light');
                          addToRouteQueue(wp.id);
                        }}
                        style={({ pressed }) => [styles.wpQueueBtn, pressed && styles.pressed]}
                      >
                        <Ionicons name="add" size={13} color={THEME.accent} />
                        <Text style={styles.wpQueueText}>队列</Text>
                      </Pressable>

                      <View style={styles.wpSpacer} />

                      <Pressable
                        onPress={() => handleStartRename(wp)}
                        hitSlop={6}
                        accessibilityLabel="重命名点位"
                        style={({ pressed }) => [styles.iconActionBtn, pressed && styles.pressed]}
                      >
                        <Ionicons name="pencil-outline" size={14} color={THEME.textSecondary} />
                      </Pressable>

                      <Pressable
                        onPress={() => {
                          triggerHaptic('light');
                          deleteWaypoint(wp.id);
                        }}
                        hitSlop={6}
                        accessibilityLabel="删除点位"
                        style={({ pressed }) => [
                          styles.iconActionBtn,
                          styles.deleteIconBtn,
                          pressed && styles.pressed,
                        ]}
                      >
                        <Ionicons name="trash-outline" size={14} color={THEME.danger} />
                      </Pressable>
                    </View>
                  </>
                )}
              </View>
            );
          })
        )}
      </View>

      {/* Section 4: Multi-Waypoint Tour Queue */}
      <View style={styles.card}>
        <View style={styles.cardHeaderRow}>
          <View style={styles.cardHeader}>
            <Ionicons name="git-branch-outline" size={15} color={THEME.warn} />
            <Text style={styles.cardTitle}>多点巡航队列 ({resolvedQueue.length})</Text>
          </View>
          <View style={styles.loopRow}>
            <Text style={styles.loopLabel}>循环巡航</Text>
            <Switch
              value={routeLoop}
              onValueChange={setRouteLoop}
              trackColor={{ false: '#334155', true: THEME.accentDim }}
              thumbColor={routeLoop ? THEME.accent : '#94A3B8'}
            />
          </View>
        </View>

        {resolvedQueue.length === 0 ? (
          <Text style={styles.emptyQueueText}>
            点击上方点位的「+队列」按顺序编排多点巡航路线
          </Text>
        ) : (
          <View style={styles.queueChipsWrap}>
            {resolvedQueue.map(({ wp, queueIndex }, displayIdx) => (
              <View key={`${wp.id}-${queueIndex}`} style={styles.queueChip}>
                <View style={styles.queueBadge}>
                  <Text style={styles.queueBadgeText}>{displayIdx + 1}</Text>
                </View>
                <Text numberOfLines={1} style={styles.queueChipText}>
                  {wp.name}
                </Text>
                <Pressable
                  onPress={() => {
                    triggerHaptic('light');
                    removeFromRouteQueue(queueIndex);
                  }}
                  hitSlop={6}
                >
                  <Ionicons name="close-circle" size={14} color={THEME.textSecondary} />
                </Pressable>
              </View>
            ))}
          </View>
        )}

        <View style={styles.tourActionRow}>
          <Pressable
            onPress={handleStartTour}
            disabled={!canNavigate || resolvedQueue.length === 0}
            style={({ pressed }) => [
              styles.startTourBtn,
              pressed && styles.pressed,
              (!canNavigate || resolvedQueue.length === 0) && styles.disabled,
            ]}
          >
            <Ionicons name="play" size={14} color="#06121A" />
            <Text style={styles.startTourText}>开始多点巡航</Text>
          </Pressable>

          <Pressable
            onPress={() => {
              triggerHaptic('light');
              clearRouteQueue();
            }}
            disabled={resolvedQueue.length === 0}
            style={({ pressed }) => [
              styles.clearQueueBtn,
              pressed && styles.pressed,
              resolvedQueue.length === 0 && styles.disabled,
            ]}
          >
            <Text style={styles.clearQueueText}>清空</Text>
          </Pressable>
        </View>

        {isNavActive ? (
          <Pressable
            onPress={handleCancelNav}
            style={({ pressed }) => [styles.cancelNavBtn, pressed && styles.pressed]}
          >
            <Ionicons name="stop-circle-outline" size={15} color="#FFFFFF" />
            <Text style={styles.cancelNavText}>取消当前导航</Text>
          </Pressable>
        ) : null}
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    gap: 12,
    paddingBottom: 16,
  },
  estopWarn: {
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
  estopWarnText: {
    color: '#FCA5A5',
    fontSize: 11,
    fontWeight: '700',
  },
  card: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    padding: 11,
    gap: 9,
  },
  cardHeaderRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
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
  stateChip: {
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
    paddingHorizontal: 8,
    paddingVertical: 2,
  },
  stateChipText: {
    fontSize: 10,
    fontWeight: '700',
  },
  readinessRow: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 6,
  },
  readyChip: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    borderWidth: 1,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 8,
    paddingVertical: 5,
    maxWidth: '100%',
  },
  readyText: {
    fontSize: 11,
    fontWeight: '700',
  },
  topicTag: {
    color: THEME.textSecondary,
    fontSize: 10,
    fontVariant: ['tabular-nums'],
    maxWidth: 120,
  },
  statusMsg: {
    color: THEME.textSecondary,
    fontSize: 11,
    lineHeight: 15,
  },
  mapJumpBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    backgroundColor: THEME.accentDim,
    borderWidth: 1,
    borderColor: `${THEME.accent}77`,
    borderRadius: THEME.radiusSm,
    paddingVertical: 8,
  },
  mapJumpText: {
    color: THEME.accent,
    fontSize: 12,
    fontWeight: '700',
  },
  poseHint: {
    color: THEME.textSecondary,
    fontSize: 10,
    fontWeight: '600',
    fontVariant: ['tabular-nums'],
  },
  tfWaitHint: {
    color: THEME.warn,
    fontSize: 10,
    fontWeight: '600',
  },
  inlineRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 7,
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
  saveHereBtn: {
    backgroundColor: THEME.ok,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 11,
    paddingVertical: 9,
  },
  saveHereText: {
    color: '#052E16',
    fontSize: 11,
    fontWeight: '800',
  },
  sectionHeaderRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  sectionTitle: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  syncBadge: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    borderWidth: 1,
    borderRadius: THEME.radiusPill,
    paddingHorizontal: 7,
    paddingVertical: 2,
  },
  syncBadgeText: {
    fontSize: 10,
    fontWeight: '700',
  },
  waypointList: {
    gap: 7,
  },
  emptyCard: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    padding: 12,
  },
  emptyText: {
    color: THEME.textMuted,
    fontSize: 11,
    lineHeight: 16,
    textAlign: 'center',
  },
  wpCard: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    padding: 10,
    gap: 8,
  },
  wpTopRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    gap: 8,
  },
  wpNameWrap: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    flex: 1,
  },
  wpName: {
    color: THEME.text,
    fontSize: 13,
    fontWeight: '700',
    flexShrink: 1,
  },
  wpCoords: {
    color: THEME.textSecondary,
    fontSize: 10,
    fontVariant: ['tabular-nums'],
  },
  wpActions: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  wpGoBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 4,
    backgroundColor: THEME.accent,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 6,
  },
  wpGoText: {
    color: '#06121A',
    fontSize: 11,
    fontWeight: '800',
  },
  wpQueueBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 2,
    backgroundColor: THEME.accentDim,
    borderWidth: 1,
    borderColor: `${THEME.accent}66`,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 9,
    paddingVertical: 5,
  },
  wpQueueText: {
    color: THEME.accent,
    fontSize: 11,
    fontWeight: '700',
  },
  wpSpacer: {
    flex: 1,
  },
  iconActionBtn: {
    padding: 6,
    borderRadius: THEME.radiusSm,
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
  },
  deleteIconBtn: {
    backgroundColor: THEME.dangerDim,
    borderColor: `${THEME.danger}55`,
  },
  smallPrimaryBtn: {
    backgroundColor: THEME.accent,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 10,
    paddingVertical: 8,
  },
  smallPrimaryText: {
    color: '#06121A',
    fontSize: 11,
    fontWeight: '800',
  },
  smallGhostBtn: {
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 9,
    paddingVertical: 8,
  },
  smallGhostText: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '600',
  },
  loopRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  loopLabel: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '600',
  },
  emptyQueueText: {
    color: THEME.textMuted,
    fontSize: 11,
    textAlign: 'center',
    paddingVertical: 6,
  },
  queueChipsWrap: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 6,
  },
  queueChip: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: `${THEME.warn}66`,
    borderRadius: THEME.radiusPill,
    paddingLeft: 4,
    paddingRight: 7,
    paddingVertical: 4,
    maxWidth: 160,
  },
  queueBadge: {
    width: 18,
    height: 18,
    borderRadius: 9,
    backgroundColor: THEME.warn,
    alignItems: 'center',
    justifyContent: 'center',
  },
  queueBadgeText: {
    color: '#1C1917',
    fontSize: 10,
    fontWeight: '800',
  },
  queueChipText: {
    color: THEME.text,
    fontSize: 11,
    fontWeight: '700',
    flexShrink: 1,
  },
  tourActionRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
  },
  startTourBtn: {
    flex: 1,
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    backgroundColor: THEME.accent,
    borderRadius: THEME.radiusSm,
    paddingVertical: 9,
  },
  startTourText: {
    color: '#06121A',
    fontSize: 12,
    fontWeight: '800',
  },
  clearQueueBtn: {
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 12,
    paddingVertical: 9,
  },
  clearQueueText: {
    color: THEME.textSecondary,
    fontSize: 12,
    fontWeight: '700',
  },
  cancelNavBtn: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
    backgroundColor: THEME.danger,
    borderRadius: THEME.radiusSm,
    paddingVertical: 9,
  },
  cancelNavText: {
    color: '#FFFFFF',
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
