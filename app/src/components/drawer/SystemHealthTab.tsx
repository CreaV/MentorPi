import React, { useState } from 'react';
import { StyleSheet, Switch, Text, View } from 'react-native';
import { Ionicons } from '@expo/vector-icons';
import { useRobotStore } from '../../store/useRobotStore';
import { AttitudeHorizon } from '../AttitudeHorizon';
import type { BlockedDirection } from '../../types/ros';
import type { BatteryStatus } from '../../types/app';
import { THEME } from '../../theme';

const BLOCKED_LABELS: Record<BlockedDirection, string> = {
  front: '前方拦截',
  front_low: '前向低障',
  back: '后方拦截',
  left: '左侧拦截',
  right: '右侧拦截',
};

const THROTTLED_FLAG_LABELS: Record<string, string> = {
  undervoltage: '实时欠压',
  frequency_capped: '实时降频',
  throttled: '实时节流',
  soft_temperature_limit: '实时温控限频',
  undervoltage_occurred: '曾发生欠压',
  frequency_capped_occurred: '曾发生降频',
  throttled_occurred: '曾发生节流',
  soft_temperature_limit_occurred: '曾触发温控',
};

function getBatterySummary(state: BatteryStatus['state']): { label: string; desc: string; color: string } {
  switch (state) {
    case 'ok':
      return { label: '电量正常', desc: '2S LiPo 正常工作电压区间 (6.4V–8.4V)', color: THEME.ok };
    case 'low':
      return { label: '电量偏低', desc: '电压 ≤7.0V，建议尽快返航充电', color: THEME.warn };
    case 'critical':
      return { label: '严重欠压', desc: '电压 ≤6.6V，请立即停机充电避免过放！', color: THEME.danger };
    case 'switch_off':
      return { label: '开关未开', desc: '电压 <5.5V（典型 4.4V 寄生电压），请检查底盘电源总开关', color: THEME.warn };
    case 'absent':
      return { label: '未接电池', desc: 'STM32 报告电池未接入或采样异常', color: THEME.textSecondary };
    default:
      return { label: '等待数据', desc: '尚未收到 /battery 遥测数据', color: THEME.textMuted };
  }
}

function formatUptime(uptimeS: number | null): string {
  if (uptimeS === null || !Number.isFinite(uptimeS)) return '--';
  const totalMin = Math.floor(uptimeS / 60);
  const days = Math.floor(totalMin / 1440);
  const hours = Math.floor((totalMin % 1440) / 60);
  const mins = totalMin % 60;
  if (days > 0) return `${days}d ${hours}h ${mins}m`;
  if (hours > 0) return `${hours}h ${mins}m`;
  return `${mins}m`;
}

export const SystemHealthTab: React.FC = () => {
  const connectionState = useRobotStore((s) => s.connectionState);
  const attitude = useRobotStore((s) => s.attitude);
  const battery = useRobotStore((s) => s.battery);
  const obstacleGuardEnabled = useRobotStore((s) => s.obstacleGuardEnabled);
  const blockedDirections = useRobotStore((s) => s.blockedDirections);
  const systemHealth = useRobotStore((s) => s.systemHealth);
  const setObstacleGuard = useRobotStore((s) => s.setObstacleGuard);

  const [guardBusy, setGuardBusy] = useState(false);

  const batSummary = getBatterySummary(battery.state);
  const batPct = Math.max(0, Math.min(100, battery.percentage ?? 0));
  const isConnected = connectionState === 'connected';

  const handleToggleGuard = async (next: boolean) => {
    if (guardBusy || !isConnected) return;
    setGuardBusy(true);
    try {
      await setObstacleGuard(next);
    } finally {
      setGuardBusy(false);
    }
  };

  const ipEntries = systemHealth ? Object.entries(systemHealth.ip_addresses ?? {}) : [];
  const throttledFlags = systemHealth?.throttled_flags ?? null;

  return (
    <View style={styles.container}>
      {/* Live Attitude Horizon (full detail view) */}
      <View style={styles.card}>
        <View style={styles.cardHeader}>
          <Ionicons name="compass-outline" size={15} color={THEME.accent} />
          <Text style={styles.cardTitle}>机身姿态 (IMU)</Text>
        </View>
        <View style={styles.horizonWrap}>
          <AttitudeHorizon attitude={attitude} compact={false} />
        </View>
      </View>

      {/* STM32 2S Battery Card */}
      <View style={styles.card}>
        <View style={styles.cardHeaderRow}>
          <View style={styles.cardHeader}>
            <Ionicons name="battery-charging-outline" size={15} color={batSummary.color} />
            <Text style={styles.cardTitle}>STM32 底盘电池 (2S LiPo)</Text>
          </View>
          <View style={[styles.badge, { borderColor: `${batSummary.color}88`, backgroundColor: `${batSummary.color}22` }]}>
            <Text style={[styles.badgeText, { color: batSummary.color }]}>{batSummary.label}</Text>
          </View>
        </View>

        <View style={styles.batMainRow}>
          <Text style={styles.batVoltage}>
            {battery.voltage !== null ? `${battery.voltage.toFixed(2)} V` : '--.-- V'}
          </Text>
          <Text style={styles.batPct}>
            {battery.percentage !== null ? `${Math.round(batPct)}%` : '--%'}
          </Text>
        </View>

        <View style={styles.progressTrack}>
          <View style={[styles.progressFill, { width: `${batPct}%`, backgroundColor: batSummary.color }]} />
        </View>
        <Text style={styles.descText}>{batSummary.desc}</Text>
      </View>

      {/* Obstacle Guard Card */}
      <View style={styles.card}>
        <View style={styles.cardHeaderRow}>
          <View style={styles.cardHeader}>
            <Ionicons name="shield-checkmark-outline" size={15} color={THEME.accent} />
            <Text style={styles.cardTitle}>激光避障兜底 (obstacle_guard)</Text>
          </View>
          <Switch
            value={obstacleGuardEnabled ?? false}
            onValueChange={(val) => void handleToggleGuard(val)}
            disabled={!isConnected || guardBusy}
            trackColor={{ false: '#334155', true: THEME.okDim }}
            thumbColor={obstacleGuardEnabled ? THEME.ok : '#94A3B8'}
          />
        </View>

        <Text style={styles.descText}>
          状态：{obstacleGuardEnabled === null ? '未知' : obstacleGuardEnabled ? '已启用（动态热更新）' : '已关闭'}
        </Text>

        <View style={styles.tagRow}>
          {blockedDirections.length === 0 ? (
            <View style={[styles.tagChip, { backgroundColor: THEME.okDim, borderColor: `${THEME.ok}66` }]}>
              <Text style={[styles.tagText, { color: THEME.ok }]}>当前无阻挡</Text>
            </View>
          ) : (
            blockedDirections.map((dir) => (
              <View
                key={dir}
                style={[styles.tagChip, { backgroundColor: THEME.dangerDim, borderColor: THEME.danger }]}
              >
                <Text style={[styles.tagText, { color: '#FCA5A5' }]}>
                  {BLOCKED_LABELS[dir] ?? dir}
                </Text>
              </View>
            ))
          )}
        </View>
      </View>

      {/* Raspberry Pi 5 System Health Card */}
      <View style={styles.card}>
        <View style={styles.cardHeaderRow}>
          <View style={styles.cardHeader}>
            <Ionicons name="hardware-chip-outline" size={15} color={THEME.accent} />
            <Text style={styles.cardTitle}>Raspberry Pi 5 系统健康</Text>
          </View>
          {systemHealth ? (
            <Text style={styles.hostMeta}>
              {systemHealth.hostname} · {formatUptime(systemHealth.uptime_s)}
            </Text>
          ) : null}
        </View>

        {systemHealth === null ? (
          <View style={styles.infoBox}>
            <Ionicons name="information-circle-outline" size={16} color={THEME.accent} />
            <Text style={styles.infoBoxText}>
              未检测到 `/system/health`（Pi 端尚未部署健康节点，核心遥控功能不受影响）
            </Text>
          </View>
        ) : (
          <View style={styles.healthBody}>
            <View style={styles.metricGrid}>
              <View style={styles.metricCell}>
                <Text style={styles.metricLabel}>CPU / 1m 负载</Text>
                <Text style={styles.metricValue}>
                  {systemHealth.cpu_percent !== null ? `${systemHealth.cpu_percent.toFixed(0)}%` : '--%'} ·{' '}
                  {systemHealth.load_1m !== null ? systemHealth.load_1m.toFixed(2) : '--'}
                </Text>
              </View>
              <View style={styles.metricCell}>
                <Text style={styles.metricLabel}>内存 RAM</Text>
                <Text style={styles.metricValue}>
                  {systemHealth.mem_used_mb !== null && systemHealth.mem_total_mb !== null
                    ? `${systemHealth.mem_used_mb}/${systemHealth.mem_total_mb}MB`
                    : '--'}
                  {systemHealth.mem_percent !== null ? ` (${Math.round(systemHealth.mem_percent)}%)` : ''}
                </Text>
              </View>
              <View style={styles.metricCell}>
                <Text style={styles.metricLabel}>SoC 温度</Text>
                <Text
                  style={[
                    styles.metricValue,
                    systemHealth.soc_temp_c !== null && systemHealth.soc_temp_c >= 80
                      ? { color: THEME.danger }
                      : systemHealth.soc_temp_c !== null && systemHealth.soc_temp_c >= 70
                        ? { color: THEME.warn }
                        : null,
                  ]}
                >
                  {systemHealth.soc_temp_c !== null ? `${systemHealth.soc_temp_c.toFixed(1)} °C` : '-- °C'}
                </Text>
              </View>
              <View style={styles.metricCell}>
                <Text style={styles.metricLabel}>PMIC EXT5V_V</Text>
                <Text
                  style={[
                    styles.metricValue,
                    systemHealth.ext5v_v !== null && systemHealth.ext5v_v < 4.65
                      ? { color: THEME.danger }
                      : systemHealth.ext5v_v !== null && systemHealth.ext5v_v < 4.85
                        ? { color: THEME.warn }
                        : { color: THEME.ok },
                  ]}
                >
                  {systemHealth.ext5v_v !== null ? `${systemHealth.ext5v_v.toFixed(2)} V` : '-- V'}
                </Text>
              </View>
              <View style={styles.metricCell}>
                <Text style={styles.metricLabel}>节流状态</Text>
                <Text style={styles.metricValue}>{systemHealth.throttled_hex ?? '--'}</Text>
              </View>
              <View style={styles.metricCell}>
                <Text style={styles.metricLabel}>
                  Wi-Fi ({systemHealth.wifi_iface ?? 'wlan0'})
                </Text>
                <Text style={styles.metricValue}>
                  {systemHealth.wifi_rssi_dbm !== null ? `${systemHealth.wifi_rssi_dbm} dBm` : '--'}
                </Text>
              </View>
            </View>

            {/* Throttled warning flag chips */}
            {throttledFlags === null ? (
              <View style={styles.tagRow}>
                <View style={[styles.tagChip, { backgroundColor: THEME.warnDim, borderColor: `${THEME.warn}66` }]}>
                  <Text style={[styles.tagText, { color: THEME.warn }]}>节流状态未知 (读取失败)</Text>
                </View>
              </View>
            ) : throttledFlags.length > 0 ? (
              <View style={styles.tagRow}>
                {throttledFlags.map((flag) => {
                  const isActive = !flag.endsWith('_occurred');
                  return (
                    <View
                      key={flag}
                      style={[
                        styles.tagChip,
                        isActive
                          ? { backgroundColor: THEME.dangerDim, borderColor: THEME.danger }
                          : { backgroundColor: THEME.warnDim, borderColor: `${THEME.warn}88` },
                      ]}
                    >
                      <Text style={[styles.tagText, { color: isActive ? '#FCA5A5' : THEME.warn }]}>
                        {THROTTLED_FLAG_LABELS[flag] ?? flag}
                      </Text>
                    </View>
                  );
                })}
              </View>
            ) : (
              <View style={styles.tagRow}>
                <View style={[styles.tagChip, { backgroundColor: THEME.okDim, borderColor: `${THEME.ok}66` }]}>
                  <Text style={[styles.tagText, { color: THEME.ok }]}>供电与温控正常 (0x0)</Text>
                </View>
              </View>
            )}

            {/* IP map */}
            {ipEntries.length > 0 ? (
              <View style={styles.ipSection}>
                <Text style={styles.metricLabel}>网络接口 IP</Text>
                <View style={styles.tagRow}>
                  {ipEntries.map(([iface, ip]) => (
                    <View key={iface} style={styles.ipChip}>
                      <Text style={styles.ipText}>
                        {iface}: {ip}
                      </Text>
                    </View>
                  ))}
                </View>
              </View>
            ) : null}
          </View>
        )}
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    gap: 12,
    paddingBottom: 16,
  },
  card: {
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusMd,
    padding: 11,
    gap: 8,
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
  horizonWrap: {
    minHeight: 156,
  },
  badge: {
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
    paddingHorizontal: 8,
    paddingVertical: 2,
  },
  badgeText: {
    fontSize: 10,
    fontWeight: '700',
  },
  batMainRow: {
    flexDirection: 'row',
    alignItems: 'baseline',
    justifyContent: 'space-between',
  },
  batVoltage: {
    color: THEME.text,
    fontSize: 20,
    fontWeight: '800',
    fontVariant: ['tabular-nums'],
  },
  batPct: {
    color: THEME.textSecondary,
    fontSize: 13,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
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
  descText: {
    color: THEME.textSecondary,
    fontSize: 11,
    lineHeight: 15,
  },
  tagRow: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 6,
  },
  tagChip: {
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
    paddingHorizontal: 8,
    paddingVertical: 3,
  },
  tagText: {
    fontSize: 10,
    fontWeight: '700',
  },
  hostMeta: {
    color: THEME.textMuted,
    fontSize: 10,
    fontVariant: ['tabular-nums'],
  },
  infoBox: {
    flexDirection: 'row',
    alignItems: 'flex-start',
    gap: 8,
    backgroundColor: THEME.accentDim,
    borderWidth: 1,
    borderColor: `${THEME.accent}55`,
    borderRadius: THEME.radiusSm,
    padding: 9,
  },
  infoBoxText: {
    flex: 1,
    color: THEME.text,
    fontSize: 11,
    lineHeight: 16,
  },
  healthBody: {
    gap: 8,
  },
  metricGrid: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: 6,
  },
  metricCell: {
    width: '48.5%',
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    padding: 8,
    gap: 2,
  },
  metricLabel: {
    color: THEME.textMuted,
    fontSize: 10,
    fontWeight: '600',
  },
  metricValue: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '700',
    fontVariant: ['tabular-nums'],
  },
  ipSection: {
    gap: 5,
  },
  ipChip: {
    backgroundColor: THEME.bg,
    borderWidth: 1,
    borderColor: THEME.border,
    borderRadius: THEME.radiusSm,
    paddingHorizontal: 8,
    paddingVertical: 4,
  },
  ipText: {
    color: THEME.textSecondary,
    fontSize: 10,
    fontWeight: '600',
    fontVariant: ['tabular-nums'],
  },
});
