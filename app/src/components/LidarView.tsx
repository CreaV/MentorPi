import React, { useContext, useMemo, useState } from 'react';
import { LayoutChangeEvent, Platform, StyleSheet, Text, View } from 'react-native';
import { SafeAreaInsetsContext } from 'react-native-safe-area-context';
import Svg, {
  Circle,
  G,
  Line,
  Path,
  Polygon,
  Rect,
  Text as SvgText,
} from 'react-native-svg';
import { THEME } from '../theme';
import type { LidarViewProps } from '../types/components';

const VIEW_SIZE = 360;
const CX = VIEW_SIZE / 2;
const CY = VIEW_SIZE / 2;
const OUTER_RADIUS = 158;
const MAX_RANGE_M = 3.0;
const PX_PER_METER = OUTER_RADIUS / MAX_RANGE_M;

const STOP_ZONE_M = 0.3;
const SLOW_ZONE_M = 0.6;
const MID_RING_M = 1.5;

const DOT_RED_THRESHOLD_M = 0.35;
const DOT_AMBER_THRESHOLD_M = 0.65;

const MONO_FONT = Platform.select({ ios: 'Menlo', android: 'monospace', default: 'monospace' });

function polarToCartesian(cx: number, cy: number, radius: number, angleDeg: number) {
  const rad = (angleDeg * Math.PI) / 180;
  return {
    x: cx + radius * Math.cos(rad),
    y: cy + radius * Math.sin(rad),
  };
}

function describeSectorWedge(
  cx: number,
  cy: number,
  innerR: number,
  outerR: number,
  startDeg: number,
  endDeg: number,
): string {
  const outerStart = polarToCartesian(cx, cy, outerR, startDeg);
  const outerEnd = polarToCartesian(cx, cy, outerR, endDeg);
  const innerEnd = polarToCartesian(cx, cy, innerR, endDeg);
  const innerStart = polarToCartesian(cx, cy, innerR, startDeg);
  const largeArc = endDeg - startDeg > 180 ? 1 : 0;

  return [
    `M ${outerStart.x.toFixed(2)} ${outerStart.y.toFixed(2)}`,
    `A ${outerR.toFixed(2)} ${outerR.toFixed(2)} 0 ${largeArc} 1 ${outerEnd.x.toFixed(2)} ${outerEnd.y.toFixed(2)}`,
    `L ${innerEnd.x.toFixed(2)} ${innerEnd.y.toFixed(2)}`,
    `A ${innerR.toFixed(2)} ${innerR.toFixed(2)} 0 ${largeArc} 0 ${innerStart.x.toFixed(2)} ${innerStart.y.toFixed(2)}`,
    'Z',
  ].join(' ');
}

function describeArc(
  cx: number,
  cy: number,
  radius: number,
  startDeg: number,
  endDeg: number,
): string {
  const start = polarToCartesian(cx, cy, radius, startDeg);
  const end = polarToCartesian(cx, cy, radius, endDeg);
  const largeArc = endDeg - startDeg > 180 ? 1 : 0;
  return `M ${start.x.toFixed(2)} ${start.y.toFixed(2)} A ${radius.toFixed(2)} ${radius.toFixed(2)} 0 ${largeArc} 1 ${end.x.toFixed(2)} ${end.y.toFixed(2)}`;
}

function formatSectorDistance(dist: number): string {
  if (!Number.isFinite(dist) || dist <= 0 || dist > 20) {
    return '--';
  }
  return `${dist.toFixed(2)}m`;
}

function getSectorSeverity(dist: number, blocked: boolean): 'danger' | 'warn' | 'normal' {
  if (blocked || (Number.isFinite(dist) && dist < DOT_RED_THRESHOLD_M)) {
    return 'danger';
  }
  if (Number.isFinite(dist) && dist < DOT_AMBER_THRESHOLD_M) {
    return 'warn';
  }
  return 'normal';
}

export function LidarView({
  lidar,
  blockedDirections,
  compact = false,
}: LidarViewProps) {
  const insets = useContext(SafeAreaInsetsContext) ?? { top: 0, bottom: 0, left: 0, right: 0 };
  const [layout, setLayout] = useState({ width: 0, height: 0 });

  const handleLayout = (e: LayoutChangeEvent) => {
    const { width, height } = e.nativeEvent.layout;
    if (Math.abs(width - layout.width) > 1 || Math.abs(height - layout.height) > 1) {
      setLayout({ width, height });
    }
  };

  const frontLowBlocked = blockedDirections.includes('front_low');
  const sectorBlocked = useMemo(
    () => ({
      front: blockedDirections.includes('front') || frontLowBlocked,
      back: blockedDirections.includes('back'),
      left: blockedDirections.includes('left'),
      right: blockedDirections.includes('right'),
    }),
    [blockedDirections, frontLowBlocked],
  );

  // Batch points by color into 3 SVG paths for silky-smooth 60fps mobile rendering
  const { redPath, amberPath, cyanPath, renderedCount } = useMemo(() => {
    const redParts: string[] = [];
    const amberParts: string[] = [];
    const cyanParts: string[] = [];
    let count = 0;

    for (let i = 0; i < lidar.points.length; i += 1) {
      const pt = lidar.points[i];
      if (!Number.isFinite(pt.r) || !Number.isFinite(pt.x) || !Number.isFinite(pt.y)) {
        continue;
      }
      if (pt.r <= 0.02 || pt.r > MAX_RANGE_M) {
        continue;
      }

      // REP-103: +x forward -> UP (-y screen), +y left -> LEFT (-x screen)
      const sx = CX - pt.y * PX_PER_METER;
      const sy = CY - pt.x * PX_PER_METER;
      const cmd = `M${sx.toFixed(1)},${sy.toFixed(1)}l0.1,0`;
      count += 1;

      if (pt.r < DOT_RED_THRESHOLD_M) {
        redParts.push(cmd);
      } else if (pt.r < DOT_AMBER_THRESHOLD_M) {
        amberParts.push(cmd);
      } else {
        cyanParts.push(cmd);
      }
    }

    return {
      redPath: redParts.join(' '),
      amberPath: amberParts.join(' '),
      cyanPath: cyanParts.join(' '),
      renderedCount: count,
    };
  }, [lidar.points]);

  const sectorWedges = useMemo(() => {
    const innerR = 0.16 * PX_PER_METER;
    const outerR = 1.15 * PX_PER_METER;
    const slowR = SLOW_ZONE_M * PX_PER_METER;
    const stopR = STOP_ZONE_M * PX_PER_METER;
    return {
      front: {
        wedge: describeSectorWedge(CX, CY, innerR, outerR, -135, -45),
        arcOuter: describeArc(CX, CY, slowR, -135, -45),
        arcInner: describeArc(CX, CY, stopR, -135, -45),
      },
      right: {
        wedge: describeSectorWedge(CX, CY, innerR, outerR, -45, 45),
        arcOuter: describeArc(CX, CY, slowR, -45, 45),
        arcInner: describeArc(CX, CY, stopR, -45, 45),
      },
      back: {
        wedge: describeSectorWedge(CX, CY, innerR, outerR, 45, 135),
        arcOuter: describeArc(CX, CY, slowR, 45, 135),
        arcInner: describeArc(CX, CY, stopR, 45, 135),
      },
      left: {
        wedge: describeSectorWedge(CX, CY, innerR, outerR, 135, 225),
        arcOuter: describeArc(CX, CY, slowR, 135, 225),
        arcInner: describeArc(CX, CY, stopR, 135, 225),
      },
    };
  }, []);

  const stopR = STOP_ZONE_M * PX_PER_METER;
  const slowR = SLOW_ZONE_M * PX_PER_METER;
  const midR = MID_RING_M * PX_PER_METER;
  const diagOffset = OUTER_RADIUS * Math.SQRT1_2;
  const dotStroke = compact ? 5.5 : 3.6;

  // Compute responsive square radar size in full mode to avoid top HUD & bottom PiP/joysticks
  const topClear = Math.max(insets.top, 6) + 58;
  const bottomClear = Math.max(insets.bottom, 8) + 64;
  const sideClear = Math.max(insets.left, insets.right, 12) + 12;

  const radarPixelSize = compact
    ? undefined
    : layout.width > 0 && layout.height > 0
      ? Math.max(
          150,
          Math.min(
            layout.width - sideClear * 2 - 168,
            layout.height - topClear - bottomClear - 56,
          ),
        )
      : 220;

  const radarSvg = (
    <Svg
      width={compact ? '100%' : radarPixelSize}
      height={compact ? '100%' : radarPixelSize}
      viewBox={`0 0 ${VIEW_SIZE} ${VIEW_SIZE}`}
      preserveAspectRatio="xMidYMid meet"
    >
      {/* Radar disc background */}
      <Circle cx={CX} cy={CY} r={OUTER_RADIUS} fill="#0D141F" />

      {/* 4-sector 90° diagonal dividers */}
      <Line
        x1={CX - diagOffset}
        y1={CY - diagOffset}
        x2={CX + diagOffset}
        y2={CY + diagOffset}
        stroke="rgba(148, 163, 184, 0.14)"
        strokeWidth={1}
        strokeDasharray="4,4"
      />
      <Line
        x1={CX - diagOffset}
        y1={CY + diagOffset}
        x2={CX + diagOffset}
        y2={CY - diagOffset}
        stroke="rgba(148, 163, 184, 0.14)"
        strokeWidth={1}
        strokeDasharray="4,4"
      />

      {/* Forward / lateral axes */}
      <Line
        x1={CX}
        y1={CY - OUTER_RADIUS}
        x2={CX}
        y2={CY + OUTER_RADIUS}
        stroke="rgba(148, 163, 184, 0.1)"
        strokeWidth={1}
      />
      <Line
        x1={CX - OUTER_RADIUS}
        y1={CY}
        x2={CX + OUTER_RADIUS}
        y2={CY}
        stroke="rgba(148, 163, 184, 0.1)"
        strokeWidth={1}
      />

      {/* Blocked sector glowing red warning wedges */}
      {(['front', 'back', 'left', 'right'] as const).map((dir) =>
        sectorBlocked[dir] ? (
          <G key={dir}>
            <Path d={sectorWedges[dir].wedge} fill="rgba(239, 68, 68, 0.24)" />
            <Path
              d={sectorWedges[dir].arcOuter}
              fill="none"
              stroke={THEME.danger}
              strokeWidth={compact ? 4 : 2.8}
              strokeOpacity={0.9}
            />
            <Path
              d={sectorWedges[dir].arcInner}
              fill="none"
              stroke="#FCA5A5"
              strokeWidth={compact ? 3 : 2}
            />
          </G>
        ) : null,
      )}

      {/* Concentric range rings: 3.0m, 1.5m, 0.6m (dashed amber), 0.3m (dashed red) */}
      <Circle
        cx={CX}
        cy={CY}
        r={OUTER_RADIUS}
        fill="none"
        stroke="rgba(148, 163, 184, 0.34)"
        strokeWidth={compact ? 2 : 1.3}
      />
      <Circle
        cx={CX}
        cy={CY}
        r={midR}
        fill="none"
        stroke="rgba(148, 163, 184, 0.24)"
        strokeWidth={compact ? 1.5 : 1}
      />
      <Circle
        cx={CX}
        cy={CY}
        r={slowR}
        fill="rgba(245, 158, 11, 0.04)"
        stroke={THEME.warn}
        strokeOpacity={0.75}
        strokeWidth={compact ? 2 : 1.3}
        strokeDasharray="5,4"
      />
      <Circle
        cx={CX}
        cy={CY}
        r={stopR}
        fill="rgba(239, 68, 68, 0.08)"
        stroke={THEME.danger}
        strokeOpacity={0.85}
        strokeWidth={compact ? 2.2 : 1.4}
        strokeDasharray="4,3"
      />

      {/* Range scale labels inside full mode */}
      {!compact ? (
        <G>
          <SvgText
            x={CX + 4}
            y={CY - stopR - 3}
            fill={THEME.danger}
            fontSize={9}
            fontWeight="600"
          >
            0.3m
          </SvgText>
          <SvgText
            x={CX + 4}
            y={CY - slowR - 3}
            fill={THEME.warn}
            fontSize={9}
            fontWeight="600"
          >
            0.6m
          </SvgText>
          <SvgText
            x={CX + 4}
            y={CY - midR - 3}
            fill={THEME.textSecondary}
            fontSize={9.5}
          >
            1.5m
          </SvgText>
          <SvgText
            x={CX + 4}
            y={CY - OUTER_RADIUS + 11}
            fill={THEME.textSecondary}
            fontSize={9.5}
          >
            3.0m
          </SvgText>
        </G>
      ) : null}

      {/* Batched lidar scan dots (cyan -> amber -> red on top) */}
      {cyanPath ? (
        <Path
          d={cyanPath}
          stroke={THEME.accent}
          strokeWidth={dotStroke}
          strokeLinecap="round"
          fill="none"
        />
      ) : null}
      {amberPath ? (
        <Path
          d={amberPath}
          stroke={THEME.warn}
          strokeWidth={dotStroke + 0.5}
          strokeLinecap="round"
          fill="none"
        />
      ) : null}
      {redPath ? (
        <Path
          d={redPath}
          stroke={THEME.danger}
          strokeWidth={dotStroke + 1}
          strokeLinecap="round"
          fill="none"
        />
      ) : null}

      {/* Robot chassis rectangle + forward heading triangle */}
      <G>
        <Rect
          x={CX - 7}
          y={CY - 9}
          width={14}
          height={18}
          rx={3}
          fill="#1E293B"
          stroke={THEME.text}
          strokeWidth={1.4}
        />
        <Polygon
          points={`${CX},${CY - 15} ${CX - 5.5},${CY - 6} ${CX + 5.5},${CY - 6}`}
          fill={THEME.accent}
          stroke={THEME.bg}
          strokeWidth={0.8}
        />
        <Circle cx={CX} cy={CY + 1} r={2.2} fill={THEME.text} />
      </G>
    </Svg>
  );

  if (compact) {
    return (
      <View style={styles.compactRoot}>
        {radarSvg}
      </View>
    );
  }

  const frontSev = getSectorSeverity(lidar.sectors.front, sectorBlocked.front);
  const backSev = getSectorSeverity(lidar.sectors.back, sectorBlocked.back);
  const leftSev = getSectorSeverity(lidar.sectors.left, sectorBlocked.left);
  const rightSev = getSectorSeverity(lidar.sectors.right, sectorBlocked.right);

  return (
    <View style={styles.root} onLayout={handleLayout}>
      {/* Top-left scale & status chip */}
      <View
        style={[
          styles.infoBadge,
          {
            top: topClear,
            left: Math.max(insets.left, 12) + 4,
          },
        ]}
      >
        <View
          style={[
            styles.statusDot,
            lidar.updatedAt !== null ? styles.statusDotOk : styles.statusDotIdle,
          ]}
        />
        <Text style={styles.infoTitle}>MS200 激光雷达</Text>
        <Text style={styles.infoMeta}>量程 3.0m</Text>
        <Text style={styles.infoMeta}>
          {lidar.updatedAt !== null ? `${renderedCount} 点` : '等待扫描'}
        </Text>
      </View>

      {/* Main radar stage with 4-sector distance badges */}
      <View
        style={[
          styles.stage,
          {
            paddingTop: topClear,
            paddingBottom: bottomClear,
          },
        ]}
      >
        {/* Front sector badge */}
        <View style={[styles.sectorBadge, severityStyle(frontSev)]}>
          <Text style={[styles.sectorLabel, severityTextStyle(frontSev)]}>
            {frontLowBlocked ? '前·低障' : '前'}
          </Text>
          <Text style={[styles.sectorValue, severityTextStyle(frontSev)]}>
            {formatSectorDistance(lidar.sectors.front)}
          </Text>
        </View>

        <View style={styles.middleRow}>
          {/* Left sector badge */}
          <View style={[styles.sectorBadge, severityStyle(leftSev)]}>
            <Text style={[styles.sectorLabel, severityTextStyle(leftSev)]}>左</Text>
            <Text style={[styles.sectorValue, severityTextStyle(leftSev)]}>
              {formatSectorDistance(lidar.sectors.left)}
            </Text>
          </View>

          <View style={styles.radarHolder}>{radarSvg}</View>

          {/* Right sector badge */}
          <View style={[styles.sectorBadge, severityStyle(rightSev)]}>
            <Text style={[styles.sectorLabel, severityTextStyle(rightSev)]}>右</Text>
            <Text style={[styles.sectorValue, severityTextStyle(rightSev)]}>
              {formatSectorDistance(lidar.sectors.right)}
            </Text>
          </View>
        </View>

        {/* Back sector badge */}
        <View style={[styles.sectorBadge, severityStyle(backSev)]}>
          <Text style={[styles.sectorLabel, severityTextStyle(backSev)]}>后</Text>
          <Text style={[styles.sectorValue, severityTextStyle(backSev)]}>
            {formatSectorDistance(lidar.sectors.back)}
          </Text>
        </View>
      </View>
    </View>
  );
}

function severityStyle(sev: 'danger' | 'warn' | 'normal') {
  if (sev === 'danger') {
    return styles.sectorBadgeDanger;
  }
  if (sev === 'warn') {
    return styles.sectorBadgeWarn;
  }
  return styles.sectorBadgeNormal;
}

function severityTextStyle(sev: 'danger' | 'warn' | 'normal') {
  if (sev === 'danger') {
    return styles.sectorTextDanger;
  }
  if (sev === 'warn') {
    return styles.sectorTextWarn;
  }
  return styles.sectorTextNormal;
}

const styles = StyleSheet.create({
  root: {
    flex: 1,
    backgroundColor: THEME.bg,
  },
  compactRoot: {
    flex: 1,
    backgroundColor: '#0A1019',
    alignItems: 'center',
    justifyContent: 'center',
    padding: 3,
  },
  infoBadge: {
    position: 'absolute',
    zIndex: 10,
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
    paddingHorizontal: 10,
    paddingVertical: 5,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgGlass,
    borderWidth: 1,
    borderColor: THEME.border,
  },
  statusDot: {
    width: 7,
    height: 7,
    borderRadius: 4,
  },
  statusDotOk: {
    backgroundColor: THEME.ok,
  },
  statusDotIdle: {
    backgroundColor: THEME.textMuted,
  },
  infoTitle: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '600',
  },
  infoMeta: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  stage: {
    flex: 1,
    alignItems: 'center',
    justifyContent: 'center',
    gap: 6,
  },
  middleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 10,
  },
  radarHolder: {
    alignItems: 'center',
    justifyContent: 'center',
  },
  sectorBadge: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    paddingHorizontal: 9,
    paddingVertical: 4,
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
    minWidth: 74,
    justifyContent: 'center',
  },
  sectorBadgeNormal: {
    backgroundColor: THEME.bgGlass,
    borderColor: THEME.border,
  },
  sectorBadgeWarn: {
    backgroundColor: THEME.warnDim,
    borderColor: THEME.warn,
  },
  sectorBadgeDanger: {
    backgroundColor: THEME.dangerDim,
    borderColor: THEME.danger,
  },
  sectorLabel: {
    fontSize: 11,
    fontWeight: '700',
  },
  sectorValue: {
    fontSize: 11,
    fontWeight: '600',
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  sectorTextNormal: {
    color: THEME.text,
  },
  sectorTextWarn: {
    color: THEME.warn,
  },
  sectorTextDanger: {
    color: '#FCA5A5',
  },
});
