import React, { useId } from 'react';
import { Platform, StyleSheet, Text, View } from 'react-native';
import Svg, {
  Circle,
  ClipPath,
  Defs,
  G,
  Line,
  Path,
  Polygon,
  Rect,
  Text as SvgText,
} from 'react-native-svg';
import { THEME } from '../theme';
import type { AttitudeHorizonProps } from '../types/components';

const MONO_FONT = Platform.select({ ios: 'Menlo', android: 'monospace', default: 'monospace' });
const ROLL_TICKS_DEG = [-45, -30, -15, 0, 15, 30, 45];
const PITCH_LEVELS_DEG = [-20, -10, 10, 20];

function clamp(v: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, v));
}

function formatSigned(val: number, decimals = 1): string {
  const safe = Number.isFinite(val) ? val : 0;
  const fixed = safe.toFixed(decimals);
  return safe >= 0 ? `+${fixed}°` : `${fixed}°`;
}

function formatYaw(val: number, decimals = 1): string {
  const safe = Number.isFinite(val) ? val : 0;
  return `${safe.toFixed(decimals)}°`;
}

export function AttitudeHorizon({ attitude, compact = false }: AttitudeHorizonProps) {
  const rawId = useId();
  const clipId = `horizon_${rawId.replace(/[^a-zA-Z0-9_-]/g, '')}`;

  const rollDeg = Number.isFinite(attitude.rollDeg) ? attitude.rollDeg : 0;
  const pitchDeg = Number.isFinite(attitude.pitchDeg) ? attitude.pitchDeg : 0;
  const yawDeg = Number.isFinite(attitude.yawDeg) ? attitude.yawDeg : 0;

  // REP-103 (matching rrclite_car.ts):
  // +roll = bank right -> horizon tilts CCW (-rollDeg in SVG)
  // +pitch = nose down -> horizon moves UP (-pitchDeg * pxPerDeg in SVG)
  const clampedPitch = clamp(pitchDeg, -45, 45);
  const clampedRoll = clamp(rollDeg, -90, 90);

  const svgSize = compact ? 74 : 132;
  const cx = 100;
  const cy = 100;
  const radius = 86;
  const pxPerDeg = 2.3;
  const pitchOffsetPx = -clampedPitch * pxPerDeg;
  const hasSignal = attitude.updatedAt !== null;

  const horizonSvg = (
    <Svg width={svgSize} height={svgSize} viewBox="0 0 200 200">
      <Defs>
        <ClipPath id={clipId}>
          <Circle cx={cx} cy={cy} r={radius} />
        </ClipPath>
      </Defs>

      {/* Clipped artificial horizon sky / ground / pitch ladder */}
      <G clipPath={`url(#${clipId})`}>
        <G
          transform={`translate(${cx}, ${cy}) rotate(${(-clampedRoll).toFixed(2)}) translate(0, ${pitchOffsetPx.toFixed(2)})`}
        >
          {/* Sky half */}
          <Rect x={-260} y={-260} width={520} height={260} fill="#102C48" />
          {/* Subtle upper sky band */}
          <Rect x={-260} y={-260} width={520} height={160} fill="#0B1E34" />
          {/* Ground half */}
          <Rect x={-260} y={0} width={520} height={260} fill="#362417" />
          {/* Deeper earth band */}
          <Rect x={-260} y={90} width={520} height={170} fill="#25180F" />

          {/* Horizon line */}
          <Line
            x1={-220}
            y1={0}
            x2={220}
            y2={0}
            stroke="#E2E8F0"
            strokeWidth={compact ? 2.4 : 2}
          />

          {/* Pitch ladder ticks (±10°, ±20°) */}
          {PITCH_LEVELS_DEG.map((deg) => {
            const y = -deg * pxPerDeg;
            const halfW = Math.abs(deg) === 20 ? 28 : 20;
            return (
              <G key={deg}>
                <Line
                  x1={-halfW}
                  y1={y}
                  x2={halfW}
                  y2={y}
                  stroke="rgba(241, 245, 249, 0.78)"
                  strokeWidth={compact ? 2 : 1.5}
                />
                {!compact ? (
                  <>
                    <SvgText
                      x={-halfW - 14}
                      y={y + 3.5}
                      fill="rgba(241, 245, 249, 0.72)"
                      fontSize={9.5}
                      textAnchor="middle"
                    >
                      {Math.abs(deg)}
                    </SvgText>
                    <SvgText
                      x={halfW + 14}
                      y={y + 3.5}
                      fill="rgba(241, 245, 249, 0.72)"
                      fontSize={9.5}
                      textAnchor="middle"
                    >
                      {Math.abs(deg)}
                    </SvgText>
                  </>
                ) : null}
              </G>
            );
          })}

          {/* Subtle ±5° half ticks in full mode */}
          {!compact
            ? [-5, 5].map((deg) => {
                const y = -deg * pxPerDeg;
                return (
                  <Line
                    key={`half-${deg}`}
                    x1={-10}
                    y1={y}
                    x2={10}
                    y2={y}
                    stroke="rgba(241, 245, 249, 0.45)"
                    strokeWidth={1.2}
                  />
                );
              })
            : null}
        </G>

        {/* Top roll bank scale arc & ticks */}
        <Path
          d={`M ${(cx - radius * Math.SQRT1_2).toFixed(1)} ${(cy - radius * Math.SQRT1_2).toFixed(1)} A ${radius} ${radius} 0 0 1 ${(cx + radius * Math.SQRT1_2).toFixed(1)} ${(cy - radius * Math.SQRT1_2).toFixed(1)}`}
          fill="none"
          stroke="rgba(148, 163, 184, 0.45)"
          strokeWidth={1.2}
        />
        {ROLL_TICKS_DEG.map((deg) => {
          const rad = ((deg - 90) * Math.PI) / 180;
          const rOuter = radius - 1;
          const rInner = deg === 0 ? radius - 11 : Math.abs(deg) === 30 ? radius - 9 : radius - 6;
          return (
            <Line
              key={`roll-${deg}`}
              x1={cx + rInner * Math.cos(rad)}
              y1={cy + rInner * Math.sin(rad)}
              x2={cx + rOuter * Math.cos(rad)}
              y2={cy + rOuter * Math.sin(rad)}
              stroke={deg === 0 ? THEME.accent : 'rgba(226, 232, 240, 0.72)'}
              strokeWidth={deg === 0 ? 2.2 : 1.4}
            />
          );
        })}

        {/* Dynamic roll bank pointer triangle */}
        <G transform={`translate(${cx}, ${cy}) rotate(${(-clampedRoll).toFixed(2)})`}>
          <Polygon
            points={`0,${-(radius - 12)} -5,${-(radius - 20)} 5,${-(radius - 20)}`}
            fill={THEME.warn}
          />
        </G>
      </G>

      {/* Fixed center aircraft/rover reticle */}
      <G>
        <Line
          x1={cx - 34}
          y1={cy}
          x2={cx - 11}
          y2={cy}
          stroke={THEME.warn}
          strokeWidth={compact ? 3.2 : 2.6}
          strokeLinecap="round"
        />
        <Line
          x1={cx - 11}
          y1={cy}
          x2={cx - 11}
          y2={cy + 6}
          stroke={THEME.warn}
          strokeWidth={compact ? 3.2 : 2.6}
          strokeLinecap="round"
        />
        <Line
          x1={cx + 11}
          y1={cy}
          x2={cx + 34}
          y2={cy}
          stroke={THEME.warn}
          strokeWidth={compact ? 3.2 : 2.6}
          strokeLinecap="round"
        />
        <Line
          x1={cx + 11}
          y1={cy}
          x2={cx + 11}
          y2={cy + 6}
          stroke={THEME.warn}
          strokeWidth={compact ? 3.2 : 2.6}
          strokeLinecap="round"
        />
        <Circle cx={cx} cy={cy} r={compact ? 3.4 : 2.8} fill={THEME.warn} />
      </G>

      {/* Outer tactical bezel */}
      <Circle
        cx={cx}
        cy={cy}
        r={radius}
        fill="none"
        stroke={THEME.borderStrong}
        strokeWidth={compact ? 2.5 : 2}
      />
    </Svg>
  );

  if (compact) {
    return (
      <View style={styles.compactRoot}>
        <View style={styles.compactHorizonWrap}>{horizonSvg}</View>
        <View style={styles.compactReadoutBar}>
          <Text style={styles.compactReadoutText} numberOfLines={1}>
            R {formatSigned(rollDeg, 0)}  P {formatSigned(pitchDeg, 0)}  Y {formatYaw(yawDeg, 0)}
          </Text>
        </View>
      </View>
    );
  }

  const isTfStatic = attitude.source === 'tf_static';

  return (
    <View style={styles.card}>
      <View style={styles.headerRow}>
        <View style={styles.titleRow}>
          <View style={[styles.signalDot, hasSignal ? styles.signalDotOk : styles.signalDotIdle]} />
          <Text style={styles.title}>姿态地平仪 (IMU)</Text>
        </View>
        <View style={[styles.sourcePill, isTfStatic ? styles.sourcePillTf : styles.sourcePillDefault]}>
          <Text style={[styles.sourceText, isTfStatic ? styles.sourceTextTf : styles.sourceTextDefault]}>
            {isTfStatic ? 'TF 静态外参' : '默认标定外参'}
          </Text>
        </View>
      </View>

      <View style={styles.bodyRow}>
        <View style={styles.horizonWrap}>{horizonSvg}</View>

        <View style={styles.metricsCol}>
          <View style={styles.metricItem}>
            <Text style={styles.metricLabel}>横滚 Roll</Text>
            <Text style={styles.metricValue}>{formatSigned(rollDeg, 1)}</Text>
          </View>
          <View style={styles.metricItem}>
            <Text style={styles.metricLabel}>俯仰 Pitch</Text>
            <Text style={styles.metricValue}>{formatSigned(pitchDeg, 1)}</Text>
          </View>
          <View style={styles.metricItem}>
            <Text style={styles.metricLabel}>航向 Yaw</Text>
            <Text style={[styles.metricValue, styles.metricValueYaw]}>
              {formatYaw(yawDeg, 1)}
            </Text>
          </View>
          <Text style={styles.statusHint}>
            {hasSignal ? 'IMU 姿态在线' : '等待 /imu/data'}
          </Text>
        </View>
      </View>
    </View>
  );
}

const styles = StyleSheet.create({
  compactRoot: {
    flex: 1,
    backgroundColor: '#0A1019',
    alignItems: 'center',
    justifyContent: 'space-between',
    paddingTop: 4,
    paddingBottom: 3,
    paddingHorizontal: 4,
  },
  compactHorizonWrap: {
    flex: 1,
    alignItems: 'center',
    justifyContent: 'center',
  },
  compactReadoutBar: {
    width: '100%',
    alignItems: 'center',
    justifyContent: 'center',
    paddingVertical: 1,
    borderRadius: 4,
    backgroundColor: 'rgba(15, 23, 42, 0.78)',
  },
  compactReadoutText: {
    color: THEME.text,
    fontSize: 9.5,
    fontWeight: '600',
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  card: {
    backgroundColor: THEME.bgElevated,
    borderRadius: THEME.radiusMd,
    borderWidth: 1,
    borderColor: THEME.border,
    padding: 12,
    gap: 10,
  },
  headerRow: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    gap: 8,
  },
  titleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  signalDot: {
    width: 7,
    height: 7,
    borderRadius: 4,
  },
  signalDotOk: {
    backgroundColor: THEME.ok,
  },
  signalDotIdle: {
    backgroundColor: THEME.textMuted,
  },
  title: {
    color: THEME.text,
    fontSize: 13,
    fontWeight: '600',
  },
  sourcePill: {
    paddingHorizontal: 8,
    paddingVertical: 2,
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
  },
  sourcePillTf: {
    backgroundColor: THEME.okDim,
    borderColor: THEME.ok,
  },
  sourcePillDefault: {
    backgroundColor: THEME.warnDim,
    borderColor: THEME.warn,
  },
  sourceText: {
    fontSize: 10,
    fontWeight: '600',
  },
  sourceTextTf: {
    color: THEME.ok,
  },
  sourceTextDefault: {
    color: THEME.warn,
  },
  bodyRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 14,
  },
  horizonWrap: {
    alignItems: 'center',
    justifyContent: 'center',
  },
  metricsCol: {
    flex: 1,
    gap: 7,
  },
  metricItem: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    paddingVertical: 4,
    paddingHorizontal: 8,
    borderRadius: THEME.radiusSm,
    backgroundColor: 'rgba(9, 13, 18, 0.65)',
    borderWidth: 1,
    borderColor: THEME.border,
  },
  metricLabel: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontWeight: '500',
  },
  metricValue: {
    color: THEME.text,
    fontSize: 13,
    fontWeight: '700',
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  metricValueYaw: {
    color: THEME.accent,
  },
  statusHint: {
    color: THEME.textMuted,
    fontSize: 10,
    textAlign: 'right',
  },
});
