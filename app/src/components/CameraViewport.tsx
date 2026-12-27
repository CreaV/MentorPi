import React, { useCallback, useContext, useEffect, useMemo, useRef, useState } from 'react';
import { Platform, Pressable, StyleSheet, Text, View } from 'react-native';
import { Image } from 'expo-image';
import { Gesture, GestureDetector } from 'react-native-gesture-handler';
import { SafeAreaInsetsContext } from 'react-native-safe-area-context';
import { Ionicons } from '@expo/vector-icons';
import { THEME } from '../theme';
import type { CameraViewportProps } from '../types/components';

const WARN_STALE_MS = 4000;
const HARD_STALE_MS = 15000;
const DECODE_SAFETY_TIMEOUT_MS = 1200;
const GIMBAL_DEG_PER_PX = 0.18;
const MONO_FONT = Platform.select({ ios: 'Menlo', android: 'monospace', default: 'monospace' });

interface DragHudState {
  x: number;
  y: number;
  cumPitchDeg: number;
  cumYawDeg: number;
}

function formatSignedDeg(value: number): string {
  const sign = value >= 0 ? '+' : '';
  return `${sign}${value.toFixed(1)}°`;
}

export function CameraViewport({
  source,
  frame,
  quality,
  onToggleQuality,
  onGimbalDrag,
  dragEnabled = false,
  compact = false,
}: CameraViewportProps) {
  const insets = useContext(SafeAreaInsetsContext) ?? { top: 0, bottom: 0, left: 0, right: 0 };

  // Strict frame-level backpressure double-buffer:
  // Never overwrite a slot while expo-image is actively decoding it.
  const [slots, setSlots] = useState<[string | null, string | null]>([null, null]);
  const [visibleSlot, setVisibleSlot] = useState<0 | 1>(0);
  const [hasDecodedFrame, setHasDecodedFrame] = useState(false);

  const slotUrisRef = useRef<[string | null, string | null]>([null, null]);
  const lastDecodedUriBySlotRef = useRef<[string | null, string | null]>([null, null]);
  const visibleSlotRef = useRef<0 | 1>(0);
  const hasDecodedFrameRef = useRef(false);
  const inFlightSlotRef = useRef<0 | 1 | null>(null);
  const inFlightTokenRef = useRef(0);
  const pendingUriRef = useRef<string | null>(null);
  const lastSeenIncomingRef = useRef<string | null>(null);
  const decodeTimeoutRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const prevSourceRef = useRef<'gemini' | 'mono'>(source);

  // Periodic clock so stale state updates even when frames stop arriving
  const [now, setNow] = useState<number>(() => Date.now());
  const [dragHud, setDragHud] = useState<DragHudState | null>(null);

  const onGimbalDragRef = useRef(onGimbalDrag);
  onGimbalDragRef.current = onGimbalDrag;

  const lastTranslationRef = useRef({ x: 0, y: 0 });
  const cumDeltaRef = useRef({ pitch: 0, yaw: 0 });

  const clearDecodeTimer = useCallback(() => {
    if (decodeTimeoutRef.current !== null) {
      clearTimeout(decodeTimeoutRef.current);
      decodeTimeoutRef.current = null;
    }
  }, []);

  const startDecode = useCallback(
    (uri: string) => {
      clearDecodeTimer();

      const targetSlot: 0 | 1 = hasDecodedFrameRef.current
        ? ((1 - visibleSlotRef.current) as 0 | 1)
        : 0;

      // If this exact URI is already decoded in the hidden slot, swap immediately without re-decoding
      if (lastDecodedUriBySlotRef.current[targetSlot] === uri) {
        if (!hasDecodedFrameRef.current) {
          hasDecodedFrameRef.current = true;
          setHasDecodedFrame(true);
        }
        visibleSlotRef.current = targetSlot;
        setVisibleSlot(targetSlot);
        return;
      }

      const token = inFlightTokenRef.current + 1;
      inFlightTokenRef.current = token;
      inFlightSlotRef.current = targetSlot;

      const nextSlots: [string | null, string | null] =
        targetSlot === 0
          ? [uri, slotUrisRef.current[1]]
          : [slotUrisRef.current[0], uri];
      slotUrisRef.current = nextSlots;
      setSlots(nextSlots);

      decodeTimeoutRef.current = setTimeout(() => {
        if (inFlightSlotRef.current !== targetSlot || inFlightTokenRef.current !== token) {
          return;
        }
        decodeTimeoutRef.current = null;
        inFlightSlotRef.current = null;

        const queued = pendingUriRef.current;
        if (queued) {
          pendingUriRef.current = null;
          if (queued !== slotUrisRef.current[visibleSlotRef.current]) {
            startDecode(queued);
          }
        }
      }, DECODE_SAFETY_TIMEOUT_MS);
    },
    [clearDecodeTimer],
  );

  const finishDecode = useCallback(
    (slotIndex: 0 | 1, succeeded: boolean) => {
      if (inFlightSlotRef.current !== slotIndex) {
        return;
      }

      clearDecodeTimer();
      inFlightSlotRef.current = null;

      if (succeeded && slotUrisRef.current[slotIndex]) {
        lastDecodedUriBySlotRef.current[slotIndex] = slotUrisRef.current[slotIndex];
        if (!hasDecodedFrameRef.current) {
          hasDecodedFrameRef.current = true;
          setHasDecodedFrame(true);
        }
        visibleSlotRef.current = slotIndex;
        setVisibleSlot(slotIndex);
      } else if (!succeeded) {
        lastDecodedUriBySlotRef.current[slotIndex] = null;
      }

      const queued = pendingUriRef.current;
      if (queued) {
        pendingUriRef.current = null;
        if (queued !== slotUrisRef.current[visibleSlotRef.current]) {
          startDecode(queued);
        }
      }
    },
    [clearDecodeTimer, startDecode],
  );

  useEffect(() => {
    const timer = setInterval(() => {
      setNow(Date.now());
    }, 1000);
    return () => clearInterval(timer);
  }, []);

  useEffect(() => {
    return () => {
      clearDecodeTimer();
      inFlightTokenRef.current += 1;
      inFlightSlotRef.current = null;
      pendingUriRef.current = null;
    };
  }, [clearDecodeTimer]);

  const ageMs =
    frame.updatedAt !== null ? Math.max(0, now - frame.updatedAt) : Number.POSITIVE_INFINITY;
  const isHardStale = ageMs > HARD_STALE_MS;

  useEffect(() => {
    const incoming = frame.uri;
    const sourceChanged = prevSourceRef.current !== source;
    prevSourceRef.current = source;

    if (sourceChanged) {
      clearDecodeTimer();
      inFlightTokenRef.current += 1;
      inFlightSlotRef.current = null;
      pendingUriRef.current = null;
      lastSeenIncomingRef.current = null;
      lastDecodedUriBySlotRef.current = [null, null];
      hasDecodedFrameRef.current = false;
      setHasDecodedFrame(false);
      visibleSlotRef.current = 0;
      setVisibleSlot(0);
      slotUrisRef.current = [null, null];
      setSlots([null, null]);
    }

    if (!incoming) {
      if (lastSeenIncomingRef.current !== null || hasDecodedFrameRef.current) {
        clearDecodeTimer();
        inFlightTokenRef.current += 1;
        inFlightSlotRef.current = null;
        pendingUriRef.current = null;
        lastSeenIncomingRef.current = null;
        lastDecodedUriBySlotRef.current = [null, null];
        hasDecodedFrameRef.current = false;
        setHasDecodedFrame(false);
        visibleSlotRef.current = 0;
        setVisibleSlot(0);
        slotUrisRef.current = [null, null];
        setSlots([null, null]);
      }
      return;
    }

    if (isHardStale) {
      return;
    }

    if (!sourceChanged && incoming === lastSeenIncomingRef.current) {
      return;
    }
    lastSeenIncomingRef.current = incoming;

    if (inFlightSlotRef.current !== null) {
      // Backpressure: keep only the newest incoming URI while current decode finishes
      pendingUriRef.current = incoming;
      return;
    }

    startDecode(incoming);
  }, [frame.uri, source, isHardStale, clearDecodeTimer, startDecode]);

  // Fully reset slots & decode state once stream exceeds hard-stale (>15s) so when video
  // resumes (even with a previously buffered URI), <Image> remounts cleanly and fires onLoad.
  useEffect(() => {
    if (
      isHardStale &&
      (hasDecodedFrameRef.current ||
        slotUrisRef.current[0] !== null ||
        slotUrisRef.current[1] !== null)
    ) {
      clearDecodeTimer();
      inFlightTokenRef.current += 1;
      inFlightSlotRef.current = null;
      pendingUriRef.current = null;
      lastSeenIncomingRef.current = null;
      lastDecodedUriBySlotRef.current = [null, null];
      hasDecodedFrameRef.current = false;
      setHasDecodedFrame(false);
      visibleSlotRef.current = 0;
      setVisibleSlot(0);
      slotUrisRef.current = [null, null];
      setSlots([null, null]);
    }
  }, [isHardStale, clearDecodeTimer]);

  const showEmptyPlaceholder =
    !frame.uri || !hasDecodedFrame || isHardStale;
  const showInterruptedBadge =
    !showEmptyPlaceholder && ageMs > WARN_STALE_MS;
  const isLiveFresh = !showEmptyPlaceholder && !showInterruptedBadge;

  // Referentially stable ImageSource objects & callbacks so 1s clock ticks or drag HUD updates
  // never re-trigger expo-image decode on the currently visible slot
  const slot0Source = useMemo(() => (slots[0] ? { uri: slots[0] } : null), [slots[0]]);
  const slot1Source = useMemo(() => (slots[1] ? { uri: slots[1] } : null), [slots[1]]);
  const handleSlot0Load = useCallback(() => finishDecode(0, true), [finishDecode]);
  const handleSlot0Error = useCallback(() => finishDecode(0, false), [finishDecode]);
  const handleSlot1Load = useCallback(() => finishDecode(1, true), [finishDecode]);
  const handleSlot1Error = useCallback(() => finishDecode(1, false), [finishDecode]);

  const cameraLabel = source === 'gemini' ? 'Gemini 2 主摄' : '云台单目';
  const canDrag = Boolean(dragEnabled && onGimbalDrag && !compact);

  const panGesture = useMemo(
    () =>
      Gesture.Pan()
        .enabled(canDrag)
        .maxPointers(1)
        .minDistance(6)
        .runOnJS(true)
        .onStart((e) => {
          lastTranslationRef.current = { x: 0, y: 0 };
          cumDeltaRef.current = { pitch: 0, yaw: 0 };
          setDragHud({ x: e.x, y: e.y, cumPitchDeg: 0, cumYawDeg: 0 });
        })
        .onUpdate((e) => {
          const dx = e.translationX - lastTranslationRef.current.x;
          const dy = e.translationY - lastTranslationRef.current.y;
          lastTranslationRef.current = { x: e.translationX, y: e.translationY };

          // REP-103: drag right (+dx) -> negative yaw (turn right); drag left (-dx) -> positive yaw (turn left)
          // base_node gimbal: drag down (+dy) -> positive pitch (tilt down)
          const deltaYawDeg = -dx * GIMBAL_DEG_PER_PX;
          const deltaPitchDeg = dy * GIMBAL_DEG_PER_PX;

          if (Math.abs(deltaPitchDeg) > 0.001 || Math.abs(deltaYawDeg) > 0.001) {
            onGimbalDragRef.current?.(deltaPitchDeg, deltaYawDeg);
          }

          cumDeltaRef.current = {
            pitch: cumDeltaRef.current.pitch + deltaPitchDeg,
            yaw: cumDeltaRef.current.yaw + deltaYawDeg,
          };
          setDragHud({
            x: e.x,
            y: e.y,
            cumPitchDeg: cumDeltaRef.current.pitch,
            cumYawDeg: cumDeltaRef.current.yaw,
          });
        })
        .onFinalize(() => {
          setDragHud(null);
        }),
    [canDrag],
  );

  const contentFit = compact ? 'cover' : 'contain';
  const slot0Visible = hasDecodedFrame && visibleSlot === 0;
  const slot1Visible = hasDecodedFrame && visibleSlot === 1;

  const surfaceContent = (
    <View style={styles.surface}>
      {slot0Source ? (
        <Image
          source={slot0Source}
          style={[
            styles.frameImage,
            slot0Visible ? styles.slotVisible : styles.slotHidden,
          ]}
          contentFit={contentFit}
          cachePolicy="none"
          transition={0}
          priority="high"
          onLoad={handleSlot0Load}
          onError={handleSlot0Error}
        />
      ) : null}

      {slot1Source ? (
        <Image
          source={slot1Source}
          style={[
            styles.frameImage,
            slot1Visible ? styles.slotVisible : styles.slotHidden,
          ]}
          contentFit={contentFit}
          cachePolicy="none"
          transition={0}
          priority="high"
          onLoad={handleSlot1Load}
          onError={handleSlot1Error}
        />
      ) : null}

      {showEmptyPlaceholder ? (
        <View style={styles.placeholderOverlay} pointerEvents="none">
          <View style={[styles.placeholderCard, compact && styles.placeholderCardCompact]}>
            <Ionicons
              name={source === 'gemini' ? 'videocam-off-outline' : 'aperture-outline'}
              size={compact ? 22 : 38}
              color={THEME.textMuted}
            />
            <Text
              style={[styles.placeholderTitle, compact && styles.placeholderTitleCompact]}
              numberOfLines={1}
            >
              {cameraLabel}
            </Text>
            <Text
              style={[styles.placeholderSub, compact && styles.placeholderSubCompact]}
              numberOfLines={1}
            >
              {compact ? '等待视频信号' : '等待视频信号 / 无图像'}
            </Text>
          </View>
        </View>
      ) : null}

      {showInterruptedBadge && !dragHud ? (
        <View
          style={[
            styles.interruptedWrap,
            compact
              ? styles.interruptedWrapCompact
              : { top: Math.max(insets.top, 6) + 58 },
          ]}
          pointerEvents="none"
        >
          <View style={[styles.interruptedPill, compact && styles.interruptedPillCompact]}>
            <Ionicons
              name="warning-outline"
              size={compact ? 11 : 13}
              color={THEME.warn}
            />
            <Text style={[styles.interruptedText, compact && styles.interruptedTextCompact]}>
              信号中断
            </Text>
          </View>
        </View>
      ) : null}

      {dragHud && !compact ? (
        <View style={StyleSheet.absoluteFill} pointerEvents="none">
          <View
            style={[
              styles.dragCrosshair,
              {
                left: dragHud.x - 24,
                top: dragHud.y - 24,
              },
            ]}
          >
            <View style={styles.crosshairH} />
            <View style={styles.crosshairV} />
            <View style={styles.crosshairDot} />
          </View>
          <View
            style={[
              styles.dragHintPill,
              { top: Math.max(insets.top, 6) + 58 },
            ]}
          >
            <Ionicons name="move-outline" size={13} color={THEME.gimbal} />
            <Text style={styles.dragHintText}>
              云台拖拽  P {formatSignedDeg(dragHud.cumPitchDeg)} · Y {formatSignedDeg(dragHud.cumYawDeg)}
            </Text>
          </View>
        </View>
      ) : null}
    </View>
  );

  return (
    <View style={styles.root}>
      {canDrag ? (
        <GestureDetector gesture={panGesture}>{surfaceContent}</GestureDetector>
      ) : (
        surfaceContent
      )}

      {!compact ? (
        <View
          style={[
            styles.topBadge,
            {
              top: Math.max(insets.top, 6) + 58,
              left: Math.max(insets.left, 12) + 4,
            },
          ]}
        >
          <View
            style={[
              styles.liveDot,
              isLiveFresh
                ? styles.liveDotOk
                : showInterruptedBadge
                  ? styles.liveDotWarn
                  : styles.liveDotStale,
            ]}
          />
          <Text style={styles.cameraName}>{cameraLabel}</Text>
          <Text style={styles.fpsText}>
            {isLiveFresh ? frame.fps.toFixed(1) : '0.0'} FPS
          </Text>
          <Pressable
            onPress={onToggleQuality}
            hitSlop={6}
            style={({ pressed }) => [
              styles.qualityPill,
              quality === 'smooth' ? styles.qualityPillSmooth : styles.qualityPillEco,
              pressed && styles.pressed,
            ]}
          >
            <Text
              style={[
                styles.qualityText,
                quality === 'smooth' ? styles.qualityTextSmooth : styles.qualityTextEco,
              ]}
            >
              {quality === 'eco' ? '省流 2Hz' : '流畅'}
            </Text>
          </Pressable>
        </View>
      ) : null}
    </View>
  );
}

const styles = StyleSheet.create({
  root: {
    flex: 1,
    backgroundColor: THEME.bg,
    overflow: 'hidden',
  },
  surface: {
    flex: 1,
    backgroundColor: THEME.bg,
  },
  frameImage: {
    position: 'absolute',
    top: 0,
    right: 0,
    bottom: 0,
    left: 0,
    width: '100%',
    height: '100%',
    backgroundColor: THEME.bg,
  },
  slotVisible: {
    opacity: 1,
    zIndex: 2,
  },
  slotHidden: {
    opacity: 0,
    zIndex: 1,
  },
  placeholderOverlay: {
    position: 'absolute',
    top: 0,
    right: 0,
    bottom: 0,
    left: 0,
    zIndex: 3,
    backgroundColor: THEME.bg,
    alignItems: 'center',
    justifyContent: 'center',
    padding: 12,
  },
  placeholderCard: {
    alignItems: 'center',
    justifyContent: 'center',
    paddingHorizontal: 24,
    paddingVertical: 18,
    borderRadius: THEME.radiusLg,
    backgroundColor: THEME.bgElevated,
    borderWidth: 1,
    borderColor: THEME.border,
    gap: 6,
  },
  placeholderCardCompact: {
    paddingHorizontal: 8,
    paddingVertical: 6,
    borderRadius: THEME.radiusSm,
    backgroundColor: 'transparent',
    borderWidth: 0,
    gap: 2,
  },
  placeholderTitle: {
    color: THEME.text,
    fontSize: 15,
    fontWeight: '600',
    letterSpacing: 0.3,
  },
  placeholderTitleCompact: {
    fontSize: 11,
    fontWeight: '600',
  },
  placeholderSub: {
    color: THEME.textSecondary,
    fontSize: 12,
  },
  placeholderSubCompact: {
    fontSize: 10,
    color: THEME.textMuted,
  },
  interruptedWrap: {
    position: 'absolute',
    left: 0,
    right: 0,
    zIndex: 8,
    alignItems: 'center',
  },
  interruptedWrapCompact: {
    bottom: 6,
  },
  interruptedPill: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 5,
    paddingHorizontal: 11,
    paddingVertical: 5,
    borderRadius: THEME.radiusPill,
    backgroundColor: 'rgba(120, 53, 15, 0.88)',
    borderWidth: 1,
    borderColor: THEME.warn,
  },
  interruptedPillCompact: {
    paddingHorizontal: 7,
    paddingVertical: 2,
    gap: 3,
  },
  interruptedText: {
    color: '#FDE68A',
    fontSize: 12,
    fontWeight: '700',
  },
  interruptedTextCompact: {
    fontSize: 9.5,
  },
  topBadge: {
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
  liveDot: {
    width: 7,
    height: 7,
    borderRadius: 4,
  },
  liveDotOk: {
    backgroundColor: THEME.ok,
  },
  liveDotWarn: {
    backgroundColor: THEME.warn,
  },
  liveDotStale: {
    backgroundColor: THEME.textMuted,
  },
  cameraName: {
    color: THEME.text,
    fontSize: 12,
    fontWeight: '600',
  },
  fpsText: {
    color: THEME.textSecondary,
    fontSize: 11,
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
  qualityPill: {
    paddingHorizontal: 8,
    paddingVertical: 2,
    borderRadius: THEME.radiusPill,
    borderWidth: 1,
  },
  qualityPillEco: {
    backgroundColor: 'rgba(148, 163, 184, 0.14)',
    borderColor: THEME.borderStrong,
  },
  qualityPillSmooth: {
    backgroundColor: THEME.accentDim,
    borderColor: THEME.accent,
  },
  qualityText: {
    fontSize: 11,
    fontWeight: '600',
  },
  qualityTextEco: {
    color: THEME.textSecondary,
  },
  qualityTextSmooth: {
    color: THEME.accent,
  },
  pressed: {
    opacity: 0.72,
  },
  dragCrosshair: {
    position: 'absolute',
    width: 48,
    height: 48,
    borderRadius: 24,
    borderWidth: 1.5,
    borderColor: THEME.gimbal,
    backgroundColor: THEME.gimbalDim,
    alignItems: 'center',
    justifyContent: 'center',
  },
  crosshairH: {
    position: 'absolute',
    width: 28,
    height: 1.5,
    backgroundColor: THEME.gimbal,
  },
  crosshairV: {
    position: 'absolute',
    width: 1.5,
    height: 28,
    backgroundColor: THEME.gimbal,
  },
  crosshairDot: {
    width: 5,
    height: 5,
    borderRadius: 3,
    backgroundColor: '#FFFFFF',
  },
  dragHintPill: {
    position: 'absolute',
    alignSelf: 'center',
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
    paddingHorizontal: 12,
    paddingVertical: 5,
    borderRadius: THEME.radiusPill,
    backgroundColor: THEME.bgPanel,
    borderWidth: 1,
    borderColor: THEME.gimbal,
  },
  dragHintText: {
    color: THEME.text,
    fontSize: 12,
    fontFamily: MONO_FONT,
    fontVariant: ['tabular-nums'],
  },
});
