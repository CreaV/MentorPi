import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { SafetyController } from '../ros/safetyController';
import type { TwistMsg } from '../types/ros';

function isZeroTwist(t: TwistMsg): boolean {
  return (
    t.linear.x === 0 &&
    t.linear.y === 0 &&
    t.linear.z === 0 &&
    t.angular.x === 0 &&
    t.angular.y === 0 &&
    t.angular.z === 0
  );
}

describe('SafetyController', () => {
  beforeEach(() => {
    vi.useFakeTimers();
    vi.setSystemTime(new Date('2026-12-26T12:00:00Z'));
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  it('stays completely silent when idle', () => {
    const published: TwistMsg[] = [];
    const ctrl = new SafetyController({
      publishTwist: (t) => published.push(t),
    });

    vi.advanceTimersByTime(10000);
    expect(published).toHaveLength(0);

    // Zero input while already idle should also stay silent
    ctrl.setInput(0, 0, 0);
    vi.advanceTimersByTime(2000);
    expect(published).toHaveLength(0);

    ctrl.dispose();
  });

  it('publishes at 20Hz while active and emits 4-packet stop-burst on release then goes silent', () => {
    const published: TwistMsg[] = [];
    const ctrl = new SafetyController({
      publishTwist: (t) => published.push(t),
      maxLinear: 0.4,
      maxAngular: 1.0,
    });

    ctrl.setInput(0.5, -0.25, 0.5);
    // Immediate publish on idle -> active
    expect(published).toHaveLength(1);
    expect(published[0].linear.x).toBeCloseTo(0.2, 6);
    expect(published[0].linear.y).toBeCloseTo(-0.1, 6);
    expect(published[0].angular.z).toBeCloseTo(0.5, 6);

    // 20Hz -> 2 more ticks in 100ms
    vi.advanceTimersByTime(100);
    expect(published).toHaveLength(3);

    // Release both sticks via zero input -> immediate 1st stop-burst zero + 3 more at 50, 100, 150ms
    published.length = 0;
    ctrl.setInput(0, 0, 0);
    expect(published).toHaveLength(1);
    expect(isZeroTwist(published[0])).toBe(true);

    vi.advanceTimersByTime(150);
    expect(published).toHaveLength(4);
    expect(published.every(isZeroTwist)).toBe(true);

    // After burst completes, must be COMPLETELY SILENT
    vi.advanceTimersByTime(5000);
    expect(published).toHaveLength(4);
    expect(ctrl.isDriving()).toBe(false);
    expect(ctrl.isBursting()).toBe(false);

    ctrl.dispose();
  });

  it('keeps driving remaining stick when only one stick is released, then stop-bursts when both release', () => {
    const published: TwistMsg[] = [];
    const ctrl = new SafetyController({
      publishTwist: (t) => published.push(t),
      maxLinear: 0.2,
      maxAngular: 1.0,
    });

    ctrl.setInput(1.0, 0, 0.5);
    expect(published).toHaveLength(1);

    // Release right stick only -> immediately publishes (0.2, 0, 0), keeps driving
    ctrl.releaseRight();
    expect(published).toHaveLength(2);
    expect(published[1].linear.x).toBeCloseTo(0.2, 6);
    expect(published[1].angular.z).toBe(0);
    expect(ctrl.isDriving()).toBe(true);

    // Release left stick -> fires 4 zero packets then silence
    published.length = 0;
    ctrl.releaseLeft();
    vi.advanceTimersByTime(200);
    expect(published).toHaveLength(4);
    expect(published.every(isZeroTwist)).toBe(true);

    vi.advanceTimersByTime(3000);
    expect(published).toHaveLength(4);

    ctrl.dispose();
  });

  it('triggers deadman watchdog after 300ms without input refresh and fires stop-burst then silence', () => {
    const published: TwistMsg[] = [];
    const ctrl = new SafetyController({
      publishTwist: (t) => published.push(t),
      maxLinear: 0.28,
      maxAngular: 1.05,
    });

    ctrl.setInput(1.0, 0, 0);
    // Refresh at 100ms and 200ms -> stays alive
    vi.advanceTimersByTime(100);
    ctrl.setInput(1.0, 0, 0);
    vi.advanceTimersByTime(100);
    ctrl.setInput(1.0, 0, 0);
    expect(ctrl.isDriving()).toBe(true);

    // Now stop refreshing: at +300ms deadman fires and emits 4 zero packets
    published.length = 0;
    vi.advanceTimersByTime(250);
    expect(ctrl.isDriving()).toBe(true);
    expect(published.every((t) => t.linear.x > 0)).toBe(true);

    published.length = 0;
    vi.advanceTimersByTime(50); // hits 300ms since last input -> deadman trips + 1st zero sent
    expect(ctrl.isDriving()).toBe(false);
    expect(published).toHaveLength(1);
    expect(isZeroTwist(published[0])).toBe(true);

    vi.advanceTimersByTime(150); // remaining 3 zero packets
    expect(published).toHaveLength(4);
    expect(published.every(isZeroTwist)).toBe(true);

    // Completely silent afterwards
    vi.advanceTimersByTime(5000);
    expect(published).toHaveLength(4);

    ctrl.dispose();
  });

  it('fires 4-packet stop-burst on background and disconnect then stays silent', () => {
    const published: TwistMsg[] = [];
    const ctrl = new SafetyController({
      publishTwist: (t) => published.push(t),
    });

    ctrl.setInput(0.8, 0, 0);
    published.length = 0;
    ctrl.handleBackground();
    vi.advanceTimersByTime(200);
    expect(published).toHaveLength(4);
    expect(published.every(isZeroTwist)).toBe(true);
    vi.advanceTimersByTime(3000);
    expect(published).toHaveLength(4);

    ctrl.setInput(0, 0.5, 0);
    published.length = 0;
    ctrl.handleDisconnect();
    vi.advanceTimersByTime(200);
    expect(published).toHaveLength(4);
    expect(published.every(isZeroTwist)).toBe(true);
    vi.advanceTimersByTime(3000);
    expect(published).toHaveLength(4);

    ctrl.dispose();
  });

  it('latches E-Stop lock, blocks inputs, runs /motion/stop & pauses follow only in follow mode, and unlocks cleanly', async () => {
    const published: TwistMsg[] = [];
    const lockEvents: boolean[] = [];
    let followMode = true;
    const onMotionStop = vi.fn().mockResolvedValue(undefined);
    const onPauseFollow = vi.fn().mockResolvedValue(undefined);

    const ctrl = new SafetyController({
      publishTwist: (t) => published.push(t),
      onEStopChange: (locked) => lockEvents.push(locked),
      onMotionStop,
      onPauseFollow,
      isFollowMode: () => followMode,
      maxLinear: 0.3,
    });

    ctrl.setInput(1.0, 0, 0);
    published.length = 0;

    await ctrl.triggerEStop();
    expect(ctrl.isEStopLocked()).toBe(true);
    expect(lockEvents).toEqual([true]);
    expect(onMotionStop).toHaveBeenCalledTimes(1);
    expect(onPauseFollow).toHaveBeenCalledTimes(1);

    // Stop-burst finishes with 4 zeros
    vi.advanceTimersByTime(150);
    expect(published).toHaveLength(4);
    expect(published.every(isZeroTwist)).toBe(true);

    // Inputs are rejected while locked
    ctrl.setInput(1.0, 1.0, 1.0);
    vi.advanceTimersByTime(1000);
    expect(published).toHaveLength(4);

    // Unlock stays silent until new input arrives
    ctrl.unlockEStop();
    expect(ctrl.isEStopLocked()).toBe(false);
    expect(lockEvents).toEqual([true, false]);
    vi.advanceTimersByTime(500);
    expect(published).toHaveLength(4);

    // New input works after unlock and respects updated speed limits
    ctrl.setSpeedLimits(0.16, 0.65);
    published.length = 0;
    ctrl.setInput(0.5, 0, 0);
    expect(published).toHaveLength(1);
    expect(published[0].linear.x).toBeCloseTo(0.08, 6);

    // When NOT in follow mode, E-Stop should NOT call onPauseFollow
    followMode = false;
    await ctrl.triggerEStop();
    expect(onMotionStop).toHaveBeenCalledTimes(2);
    expect(onPauseFollow).toHaveBeenCalledTimes(1);

    ctrl.dispose();
  });
});
