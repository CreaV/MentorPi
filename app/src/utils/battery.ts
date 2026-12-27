import type { BatteryStatus } from '../types/app';
import type { BatteryStateMsg } from '../types/ros';

export const LIPO_2S_MIN_V = 6.4;
export const LIPO_2S_MAX_V = 8.4;
export const BATTERY_SWITCH_OFF_V = 5.5;
export const BATTERY_CRITICAL_V = 6.6;
export const BATTERY_LOW_V = 7.0;

/**
 * Convert a 2S LiPo pack voltage (6.4V..8.4V) to an integer percentage [0..100].
 */
export function batteryVoltageToPercentage(voltage: number): number {
  if (!Number.isFinite(voltage)) {
    return 0;
  }
  const ratio = (voltage - LIPO_2S_MIN_V) / (LIPO_2S_MAX_V - LIPO_2S_MIN_V);
  const clamped = Math.max(0, Math.min(1, ratio));
  return Math.round(clamped * 100);
}

/**
 * Evaluate STM32 2S LiPo BatteryState message into normalized UI status.
 *
 * Thresholds:
 *  - !present          -> 'absent'
 *  - voltage < 5.5V    -> 'switch_off' (parasitic ~4.4V rail when main switch is off)
 *  - voltage <= 6.6V   -> 'critical'
 *  - voltage <= 7.0V   -> 'low'
 *  - voltage > 7.0V    -> 'ok'
 */
export function evaluateBattery(msg: BatteryStateMsg, now: number = Date.now()): BatteryStatus {
  const validVoltage = typeof msg.voltage === 'number' && Number.isFinite(msg.voltage);

  if (!msg.present) {
    return {
      voltage: validVoltage ? msg.voltage : null,
      present: false,
      percentage: null,
      state: 'absent',
      updatedAt: now,
    };
  }

  if (!validVoltage) {
    return {
      voltage: null,
      present: true,
      percentage: null,
      state: 'unknown',
      updatedAt: now,
    };
  }

  const v = msg.voltage;
  if (v < BATTERY_SWITCH_OFF_V) {
    return {
      voltage: v,
      present: true,
      percentage: null,
      state: 'switch_off',
      updatedAt: now,
    };
  }

  const percentage = batteryVoltageToPercentage(v);
  let state: BatteryStatus['state'];
  if (v <= BATTERY_CRITICAL_V) {
    state = 'critical';
  } else if (v <= BATTERY_LOW_V) {
    state = 'low';
  } else {
    state = 'ok';
  }

  return {
    voltage: v,
    present: true,
    percentage,
    state,
    updatedAt: now,
  };
}
