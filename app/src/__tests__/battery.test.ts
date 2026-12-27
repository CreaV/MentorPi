import { describe, expect, it } from 'vitest';

import { batteryVoltageToPercentage, evaluateBattery } from '../utils/battery';

describe('battery evaluation (2S LiPo)', () => {
  it('maps 6.4V..8.4V linearly to 0..100% with clamping', () => {
    expect(batteryVoltageToPercentage(6.0)).toBe(0);
    expect(batteryVoltageToPercentage(6.4)).toBe(0);
    expect(batteryVoltageToPercentage(7.4)).toBe(50);
    expect(batteryVoltageToPercentage(7.82)).toBe(71);
    expect(batteryVoltageToPercentage(8.4)).toBe(100);
    expect(batteryVoltageToPercentage(8.8)).toBe(100);
    expect(batteryVoltageToPercentage(Number.NaN)).toBe(0);
  });

  it('classifies absent battery when present is false', () => {
    const status = evaluateBattery({ voltage: 0.2, present: false }, 1000);
    expect(status).toEqual({
      voltage: 0.2,
      present: false,
      percentage: null,
      state: 'absent',
      updatedAt: 1000,
    });
  });

  it('classifies parasitic <5.5V rail as switch_off', () => {
    const parasitic = evaluateBattery({ voltage: 4.42, present: true }, 2000);
    expect(parasitic.state).toBe('switch_off');
    expect(parasitic.voltage).toBe(4.42);
    expect(parasitic.percentage).toBeNull();
    expect(parasitic.present).toBe(true);

    expect(evaluateBattery({ voltage: 5.49, present: true }).state).toBe('switch_off');
  });

  it('classifies critical, low, and ok voltage thresholds accurately', () => {
    const at55 = evaluateBattery({ voltage: 5.5, present: true });
    expect(at55.state).toBe('critical');
    expect(at55.percentage).toBe(0);

    const at66 = evaluateBattery({ voltage: 6.6, present: true });
    expect(at66.state).toBe('critical');
    expect(at66.percentage).toBe(10);

    const lowStart = evaluateBattery({ voltage: 6.61, present: true });
    expect(lowStart.state).toBe('low');

    const at70 = evaluateBattery({ voltage: 7.0, present: true });
    expect(at70.state).toBe('low');
    expect(at70.percentage).toBe(30);

    const okStart = evaluateBattery({ voltage: 7.01, present: true });
    expect(okStart.state).toBe('ok');

    const full = evaluateBattery({ voltage: 8.4, present: true });
    expect(full.state).toBe('ok');
    expect(full.percentage).toBe(100);
  });

  it('returns unknown state when voltage is non-finite', () => {
    const status = evaluateBattery({ voltage: Number.NaN, present: true }, 3000);
    expect(status).toEqual({
      voltage: null,
      present: true,
      percentage: null,
      state: 'unknown',
      updatedAt: 3000,
    });
  });
});
