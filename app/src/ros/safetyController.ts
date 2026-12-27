import type { TwistMsg } from '../types/ros';

export interface SafetyControllerOptions {
  publishTwist: (twist: TwistMsg) => void;
  onEStopChange?: (locked: boolean) => void;
  onMotionStop?: () => Promise<void> | void;
  onPauseFollow?: () => Promise<void> | void;
  isFollowMode?: () => boolean;
  onNavCancel?: () => Promise<void> | void;
  isNavActive?: () => boolean;
  maxLinear?: number;
  maxAngular?: number;
  publishIntervalMs?: number;
  deadmanMs?: number;
  stopBurstCount?: number;
  stopBurstIntervalMs?: number;
  now?: () => number;
}

const INPUT_EPS = 1e-4;

function clampUnit(v: number): number {
  if (!Number.isFinite(v)) {
    return 0;
  }
  return Math.max(-1, Math.min(1, v));
}

export function createZeroTwist(): TwistMsg {
  return {
    linear: { x: 0, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: 0 },
  };
}

/**
 * Publish-on-active + stop-burst chassis safety controller.
 *
 * Key invariants:
 * 1. Completely SILENT on /cmd_vel when idle (never fights gamepad, Follow, or Motion Primitives).
 * 2. Streams /cmd_vel at 20 Hz only while joystick input is active and E-Stop is unlocked.
 * 3. Deadman watchdog (300 ms) halts motion automatically if touch updates stall.
 * 4. On release / deadman / disconnect / app background / E-Stop, fires a 4-packet zero-Twist
 *    stop-burst spaced 50 ms apart, then returns to total silence.
 * 5. E-Stop latches locked, clears inputs, fires stop-burst, calls /motion/stop and pauses Follow
 *    (if in follow mode) WITHOUT switching supervisor mode back to idle.
 */
export class SafetyController {
  private readonly publishTwist: (twist: TwistMsg) => void;
  private readonly onEStopChange?: (locked: boolean) => void;
  private readonly onMotionStop?: () => Promise<void> | void;
  private readonly onPauseFollow?: () => Promise<void> | void;
  private readonly isFollowMode?: () => boolean;
  private readonly onNavCancel?: () => Promise<void> | void;
  private readonly isNavActive?: () => boolean;
  private readonly publishIntervalMs: number;
  private readonly deadmanMs: number;
  private readonly stopBurstCount: number;
  private readonly stopBurstIntervalMs: number;
  private readonly now: () => number;

  private maxLinear: number;
  private maxAngular: number;

  private eStopLocked = false;
  private leftNormX = 0;
  private leftNormY = 0;
  private rightNormZ = 0;
  private leftActive = false;
  private rightActive = false;
  private driving = false;
  private lastInputAt = 0;

  private driveTimer: ReturnType<typeof setInterval> | null = null;
  private burstTimer: ReturnType<typeof setInterval> | null = null;
  private burstRemaining = 0;

  constructor(options: SafetyControllerOptions) {
    this.publishTwist = options.publishTwist;
    this.onEStopChange = options.onEStopChange;
    this.onMotionStop = options.onMotionStop;
    this.onPauseFollow = options.onPauseFollow;
    this.isFollowMode = options.isFollowMode;
    this.onNavCancel = options.onNavCancel;
    this.isNavActive = options.isNavActive;
    this.maxLinear = options.maxLinear ?? 0.28;
    this.maxAngular = options.maxAngular ?? 1.05;
    this.publishIntervalMs = options.publishIntervalMs ?? 50; // 20 Hz
    this.deadmanMs = options.deadmanMs ?? 300;
    this.stopBurstCount = options.stopBurstCount ?? 4;
    this.stopBurstIntervalMs = options.stopBurstIntervalMs ?? 50;
    this.now = options.now ?? (() => Date.now());
  }

  public isEStopLocked(): boolean {
    return this.eStopLocked;
  }

  public isDriving(): boolean {
    return this.driving;
  }

  public isBursting(): boolean {
    return this.burstTimer !== null;
  }

  public setSpeedLimits(maxLinear: number, maxAngular: number): void {
    if (Number.isFinite(maxLinear) && maxLinear >= 0) {
      this.maxLinear = maxLinear;
    }
    if (Number.isFinite(maxAngular) && maxAngular >= 0) {
      this.maxAngular = maxAngular;
    }
  }

  /**
   * Update normalized joystick axes:
   *  - vxNorm in [-1, 1] (+ forward)
   *  - vyNorm in [-1, 1] (+ left, ROS REP-103)
   *  - wzNorm in [-1, 1] (+ CCW)
   */
  public setInput(vxNorm: number, vyNorm: number, wzNorm: number): void {
    if (this.eStopLocked) {
      return;
    }

    const vx = clampUnit(vxNorm);
    const vy = clampUnit(vyNorm);
    const wz = clampUnit(wzNorm);

    const hasLeft = Math.abs(vx) > INPUT_EPS || Math.abs(vy) > INPUT_EPS;
    const hasRight = Math.abs(wz) > INPUT_EPS;

    this.leftNormX = hasLeft ? vx : 0;
    this.leftNormY = hasLeft ? vy : 0;
    this.rightNormZ = hasRight ? wz : 0;
    this.leftActive = hasLeft;
    this.rightActive = hasRight;

    if (hasLeft || hasRight) {
      this.cancelStopBurst();
      this.lastInputAt = this.now();
      if (!this.driving) {
        this.driving = true;
        this.emitCurrentTwist();
        this.startDriveLoop();
      }
      return;
    }

    if (this.driving) {
      this.stopDriveLoop();
      this.startStopBurst();
    }
  }

  public releaseLeft(): void {
    this.leftNormX = 0;
    this.leftNormY = 0;
    this.leftActive = false;

    if (!this.rightActive) {
      if (this.driving) {
        this.stopDriveLoop();
        this.startStopBurst();
      }
      return;
    }

    if (this.driving) {
      this.emitCurrentTwist();
    }
  }

  public releaseRight(): void {
    this.rightNormZ = 0;
    this.rightActive = false;

    if (!this.leftActive) {
      if (this.driving) {
        this.stopDriveLoop();
        this.startStopBurst();
      }
      return;
    }

    if (this.driving) {
      this.emitCurrentTwist();
    }
  }

  public async triggerEStop(): Promise<void> {
    this.eStopLocked = true;
    this.clearInputs();
    this.stopDriveLoop();
    this.onEStopChange?.(true);
    this.startStopBurst();

    const tasks: Array<Promise<unknown>> = [];
    if (this.onMotionStop) {
      tasks.push(Promise.resolve().then(() => this.onMotionStop?.()));
    }
    if (this.onPauseFollow && this.isFollowMode?.()) {
      tasks.push(Promise.resolve().then(() => this.onPauseFollow?.()));
    }
    if (this.onNavCancel && (this.isNavActive ? this.isNavActive() : true)) {
      tasks.push(Promise.resolve().then(() => this.onNavCancel?.()));
    }
    if (tasks.length > 0) {
      await Promise.allSettled(tasks);
    }
  }

  public unlockEStop(): void {
    if (!this.eStopLocked) {
      return;
    }
    this.eStopLocked = false;
    this.clearInputs();
    this.onEStopChange?.(false);
  }

  public handleBackground(): void {
    this.clearInputs();
    this.stopDriveLoop();
    this.startStopBurst();
  }

  public handleDisconnect(): void {
    this.clearInputs();
    this.stopDriveLoop();
    this.startStopBurst();
  }

  public dispose(): void {
    this.clearInputs();
    this.stopDriveLoop();
    this.cancelStopBurst();
  }

  // ---- internals ----

  private clearInputs(): void {
    this.leftNormX = 0;
    this.leftNormY = 0;
    this.rightNormZ = 0;
    this.leftActive = false;
    this.rightActive = false;
  }

  private startDriveLoop(): void {
    if (this.driveTimer !== null) {
      return;
    }
    this.driveTimer = setInterval(() => {
      this.onDriveTick();
    }, this.publishIntervalMs);
  }

  private stopDriveLoop(): void {
    this.driving = false;
    if (this.driveTimer !== null) {
      clearInterval(this.driveTimer);
      this.driveTimer = null;
    }
  }

  private onDriveTick(): void {
    if (this.eStopLocked || (!this.leftActive && !this.rightActive)) {
      this.stopDriveLoop();
      return;
    }
    if (this.now() - this.lastInputAt >= this.deadmanMs) {
      this.clearInputs();
      this.stopDriveLoop();
      this.startStopBurst();
      return;
    }
    this.emitCurrentTwist();
  }

  private emitCurrentTwist(): void {
    const twist: TwistMsg = {
      linear: {
        x: this.leftNormX * this.maxLinear,
        y: this.leftNormY * this.maxLinear,
        z: 0,
      },
      angular: {
        x: 0,
        y: 0,
        z: this.rightNormZ * this.maxAngular,
      },
    };
    this.publishTwist(twist);
  }

  private emitZeroTwist(): void {
    this.publishTwist(createZeroTwist());
  }

  private startStopBurst(): void {
    this.cancelStopBurst();
    if (this.stopBurstCount <= 0) {
      return;
    }

    this.emitZeroTwist();
    this.burstRemaining = this.stopBurstCount - 1;
    if (this.burstRemaining <= 0) {
      return;
    }

    this.burstTimer = setInterval(() => {
      this.emitZeroTwist();
      this.burstRemaining -= 1;
      if (this.burstRemaining <= 0) {
        this.cancelStopBurst();
      }
    }, this.stopBurstIntervalMs);
  }

  private cancelStopBurst(): void {
    this.burstRemaining = 0;
    if (this.burstTimer !== null) {
      clearInterval(this.burstTimer);
      this.burstTimer = null;
    }
  }
}
