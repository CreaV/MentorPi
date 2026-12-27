import type { ConnectionState } from '../types/app';
import { ROS_PARAMETER_TYPE, SERVICES } from './topics';

export const WS_READY_STATE_OPEN = 1;

export interface WebSocketLike {
  readonly readyState: number;
  onopen: ((ev?: unknown) => void) | null;
  onmessage: ((ev: { data: unknown }) => void) | null;
  onerror: ((ev?: unknown) => void) | null;
  onclose: ((ev?: { code?: number; reason?: string }) => void) | null;
  send(data: string): void;
  close(code?: number, reason?: string): void;
}

export type WebSocketFactory = (url: string) => WebSocketLike;

export interface SubscribeOptions {
  throttle_rate?: number;
  queue_length?: number;
}

export interface ActionResultEnvelope<TResult = unknown> {
  id: string;
  action: string;
  result: boolean;
  status?: number;
  values?: TResult;
  error?: string;
}

export interface ActionGoalHandle<TResult = unknown> {
  id: string;
  promise: Promise<ActionResultEnvelope<TResult>>;
  cancel: () => void;
}

export interface HeartbeatResult {
  rttMs: number;
  obstacleGuardEnabled?: boolean;
}

export interface RosbridgeClientOptions {
  webSocketFactory?: WebSocketFactory;
  reconnectBaseMs?: number;
  reconnectMaxMs?: number;
  reconnectFactor?: number;
  heartbeatIntervalMs?: number;
  heartbeatTimeoutMs?: number;
  maxMissedHeartbeats?: number;
  defaultServiceTimeoutMs?: number;
  now?: () => number;
  onStateChange?: (state: ConnectionState, error?: string | null) => void;
  onHeartbeat?: (info: HeartbeatResult) => void;
}

interface SubscriptionEntry {
  id: string;
  topic: string;
  type: string;
  callback: (msg: unknown) => void;
  options?: SubscribeOptions;
}

interface PendingServiceCall {
  resolve: (value: unknown) => void;
  reject: (reason: Error) => void;
  timer: ReturnType<typeof setTimeout>;
}

interface PendingActionGoal {
  action: string;
  resolve: (envelope: ActionResultEnvelope<unknown>) => void;
  reject: (reason: Error) => void;
  onFeedback?: (feedback: unknown) => void;
}

interface GetParametersResponse {
  values?: Array<{
    type?: number;
    bool_value?: boolean;
  }>;
}

function defaultWebSocketFactory(url: string): WebSocketLike {
  const WS = (globalThis as { WebSocket?: new (u: string) => WebSocketLike }).WebSocket;
  if (!WS) {
    throw new Error('WebSocket implementation is unavailable in this environment');
  }
  return new WS(url);
}

/**
 * Pure TypeScript rosbridge v2 WebSocket client supporting ROS 2 topics,
 * services, actions, automatic resubscribe, exponential-backoff reconnect,
 * and /mentorpi_base/get_parameters RTT heartbeat.
 */
export class RosbridgeClient {
  private readonly wsFactory: WebSocketFactory;
  private readonly reconnectBaseMs: number;
  private readonly reconnectMaxMs: number;
  private readonly reconnectFactor: number;
  private readonly heartbeatIntervalMs: number;
  private readonly heartbeatTimeoutMs: number;
  private readonly maxMissedHeartbeats: number;
  private readonly defaultServiceTimeoutMs: number;
  private readonly now: () => number;
  private readonly onStateChange?: (state: ConnectionState, error?: string | null) => void;
  private readonly onHeartbeat?: (info: HeartbeatResult) => void;

  private ws: WebSocketLike | null = null;
  private url: string | null = null;
  private state: ConnectionState = 'disconnected';
  private lastError: string | null = null;
  private intentionalDisconnect = false;
  private connectionGen = 0;
  private nextId = 1;
  private reconnectAttempt = 0;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private heartbeatTimer: ReturnType<typeof setInterval> | null = null;
  private heartbeatInFlight = false;
  private missedHeartbeats = 0;

  private readonly advertised = new Map<string, string>();
  private readonly subscriptions = new Map<string, SubscriptionEntry>();
  private readonly pendingServices = new Map<string, PendingServiceCall>();
  private readonly pendingActions = new Map<string, PendingActionGoal>();

  constructor(options: RosbridgeClientOptions = {}) {
    this.wsFactory = options.webSocketFactory ?? defaultWebSocketFactory;
    this.reconnectBaseMs = options.reconnectBaseMs ?? 1500;
    this.reconnectMaxMs = options.reconnectMaxMs ?? 5000;
    this.reconnectFactor = options.reconnectFactor ?? 1.5;
    this.heartbeatIntervalMs = options.heartbeatIntervalMs ?? 5000;
    this.heartbeatTimeoutMs = options.heartbeatTimeoutMs ?? 4000;
    this.maxMissedHeartbeats = options.maxMissedHeartbeats ?? 3;
    this.defaultServiceTimeoutMs = options.defaultServiceTimeoutMs ?? 10000;
    this.now = options.now ?? (() => Date.now());
    this.onStateChange = options.onStateChange;
    this.onHeartbeat = options.onHeartbeat;
  }

  public getState(): ConnectionState {
    return this.state;
  }

  public isConnected(): boolean {
    return this.state === 'connected' && this.ws !== null && this.ws.readyState === WS_READY_STATE_OPEN;
  }

  public getUrl(): string | null {
    return this.url;
  }

  public connect(url: string): void {
    this.clearReconnectTimer();
    this.stopHeartbeat();
    this.connectionGen += 1;

    if (this.ws) {
      const oldWs = this.ws;
      this.ws = null;
      this.detachSocketHandlers(oldWs);
      try {
        oldWs.close(1000, 'Reconnecting');
      } catch {
        // Ignore close errors on stale socket
      }
    }

    this.rejectAllPending(new Error('Connection reset'));
    this.url = url;
    this.intentionalDisconnect = false;
    this.reconnectAttempt = 0;
    this.missedHeartbeats = 0;
    this.lastError = null;
    this.setState('connecting', null);
    this.openSocket();
  }

  public disconnect(): void {
    this.intentionalDisconnect = true;
    this.clearReconnectTimer();
    this.stopHeartbeat();
    this.connectionGen += 1;

    if (this.ws) {
      const oldWs = this.ws;
      this.ws = null;
      this.detachSocketHandlers(oldWs);
      try {
        oldWs.close(1000, 'Client disconnect');
      } catch {
        // Ignore close errors
      }
    }

    this.rejectAllPending(new Error('Disconnected'));
    this.reconnectAttempt = 0;
    this.missedHeartbeats = 0;
    this.setState('disconnected', null);
  }

  public advertise(topic: string, type: string): void {
    const existing = this.advertised.get(topic);
    this.advertised.set(topic, type);
    if (this.isConnected() && existing !== type) {
      this.sendJson({ op: 'advertise', topic, type });
    }
  }

  public unadvertise(topic: string): void {
    if (!this.advertised.delete(topic)) {
      return;
    }
    if (this.isConnected()) {
      this.sendJson({ op: 'unadvertise', topic });
    }
  }

  public publish<T>(topic: string, msg: T, type?: string): boolean {
    if (type && !this.advertised.has(topic)) {
      this.advertise(topic, type);
    }
    if (!this.isConnected()) {
      return false;
    }
    return this.sendJson({ op: 'publish', topic, msg });
  }

  public subscribe<T>(
    topic: string,
    type: string,
    callback: (msg: T) => void,
    options?: SubscribeOptions,
  ): () => void {
    const id = `sub_${this.nextId++}`;
    const entry: SubscriptionEntry = {
      id,
      topic,
      type,
      callback: callback as (msg: unknown) => void,
      options,
    };
    this.subscriptions.set(id, entry);

    if (this.isConnected()) {
      this.sendSubscribe(entry);
    }

    return () => {
      if (!this.subscriptions.delete(id)) {
        return;
      }
      if (this.isConnected()) {
        this.sendJson({ op: 'unsubscribe', id, topic });
      }
    };
  }

  public callService<Req extends object = Record<string, unknown>, Res = unknown>(
    service: string,
    type: string,
    args?: Req,
    timeoutMs: number = this.defaultServiceTimeoutMs,
  ): Promise<Res> {
    if (!this.isConnected()) {
      return Promise.reject(new Error(`Cannot call service ${service}: not connected`));
    }

    const id = `srv_${this.nextId++}`;
    return new Promise<Res>((resolve, reject) => {
      const timer = setTimeout(() => {
        if (this.pendingServices.delete(id)) {
          reject(new Error(`Service call ${service} timed out after ${timeoutMs}ms`));
        }
      }, timeoutMs);

      this.pendingServices.set(id, {
        resolve: resolve as (v: unknown) => void,
        reject,
        timer,
      });

      const ok = this.sendJson({
        op: 'call_service',
        id,
        service,
        type,
        args: args ?? {},
      });

      if (!ok) {
        clearTimeout(timer);
        this.pendingServices.delete(id);
        reject(new Error(`Failed to send service request ${service}`));
      }
    });
  }

  public sendActionGoal<
    TGoal extends object = Record<string, unknown>,
    TFeedback = unknown,
    TResult = unknown,
  >(
    action: string,
    actionType: string,
    args: TGoal,
    onFeedback?: (feedback: TFeedback) => void,
  ): ActionGoalHandle<TResult> {
    const id = `act_${this.nextId++}`;

    if (!this.isConnected()) {
      return {
        id,
        promise: Promise.reject(new Error(`Cannot send action goal ${action}: not connected`)),
        cancel: () => undefined,
      };
    }

    const promise = new Promise<ActionResultEnvelope<TResult>>((resolve, reject) => {
      this.pendingActions.set(id, {
        action,
        resolve: resolve as (env: ActionResultEnvelope<unknown>) => void,
        reject,
        onFeedback: onFeedback as ((fb: unknown) => void) | undefined,
      });

      const ok = this.sendJson({
        op: 'send_action_goal',
        id,
        action,
        action_type: actionType,
        args,
        feedback: true,
      });

      if (!ok) {
        this.pendingActions.delete(id);
        reject(new Error(`Failed to send action goal ${action}`));
      }
    });

    return {
      id,
      promise,
      cancel: () => {
        this.cancelActionGoal(id, action);
      },
    };
  }

  public cancelActionGoal(id: string, action: string): boolean {
    if (!this.isConnected()) {
      return false;
    }
    return this.sendJson({
      op: 'cancel_action_goal',
      id,
      action,
    });
  }

  /**
   * Probe RTT and obstacle_guard parameter via /mentorpi_base/get_parameters.
   * Used as heartbeat since rosapi is not launched in remote.launch.py.
   */
  public async probeHeartbeat(): Promise<HeartbeatResult | null> {
    if (!this.isConnected() || this.heartbeatInFlight) {
      return null;
    }
    const gen = this.connectionGen;
    this.heartbeatInFlight = true;
    const t0 = this.now();

    try {
      const res = await this.callService<{ names: string[] }, GetParametersResponse>(
        SERVICES.baseGetParameters.name,
        SERVICES.baseGetParameters.type,
        { names: ['obstacle_guard'] },
        this.heartbeatTimeoutMs,
      );
      if (gen !== this.connectionGen || !this.isConnected()) {
        return null;
      }

      const rttMs = Math.max(0, Math.round(this.now() - t0));
      const firstParam = res?.values?.[0];
      const obstacleGuardEnabled =
        firstParam &&
        firstParam.type === ROS_PARAMETER_TYPE.BOOL &&
        typeof firstParam.bool_value === 'boolean'
          ? firstParam.bool_value
          : undefined;

      this.missedHeartbeats = 0;
      const info: HeartbeatResult = { rttMs, obstacleGuardEnabled };
      this.onHeartbeat?.(info);
      return info;
    } catch {
      if (gen !== this.connectionGen || !this.isConnected()) {
        return null;
      }
      this.missedHeartbeats += 1;
      if (this.missedHeartbeats >= this.maxMissedHeartbeats && this.ws) {
        // Force socket close to recover from half-open WiFi drop.
        try {
          this.ws.close(4000, 'Heartbeat timeout');
        } catch {
          // Ignore close error
        }
      }
      return null;
    } finally {
      if (gen === this.connectionGen) {
        this.heartbeatInFlight = false;
      }
    }
  }

  // ---- internals ----

  private openSocket(): void {
    if (!this.url) {
      return;
    }
    const gen = this.connectionGen;
    let ws: WebSocketLike;
    try {
      ws = this.wsFactory(this.url);
    } catch (err) {
      const message = err instanceof Error ? err.message : String(err);
      this.lastError = message;
      this.setState('error', message);
      this.scheduleReconnect();
      return;
    }

    this.ws = ws;

    ws.onopen = () => {
      if (gen !== this.connectionGen) return;
      this.reconnectAttempt = 0;
      this.missedHeartbeats = 0;
      this.state = 'connected';
      this.lastError = null;
      this.restoreSession();
      this.onStateChange?.('connected', null);
      this.startHeartbeat();
    };

    ws.onmessage = (ev) => {
      if (gen !== this.connectionGen) return;
      this.handleMessage(ev.data);
    };

    ws.onerror = () => {
      if (gen !== this.connectionGen) return;
      this.lastError = `WebSocket error (${this.url})`;
      if (this.state === 'connecting') {
        this.setState('error', this.lastError);
      }
    };

    ws.onclose = (ev) => {
      if (gen !== this.connectionGen) return;
      this.stopHeartbeat();
      this.ws = null;
      this.rejectAllPending(new Error('WebSocket closed'));

      if (this.intentionalDisconnect) {
        this.setState('disconnected', null);
        return;
      }

      const reason = ev?.reason || this.lastError || 'Connection closed';
      this.lastError = reason;
      this.setState('reconnecting', reason);
      this.scheduleReconnect();
    };
  }

  private restoreSession(): void {
    for (const [topic, type] of this.advertised.entries()) {
      this.sendJson({ op: 'advertise', topic, type });
    }
    for (const entry of this.subscriptions.values()) {
      this.sendSubscribe(entry);
    }
  }

  private sendSubscribe(entry: SubscriptionEntry): void {
    const payload: Record<string, unknown> = {
      op: 'subscribe',
      id: entry.id,
      topic: entry.topic,
      type: entry.type,
    };
    if (entry.options?.throttle_rate !== undefined) {
      payload.throttle_rate = entry.options.throttle_rate;
    }
    if (entry.options?.queue_length !== undefined) {
      payload.queue_length = entry.options.queue_length;
    }
    this.sendJson(payload);
  }

  private handleMessage(rawData: unknown): void {
    if (typeof rawData !== 'string') {
      return;
    }
    let msg: Record<string, unknown>;
    try {
      const parsed = JSON.parse(rawData);
      if (!parsed || typeof parsed !== 'object') {
        return;
      }
      msg = parsed as Record<string, unknown>;
    } catch {
      return;
    }

    const op = msg.op;
    if (op === 'publish') {
      const topic = msg.topic;
      if (typeof topic !== 'string') return;
      const entries = Array.from(this.subscriptions.values());
      for (const entry of entries) {
        if (entry.topic === topic) {
          try {
            entry.callback(msg.msg);
          } catch {
            // Isolate subscriber callback errors from client receive loop
          }
        }
      }
      return;
    }

    if (op === 'service_response') {
      const id = msg.id;
      if (typeof id !== 'string') return;
      const pending = this.pendingServices.get(id);
      if (!pending) return;
      this.pendingServices.delete(id);
      clearTimeout(pending.timer);

      if (msg.result === false) {
        const detail =
          typeof msg.values === 'string'
            ? msg.values
            : msg.values !== undefined
              ? JSON.stringify(msg.values)
              : 'Service call failed';
        pending.reject(new Error(detail));
      } else {
        pending.resolve(msg.values);
      }
      return;
    }

    if (op === 'action_feedback') {
      const id = msg.id;
      if (typeof id !== 'string') return;
      const pending = this.pendingActions.get(id);
      if (!pending || !pending.onFeedback) return;
      try {
        pending.onFeedback(msg.values);
      } catch {
        // Isolate callback errors
      }
      return;
    }

    if (op === 'action_result') {
      const id = msg.id;
      if (typeof id !== 'string') return;
      const pending = this.pendingActions.get(id);
      if (!pending) return;
      this.pendingActions.delete(id);

      const ok = msg.result !== false;
      const isErrorString = !ok && typeof msg.values === 'string';
      pending.resolve({
        id,
        action: typeof msg.action === 'string' ? msg.action : pending.action,
        result: ok,
        status: typeof msg.status === 'number' ? msg.status : undefined,
        values: isErrorString ? undefined : msg.values,
        error: isErrorString ? (msg.values as string) : undefined,
      });
    }
  }

  private scheduleReconnect(): void {
    if (this.intentionalDisconnect || !this.url) {
      return;
    }
    this.clearReconnectTimer();
    const delay = Math.min(
      this.reconnectMaxMs,
      Math.round(this.reconnectBaseMs * Math.pow(this.reconnectFactor, this.reconnectAttempt)),
    );
    this.reconnectAttempt += 1;
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      if (!this.intentionalDisconnect) {
        this.openSocket();
      }
    }, delay);
  }

  private clearReconnectTimer(): void {
    if (this.reconnectTimer !== null) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  private startHeartbeat(): void {
    this.stopHeartbeat();
    void this.probeHeartbeat();
    if (this.heartbeatIntervalMs > 0) {
      this.heartbeatTimer = setInterval(() => {
        void this.probeHeartbeat();
      }, this.heartbeatIntervalMs);
    }
  }

  private stopHeartbeat(): void {
    if (this.heartbeatTimer !== null) {
      clearInterval(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
    this.heartbeatInFlight = false;
  }

  private sendJson(payload: Record<string, unknown>): boolean {
    if (!this.ws || this.ws.readyState !== WS_READY_STATE_OPEN) {
      return false;
    }
    try {
      this.ws.send(JSON.stringify(payload));
      return true;
    } catch {
      return false;
    }
  }

  private detachSocketHandlers(ws: WebSocketLike): void {
    ws.onopen = null;
    ws.onmessage = null;
    ws.onerror = null;
    ws.onclose = null;
  }

  private rejectAllPending(error: Error): void {
    for (const [id, pending] of this.pendingServices.entries()) {
      clearTimeout(pending.timer);
      this.pendingServices.delete(id);
      pending.reject(error);
    }
    for (const [id, pending] of this.pendingActions.entries()) {
      this.pendingActions.delete(id);
      pending.reject(error);
    }
  }

  private setState(state: ConnectionState, error: string | null): void {
    this.state = state;
    this.lastError = error;
    this.onStateChange?.(state, error);
  }
}
