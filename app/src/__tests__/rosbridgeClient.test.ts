import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import {
  RosbridgeClient,
  WS_READY_STATE_OPEN,
  type HeartbeatResult,
  type WebSocketLike,
} from '../ros/rosbridgeClient';
import { ACTIONS, ROS_PARAMETER_TYPE, SERVICES } from '../ros/topics';
import type { ConnectionState } from '../types/app';

class MockWebSocket implements WebSocketLike {
  public readyState = 0; // CONNECTING
  public onopen: ((ev?: unknown) => void) | null = null;
  public onmessage: ((ev: { data: unknown }) => void) | null = null;
  public onerror: ((ev?: unknown) => void) | null = null;
  public onclose: ((ev?: { code?: number; reason?: string }) => void) | null = null;

  public readonly url: string;
  public readonly sent: Array<Record<string, unknown>> = [];
  public closed = false;

  constructor(url: string) {
    this.url = url;
  }

  public send(data: string): void {
    this.sent.push(JSON.parse(data) as Record<string, unknown>);
  }

  public close(code?: number, reason?: string): void {
    if (this.closed) return;
    this.closed = true;
    this.readyState = 3; // CLOSED
    this.onclose?.({ code, reason });
  }

  public simulateOpen(): void {
    this.readyState = WS_READY_STATE_OPEN;
    this.onopen?.({});
  }

  public simulateMessage(payload: Record<string, unknown>): void {
    this.onmessage?.({ data: JSON.stringify(payload) });
  }

  public simulateDrop(reason = 'network dropped'): void {
    this.readyState = 3;
    this.closed = true;
    this.onclose?.({ code: 1006, reason });
  }
}

describe('RosbridgeClient', () => {
  let sockets: MockWebSocket[];
  let nowMs: number;

  beforeEach(() => {
    vi.useFakeTimers();
    sockets = [];
    nowMs = 10000;
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  function createClient(
    overrides: Partial<ConstructorParameters<typeof RosbridgeClient>[0]> = {},
  ) {
    const states: ConnectionState[] = [];
    const heartbeats: HeartbeatResult[] = [];
    const client = new RosbridgeClient({
      webSocketFactory: (url) => {
        const ws = new MockWebSocket(url);
        sockets.push(ws);
        return ws;
      },
      now: () => nowMs,
      onStateChange: (s) => states.push(s),
      onHeartbeat: (h) => heartbeats.push(h),
      ...overrides,
    });
    return { client, states, heartbeats };
  }

  it('handles advertise, publish, subscribe with options, message routing, and unsubscribe', () => {
    const { client, states } = createClient({ heartbeatIntervalMs: 0 });
    client.connect('ws://192.168.8.117:9090');
    expect(states).toEqual(['connecting']);
    expect(sockets).toHaveLength(1);

    const ws = sockets[0];
    ws.simulateOpen();
    expect(client.isConnected()).toBe(true);
    expect(states).toEqual(['connecting', 'connected']);

    // Advertise & publish
    client.advertise('/cmd_vel', 'geometry_msgs/msg/Twist');
    const ok = client.publish('/cmd_vel', { linear: { x: 0.2, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } });
    expect(ok).toBe(true);
    expect(ws.sent.some((m) => m.op === 'advertise' && m.topic === '/cmd_vel')).toBe(true);
    expect(ws.sent.some((m) => m.op === 'publish' && m.topic === '/cmd_vel')).toBe(true);

    // Subscribe with throttle_rate and queue_length
    const received: unknown[] = [];
    const unsub = client.subscribe(
      '/scan',
      'sensor_msgs/msg/LaserScan',
      (msg) => received.push(msg),
      { throttle_rate: 120, queue_length: 1 },
    );
    const subMsg = ws.sent.find((m) => m.op === 'subscribe' && m.topic === '/scan');
    expect(subMsg).toBeDefined();
    expect(subMsg?.throttle_rate).toBe(120);
    expect(subMsg?.queue_length).toBe(1);

    ws.simulateMessage({ op: 'publish', topic: '/scan', msg: { ranges: [1.0, 2.0] } });
    expect(received).toEqual([{ ranges: [1.0, 2.0] }]);

    // Unsubscribe stops routing and sends unsubscribe op
    unsub();
    expect(ws.sent.some((m) => m.op === 'unsubscribe' && m.topic === '/scan')).toBe(true);
    ws.simulateMessage({ op: 'publish', topic: '/scan', msg: { ranges: [3.0] } });
    expect(received).toHaveLength(1);

    client.disconnect();
  });

  it('calls ROS 2 services, resolves on success, rejects on error or timeout', async () => {
    const { client } = createClient({ heartbeatIntervalMs: 0 });
    client.connect('ws://192.168.8.117:9090');
    const ws = sockets[0];
    ws.simulateOpen();

    // Success case
    const p1 = client.callService('/mode/set', 'mentorpi_msgs/srv/SetMode', {
      mode: 'slam_2d',
      map_file: '',
      database_path: '',
      load_all_nodes: false,
    });
    const req1 = ws.sent.find((m) => m.op === 'call_service' && m.service === '/mode/set');
    expect(req1).toBeDefined();
    ws.simulateMessage({
      op: 'service_response',
      id: req1!.id,
      service: '/mode/set',
      result: true,
      values: { success: true, message: 'switched to slam_2d', current_mode: 'slam_2d' },
    });
    await expect(p1).resolves.toEqual({
      success: true,
      message: 'switched to slam_2d',
      current_mode: 'slam_2d',
    });

    // Server result=false rejection
    const p2 = client.callService('/follow/reset', 'std_srvs/srv/Trigger', {});
    const req2 = ws.sent.find((m) => m.op === 'call_service' && m.service === '/follow/reset');
    ws.simulateMessage({
      op: 'service_response',
      id: req2!.id,
      service: '/follow/reset',
      result: false,
      values: 'service unavailable',
    });
    await expect(p2).rejects.toThrow('service unavailable');

    // Timeout rejection
    const p3 = client.callService('/mode/list_maps', 'mentorpi_msgs/srv/ListMaps', { mode: 'loc_2d' }, 500);
    vi.advanceTimersByTime(500);
    await expect(p3).rejects.toThrow(/timed out/);

    client.disconnect();
  });

  it('supports ROS 2 action goals: send_action_goal, action_feedback, action_result, and cancel_action_goal', async () => {
    const { client } = createClient({ heartbeatIntervalMs: 0 });
    client.connect('ws://192.168.8.117:9090');
    const ws = sockets[0];
    ws.simulateOpen();

    const feedbacks: Array<{ traveled: number; progress: number }> = [];
    const handle = client.sendActionGoal(
      ACTIONS.motionPrimitive.name,
      ACTIONS.motionPrimitive.type,
      { type: 'forward', distance: 0.5, max_speed: 0, timeout: 0 },
      (fb: { traveled: number; progress: number }) => feedbacks.push(fb),
    );

    const sendMsg = ws.sent.find((m) => m.op === 'send_action_goal');
    expect(sendMsg).toEqual({
      op: 'send_action_goal',
      id: handle.id,
      action: '/motion/primitive',
      action_type: 'mentorpi_msgs/action/MotionPrimitive',
      args: { type: 'forward', distance: 0.5, max_speed: 0, timeout: 0 },
      feedback: true,
    });

    // Feedback routing
    ws.simulateMessage({
      op: 'action_feedback',
      id: handle.id,
      action: '/motion/primitive',
      values: { traveled: 0.25, progress: 0.5 },
    });
    expect(feedbacks).toEqual([{ traveled: 0.25, progress: 0.5 }]);

    // Cancel sends cancel_action_goal
    handle.cancel();
    expect(ws.sent.some((m) => m.op === 'cancel_action_goal' && m.id === handle.id && m.action === '/motion/primitive')).toBe(
      true,
    );

    // Final action_result resolves promise
    ws.simulateMessage({
      op: 'action_result',
      id: handle.id,
      action: '/motion/primitive',
      status: 5,
      result: false,
      values: { success: false, message: 'canceled', traveled: 0.27 },
    });

    const result = await handle.promise;
    expect(result).toEqual({
      id: handle.id,
      action: '/motion/primitive',
      result: false,
      status: 5,
      values: { success: false, message: 'canceled', traveled: 0.27 },
      error: undefined,
    });

    client.disconnect();
  });

  it('auto-reconnects with exponential backoff (1.5s..5s), resubscribes cleanly, and honors intentional disconnect', () => {
    const { client, states } = createClient({ heartbeatIntervalMs: 0 });
    client.advertise('/cmd_vel', 'geometry_msgs/msg/Twist');
    const cb = vi.fn();
    client.subscribe('/mode/status', 'std_msgs/msg/String', cb);

    client.connect('ws://192.168.8.117:9090');
    sockets[0].simulateOpen();

    // Verify no duplicate subscribe/advertise on initial open
    expect(sockets[0].sent.filter((m) => m.op === 'advertise' && m.topic === '/cmd_vel')).toHaveLength(1);
    expect(sockets[0].sent.filter((m) => m.op === 'subscribe' && m.topic === '/mode/status')).toHaveLength(1);

    // Drop #1 -> waits 1500ms
    sockets[0].simulateDrop();
    expect(states[states.length - 1]).toBe('reconnecting');
    vi.advanceTimersByTime(1499);
    expect(sockets).toHaveLength(1);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(2);

    // Drop #2 without opening -> waits 2250ms
    sockets[1].simulateDrop();
    vi.advanceTimersByTime(2249);
    expect(sockets).toHaveLength(2);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(3);

    // Drop #3 -> waits 3375ms
    sockets[2].simulateDrop();
    vi.advanceTimersByTime(3374);
    expect(sockets).toHaveLength(3);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(4);

    // Drop #4 -> capped at 5000ms
    sockets[3].simulateDrop();
    vi.advanceTimersByTime(4999);
    expect(sockets).toHaveLength(4);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(5);

    // Socket #5 opens -> automatically re-advertises and re-subscribes once
    sockets[4].simulateOpen();
    expect(sockets[4].sent.filter((m) => m.op === 'advertise' && m.topic === '/cmd_vel')).toHaveLength(1);
    expect(sockets[4].sent.filter((m) => m.op === 'subscribe' && m.topic === '/mode/status')).toHaveLength(1);

    sockets[4].simulateMessage({ op: 'publish', topic: '/mode/status', msg: { data: 'slam_2d' } });
    expect(cb).toHaveBeenCalledWith({ data: 'slam_2d' });

    // Intentional disconnect must NOT reconnect
    client.disconnect();
    expect(client.getState()).toBe('disconnected');
    vi.advanceTimersByTime(20000);
    expect(sockets).toHaveLength(5);
  });

  it('runs 5s RTT heartbeat via /mentorpi_base/get_parameters and syncs obstacleGuardEnabled', async () => {
    const { client, heartbeats } = createClient({
      heartbeatIntervalMs: 5000,
      heartbeatTimeoutMs: 2000,
    });
    client.connect('ws://192.168.8.117:9090');
    const ws = sockets[0];
    ws.simulateOpen();

    // Immediate heartbeat probe on open
    const hbReq1 = ws.sent.find(
      (m) => m.op === 'call_service' && m.service === SERVICES.baseGetParameters.name,
    );
    expect(hbReq1).toBeDefined();
    expect(hbReq1?.args).toEqual({ names: ['obstacle_guard'] });

    // Simulate 28ms RTT response with obstacle_guard = true
    nowMs += 28;
    ws.simulateMessage({
      op: 'service_response',
      id: hbReq1!.id,
      service: SERVICES.baseGetParameters.name,
      result: true,
      values: {
        values: [{ type: ROS_PARAMETER_TYPE.BOOL, bool_value: true }],
      },
    });
    await Promise.resolve();
    await Promise.resolve();

    expect(heartbeats).toEqual([{ rttMs: 28, obstacleGuardEnabled: true }]);

    // Advance 5000ms -> 2nd periodic heartbeat
    vi.advanceTimersByTime(5000);
    const hbReqs = ws.sent.filter(
      (m) => m.op === 'call_service' && m.service === SERVICES.baseGetParameters.name,
    );
    expect(hbReqs).toHaveLength(2);

    nowMs += 42;
    ws.simulateMessage({
      op: 'service_response',
      id: hbReqs[1].id,
      service: SERVICES.baseGetParameters.name,
      result: true,
      values: {
        values: [{ type: ROS_PARAMETER_TYPE.BOOL, bool_value: false }],
      },
    });
    await Promise.resolve();
    await Promise.resolve();

    expect(heartbeats).toEqual([
      { rttMs: 28, obstacleGuardEnabled: true },
      { rttMs: 42, obstacleGuardEnabled: false },
    ]);

    client.disconnect();
  });

  it('rejects pending services/actions on disconnect and forces reconnect after consecutive heartbeat timeouts', async () => {
    const { client } = createClient({
      heartbeatIntervalMs: 5000,
      heartbeatTimeoutMs: 1000,
      maxMissedHeartbeats: 2,
    });
    client.connect('ws://192.168.8.117:9090');
    const ws = sockets[0];
    ws.simulateOpen();

    // Start a service call and an action goal without answering
    const srvPromise = client.callService('/mode/set', 'mentorpi_msgs/srv/SetMode', { mode: 'idle' });
    const actHandle = client.sendActionGoal(
      ACTIONS.motionPrimitive.name,
      ACTIONS.motionPrimitive.type,
      { type: 'rotate', distance: 1.57, max_speed: 0, timeout: 0 },
    );

    // 1st immediate heartbeat times out at +1000ms
    vi.advanceTimersByTime(1000);
    await Promise.resolve();
    expect(ws.closed).toBe(false);

    // 2nd heartbeat starts at +5000ms and times out at +6000ms -> forces close -> reconnecting
    vi.advanceTimersByTime(5000);
    await Promise.resolve();
    expect(ws.closed).toBe(true);
    expect(client.getState()).toBe('reconnecting');

    await expect(srvPromise).rejects.toThrow(/WebSocket closed/);
    await expect(actHandle.promise).rejects.toThrow(/WebSocket closed/);

    // Calling services/actions while disconnected rejects cleanly
    await expect(
      client.callService('/mode/list_maps', 'mentorpi_msgs/srv/ListMaps', { mode: 'loc_2d' }),
    ).rejects.toThrow(/not connected/);
    const offlineGoal = client.sendActionGoal(
      ACTIONS.motionPrimitive.name,
      ACTIONS.motionPrimitive.type,
      { type: 'forward', distance: 0.5, max_speed: 0, timeout: 0 },
    );
    await expect(offlineGoal.promise).rejects.toThrow(/not connected/);

    client.disconnect();
  });

  it('guards heartbeatInFlight by connectionGen across fast reconnects', async () => {
    const { client, heartbeats } = createClient({
      heartbeatIntervalMs: 5000,
      heartbeatTimeoutMs: 4000,
    });

    // Connection #1 opens and starts heartbeat #1 (left unanswered)
    client.connect('ws://192.168.8.117:9090');
    const ws1 = sockets[0];
    ws1.simulateOpen();
    expect(
      ws1.sent.filter(
        (m) => m.op === 'call_service' && m.service === SERVICES.baseGetParameters.name,
      ),
    ).toHaveLength(1);

    // Immediately switch to connection #2 before heartbeat #1 resolves/rejects
    client.connect('ws://192.168.8.118:9090');
    const ws2 = sockets[1];
    ws2.simulateOpen();

    // Flush microtasks so heartbeat #1's rejection & finally() execute
    await Promise.resolve();
    await Promise.resolve();

    // Heartbeat #2 on ws2 is still in-flight; calling probeHeartbeat() must NOT overlap
    const duplicate = await client.probeHeartbeat();
    expect(duplicate).toBeNull();
    const ws2Heartbeats = ws2.sent.filter(
      (m) => m.op === 'call_service' && m.service === SERVICES.baseGetParameters.name,
    );
    expect(ws2Heartbeats).toHaveLength(1);

    // Answering ws2's heartbeat completes cleanly and releases the in-flight guard
    nowMs += 19;
    ws2.simulateMessage({
      op: 'service_response',
      id: ws2Heartbeats[0].id,
      service: SERVICES.baseGetParameters.name,
      result: true,
      values: { values: [{ type: ROS_PARAMETER_TYPE.BOOL, bool_value: true }] },
    });
    await Promise.resolve();
    await Promise.resolve();

    expect(heartbeats).toEqual([{ rttMs: 19, obstacleGuardEnabled: true }]);

    client.disconnect();
  });
});
