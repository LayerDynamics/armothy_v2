import { useEffect, useState } from "react";

export interface JointTelemetry {
  angle_deg: number;
  angle_rad: number;
  steps: number;
  speed_hz: number;
  speed_deg_s: number;
  enc_counts: number;
  enc_deg: number;
  following_error_deg: number;
  enc_ab: number;
  enc_fault: boolean;
  home_switch: boolean;
}

export interface AdxlSensorTelemetry {
  enabled: boolean;
  address: string;
  ready: boolean;
  fault: string | null;
  samples_total: number;
  last_batch_count: number;
  latest_m_s2: [number, number, number] | null;
  rms_g: number | null;
  peak_g: number | null;
  last_read_ts: number | null;
}

export interface ArmothySnapshot {
  ts: number;
  ms: number;
  connected: boolean;
  stale_telemetry?: boolean;
  last_error?: string | null;
  port: string;
  fault_hold: boolean;
  fault: string;
  en_grav: boolean;
  en_other: boolean;
  homed: [boolean, boolean];
  mode: [number, number];
  operator_id: string | null;
  recording: boolean;
  joints: {
    J1: JointTelemetry;
    J2: JointTelemetry;
  };
  fk: { x: number; y: number; z: number };
  gripper?: { opening_mm: number; steps: number };
  joints_6dof_deg?: number[];
  adxl?: {
    base: AdxlSensorTelemetry;
    upper_arm: AdxlSensorTelemetry;
  };
}

export interface IkBranch {
  branch: number;
  j1_rad: number;
  j2_rad: number;
  j1_deg: number;
  j2_deg: number;
}

export interface Waypoint {
  j1_deg: number;
  j2_deg: number;
  speed_scale: number;
  dwell_s: number;
}

export interface ConfigSummary {
  shoulder_height_m: number;
  upper_arm_len_m: number;
  joints: Record<
    string,
    {
      gear_ratio: number;
      microsteps_per_rev: number;
      encoder_cpr: number;
      min_deg: number;
      max_deg: number;
      max_speed_deg_s: number;
      max_accel_deg_s2: number;
      following_error_limit_deg: number;
      gravity_loaded: boolean;
    }
  >;
}

const CLIENT_ID = `web-${Math.random().toString(36).slice(2, 8)}`;
export function getClientId(): string {
  return CLIENT_ID;
}

async function req<T>(path: string, method = "GET", body?: unknown): Promise<T> {
  const res = await fetch(path, {
    method,
    headers: {
      "Content-Type": "application/json",
      "X-Client-Id": CLIENT_ID,
    },
    body: body !== undefined ? JSON.stringify(body) : undefined,
  });
  if (!res.ok) {
    const err = await res.json().catch(() => ({ detail: res.statusText }));
    throw new Error(err.detail || `HTTP ${res.status}`);
  }
  return res.json() as Promise<T>;
}

export const api = {
  getConfig: () => req<ConfigSummary>("/api/config"),
  acquireLease: (force = false) =>
    req<{ operator_id: string | null; granted: boolean }>("/api/lease/acquire", "POST", {
      client_id: CLIENT_ID,
      force,
    }),
  releaseLease: () =>
    req<{ operator_id: string | null }>("/api/lease/release", "POST", {
      client_id: CLIENT_ID,
    }),
  configureLimits: () => req("/api/configure-limits", "POST"),
  setEnables: (gravity_enabled: boolean, other_enabled: boolean) =>
    req("/api/enables", "POST", { gravity_enabled, other_enabled }),
  home: (joint: "J1" | "J2" | "ALL", direction: -1 | 1 = -1) =>
    req("/api/home", "POST", { joint, direction }),
  benchZero: (joint: "J1" | "J2" | "ALL" = "ALL", open_loop_bench = true) =>
    req("/api/zero", "POST", { joint, open_loop_bench }),
  moveJoint: (joint: "J1" | "J2", deg: number, speed_deg_s?: number) =>
    req("/api/move", "POST", { joint, deg, speed_deg_s }),
  moveAll: (degs: number[], duration_ms = 1500) =>
    req<{ ok: boolean; degs: number[]; steps: number[]; duration_ms: number }>("/api/move-all", "POST", {
      degs,
      duration_ms,
    }),
  setGripper: (opening_mm: number) =>
    req<{ ok: boolean; opening_mm: number }>("/api/gripper", "POST", { opening_mm }),
  zeroGripper: () => req<{ ok: boolean }>("/api/gripper/zero", "POST"),
  moveSync: (j1_deg: number, j2_deg: number, speed_scale = 0.6) =>
    req<{ ok: boolean; duration_s: number }>("/api/move-sync", "POST", {
      j1_deg,
      j2_deg,
      speed_scale,
    }),
  solveIk: (x: number, y: number, z: number) =>
    req<{ branches: IkBranch[] }>("/api/ik", "POST", { x, y, z }),
  moveXyz: (x: number, y: number, z: number, branch: number | null, speed_scale = 0.6) =>
    req<{ ok: boolean; j1_deg: number; j2_deg: number; duration_s: number }>(
      "/api/move-xyz",
      "POST",
      { x, y, z, branch, speed_scale }
    ),
  estop: () => req("/api/estop", "POST"),
  estopDrop: () => req("/api/estop-drop", "POST", { confirm: true }),
  clearFault: () => req("/api/clear-fault", "POST"),
  startRecording: (label = "session") => req<{ path: string }>("/api/recording/start", "POST", { label }),
  stopRecording: () => req<{ path: string | null; samples: number }>("/api/recording/stop", "POST"),
  listSequences: () => req<{ sequences: Record<string, Waypoint[]> }>("/api/sequences"),
  saveSequence: (name: string, waypoints: Waypoint[]) =>
    req("/api/sequences", "POST", { name, waypoints }),
  deleteSequence: (name: string) => req(`/api/sequences/${encodeURIComponent(name)}`, "DELETE"),
  reconfigureAdxl: () => req<{ ok: boolean }>("/api/adxl/reconfigure", "POST"),
};

export function useArmothyTelemetry(maxHistory = 160) {
  const [snapshot, setSnapshot] = useState<ArmothySnapshot | null>(null);
  const [history, setHistory] = useState<ArmothySnapshot[]>([]);
  const [wsConnected, setWsConnected] = useState(false);

  useEffect(() => {
    let closed = false;
    let ws: WebSocket | null = null;
    let retryTimer: number | null = null;

    const connect = () => {
      if (closed) return;
      const proto = window.location.protocol === "https:" ? "wss" : "ws";
      ws = new WebSocket(`${proto}://${window.location.host}/ws/telemetry?client_id=${CLIENT_ID}`);
      ws.onopen = () => setWsConnected(true);
      ws.onmessage = (ev) => {
        try {
          const data = JSON.parse(ev.data) as ArmothySnapshot;
          setSnapshot(data);
          setHistory((prev) => {
            const next = [...prev, data];
            return next.length > maxHistory ? next.slice(next.length - maxHistory) : next;
          });
        } catch {
          // ignore malformed frame
        }
      };
      ws.onclose = () => {
        setWsConnected(false);
        if (!closed) retryTimer = window.setTimeout(connect, 1000);
      };
    };

    connect();
    return () => {
      closed = true;
      if (retryTimer !== null) window.clearTimeout(retryTimer);
      ws?.close();
    };
  }, [maxHistory]);

  return { snapshot, history, wsConnected };
}
