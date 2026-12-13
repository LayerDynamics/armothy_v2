import { useState } from "react";
import { Compass, Crosshair, Home, Play, ShieldCheck } from "lucide-react";
import { api, type ArmothySnapshot, type IkBranch } from "@/lib/api";
import { Arm3DViewport } from "@/components/Arm3DViewport";
import { Badge } from "@/components/ui/badge";
import { Button } from "@/components/ui/button";
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from "@/components/ui/card";
import { Input } from "@/components/ui/input";

interface ControlTabProps {
  snapshot: ArmothySnapshot | null;
  onError: (msg: string) => void;
  onInfo: (msg: string) => void;
}

export function ControlTab({ snapshot, onError, onInfo }: ControlTabProps) {
  const curJ1 = snapshot?.joints.J1.angle_deg ?? 0;
  const curJ2 = snapshot?.joints.J2.angle_deg ?? 0;
  const fk = snapshot?.fk ?? { x: 0, y: 0, z: 0.3 };

  const [targetJ1, setTargetJ1] = useState(0);
  const [targetJ2, setTargetJ2] = useState(0);
  const [speedScale, setSpeedScale] = useState(0.6);
  const [targetWrist, setTargetWrist] = useState<[number, number, number, number, number]>([0, 0, 0, 0, 0]);
  const [gripMm, setGripMm] = useState<number>(40);

  const [xyz, setXyz] = useState({ x: "0.120", y: "0.000", z: "0.254" });
  const [branches, setBranches] = useState<IkBranch[]>([]);
  const [selectedBranch, setSelectedBranch] = useState<number>(0);

  const run = async (fn: () => Promise<unknown>, okMsg?: string) => {
    try {
      await fn();
      if (okMsg) onInfo(okMsg);
    } catch (e) {
      onError((e as Error).message);
    }
  };

  const jog = (joint: "J1" | "J2", deltaDeg: number) => {
    const base = joint === "J1" ? curJ1 : curJ2;
    const min = joint === "J1" ? -180 : -90;
    const max = joint === "J1" ? 180 : 90;
    const next = Math.max(min, Math.min(max, Number((base + deltaDeg).toFixed(2))));
    if (joint === "J1") setTargetJ1(next);
    else setTargetJ2(next);
    void run(() => api.moveJoint(joint, next), `Jogged ${joint} -> ${next.toFixed(1)}°`);
  };

  const moveAll = async () => {
    const [state, config] = await Promise.all([api.getState(), api.getConfig()]);
    if (!state.connected || state.stale_telemetry) {
      throw new Error("A seven-axis move requires current joint positions.");
    }
    const targets = [targetJ1, targetJ2, ...targetWrist];
    let seconds = 0.05; // Minimum MOVE_ALL duration accepted by the controller.
    for (const [i, name] of (["J1", "J2", "J3", "J4", "J5", "J6", "J7"] as const).entries()) {
      const joint = state.joints[name];
      const limits = config.joints[name];
      if (!joint || !Number.isFinite(joint.angle_deg) || !limits ||
          ![limits.microsteps_per_rev, limits.max_speed_deg_s, limits.max_accel_deg_s2]
            .every(value => Number.isFinite(value) && value > 0)) {
        throw new Error(`Missing position or motion limits for ${name}.`);
      }
      const degreesPerStep = 360 / limits.microsteps_per_rev;
      const start = Math.round(joint.angle_deg / degreesPerStep);
      const travel = Math.ceil(Math.abs(targets[i] / degreesPerStep - start)) * degreesPerStep;
      // The firmware spends 20% of the shared time accelerating and 20% braking.
      seconds = Math.max(seconds, travel / (0.8 * limits.max_speed_deg_s * speedScale),
        Math.sqrt(travel / (0.16 * limits.max_accel_deg_s2 * speedScale)));
    }
    const durationMs = Math.ceil(seconds * 1000);
    if (durationMs > 30000) {
      throw new Error("This move exceeds 30 seconds. Increase the speed or choose a closer target.");
    }
    await api.moveAll(targets, durationMs);
  };

  const handleSolveIk = async () => {
    try {
      const res = await api.solveIk(Number(xyz.x), Number(xyz.y), Number(xyz.z));
      setBranches(res.branches);
      setSelectedBranch(0);
      if (res.branches[0]) {
        setTargetJ1(res.branches[0].j1_deg);
        setTargetJ2(res.branches[0].j2_deg);
        if (res.branches[0].joints_deg && res.branches[0].joints_deg.length === 7) {
          setTargetWrist([
            res.branches[0].joints_deg[2],
            res.branches[0].joints_deg[3],
            res.branches[0].joints_deg[4],
            res.branches[0].joints_deg[5],
            res.branches[0].joints_deg[6],
          ]);
        }
      }
      onInfo(`Found ${res.branches.length} valid IK branch(es)`);
    } catch (e) {
      setBranches([]);
      onError((e as Error).message);
    }
  };

  return (
    <div className="grid gap-4 lg:grid-cols-12">
      {/* Left: 3D Twin + Quick Homing Bar */}
      <div className="space-y-4 lg:col-span-7">
        <Arm3DViewport
          j1Deg={curJ1}
          j2Deg={curJ2}
          joints7DofDeg={snapshot?.joints_7dof_deg}
          gripperMm={snapshot?.gripper?.opening_mm ?? gripMm}
          targetJ1Deg={targetJ1}
          targetJ2Deg={targetJ2}
          faultHold={snapshot?.fault_hold}
          fk={fk}
        />

        <Card>
          <CardHeader>
            <CardTitle className="flex items-center gap-2">
              <Home className="h-4 w-4 text-primary" />
              Homing & Safety Setup
            </CardTitle>
            <CardDescription>
              Onboard 2-stage 10 ms debounced homing on ESP32 (approach -&gt; backoff -&gt; zero).
            </CardDescription>
          </CardHeader>
          <CardContent className="flex flex-wrap gap-2">
            <Button size="sm" onClick={() => run(() => api.home("ALL"), "Homing J1 & J2...")}>
              Home ALL
            </Button>
            <Button size="sm" variant="secondary" onClick={() => run(() => api.home("J1"), "Homing J1...")}>
              Home J1
            </Button>
            <Button size="sm" variant="secondary" onClick={() => run(() => api.home("J2"), "Homing J2...")}>
              Home J2
            </Button>
            <Button
              size="sm"
              variant="outline"
              className="border-amber-500/40 text-amber-300 hover:bg-amber-500/10"
              onClick={() =>
                run(
                  () => api.benchZero("ALL", true),
                  "Bench Zero complete (homed in place, open-loop FERR disabled for bare ESP32)"
                )
              }
            >
              Bench Zero (Bare ESP32)
            </Button>
            <Button
              size="sm"
              variant="outline"
              onClick={() => run(() => api.configureLimits(), "Pushed J1/J2 soft limits & FERR to ESP32")}
            >
              <ShieldCheck className="h-3.5 w-3.5" />
              Push Limits
            </Button>
            <Button
              size="sm"
              variant="outline"
              onClick={() => {
                setTargetJ1(Number(curJ1.toFixed(1)));
                setTargetJ2(Number(curJ2.toFixed(1)));
              }}
            >
              Sync Sliders to Live
            </Button>
          </CardContent>
        </Card>
      </div>

      {/* Right: Joint Controls + Cartesian IK */}
      <div className="space-y-4 lg:col-span-5">
        <Card>
          <CardHeader>
            <CardTitle className="flex items-center justify-between">
              <span className="flex items-center gap-2">
                <Compass className="h-4 w-4 text-primary" />
                Joint Space Control
              </span>
              <Badge variant="outline">Speed {Math.round(speedScale * 100)}%</Badge>
            </CardTitle>
          </CardHeader>
          <CardContent className="space-y-4">
            {/* J1 Control */}
            <div className="space-y-2">
              <div className="flex items-center justify-between text-xs">
                <span className="font-medium">J1 Base Yaw (±180°, 6:1)</span>
                <span className="font-mono text-muted-foreground">
                  Live {curJ1.toFixed(1)}° / Target <strong className="text-foreground">{targetJ1.toFixed(1)}°</strong>
                </span>
              </div>
              <input
                type="range"
                min={-180}
                max={180}
                step={0.5}
                value={targetJ1}
                onChange={(e) => setTargetJ1(Number(e.target.value))}
                className="w-full accent-blue-500"
              />
              <div className="flex flex-wrap gap-1.5">
                {[-15, -5, -1, 1, 5, 15].map((d) => (
                  <Button key={d} size="sm" variant="outline" className="h-7 px-2 font-mono text-xs" onClick={() => jog("J1", d)}>
                    {d > 0 ? `+${d}°` : `${d}°`}
                  </Button>
                ))}
              </div>
            </div>

            {/* J2 Control */}
            <div className="space-y-2">
              <div className="flex items-center justify-between text-xs">
                <span className="font-medium">J2 Shoulder Pitch (±90°, 16:1 Gravity)</span>
                <span className="font-mono text-muted-foreground">
                  Live {curJ2.toFixed(1)}° / Target <strong className="text-foreground">{targetJ2.toFixed(1)}°</strong>
                </span>
              </div>
              <input
                type="range"
                min={-90}
                max={90}
                step={0.5}
                value={targetJ2}
                onChange={(e) => setTargetJ2(Number(e.target.value))}
                className="w-full accent-orange-500"
              />
              <div className="flex flex-wrap gap-1.5">
                {[-15, -5, -1, 1, 5, 15].map((d) => (
                  <Button key={d} size="sm" variant="outline" className="h-7 px-2 font-mono text-xs" onClick={() => jog("J2", d)}>
                    {d > 0 ? `+${d}°` : `${d}°`}
                  </Button>
                ))}
              </div>
            </div>

            {/* Speed scale */}
            <div className="space-y-1">
              <div className="flex justify-between text-xs text-muted-foreground">
                <span>Synchronized Speed Scale</span>
                <span className="font-mono">{Math.round(speedScale * 100)}%</span>
              </div>
              <input
                type="range"
                min={0.1}
                max={1.0}
                step={0.05}
                value={speedScale}
                onChange={(e) => setSpeedScale(Number(e.target.value))}
                className="w-full accent-blue-500"
              />
            </div>

            <div className="flex gap-2 pt-1">
              <Button
                className="flex-1"
                onClick={() =>
                  run(
                    () => api.moveSync(targetJ1, targetJ2, speedScale),
                    `MOVE_SYNC -> (${targetJ1.toFixed(1)}°, ${targetJ2.toFixed(1)}°)`
                  )
                }
              >
                <Play className="h-4 w-4" />
                Execute MOVE_SYNC
              </Button>
              <Button
                variant="secondary"
                onClick={() => {
                  setTargetJ1(0);
                  setTargetJ2(0);
                  void run(() => api.moveSync(0, 0, speedScale), "Moving upright to (0°, 0°)");
                }}
              >
                Upright (0, 0)
              </Button>
            </div>
          </CardContent>
        </Card>


        {/* 7-DOF Arm (J3-J7) + 24BYJ-48 Parallel Jaw Gripper Card */}
        <Card>
          <CardHeader>
            <CardTitle className="flex items-center justify-between text-base">
              <span>7-DOF Arm (MOVE_ALL) &amp; 24BYJ-48 Gripper</span>
              <Badge variant="outline">
                {snapshot?.gripper?.opening_mm == null ? "Grip position unavailable" : `Grip ${snapshot.gripper.opening_mm.toFixed(1)} mm`}
              </Badge>
            </CardTitle>
            <CardDescription>
              Coordinated J1–J7 motion (v5 firmware) &amp; 0–40 mm rack-and-pinion gripper.
            </CardDescription>
          </CardHeader>
          <CardContent className="space-y-3">
            {([
              { label: "J3 Upper-Arm Roll (±180°, 4:1)", idx: 0, min: -180, max: 180 },
              { label: "J4 Elbow Pitch (±135°, 24:1)", idx: 1, min: -135, max: 135 },
              { label: "J5 Wrist 1 Pitch (±110°, 4:1)", idx: 2, min: -110, max: 110 },
              { label: "J6 Wrist 2 Yaw (±180°, 4:1)", idx: 3, min: -180, max: 180 },
              { label: "J7 Wrist 3 Tool Roll (±180°, 1:1)", idx: 4, min: -180, max: 180 },
            ] as const).map((w) => (
              <div key={w.label} className="space-y-1">
                <div className="flex justify-between text-xs">
                  <span>{w.label}</span>
                  <span className="font-mono text-muted-foreground">
                    Live {(snapshot?.joints_7dof_deg?.[w.idx + 2] ?? 0).toFixed(1)}° /{" "}
                    <strong className="text-foreground">{targetWrist[w.idx].toFixed(1)}°</strong>
                  </span>
                </div>
                <input
                  type="range"
                  min={w.min}
                  max={w.max}
                  step={1}
                  value={targetWrist[w.idx]}
                  onChange={(e) => {
                    const v = Number(e.target.value);
                    setTargetWrist((prev) => {
                      const next = [...prev] as [number, number, number, number, number];
                      next[w.idx] = v;
                      return next;
                    });
                  }}
                  className="w-full accent-amber-500"
                />
              </div>
            ))}
            <Button
              size="sm"
              className="w-full"
              onClick={() =>
                run(
                  moveAll,
                  `MOVE_ALL -> [${targetJ1.toFixed(0)}°, ${targetJ2.toFixed(0)}°, ${targetWrist.map((v) => v.toFixed(0) + "°").join(", ")}]`
                )
              }
            >
              <Play className="h-3.5 w-3.5" />
              Execute 7-DOF MOVE_ALL
            </Button>

            <div className="space-y-1.5 border-t border-border pt-3">
              <div className="flex justify-between text-xs">
                <span className="font-medium">24BYJ-48 Gripper Opening (0–40 mm)</span>
                <span className="font-mono">{gripMm.toFixed(1)} mm</span>
              </div>
              <input
                type="range"
                min={0}
                max={40}
                step={0.5}
                value={gripMm}
                onChange={(e) => setGripMm(Number(e.target.value))}
                className="w-full accent-emerald-500"
              />
              <div className="flex gap-2">
                <Button size="sm" variant="secondary" className="flex-1" onClick={() => { setGripMm(40); void run(() => api.setGripper(40), "Gripper OPEN (40 mm)"); }}>
                  Open (40 mm)
                </Button>
                <Button size="sm" variant="secondary" className="flex-1" onClick={() => { setGripMm(0); void run(() => api.setGripper(0), "Gripper CLOSE (0 mm)"); }}>
                  Close (0 mm)
                </Button>
                <Button size="sm" disabled={snapshot?.gripper?.transport === "pi5_gpio_unavailable"} onClick={() => run(() => api.setGripper(gripMm), `Gripper -> ${gripMm.toFixed(1)} mm`)}>
                  Set
                </Button>
                <Button size="sm" variant="outline" onClick={() => run(() => api.homeGripper(), "Homing gripper (BCM 7)")}>
                  Home
                </Button>
                <Button size="sm" variant="outline" disabled={snapshot?.gripper?.transport === "pi5_gpio_unavailable"} onClick={() => run(() => api.zeroGripper(), "Gripper zeroed at 0 mm")}>
                  Zero
                </Button>
              </div>
            </div>
          </CardContent>
        </Card>

        {/* Cartesian IK Card */}
        <Card>
          <CardHeader>
            <CardTitle className="flex items-center gap-2">
              <Crosshair className="h-4 w-4 text-primary" />
              Cartesian Target (7-DOF IK)
            </CardTitle>
            <CardDescription>
              Damped-least-squares 7-DOF TCP IK (J2 shoulder at Z = 0.216 m, 0.165 m upper arm + 0.135 m forearm).
            </CardDescription>
          </CardHeader>
          <CardContent className="space-y-3">
            <div className="grid grid-cols-3 gap-2">
              {(["x", "y", "z"] as const).map((axis) => (
                <div key={axis} className="space-y-1">
                  <label className="text-[11px] uppercase text-muted-foreground">{axis} (m)</label>
                  <Input
                    value={xyz[axis]}
                    onChange={(e) => setXyz((p) => ({ ...p, [axis]: e.target.value }))}
                    className="h-8 font-mono text-xs"
                  />
                </div>
              ))}
            </div>

            <div className="flex gap-2">
              <Button size="sm" variant="secondary" onClick={handleSolveIk}>
                Solve IK
              </Button>
              <Button
                size="sm"
                className="flex-1"
                disabled={branches.length === 0}
                onClick={() =>
                  run(
                    () =>
                      api.moveXyz(
                        Number(xyz.x),
                        Number(xyz.y),
                        Number(xyz.z),
                        selectedBranch,
                        speedScale
                      ),
                    `Moving to XYZ (${xyz.x}, ${xyz.y}, ${xyz.z})`
                  )
                }
              >
                Move to XYZ (Branch {selectedBranch})
              </Button>
            </div>

            {branches.length > 0 && (
              <div className="flex flex-wrap gap-2">
                {branches.map((b) => (
                  <button
                    key={b.branch}
                    type="button"
                    onClick={() => {
                      setSelectedBranch(b.branch);
                      setTargetJ1(b.j1_deg);
                      setTargetJ2(b.j2_deg);
                    }}
                    className={`rounded-md border px-2.5 py-1 font-mono text-xs transition ${
                      selectedBranch === b.branch
                        ? "border-primary bg-primary/15 text-primary"
                        : "border-border text-muted-foreground hover:bg-accent"
                    }`}
                  >
                    B{b.branch}: J1 {b.j1_deg.toFixed(1)}°, J2 {b.j2_deg.toFixed(1)}°
                  </button>
                ))}
              </div>
            )}
          </CardContent>
        </Card>
      </div>
    </div>
  );
}
