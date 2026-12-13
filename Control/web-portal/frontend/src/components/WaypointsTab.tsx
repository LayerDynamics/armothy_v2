import { useEffect, useRef, useState } from "react";
import { ListOrdered, Play, Plus, Save, Square, Trash2 } from "lucide-react";
import { api, type ArmothySnapshot, type Waypoint } from "@/lib/api";
import { Button } from "@/components/ui/button";
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from "@/components/ui/card";
import { Input } from "@/components/ui/input";

interface WaypointsTabProps {
  snapshot: ArmothySnapshot | null;
  onError: (msg: string) => void;
  onInfo: (msg: string) => void;
}

export function WaypointsTab({ snapshot, onError, onInfo }: WaypointsTabProps) {
  const [name, setName] = useState("pick_demo_7dof");
  const [waypoints, setWaypoints] = useState<Waypoint[]>([
    { j1_deg: 0, j2_deg: 0, j3_deg: 0, j4_deg: 0, j5_deg: 0, j6_deg: 0, j7_deg: 0, gripper_mm: 40, speed_scale: 0.6, dwell_s: 0.4 },
    { j1_deg: 35, j2_deg: 25, j3_deg: 0, j4_deg: 30, j5_deg: -15, j6_deg: 0, j7_deg: 0, gripper_mm: 10, speed_scale: 0.6, dwell_s: 0.5 },
    { j1_deg: -35, j2_deg: 20, j3_deg: 0, j4_deg: 20, j5_deg: -10, j6_deg: 0, j7_deg: 0, gripper_mm: 40, speed_scale: 0.6, dwell_s: 0.5 },
  ]);
  const [saved, setSaved] = useState<Record<string, Waypoint[]>>({});
  const [running, setRunning] = useState(false);
  const stopRef = useRef(false);

  const refresh = async () => {
    try {
      const res = await api.listSequences();
      setSaved(res.sequences);
    } catch {
      // ignore initial offline load
    }
  };

  useEffect(() => {
    void refresh();
  }, []);

  const teachCurrent = () => {
    const q = snapshot?.joints_7dof_deg ?? [
      snapshot?.joints.J1.angle_deg ?? 0,
      snapshot?.joints.J2.angle_deg ?? 0,
      snapshot?.joints.J3?.angle_deg ?? 0,
      snapshot?.joints.J4?.angle_deg ?? 0,
      snapshot?.joints.J5?.angle_deg ?? 0,
      snapshot?.joints.J6?.angle_deg ?? 0,
      snapshot?.joints.J7?.angle_deg ?? 0,
    ];
    setWaypoints((prev) => [
      ...prev,
      {
        j1_deg: Number((q[0] ?? 0).toFixed(1)),
        j2_deg: Number((q[1] ?? 0).toFixed(1)),
        j3_deg: Number((q[2] ?? 0).toFixed(1)),
        j4_deg: Number((q[3] ?? 0).toFixed(1)),
        j5_deg: Number((q[4] ?? 0).toFixed(1)),
        j6_deg: Number((q[5] ?? 0).toFixed(1)),
        j7_deg: Number((q[6] ?? 0).toFixed(1)),
        gripper_mm: snapshot?.gripper?.opening_mm == null ? null : Number(snapshot.gripper.opening_mm.toFixed(1)),
        speed_scale: 0.6,
        dwell_s: 0.5,
      },
    ]);
  };

  const handleSave = async () => {
    try {
      await api.saveSequence(name, waypoints);
      await refresh();
      onInfo(`Saved sequence "${name}" (${waypoints.length} waypoints)`);
    } catch (e) {
      onError((e as Error).message);
    }
  };

  const runSequence = async () => {
    stopRef.current = false;
    setRunning(true);
    try {
      for (const wp of waypoints) {
        if (stopRef.current) break;
        const degs = [
          wp.j1_deg,
          wp.j2_deg,
          wp.j3_deg ?? 0,
          wp.j4_deg ?? 0,
          wp.j5_deg ?? 0,
          wp.j6_deg ?? 0,
          wp.j7_deg ?? 0,
        ];
        const durMs = Math.max(400, Math.round(1800 / Math.max(0.1, wp.speed_scale)));
        const res = await api.moveAll(degs, durMs);
        if (wp.gripper_mm != null) {
          await api.setGripper(wp.gripper_mm);
        }
        const waitMs = Math.max(300, res.duration_ms + wp.dwell_s * 1000);
        await new Promise((r) => setTimeout(r, waitMs));
      }
      if (!stopRef.current) onInfo(`Completed 7-DOF sequence "${name}"`);
    } catch (e) {
      onError((e as Error).message);
    } finally {
      setRunning(false);
    }
  };

  const updateWp = (idx: number, field: keyof Waypoint, value: number) => {
    setWaypoints((prev) => prev.map((w, i) => (i === idx ? { ...w, [field]: value } : w)));
  };

  return (
    <div className="grid gap-4 lg:grid-cols-12">
      <Card className="lg:col-span-9">
        <CardHeader>
          <CardTitle className="flex items-center justify-between">
            <span className="flex items-center gap-2">
              <ListOrdered className="h-4 w-4 text-primary" />
              7-DOF Waypoint Sequence Editor
            </span>
            <div className="flex items-center gap-2">
              <Input
                value={name}
                onChange={(e) => setName(e.target.value)}
                className="h-8 w-40 font-mono text-xs"
                placeholder="Sequence name"
              />
              <Button size="sm" variant="secondary" onClick={teachCurrent}>
                <Plus className="h-3.5 w-3.5" />
                Teach Live Pose
              </Button>
              <Button size="sm" variant="outline" onClick={handleSave}>
                <Save className="h-3.5 w-3.5" />
                Save
              </Button>
              {!running ? (
                <Button size="sm" onClick={runSequence} disabled={waypoints.length === 0}>
                  <Play className="h-3.5 w-3.5" />
                  Run
                </Button>
              ) : (
                <Button
                  size="sm"
                  variant="destructive"
                  onClick={() => {
                    stopRef.current = true;
                  }}
                >
                  <Square className="h-3.5 w-3.5" />
                  Stop
                </Button>
              )}
            </div>
          </CardTitle>
          <CardDescription>Executes collision-checked 7-DOF MOVE_ALL + gripper waypoints sequentially.</CardDescription>
        </CardHeader>
        <CardContent className="overflow-x-auto">
          <table className="w-full text-left font-mono text-xs">
            <thead className="border-b text-muted-foreground">
              <tr>
                <th className="py-2 pr-2">#</th>
                <th className="py-2 pr-2">J1</th>
                <th className="py-2 pr-2">J2</th>
                <th className="py-2 pr-2">J3</th>
                <th className="py-2 pr-2">J4</th>
                <th className="py-2 pr-2">J5</th>
                <th className="py-2 pr-2">J6</th>
                <th className="py-2 pr-2">J7</th>
                <th className="py-2 pr-2">Grip</th>
                <th className="py-2 pr-2">Spd</th>
                <th className="py-2 pr-2">Dwell</th>
                <th className="py-2"></th>
              </tr>
            </thead>
            <tbody>
              {waypoints.map((wp, idx) => (
                <tr key={idx} className="border-b border-border/50">
                  <td className="py-2 pr-2 text-muted-foreground">{idx + 1}</td>
                  {(["j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg", "j7_deg"] as const).map((field) => (
                    <td key={field} className="py-2 pr-1.5">
                      <Input
                        type="number"
                        value={wp[field] ?? 0}
                        onChange={(e) => updateWp(idx, field, Number(e.target.value))}
                        className="h-7 w-16 font-mono text-xs"
                      />
                    </td>
                  ))}
                  <td className="py-2 pr-1.5">
                    <Input
                      type="number"
                      min={0}
                      max={40}
                      value={wp.gripper_mm ?? 40}
                      onChange={(e) => updateWp(idx, "gripper_mm", Number(e.target.value))}
                      className="h-7 w-16 font-mono text-xs"
                    />
                  </td>
                  <td className="py-2 pr-1.5">
                    <Input
                      type="number"
                      step={0.1}
                      min={0.1}
                      max={1}
                      value={wp.speed_scale}
                      onChange={(e) => updateWp(idx, "speed_scale", Number(e.target.value))}
                      className="h-7 w-14 font-mono text-xs"
                    />
                  </td>
                  <td className="py-2 pr-1.5">
                    <Input
                      type="number"
                      step={0.1}
                      min={0}
                      value={wp.dwell_s}
                      onChange={(e) => updateWp(idx, "dwell_s", Number(e.target.value))}
                      className="h-7 w-14 font-mono text-xs"
                    />
                  </td>
                  <td className="py-2 text-right">
                    <Button
                      size="icon"
                      variant="ghost"
                      className="h-7 w-7 text-muted-foreground hover:text-destructive"
                      onClick={() => setWaypoints((prev) => prev.filter((_, i) => i !== idx))}
                    >
                      <Trash2 className="h-3.5 w-3.5" />
                    </Button>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </CardContent>
      </Card>

      <Card className="lg:col-span-3">
        <CardHeader>
          <CardTitle>Saved Sequences on Pi 5</CardTitle>
          <CardDescription>Stored in ARMOTHY_DATA_DIR/sequences.json (/var/lib/armothy on Pi 5).</CardDescription>
        </CardHeader>
        <CardContent className="space-y-2">
          {Object.keys(saved).length === 0 ? (
            <p className="text-xs text-muted-foreground">No saved sequences yet.</p>
          ) : (
            Object.entries(saved).map(([k, wps]) => (
              <div key={k} className="flex items-center justify-between rounded-md border p-2.5 text-xs">
                <div>
                  <div className="font-mono font-medium">{k}</div>
                  <div className="text-muted-foreground">{wps.length} waypoints</div>
                </div>
                <div className="flex gap-1">
                  <Button
                    size="sm"
                    variant="secondary"
                    onClick={() => {
                      setName(k);
                      setWaypoints(wps);
                    }}
                  >
                    Load
                  </Button>
                  <Button
                    size="icon"
                    variant="ghost"
                    className="h-8 w-8 text-muted-foreground hover:text-destructive"
                    onClick={async () => {
                      await api.deleteSequence(k);
                      await refresh();
                    }}
                  >
                    <Trash2 className="h-3.5 w-3.5" />
                  </Button>
                </div>
              </div>
            ))
          )}
        </CardContent>
      </Card>
    </div>
  );
}
