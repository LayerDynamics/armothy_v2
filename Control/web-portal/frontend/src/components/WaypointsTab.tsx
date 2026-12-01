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
  const [name, setName] = useState("pick_demo");
  const [waypoints, setWaypoints] = useState<Waypoint[]>([
    { j1_deg: 0, j2_deg: 0, speed_scale: 0.6, dwell_s: 0.4 },
    { j1_deg: 35, j2_deg: 25, speed_scale: 0.6, dwell_s: 0.5 },
    { j1_deg: -35, j2_deg: 20, speed_scale: 0.6, dwell_s: 0.5 },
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
    setWaypoints((prev) => [
      ...prev,
      {
        j1_deg: Number((snapshot?.joints.J1.angle_deg ?? 0).toFixed(1)),
        j2_deg: Number((snapshot?.joints.J2.angle_deg ?? 0).toFixed(1)),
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
        const res = await api.moveSync(wp.j1_deg, wp.j2_deg, wp.speed_scale);
        const waitMs = Math.max(300, (res.duration_s + wp.dwell_s) * 1000);
        await new Promise((r) => setTimeout(r, waitMs));
      }
      if (!stopRef.current) onInfo(`Completed sequence "${name}"`);
    } catch (e) {
      onError((e as Error).message);
    } finally {
      setRunning(false);
    }
  };

  return (
    <div className="grid gap-4 lg:grid-cols-12">
      <Card className="lg:col-span-8">
        <CardHeader>
          <CardTitle className="flex items-center justify-between">
            <span className="flex items-center gap-2">
              <ListOrdered className="h-4 w-4 text-primary" />
              Waypoint Sequence Editor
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
          <CardDescription>Executes time-synchronized MOVE_SYNC waypoints sequentially.</CardDescription>
        </CardHeader>
        <CardContent>
          <table className="w-full text-left font-mono text-xs">
            <thead className="border-b text-muted-foreground">
              <tr>
                <th className="py-2 pr-3">#</th>
                <th className="py-2 pr-3">J1 (°)</th>
                <th className="py-2 pr-3">J2 (°)</th>
                <th className="py-2 pr-3">Speed (0.1–1)</th>
                <th className="py-2 pr-3">Dwell (s)</th>
                <th className="py-2"></th>
              </tr>
            </thead>
            <tbody>
              {waypoints.map((wp, idx) => (
                <tr key={idx} className="border-b border-border/50">
                  <td className="py-2 pr-3 text-muted-foreground">{idx + 1}</td>
                  <td className="py-2 pr-3">
                    <Input
                      type="number"
                      value={wp.j1_deg}
                      onChange={(e) =>
                        setWaypoints((prev) =>
                          prev.map((w, i) => (i === idx ? { ...w, j1_deg: Number(e.target.value) } : w))
                        )
                      }
                      className="h-7 w-24 font-mono text-xs"
                    />
                  </td>
                  <td className="py-2 pr-3">
                    <Input
                      type="number"
                      value={wp.j2_deg}
                      onChange={(e) =>
                        setWaypoints((prev) =>
                          prev.map((w, i) => (i === idx ? { ...w, j2_deg: Number(e.target.value) } : w))
                        )
                      }
                      className="h-7 w-24 font-mono text-xs"
                    />
                  </td>
                  <td className="py-2 pr-3">
                    <Input
                      type="number"
                      step={0.1}
                      min={0.1}
                      max={1}
                      value={wp.speed_scale}
                      onChange={(e) =>
                        setWaypoints((prev) =>
                          prev.map((w, i) =>
                            i === idx ? { ...w, speed_scale: Number(e.target.value) } : w
                          )
                        )
                      }
                      className="h-7 w-20 font-mono text-xs"
                    />
                  </td>
                  <td className="py-2 pr-3">
                    <Input
                      type="number"
                      step={0.1}
                      min={0}
                      value={wp.dwell_s}
                      onChange={(e) =>
                        setWaypoints((prev) =>
                          prev.map((w, i) => (i === idx ? { ...w, dwell_s: Number(e.target.value) } : w))
                        )
                      }
                      className="h-7 w-20 font-mono text-xs"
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

      <Card className="lg:col-span-4">
        <CardHeader>
          <CardTitle>Saved Sequences on Pi 5</CardTitle>
          <CardDescription>Stored in backend/data/sequences.json.</CardDescription>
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
