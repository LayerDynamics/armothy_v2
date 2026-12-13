import { Activity, CircleDot, Square } from "lucide-react";
import { api, type ArmothySnapshot } from "@/lib/api";
import { Badge } from "@/components/ui/badge";
import { Button } from "@/components/ui/button";
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from "@/components/ui/card";

interface TelemetryTabProps {
  snapshot: ArmothySnapshot | null;
  history: ArmothySnapshot[];
  onError: (msg: string) => void;
  onInfo: (msg: string) => void;
}

function Sparkline({
  title,
  series,
  min,
  max,
  unit,
  limitLine,
}: {
  title: string;
  series: { label: string; color: string; values: number[] }[];
  min: number;
  max: number;
  unit: string;
  limitLine?: number;
}) {
  const w = 420;
  const h = 110;
  const span = Math.max(1e-6, max - min);
  const toY = (v: number) => h - ((Math.max(min, Math.min(max, v)) - min) / span) * (h - 14) - 7;

  return (
    <Card>
      <CardHeader className="pb-1">
        <CardTitle className="flex items-center justify-between text-xs">
          <span>{title}</span>
          <span className="flex gap-3 font-mono text-[11px]">
            {series.map((s) => (
              <span key={s.label} style={{ color: s.color }}>
                {s.label}: {(s.values[s.values.length - 1] ?? 0).toFixed(2)} {unit}
              </span>
            ))}
          </span>
        </CardTitle>
      </CardHeader>
      <CardContent className="pt-1">
        <svg viewBox={`0 0 ${w} ${h}`} className="h-28 w-full rounded bg-background/60">
          {limitLine !== undefined && (
            <line
              x1={0}
              x2={w}
              y1={toY(limitLine)}
              y2={toY(limitLine)}
              stroke="#ef4444"
              strokeDasharray="4 4"
              strokeWidth={1}
            />
          )}
          {series.map((s) => {
            if (s.values.length < 2) return null;
            const pts = s.values
              .map((v, i) => `${(i / (s.values.length - 1)) * w},${toY(v)}`)
              .join(" ");
            return (
              <polyline
                key={s.label}
                fill="none"
                stroke={s.color}
                strokeWidth={1.8}
                points={pts}
              />
            );
          })}
        </svg>
      </CardContent>
    </Card>
  );
}

export function TelemetryTab({ snapshot, history, onError, onInfo }: TelemetryTabProps) {
  const pi = snapshot?.pi5_inputs;
  const armLive = snapshot?.connected && !snapshot.stale_telemetry && snapshot.ms > 0;
  const toggleRecording = async () => {
    try {
      if (snapshot?.recording) {
        const res = await api.stopRecording();
        onInfo(`Saved ${res.samples} samples to ${res.path}`);
      } else {
        const res = await api.startRecording("armothy");
        onInfo(`Recording 20 Hz telemetry to ${res.path}`);
      }
    } catch (e) {
      onError((e as Error).message);
    }
  };

  return (
    <div className="space-y-4">
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-2 text-sm font-medium">
          <Activity className="h-4 w-4 text-primary" />
          Live 20 Hz Telemetry ({history.length} samples buffered)
        </div>
        <Button
          size="sm"
          variant={snapshot?.recording ? "destructive" : "secondary"}
          onClick={toggleRecording}
        >
          {snapshot?.recording ? <Square className="h-3.5 w-3.5" /> : <CircleDot className="h-3.5 w-3.5 text-red-400" />}
          {snapshot?.recording ? "Stop JSONL Recording" : "Start JSONL Recording"}
        </Button>
      </div>

      <div className="grid gap-4 md:grid-cols-2">
        <Sparkline
          title="J1 Commanded vs Optical Encoder"
          unit="°"
          min={-180}
          max={180}
          series={[
            { label: "Cmd", color: "#3b82f6", values: history.map((s) => s.joints.J1.angle_deg) },
            { label: "Enc", color: "#22c55e", values: history.map((s) => s.joints.J1.enc_deg) },
          ]}
        />
        <Sparkline
          title="J2 Commanded vs Optical Encoder"
          unit="°"
          min={-90}
          max={90}
          series={[
            { label: "Cmd", color: "#f97316", values: history.map((s) => s.joints.J2.angle_deg) },
            { label: "Enc", color: "#22c55e", values: history.map((s) => s.joints.J2.enc_deg) },
          ]}
        />
        <Sparkline
          title="Following Error (Red dashed = 3.0° trip)"
          unit="°"
          min={0}
          max={4.5}
          limitLine={3.0}
          series={[
            { label: "J1", color: "#3b82f6", values: history.map((s) => s.joints.J1.following_error_deg) },
            { label: "J2", color: "#f97316", values: history.map((s) => s.joints.J2.following_error_deg) },
          ]}
        />
        <Sparkline
          title="Step Rate (Trapezoidal Ramp)"
          unit="Hz"
          min={0}
          max={4000}
          series={[
            { label: "J1", color: "#3b82f6", values: history.map((s) => s.joints.J1.speed_hz) },
            { label: "J2", color: "#f97316", values: history.map((s) => s.joints.J2.speed_hz) },
          ]}
        />
      </div>

      <Card>
        <CardHeader className="flex flex-row items-center justify-between space-y-0">
          <div>
            <CardTitle>Dual ADXL345 Vibration Telemetry (Pi 5 I2C)</CardTitle>
            <CardDescription>
              100 Hz stream FIFO: stationary base (0x53) and upper arm (0x1D). Faults latch until explicit reconfigure.
            </CardDescription>
          </div>
          <Button
            size="sm"
            variant="outline"
            onClick={async () => {
              try {
                await api.reconfigureAdxl();
                onInfo("Reconfigured ADXL345 I2C sensors");
              } catch (e) {
                onError((e as Error).message);
              }
            }}
          >
            Reconfigure I2C
          </Button>
        </CardHeader>
        <CardContent className="space-y-4">
          <div className="grid gap-4 md:grid-cols-2">
            {(["base", "upper_arm"] as const).map((key) => {
              const s = snapshot?.adxl?.[key];
              const label = key === "base" ? "Base Stationary (0x53)" : "Upper Arm (0x1D)";
              return (
                <div key={key} className="rounded-md border border-border/60 p-3 font-mono text-xs">
                  <div className="mb-2 flex items-center justify-between">
                    <span className="font-semibold">{label}</span>
                    <Badge
                      variant={
                        !s?.enabled ? "outline" : s.ready ? "success" : "destructive"
                      }
                    >
                      {!s?.enabled ? "DISABLED" : s.ready ? "READY" : "FAULT"}
                    </Badge>
                  </div>
                  {s?.fault && s.enabled && (
                    <div className="mb-2 text-[11px] text-red-400">Fault: {s.fault}</div>
                  )}
                  <div className="grid grid-cols-3 gap-2 text-[11px]">
                    <div>RMS: {s?.rms_g !== null && s?.rms_g !== undefined ? `${s.rms_g.toFixed(3)} g` : "—"}</div>
                    <div>Peak: {s?.peak_g !== null && s?.peak_g !== undefined ? `${s.peak_g.toFixed(3)} g` : "—"}</div>
                    <div>Samples: {s?.samples_total ?? 0}</div>
                  </div>
                  <div className="mt-1 text-[11px] text-muted-foreground">
                    XYZ (m/s²):{" "}
                    {s?.latest_m_s2
                      ? s.latest_m_s2.map((v) => v.toFixed(2)).join(", ")
                      : "no data"}
                  </div>
                </div>
              );
            })}
          </div>
          <Sparkline
            title="ADXL345 AC Vibration RMS"
            unit="g"
            min={0}
            max={1.5}
            series={[
              {
                label: "Base 0x53",
                color: "#3b82f6",
                values: history.map((s) => s.adxl?.base?.rms_g ?? 0),
              },
              {
                label: "Arm 0x1D",
                color: "#f97316",
                values: history.map((s) => s.adxl?.upper_arm?.rms_g ?? 0),
              },
            ]}
          />
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>Raw Hardware & Sensor Registers</CardTitle>
          <CardDescription>J1–J2 inputs from ESP32 · J3–J7 inputs from Pi GPIO ({snapshot?.pi5_gpio_backend ?? "unavailable"})</CardDescription>
        </CardHeader>
        <CardContent>
          <div className="overflow-x-auto">
            <table className="w-full text-left font-mono text-xs">
              <thead className="border-b text-muted-foreground">
                <tr>
                  <th className="py-2 pr-4">Axis</th>
                  <th className="py-2 pr-4">Steps</th>
                  <th className="py-2 pr-4">Cmd (°)</th>
                  <th className="py-2 pr-4">Enc Cnt</th>
                  <th className="py-2 pr-4">Enc (°)</th>
                  <th className="py-2 pr-4">FERR (°)</th>
                  <th className="py-2 pr-4">A/B Bits</th>
                  <th className="py-2 pr-4">Home Sw</th>
                  <th className="py-2">Enc Fault</th>
                </tr>
              </thead>
              <tbody>
                {(["J1", "J2", "J3", "J4", "J5", "J6", "J7"] as const).map((name) => {
                  const j = armLive ? snapshot?.joints[name] : undefined;
                  const onPi = name !== "J1" && name !== "J2";
                  const bits = onPi ? pi?.encoder_ab[name] : j?.enc_ab;
                  const count = onPi ? pi?.encoders[name] : j?.enc_counts;
                  const home = onPi ? pi?.home_switches[name] : j?.home_switch;
                  const fault = onPi ? pi?.encoder_faults[name] : j?.enc_fault;
                  const paired = onPi && !pi ? undefined : j;
                  return (
                    <tr key={name} className="border-b border-border/50">
                      <td className="py-2 pr-4 font-semibold">{name}</td>
                      <td className="py-2 pr-4">{j?.steps ?? "—"}</td>
                      <td className="py-2 pr-4">{j?.angle_deg.toFixed(2) ?? "—"}</td>
                      <td className="py-2 pr-4">{count ?? "—"}</td>
                      <td className="py-2 pr-4">{paired?.enc_deg.toFixed(2) ?? "—"}</td>
                      <td className="py-2 pr-4">{paired?.following_error_deg.toFixed(2) ?? "—"}</td>
                      <td className="py-2 pr-4">{bits == null ? "—" : bits.toString(2).padStart(2, "0")}</td>
                      <td className="py-2 pr-4">
                        <Badge variant={home ? "warning" : "outline"}>
                          {home == null ? "—" : home ? "PRESSED" : "OPEN"}
                        </Badge>
                      </td>
                      <td className="py-2">
                        <Badge variant={fault == null ? "outline" : fault ? "destructive" : "success"}>
                          {fault == null ? "—" : fault ? "FAULT" : "OK"}
                        </Badge>
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </div>
          {pi && (
            <p className="mt-3 text-sm">
              Gripper home: {pi.home_switches.GRIPPER ? "PRESSED" : "OPEN"} · External E-stop: {pi.ext_estop_asserted ? "ASSERTED" : "RELEASED"}
            </p>
          )}
          {snapshot?.pi5_input_error && <p role="alert" className="mt-3 text-sm">Pi GPIO read failed: {snapshot.pi5_input_error}</p>}
        </CardContent>
      </Card>
    </div>
  );
}
