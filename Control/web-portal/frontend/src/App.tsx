import { useState } from "react";
import { Activity, Compass, ListOrdered, Settings } from "lucide-react";
import { useArmothyTelemetry } from "@/lib/api";
import { SafetyHeader } from "@/components/SafetyHeader";
import { ControlTab } from "@/components/ControlTab";
import { TelemetryTab } from "@/components/TelemetryTab";
import { WaypointsTab } from "@/components/WaypointsTab";
import { ConfigTab } from "@/components/ConfigTab";

type TabId = "control" | "telemetry" | "waypoints" | "config";

export default function App() {
  const { snapshot, history, wsConnected } = useArmothyTelemetry();
  const [tab, setTab] = useState<TabId>("control");
  const [banner, setBanner] = useState<{ kind: "info" | "err"; msg: string } | null>(null);

  const onError = (msg: string) => setBanner({ kind: "err", msg });
  const onInfo = (msg: string) => setBanner({ kind: "info", msg });

  const tabs: { id: TabId; label: string; icon: typeof Compass }[] = [
    { id: "control", label: "Live Control & 3D", icon: Compass },
    { id: "telemetry", label: "Telemetry & Diagnostics", icon: Activity },
    { id: "waypoints", label: "Waypoints", icon: ListOrdered },
    { id: "config", label: "Config & Pinout", icon: Settings },
  ];

  return (
    <div className="min-h-screen bg-background text-foreground">
      <SafetyHeader snapshot={snapshot} wsConnected={wsConnected} onError={onError} />

      <main className="mx-auto max-w-7xl space-y-4 p-4">
        {/* Tab Bar + Status Toast */}
        <div className="flex flex-wrap items-center justify-between gap-3">
          <div className="inline-flex rounded-lg border bg-card p-1">
            {tabs.map((t) => {
              const Icon = t.icon;
              const active = tab === t.id;
              return (
                <button
                  key={t.id}
                  type="button"
                  onClick={() => setTab(t.id)}
                  className={`inline-flex items-center gap-1.5 rounded-md px-3 py-1.5 text-xs font-medium transition ${
                    active
                      ? "bg-primary text-primary-foreground shadow-sm"
                      : "text-muted-foreground hover:text-foreground"
                  }`}
                >
                  <Icon className="h-3.5 w-3.5" />
                  {t.label}
                </button>
              );
            })}
          </div>

          {banner && (
            <div
              className={`rounded-md border px-3 py-1.5 text-xs ${
                banner.kind === "err"
                  ? "border-destructive/50 bg-destructive/15 text-red-300"
                  : "border-primary/40 bg-primary/10 text-blue-200"
              }`}
            >
              {banner.msg}
            </div>
          )}
        </div>

        {tab === "control" && <ControlTab snapshot={snapshot} onError={onError} onInfo={onInfo} />}
        {tab === "telemetry" && (
          <TelemetryTab snapshot={wsConnected ? snapshot : null} history={history} onError={onError} onInfo={onInfo} />
        )}
        {tab === "waypoints" && <WaypointsTab snapshot={snapshot} onError={onError} onInfo={onInfo} />}
        {tab === "config" && <ConfigTab snapshot={snapshot} onError={onError} onInfo={onInfo} />}
      </main>
    </div>
  );
}
