import { useEffect, useState } from "react";
import { AlertOctagon, Lock, PowerOff, RotateCcw, ShieldAlert, Unlock, Wifi, WifiOff } from "lucide-react";
import { api, getClientId, type ArmothySnapshot } from "@/lib/api";
import { Badge } from "@/components/ui/badge";
import { Button } from "@/components/ui/button";

interface SafetyHeaderProps {
  snapshot: ArmothySnapshot | null;
  wsConnected: boolean;
  onError: (msg: string) => void;
}

export function SafetyHeader({ snapshot, wsConnected, onError }: SafetyHeaderProps) {
  const armLive = snapshot?.connected && !snapshot.stale_telemetry && snapshot.ms > 0;
  let gpioMode = "Unknown";
  if (wsConnected && snapshot) {
    if (snapshot.pi5_gpio_hardware_mode === true) gpioMode = "Hardware";
    else if (snapshot.pi5_gpio_backend === "mock") gpioMode = "Mock";
    else if (snapshot.pi5_gpio_backend === "disabled") gpioMode = "Disabled";
  }
  const [confirmDrop, setConfirmDrop] = useState(false);
  const myId = getClientId();
  const isOperator = snapshot?.operator_id === myId;
  const leasedByOther = Boolean(snapshot?.operator_id && !isOperator);

  const triggerEstop = async () => {
    try {
      await api.estop();
    } catch (e) {
      onError((e as Error).message);
    }
  };

  // Global Space / Escape hotkey for immediate gravity-safe E-STOP
  useEffect(() => {
    const onKeyDown = (ev: KeyboardEvent) => {
      if (ev.code !== "Escape" && ev.code !== "Space") return;
      if (ev.code === "Space") {
        const target = ev.target;
        if (target instanceof HTMLTextAreaElement || (target instanceof HTMLElement && target.isContentEditable) ||
            (target instanceof HTMLInputElement &&
              ["text", "number", "search", "email", "password", "tel", "url"].includes(target.type))) return;
      }
      ev.preventDefault();
      void triggerEstop();
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, []);

  const toggleLease = async () => {
    try {
      if (isOperator) {
        await api.releaseLease();
      } else {
        await api.acquireLease(leasedByOther);
      }
    } catch (e) {
      onError((e as Error).message);
    }
  };

  const handleDropTorque = async () => {
    try {
      await api.estopDrop();
      setConfirmDrop(false);
    } catch (e) {
      onError((e as Error).message);
    }
  };

  const handleClearFault = async () => {
    try {
      await api.clearFault();
    } catch (e) {
      onError((e as Error).message);
    }
  };

  return (
    <header className="sticky top-0 z-30 border-b bg-card/95 px-4 py-3 backdrop-blur">
      <div className="mx-auto flex max-w-7xl flex-wrap items-center justify-between gap-3">
        {/* Brand + Connection Status */}
        <div className="flex flex-wrap items-center gap-2.5">
          <div className="flex items-center gap-2 pr-2">
            <div className="flex h-8 w-8 items-center justify-center rounded-md bg-primary/20 font-mono text-sm font-bold text-primary">
              A2
            </div>
            <div>
              <div className="text-sm font-semibold leading-none">Armothy Portal</div>
              <div className="mt-0.5 font-mono text-[11px] text-muted-foreground">
                {snapshot?.port || "Disconnected"}
              </div>
            </div>
          </div>

          <Badge variant={!wsConnected ? "destructive" : armLive ? "success" : "warning"}>
            {wsConnected ? <Wifi className="h-3 w-3" /> : <WifiOff className="h-3 w-3" />}
            {!wsConnected ? "Portal offline" : armLive ? "Arm telemetry live" : "Portal online · No arm telemetry"}
          </Badge>

          <Badge variant={snapshot?.en_grav ? "success" : "outline"}>
            EN_GRAV {snapshot?.en_grav ? "ON" : "OFF"}
          </Badge>
          <Badge variant={snapshot?.en_other ? "success" : "outline"}>
            EN_OTHER {snapshot?.en_other ? "ON" : "OFF"}
          </Badge>
          <Badge variant={snapshot?.homed?.length && snapshot.homed.every(Boolean) ? "default" : "warning"}>
            HOMED {(snapshot?.homed ?? [false, false, false, false, false, false])
              .map((h, i) => (h ? `J${i + 1}` : "–"))
              .join(" / ")}
          </Badge>

          <Badge variant={gpioMode === "Hardware" ? "success" : gpioMode === "Mock" ? "warning" : "outline"}>
            Pi GPIO · {gpioMode}
          </Badge>

          {snapshot?.system?.cpu_temp_c != null && (
            <Badge variant={snapshot.system.cpu_temp_c >= 75 ? "destructive" : "outline"}>
              Pi 5 {snapshot.system.cpu_temp_c.toFixed(0)}°C
            </Badge>
          )}

          {snapshot?.system?.throttled_active && (
            <Badge variant="destructive">
              THROTTLED ({snapshot.system.throttled_hex})
            </Badge>
          )}

          {snapshot?.ext_estop_asserted && (
            <Badge variant="destructive">
              <AlertOctagon className="h-3 w-3" />
              EXT E-STOP (BCM 21)
            </Badge>
          )}

          {snapshot?.fault_hold && (
            <Badge variant="destructive">
              <ShieldAlert className="h-3 w-3" />
              FAULT: {snapshot.fault || "HOLD"}
            </Badge>
          )}
        </div>

        {/* Control Lease + E-STOP Controls */}
        <div className="flex flex-wrap items-center gap-2">
          <Button
            variant={isOperator ? "secondary" : "outline"}
            size="sm"
            onClick={toggleLease}
          >
            {isOperator ? <Unlock className="h-3.5 w-3.5 text-emerald-400" /> : <Lock className="h-3.5 w-3.5" />}
            {isOperator ? "Operator (Release)" : leasedByOther ? "Take Over Lease" : "Take Control"}
          </Button>

          {snapshot?.fault_hold && (
            <Button variant="outline" size="sm" onClick={handleClearFault}>
              <RotateCcw className="h-3.5 w-3.5" />
              Clear Fault
            </Button>
          )}

          {!confirmDrop ? (
            <Button
              variant="outline"
              size="sm"
              className="border-amber-500/40 text-amber-300 hover:bg-amber-500/10"
              onClick={() => setConfirmDrop(true)}
            >
              <PowerOff className="h-3.5 w-3.5" />
              Drop Torque
            </Button>
          ) : (
            <div className="flex items-center gap-1 rounded-md border border-amber-500/60 bg-amber-950/50 px-2 py-1">
              <span className="text-xs text-amber-200">J2 will drop!</span>
              <Button variant="destructive" size="sm" className="h-7 px-2 text-xs" onClick={handleDropTorque}>
                Confirm Drop
              </Button>
              <Button variant="ghost" size="sm" className="h-7 px-2 text-xs" onClick={() => setConfirmDrop(false)}>
                Cancel
              </Button>
            </div>
          )}

          <Button
            variant="destructive"
            size="lg"
            className="font-bold tracking-wide shadow-md shadow-red-950/60"
            onClick={triggerEstop}
            title="Gravity-safe FAULT_HOLD (Space / Esc)"
          >
            <AlertOctagon className="h-4 w-4" />
            E-STOP (HOLD)
          </Button>
        </div>
      </div>
    </header>
  );
}
