import { useEffect, useState } from "react";
import { Cpu, Sliders } from "lucide-react";
import { api, type ArmothySnapshot, type ConfigSummary } from "@/lib/api";
import { Badge } from "@/components/ui/badge";
import { Button } from "@/components/ui/button";
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from "@/components/ui/card";

interface ConfigTabProps {
  snapshot: ArmothySnapshot | null;
  onError: (msg: string) => void;
  onInfo: (msg: string) => void;
}

export function ConfigTab({ snapshot, onError, onInfo }: ConfigTabProps) {
  const [cfg, setCfg] = useState<ConfigSummary | null>(null);

  useEffect(() => {
    api.getConfig().then(setCfg).catch(() => {});
  }, []);

  const toggleEnables = async (grav: boolean, other: boolean) => {
    try {
      await api.setEnables(grav, other);
      onInfo(`Updated enables: EN_GRAVITY=${grav ? "ON" : "OFF"}, EN_OTHER=${other ? "ON" : "OFF"}`);
    } catch (e) {
      onError((e as Error).message);
    }
  };

  return (
    <div className="grid gap-4 lg:grid-cols-2">
      <Card>
        <CardHeader>
          <CardTitle className="flex items-center gap-2">
            <Sliders className="h-4 w-4 text-primary" />
            Drivetrain & Safety Limits
          </CardTitle>
          <CardDescription>
            Live configuration from Control/firmware/joints.py and kinematics.py.
          </CardDescription>
        </CardHeader>
        <CardContent className="space-y-3">
          {cfg && (
            <div className="flex flex-wrap gap-4 font-mono text-xs text-muted-foreground">
              <span>Shoulder Z: {cfg.shoulder_height_m} m</span>
              <span>Upper Arm: {cfg.upper_arm_len_m} m</span>
              {cfg.forearm_len_m !== undefined && <span>Forearm: {cfg.forearm_len_m} m</span>}
            </div>
          )}
          <div className="space-y-2">
            {cfg &&
              Object.entries(cfg.joints).map(([name, j]) => (
                <div key={name} className="rounded-md border p-3 font-mono text-xs">
                  <div className="mb-1 flex items-center justify-between">
                    <span className="font-semibold text-foreground">{name}</span>
                    <Badge variant={j.gravity_loaded ? "warning" : "outline"}>
                      {j.gravity_loaded ? "Gravity-Loaded" : "Horizontal"}
                    </Badge>
                  </div>
                  <div className="grid grid-cols-2 gap-1 text-muted-foreground">
                    <span>Ratio: {j.gear_ratio}:1</span>
                    <span>Steps/rev: {j.microsteps_per_rev}</span>
                    <span>Limits: {j.min_deg}° to {j.max_deg}°</span>
                    <span>Optical Enc: {j.encoder_cpr} CPR</span>
                    <span>Max Speed: {j.max_speed_deg_s}°/s</span>
                    <span>FERR Limit: {j.following_error_limit_deg}°</span>
                  </div>
                </div>
              ))}
          </div>
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle className="flex items-center gap-2">
            <Cpu className="h-4 w-4 text-primary" />
            Driver Enables & ESP32 Pinout Reference
          </CardTitle>
          <CardDescription>
            EN_GRAVITY (GPIO 4) stays active LOW during FAULT_HOLD so J2 does not drop.
          </CardDescription>
        </CardHeader>
        <CardContent className="space-y-4">
          <div className="flex flex-wrap gap-2">
            <Button
              size="sm"
              variant={snapshot?.en_grav ? "default" : "outline"}
              onClick={() => toggleEnables(!(snapshot?.en_grav ?? false), snapshot?.en_other ?? false)}
            >
              Toggle EN_GRAVITY ({snapshot?.en_grav ? "ON" : "OFF"})
            </Button>
            <Button
              size="sm"
              variant={snapshot?.en_other ? "default" : "outline"}
              onClick={() => toggleEnables(snapshot?.en_grav ?? false, !(snapshot?.en_other ?? false))}
            >
              Toggle EN_OTHER ({snapshot?.en_other ? "ON" : "OFF"})
            </Button>
          </div>

          <div className="rounded-md border p-3 font-mono text-xs text-muted-foreground space-y-1">
            <div>J1 STEP/DIR: GPIO 13 / 14 · Home: GPIO 21 · Enc A/B: GPIO 34 / 35</div>
            <div>J2 STEP/DIR: GPIO 27 / 26 · Home: GPIO 22 · Enc A/B: GPIO 36 / 39</div>
            <div>EN_GRAVITY (J2): GPIO 4 (Active LOW) · EN_OTHER (J1): GPIO 23 (Active LOW)</div>
            <div>A4988 VREF (0.10 Ω Rs): ~0.84 V for 1.05 A RMS (1.5 A NEMA 17, 1/16 microstep)</div>
          </div>
        </CardContent>
      </Card>
    </div>
  );
}
