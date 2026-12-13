import { Canvas } from "@react-three/fiber";
import { Grid, OrbitControls } from "@react-three/drei";

interface Arm3DViewportProps {
  j1Deg: number;
  j2Deg: number;
  joints6DofDeg?: number[];
  joints7DofDeg?: number[];
  gripperMm?: number;
  targetJ1Deg?: number;
  targetJ2Deg?: number;
  faultHold?: boolean;
  fk: { x: number; y: number; z: number };
}

function UrCoaxial7DofAssembly({
  qRad,
  gripperMm = 40,
  ghost = false,
  faultHold = false,
}: {
  qRad: [number, number, number, number, number, number, number];
  gripperMm?: number;
  ghost?: boolean;
  faultHold?: boolean;
}) {
  // World mapping: CAD +Z (up) -> Three +Y (up), CAD +X -> Three +X, CAD +Y -> Three -Z.
  // J2->J3 = 0.0825 m, J3->J4 = 0.0825 m (0.165 m total upper arm w/ coaxial J3 roll); J4->J5 forearm = 0.135 m.
  const opacity = ghost ? 0.25 : 1.0;
  const drumColor = ghost ? "#38bdf8" : "#1e2126";
  const yellowColor = ghost ? "#fbbf24" : faultHold ? "#ef4444" : "#eab816";
  const jawOffset = 0.0035 + (Math.max(0, Math.min(40, gripperMm)) / 2000);

  return (
    <group position={[0, 0.034, 0]}>
      {/* Foot Rails (Z = [-34, 0] mm -> lifts J2 to 216.0 mm above workbench) + Enclosed Plinth */}
      {!ghost && (
        <group>
          <mesh position={[0, -0.017, -0.0735]} castShadow receiveShadow>
            <boxGeometry args={[0.216, 0.034, 0.011]} />
            <meshStandardMaterial color={drumColor} metalness={0.2} roughness={0.65} />
          </mesh>
          <mesh position={[0, -0.017, 0.0735]} castShadow receiveShadow>
            <boxGeometry args={[0.216, 0.034, 0.011]} />
            <meshStandardMaterial color={drumColor} metalness={0.2} roughness={0.65} />
          </mesh>
          <mesh position={[0, 0.029, 0]} castShadow receiveShadow>
            <boxGeometry args={[0.24, 0.058, 0.16]} />
            <meshStandardMaterial color={drumColor} metalness={0.2} roughness={0.65} />
          </mesh>
          <mesh position={[0, 0.06, 0]}>
            <cylinderGeometry args={[0.054, 0.054, 0.005, 32]} />
            <meshStandardMaterial color={yellowColor} roughness={0.45} />
          </mesh>
          <mesh position={[0, 0.085, 0]} castShadow>
            <cylinderGeometry args={[0.052, 0.052, 0.054, 32]} />
            <meshStandardMaterial color={drumColor} roughness={0.55} />
          </mesh>
        </group>
      )}

      {/* J1 Base Yaw (6:1, Dia 104 mm) */}
      <group position={[0, 0.114, 0]} rotation={[0, qRad[0], 0]}>
        <mesh position={[0, 0.011, 0]} castShadow={!ghost}>
          <cylinderGeometry args={[0.052, 0.052, 0.022, 32]} />
          <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
        </mesh>
        {/* J2 Stationary Drum (Dia 90 mm) */}
        <mesh position={[0, 0.068, 0.008]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
          <cylinderGeometry args={[0.045, 0.045, 0.072, 32]} />
          <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
        </mesh>
        <mesh position={[0, 0.068, 0.047]} rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.045, 0.045, 0.006, 32]} />
          <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
        </mesh>

        {/* J2 Shoulder Pitch (36:1, Z = 0.216 m above workbench) */}
        <group position={[0, 0.068, -0.04]} rotation={[0, 0, -qRad[1]]}>
          <mesh position={[0, 0, -0.0585]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
            <cylinderGeometry args={[0.045, 0.045, 0.057, 32]} />
            <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
          </mesh>
          <mesh position={[0, 0, -0.09]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[0.045, 0.045, 0.006, 32]} />
            <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
          </mesh>
          {/* J3 Upper-Arm Roll (4:1, Dia 72 mm coaxial cartridge + yellow accent ring, J2->J3 = 0.0825 m) */}
          <mesh position={[0, 0.052, -0.0585]} castShadow={!ghost}>
            <cylinderGeometry args={[0.036, 0.036, 0.056, 28]} />
            <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
          </mesh>
          <mesh position={[0, 0.0825, -0.0585]}>
            <cylinderGeometry args={[0.0364, 0.0364, 0.004, 28]} />
            <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
          </mesh>

          <group position={[0, 0.0825, 0.0313]} rotation={[0, qRad[2], 0]}>
            <mesh position={[0, 0.025, -0.0898]} castShadow={!ghost}>
              <cylinderGeometry args={[0.036, 0.036, 0.032, 28]} />
              <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
            </mesh>
            {/* J4 Stationary Drum (Dia 78 mm) at y = 0.0825 above J3 */}
            <mesh position={[0, 0.0825, -0.0838]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
              <cylinderGeometry args={[0.039, 0.039, 0.071, 28]} />
              <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
            </mesh>
            <mesh position={[0, 0.0825, -0.1223]} rotation={[Math.PI / 2, 0, 0]}>
              <cylinderGeometry args={[0.039, 0.039, 0.006, 28]} />
              <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
            </mesh>

            {/* J4 Elbow Pitch (24:1) */}
            <group position={[0, 0.0825, 0]} rotation={[0, 0, -qRad[3]]}>
              <mesh position={[0, 0, 0.0065]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
                <cylinderGeometry args={[0.039, 0.039, 0.043, 28]} />
                <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
              </mesh>
              <mesh position={[0, 0, 0.031]} rotation={[Math.PI / 2, 0, 0]}>
                <cylinderGeometry args={[0.039, 0.039, 0.006, 28]} />
                <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
              </mesh>
              {/* Matte-Yellow Forearm Tube: 0.135 m to J5 */}
              <mesh position={[0, 0.0675, 0.0058]} castShadow={!ghost}>
                <cylinderGeometry args={[0.02, 0.02, 0.058, 24]} />
                <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
              </mesh>
              {/* J5 Stationary Drum (tapered Dia 68 mm) */}
              <mesh position={[0, 0.135, -0.0133]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
                <cylinderGeometry args={[0.034, 0.034, 0.058, 24]} />
                <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
              </mesh>
              <mesh position={[0, 0.135, -0.0454]} rotation={[Math.PI / 2, 0, 0]}>
                <cylinderGeometry args={[0.034, 0.034, 0.006, 24]} />
                <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
              </mesh>

              {/* J5 Wrist 1 Pitch (4:1) */}
              <group position={[0, 0.135, 0.0364]} rotation={[0, Math.PI, -qRad[4]]}>
                <mesh position={[0, 0, -0.045]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
                  <cylinderGeometry args={[0.034, 0.034, 0.046, 24]} />
                  <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
                </mesh>
                <mesh position={[0, 0, -0.071]} rotation={[Math.PI / 2, 0, 0]}>
                  <cylinderGeometry args={[0.034, 0.034, 0.006, 24]} />
                  <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
                </mesh>
                <mesh position={[0, 0.087, -0.045]} castShadow={!ghost}>
                  <cylinderGeometry args={[0.033, 0.033, 0.068, 24]} />
                  <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
                </mesh>

                {/* J6 Wrist 2 Yaw (4:1, tapered Dia 66 mm) */}
                <group position={[0, 0.143, -0.0173]} rotation={[0, qRad[5], 0]}>
                  <mesh position={[0, 0.018, 0]} castShadow={!ghost}>
                    <cylinderGeometry args={[0.033, 0.033, 0.036, 24]} />
                    <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
                  </mesh>
                  <mesh position={[0, 0.065, 0.003]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
                    <cylinderGeometry args={[0.032, 0.032, 0.088, 24]} />
                    <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
                  </mesh>
                  <mesh position={[0, 0.065, -0.044]} rotation={[Math.PI / 2, 0, 0]}>
                    <cylinderGeometry args={[0.032, 0.032, 0.006, 24]} />
                    <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
                  </mesh>

                  {/* J7 Tool Roll (1:1 GT2) + Parallel Jaw Gripper */}
                  <group position={[0, 0.043, 0.0295]} rotation={[0, 0, qRad[6]]}>
                    <mesh position={[0, 0, 0.0035]} rotation={[Math.PI / 2, 0, 0]}>
                      <cylinderGeometry args={[0.032, 0.032, 0.007, 24]} />
                      <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.45} />
                    </mesh>
                    <mesh position={[0, 0, 0.0245]} rotation={[Math.PI / 2, 0, 0]} castShadow={!ghost}>
                      <cylinderGeometry args={[0.032, 0.032, 0.035, 24]} />
                      <meshStandardMaterial color={drumColor} transparent={ghost} opacity={opacity} roughness={0.55} />
                    </mesh>
                    {/* Parallel Grooved Matte-Yellow Jaws */}
                    <mesh position={[-jawOffset, 0, 0.068]} castShadow={!ghost}>
                      <boxGeometry args={[0.007, 0.016, 0.048]} />
                      <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.4} />
                    </mesh>
                    <mesh position={[jawOffset, 0, 0.068]} castShadow={!ghost}>
                      <boxGeometry args={[0.007, 0.016, 0.048]} />
                      <meshStandardMaterial color={yellowColor} transparent={ghost} opacity={opacity} roughness={0.4} />
                    </mesh>
                  </group>
                </group>
              </group>
            </group>
          </group>
        </group>
      </group>
    </group>
  );
}

export function Arm3DViewport({
  j1Deg,
  j2Deg,
  joints6DofDeg,
  joints7DofDeg,
  gripperMm = 40,
  targetJ1Deg,
  targetJ2Deg,
  faultHold = false,
  fk,
}: Arm3DViewportProps) {
  const srcDegs = joints7DofDeg && joints7DofDeg.length === 7
    ? joints7DofDeg
    : joints6DofDeg && joints6DofDeg.length === 7
      ? joints6DofDeg
      : [j1Deg, j2Deg, 0, 0, 0, 0, 0];
  const degs = srcDegs;
  const qRad = degs.map((d) => (d * Math.PI) / 180) as [number, number, number, number, number, number, number];
  const showGhost =
    targetJ1Deg !== undefined &&
    targetJ2Deg !== undefined &&
    (Math.abs(targetJ1Deg - j1Deg) > 0.5 || Math.abs(targetJ2Deg - j2Deg) > 0.5);

  return (
    <div className="relative h-[440px] w-full overflow-hidden rounded-lg border bg-[#0f131a]">
      <Canvas camera={{ position: [0.78, 0.62, 0.85], fov: 42 }} shadows>
        <color attach="background" args={["#0f131a"]} />
        <ambientLight intensity={0.6} />
        <directionalLight position={[1.5, 2.5, 1.5]} intensity={1.15} castShadow />
        <directionalLight position={[-1.2, 1.0, -1.0]} intensity={0.4} />

        <Grid
          args={[2, 2]}
          cellSize={0.05}
          cellThickness={0.5}
          cellColor="#252d3d"
          sectionSize={0.2}
          sectionThickness={1}
          sectionColor="#3b4760"
          fadeDistance={2.6}
          position={[0, 0, 0]}
        />

        <UrCoaxial7DofAssembly qRad={qRad} gripperMm={gripperMm} faultHold={faultHold} />
        {showGhost && (
          <UrCoaxial7DofAssembly
            qRad={[
              (targetJ1Deg! * Math.PI) / 180,
              (targetJ2Deg! * Math.PI) / 180,
              qRad[2],
              qRad[3],
              qRad[4],
              qRad[5],
              qRad[6],
            ]}
            gripperMm={gripperMm}
            ghost
          />
        )}

        <OrbitControls target={[0, 0.36, 0]} makeDefault enableDamping />
      </Canvas>

      <div className="pointer-events-none absolute left-3 top-3 rounded-md border border-border/70 bg-background/80 px-3 py-2 font-mono text-xs backdrop-blur">
        <div className="text-[10px] uppercase tracking-wider text-muted-foreground">
          UR Coaxial 7-DOF + Gripper
        </div>
        <div className="mt-0.5 flex gap-3 text-foreground">
          <span>X {fk.x.toFixed(3)}m</span>
          <span>Y {fk.y.toFixed(3)}m</span>
          <span>Z {fk.z.toFixed(3)}m</span>
          <span className="text-emerald-400">Grip {gripperMm.toFixed(1)}mm</span>
        </div>
      </div>

      <div className="pointer-events-none absolute bottom-3 left-3 flex flex-wrap items-center gap-2 rounded-md border border-border/70 bg-background/80 px-3 py-1.5 font-mono text-[11px] backdrop-blur">
        {degs.map((d, i) => (
          <span key={i}>
            J{i + 1} {d >= 0 ? "+" : ""}{d.toFixed(0)}°
          </span>
        ))}
      </div>
    </div>
  );
}
