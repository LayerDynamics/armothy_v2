"""FastAPI + WebSocket server for the Armothy Web Portal.

Run on Raspberry Pi 5 (production) or macOS (against Control/sim/run_sil.py PTY):
  ARMOTHY_PORT=/dev/armothy_esp32 uvicorn app:app --host 0.0.0.0 --port 8080
"""
from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import os
from pathlib import Path
from typing import Any, Literal

from fastapi import FastAPI, Header, HTTPException, Response, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from controller_service import ArmothyPortalController, LeaseError

FRONTEND_DIST = Path(__file__).resolve().parents[1] / "frontend" / "dist"


class LeaseReq(BaseModel):
    client_id: str
    force: bool = False


class EnablesReq(BaseModel):
    gravity_enabled: bool
    other_enabled: bool


class HomeReq(BaseModel):
    joint: Literal["J1", "J2", "J3", "J4", "J5", "J6", "J7", "ALL"] = "ALL"
    direction: Literal[-1, 1] = -1


class ZeroReq(BaseModel):
    joint: Literal["J1", "J2", "J3", "J4", "J5", "J6", "J7", "ALL"] = "ALL"
    open_loop_bench: bool = True


class MoveReq(BaseModel):
    joint: Literal["J1", "J2", "J3", "J4", "J5", "J6", "J7"]
    deg: float
    speed_deg_s: float | None = Field(default=None, gt=0)


class MoveAllReq(BaseModel):
    degs: list[float] = Field(min_length=6, max_length=6)
    duration_ms: int = Field(default=1500, ge=50, le=30000)


class GripperReq(BaseModel):
    opening_mm: float = Field(ge=0.0, le=40.0)


class MoveSyncReq(BaseModel):
    j1_deg: float
    j2_deg: float
    speed_scale: float = Field(default=0.6, gt=0.0, le=1.0)


class IkReq(BaseModel):
    x: float
    y: float
    z: float
    rpy_deg: list[float] | None = Field(default=None, min_length=3, max_length=3)


class MoveXyzReq(BaseModel):
    x: float
    y: float
    z: float
    branch: int | None = None
    speed_scale: float = Field(default=0.6, gt=0.0, le=1.0)
    rpy_deg: list[float] | None = Field(default=None, min_length=3, max_length=3)


class EstopDropReq(BaseModel):
    confirm: bool = False


class RecordReq(BaseModel):
    label: str = "session"


class Waypoint(BaseModel):
    j1_deg: float
    j2_deg: float
    j3_deg: float = 0.0
    j4_deg: float = 0.0
    j5_deg: float = 0.0
    j6_deg: float = 0.0
    gripper_mm: float | None = Field(default=None, ge=0.0, le=40.0)
    speed_scale: float = Field(default=0.6, gt=0.0, le=1.0)
    dwell_s: float = Field(default=0.5, ge=0.0)


class SequenceReq(BaseModel):
    name: str
    waypoints: list[Waypoint]


def _translate_err(exc: Exception) -> HTTPException:
    if isinstance(exc, LeaseError):
        return HTTPException(status_code=403, detail=str(exc))
    if isinstance(exc, ValueError):
        return HTTPException(status_code=400, detail=str(exc))
    return HTTPException(status_code=409, detail=str(exc))


def _check_auth(x_armothy_token: str | None) -> None:
    expected = os.environ.get("ARMOTHY_API_TOKEN", "").strip()
    if expected and x_armothy_token != expected:
        raise HTTPException(status_code=401, detail="Invalid or missing X-Armothy-Token")


def _cors_origins() -> list[str]:
    raw = os.environ.get("ARMOTHY_CORS_ORIGINS", "").strip()
    if raw:
        return [o.strip() for o in raw.split(",") if o.strip()]
    return [
        "http://localhost:8080",
        "http://127.0.0.1:8080",
        "http://localhost:5173",
        "http://127.0.0.1:5173",
        "http://armothy.local:8080",
    ]


def create_app(controller: ArmothyPortalController | None = None) -> FastAPI:
    ctrl = controller or ArmothyPortalController(
        port=os.environ.get("ARMOTHY_PORT", "/dev/armothy_esp32"),
        baudrate=int(os.environ.get("ARMOTHY_BAUD", "460800")),
        adxl_enabled=os.environ.get("ARMOTHY_ADXL_ENABLED", "0") == "1",
        i2c_bus_num=int(os.environ.get("ARMOTHY_I2C_BUS", "1")),
    )
    owns_lifecycle = controller is None

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        if owns_lifecycle:
            ctrl.start()
        try:
            yield
        finally:
            if owns_lifecycle:
                ctrl.stop()

    app = FastAPI(title="Armothy Web Portal API", version="0.3.0", lifespan=lifespan)
    app.state.controller = ctrl

    app.add_middleware(
        CORSMiddleware,
        allow_origins=_cors_origins(),
        allow_methods=["GET", "POST", "DELETE", "OPTIONS"],
        allow_headers=["Content-Type", "X-Client-Id", "X-Armothy-Token"],
    )

    @app.get("/api/health")
    def health() -> dict[str, Any]:
        snap = ctrl.snapshot()
        return {
            "status": "ok" if (snap["connected"] and not snap["stale_telemetry"]) else "degraded",
            "connected": snap["connected"],
            "stale_telemetry": snap["stale_telemetry"],
            "last_error": snap["last_error"],
            "port": snap["port"],
            "fault_hold": snap["fault_hold"],
            "pi5_gpio_hardware_mode": snap.get("pi5_gpio_hardware_mode", False),
            "pi5_gpio_backend": snap.get("pi5_gpio_backend", "disabled"),
            "operator_id": snap["operator_id"],
            "adxl": snap["adxl"],
            "system": snap.get("system"),
            "camera": snap.get("camera"),
        }

    @app.post("/api/adxl/reconfigure")
    def adxl_reconfigure(x_armothy_token: str | None = Header(default=None)) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        return ctrl.reconfigure_adxl()

    @app.get("/api/camera/status")
    def camera_status() -> dict[str, Any]:
        return ctrl.camera_status()

    @app.get("/api/camera/snapshot.jpg")
    def camera_snapshot():
        jpg = ctrl.camera_snapshot_jpeg()
        if jpg is None:
            raise HTTPException(status_code=503, detail="Camera frame unavailable")
        return Response(content=jpg, media_type="image/jpeg")

    @app.get("/api/camera/mjpeg")
    def camera_mjpeg():
        return StreamingResponse(
            ctrl.camera_mjpeg_stream(),
            media_type="multipart/x-mixed-replace; boundary=armothyframe",
        )

    @app.get("/api/config")
    def config() -> dict[str, Any]:
        return ctrl.config_summary()

    @app.get("/api/state")
    def state() -> dict[str, Any]:
        return ctrl.snapshot()

    @app.post("/api/lease/acquire")
    def lease_acquire(req: LeaseReq, x_armothy_token: str | None = Header(default=None)) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        return ctrl.acquire_lease(req.client_id, force=req.force)

    @app.post("/api/lease/release")
    def lease_release(req: LeaseReq) -> dict[str, Any]:
        return ctrl.release_lease(req.client_id)

    @app.post("/api/configure-limits")
    def configure_limits(
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.configure_limits(x_client_id)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/enables")
    def enables(
        req: EnablesReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.set_enables(x_client_id, req.gravity_enabled, req.other_enabled)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/home")
    def home(
        req: HomeReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.home(x_client_id, joint=req.joint, direction=req.direction)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/zero")
    def zero(
        req: ZeroReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.bench_zero(x_client_id, joint=req.joint, open_loop_bench=req.open_loop_bench)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/move")
    def move(
        req: MoveReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.move_joint(x_client_id, req.joint, req.deg, speed_deg_s=req.speed_deg_s)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/move-all")
    def move_all(
        req: MoveAllReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.move_all_deg(x_client_id, req.degs, duration_ms=req.duration_ms)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/gripper")
    def gripper(
        req: GripperReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.set_gripper(x_client_id, req.opening_mm)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/gripper/zero")
    def gripper_zero(
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.zero_gripper(x_client_id)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/gripper/home")
    def gripper_home(
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.home_gripper(x_client_id)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/move-sync")
    def move_sync(
        req: MoveSyncReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.move_sync(x_client_id, req.j1_deg, req.j2_deg, speed_scale=req.speed_scale)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/ik")
    def ik(req: IkReq) -> dict[str, Any]:
        try:
            return {"branches": ctrl.solve_ik(req.x, req.y, req.z, rpy_deg=req.rpy_deg)}
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/move-xyz")
    def move_xyz(
        req: MoveXyzReq,
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.move_xyz(
                x_client_id,
                req.x,
                req.y,
                req.z,
                branch=req.branch,
                speed_scale=req.speed_scale,
                rpy_deg=req.rpy_deg,
            )
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/estop")
    def estop() -> dict[str, Any]:
        """Universal gravity-safe E-STOP: never gated by auth token or operator lease."""
        try:
            return ctrl.estop(drop_torque=False)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/estop-drop")
    def estop_drop(
        req: EstopDropReq,
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        if not req.confirm:
            raise HTTPException(status_code=400, detail="confirm=true is required to drop J2/J3/J4 holding torque")
        try:
            return ctrl.estop(drop_torque=True)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/clear-fault")
    def clear_fault(
        x_client_id: str | None = Header(default=None),
        x_armothy_token: str | None = Header(default=None),
    ) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        try:
            return ctrl.clear_fault(x_client_id)
        except Exception as exc:
            raise _translate_err(exc) from exc

    @app.post("/api/recording/start")
    def rec_start(req: RecordReq, x_armothy_token: str | None = Header(default=None)) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        return ctrl.start_recording(label=req.label)

    @app.post("/api/recording/stop")
    def rec_stop(x_armothy_token: str | None = Header(default=None)) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        return ctrl.stop_recording()

    @app.get("/api/sequences")
    def list_sequences() -> dict[str, Any]:
        return {"sequences": ctrl.list_sequences()}

    @app.post("/api/sequences")
    def save_sequence(req: SequenceReq, x_armothy_token: str | None = Header(default=None)) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        return ctrl.save_sequence(req.name, [wp.model_dump() for wp in req.waypoints])

    @app.delete("/api/sequences/{name}")
    def delete_sequence(name: str, x_armothy_token: str | None = Header(default=None)) -> dict[str, Any]:
        _check_auth(x_armothy_token)
        return ctrl.delete_sequence(name)

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(ws: WebSocket, client_id: str = "observer"):
        await ws.accept()
        try:
            while True:
                await ws.send_json(ctrl.snapshot())
                await asyncio.sleep(0.05)  # 20 Hz
        except WebSocketDisconnect:
            await asyncio.to_thread(ctrl.on_ws_disconnect, client_id)
        except Exception:
            await asyncio.to_thread(ctrl.on_ws_disconnect, client_id)

    if FRONTEND_DIST.is_dir():
        app.mount("/", StaticFiles(directory=str(FRONTEND_DIST), html=True), name="frontend")

    return app


app = create_app() if os.environ.get("ARMOTHY_AUTOCONNECT", "0") == "1" else None
