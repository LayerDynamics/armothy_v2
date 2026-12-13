"""Optional Raspberry Pi 5 USB/CSI camera capture & MJPEG streaming module.

Uses OpenCV VideoCapture when a camera is attached (enabled via ARMOTHY_CAMERA_INDEX)
and degrades cleanly when no camera is present (never blocking robot control).
"""
from __future__ import annotations

import logging
import threading
import time
from typing import Iterator

logger = logging.getLogger("armothy.camera")


class CameraManager:
    def __init__(self, device_index: int | None = None, width: int = 640, height: int = 480, fps: int = 15) -> None:
        self.device_index = device_index
        self.width = width
        self.height = height
        self.fps = fps
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest_jpeg: bytes | None = None
        self._last_error: str | None = None if device_index is not None else "disabled"
        self._active = False

    def start(self) -> None:
        if self.device_index is None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._capture_loop, name="armothy-camera", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._active = False

    def _capture_loop(self) -> None:
        try:
            import cv2  # type: ignore
        except Exception as exc:
            self._last_error = f"opencv unavailable: {exc}"
            return
        cap = cv2.VideoCapture(self.device_index)
        if not cap.isOpened():
            self._last_error = f"camera index {self.device_index} could not be opened"
            return
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        self._active = True
        self._last_error = None
        interval = 1.0 / max(1, self.fps)
        try:
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    self._last_error = "camera frame read failed"
                    time.sleep(0.2)
                    continue
                ok_enc, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok_enc:
                    with self._lock:
                        self._latest_jpeg = buf.tobytes()
                    self._last_error = None
                time.sleep(interval)
        finally:
            cap.release()
            self._active = False

    def status(self) -> dict[str, object]:
        with self._lock:
            has_frame = self._latest_jpeg is not None
        return {
            "enabled": self.device_index is not None,
            "active": self._active,
            "has_frame": has_frame,
            "device_index": self.device_index,
            "error": self._last_error,
        }

    def latest_jpeg(self) -> bytes | None:
        with self._lock:
            return self._latest_jpeg

    def mjpeg_frames(self) -> Iterator[bytes]:
        boundary = b"--armothyframe\r\nContent-Type: image/jpeg\r\n\r\n"
        while not self._stop.is_set():
            jpg = self.latest_jpeg()
            if jpg is not None:
                yield boundary + jpg + b"\r\n"
            time.sleep(1.0 / max(1, self.fps))
