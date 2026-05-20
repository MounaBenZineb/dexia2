#!/usr/bin/env python3
"""Vision ROS2 via Gemini Live API — flux vidéo continu (pas snapshot)."""

from __future__ import annotations

import asyncio
import json
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from pick_and_place.camera_utils import open_camera_capture
from pick_and_place.config import (
    ANALYSIS_INTERVAL_SEC,
    CAMERA_ID,
    FRAME_HEIGHT,
    FRAME_WIDTH,
    LIVE_DETECTION_INTERVAL_SEC,
)
from pick_and_place.gemini_live_vision import GeminiLiveVisionClient
from pick_and_place.gemini_vision import (
    GeminiVisionClient,
    QuotaExceededError,
    parse_quota_info,
)
from pick_and_place.vision_node import _draw_detections, _draw_status_overlay


class VisionLiveNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_live_node")

        self.declare_parameter("camera_id", CAMERA_ID)
        self.declare_parameter("camera_device", "")
        self.declare_parameter("prefer_v4l2", True)
        self.declare_parameter("allow_builtin_fallback", True)
        self.declare_parameter("camera_open_retries", 3)
        self.declare_parameter("require_camera", False)
        self.declare_parameter("show_preview", True)
        self.declare_parameter("gemini_live_model", "")
        self.declare_parameter("video_fps", 1.0)
        self.declare_parameter("detection_interval", LIVE_DETECTION_INTERVAL_SEC)
        self.declare_parameter("frame_width", FRAME_WIDTH)
        self.declare_parameter("frame_height", FRAME_HEIGHT)

        camera_id = int(self.get_parameter("camera_id").value)
        camera_device = str(self.get_parameter("camera_device").value).strip()
        prefer_v4l2 = bool(self.get_parameter("prefer_v4l2").value)
        self._show_preview = bool(self.get_parameter("show_preview").value)
        video_fps = float(self.get_parameter("video_fps").value)
        det_interval = float(self.get_parameter("detection_interval").value)
        fw = int(self.get_parameter("frame_width").value)
        fh = int(self.get_parameter("frame_height").value)
        live_model = str(self.get_parameter("gemini_live_model").value).strip()

        from pick_and_place.config import GEMINI_LIVE_MODEL

        model = live_model or GEMINI_LIVE_MODEL

        self._bridge = CvBridge()
        self._gemini = GeminiLiveVisionClient(
            model=model,
            video_fps=video_fps,
            detection_interval_sec=det_interval,
        )
        self._lock = threading.Lock()
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._last_objects: list[dict] = []
        self._overlay_lines: list[str] = []
        self._stop_async = asyncio.Event()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._snapshot_client: GeminiVisionClient | None = None
        self._snapshot_stop = threading.Event()
        self._snapshot_interval = ANALYSIS_INTERVAL_SEC

        self._pub_image = self.create_publisher(Image, "camera/image_raw", 10)
        self._pub_objects = self.create_publisher(String, "detected_objects", 10)
        self._pub_status = self.create_publisher(String, "vision/status", 10)
        self.create_service(Trigger, "trigger_detection", self._on_trigger_detection)

        allow_builtin = bool(self.get_parameter("allow_builtin_fallback").value)
        open_retries = int(self.get_parameter("camera_open_retries").value)
        require_camera = bool(self.get_parameter("require_camera").value)

        self._cap = None
        self._camera_label = ""
        for attempt in range(max(1, open_retries)):
            self._cap, self._camera_label, probe_log = open_camera_capture(
                camera_device=camera_device,
                camera_index=camera_id,
                prefer_v4l2=prefer_v4l2,
                allow_builtin_fallback=allow_builtin,
                frame_width=fw,
                frame_height=fh,
                open_retries=2,
            )
            for line in probe_log:
                self.get_logger().info(line)
            if self._cap is not None:
                break
            if attempt + 1 < open_retries:
                self.get_logger().warn(f"Caméra: nouvel essai ({attempt + 2}/{open_retries})...")
                import time

                time.sleep(2.0)

        if self._cap is None:
            msg = "Impossible d'ouvrir la caméra"
            if require_camera:
                raise RuntimeError(msg)
            self.get_logger().error(msg)
            return

        self._timer_cam = self.create_timer(0.033, self._on_camera_tick)
        self._live_thread = threading.Thread(target=self._run_live_thread, daemon=True)
        self._live_thread.start()

        self.get_logger().info(
            f"Vision LIVE — caméra {self._camera_label} | modèle {self._gemini.model} | "
            f"flux vidéo {video_fps} FPS | détection toutes les {det_interval}s"
        )

    def _get_frame(self):
        with self._frame_lock:
            if self._latest_frame is None:
                return None
            return self._latest_frame.copy()

    def _on_objects(self, objects: list[dict]) -> None:
        with self._lock:
            self._last_objects = list(objects)
        msg = String()
        msg.data = json.dumps(objects, ensure_ascii=False)
        self._pub_objects.publish(msg)
        names = [o.get("name", "?") for o in objects]
        self.get_logger().info(
            f"[Live] {len(objects)} objet(s): {', '.join(names) or 'aucun'}"
        )

    def _on_live_status(self, status: str, detail: str) -> None:
        with self._lock:
            if status == "ok":
                self._overlay_lines = [f"LIVE {self._gemini.model}", detail]
            elif status in ("live_connected", "live_connecting"):
                self._overlay_lines = [f"LIVE {status}", detail[:40]]
            elif status == "live_analyzing":
                self._overlay_lines = ["Analyse live...", self._gemini.model]
            elif status == "quota_exceeded":
                self._overlay_lines = [
                    "QUOTA LIVE EPUSE",
                    detail[:50],
                ]
            elif status == "error":
                self._overlay_lines = ["ERREUR LIVE", detail[:60]]
            else:
                self._overlay_lines = [status, detail[:40]]

        out = String()
        out.data = json.dumps({"status": status, "detail": detail})
        self._pub_status.publish(out)

    def _run_live_thread(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        live_ok = False
        try:
            self._loop.run_until_complete(self._live_main())
            live_ok = True
        except Exception as exc:
            self.get_logger().error(f"Gemini Live terminé: {exc}")
        finally:
            self._loop.close()
        if not live_ok and not self._snapshot_stop.is_set():
            self.get_logger().warn(
                "Repli mode snapshot (JSON structuré) — relancez avec "
                "use_gemini_live:=false pour éviter ce délai."
            )
            self._run_snapshot_fallback()

    async def _live_main(self) -> None:
        try:
            await self._gemini.run(
                get_frame=self._get_frame,
                on_objects=lambda objs: self._loop.call_soon_threadsafe(
                    self._on_objects, objs
                ),
                on_status=lambda s, d: self._loop.call_soon_threadsafe(
                    self._on_live_status, s, d
                ),
                stop_event=self._stop_async,
            )
        except QuotaExceededError as exc:
            wait, daily = parse_quota_info(exc)
            if daily:
                self._on_live_status(
                    "quota_exceeded",
                    "quota journalier — nouvelle clé GEMINI_API_KEY",
                )
            else:
                self._on_live_status("quota_exceeded", f"retry {int(wait)}s")

    def _on_camera_tick(self) -> None:
        if self._cap is None:
            return
        ok, frame = self._cap.read()
        if not ok:
            return
        with self._frame_lock:
            self._latest_frame = frame.copy()

        ros_image = self._bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        ros_image.header.stamp = self.get_clock().now().to_msg()
        ros_image.header.frame_id = "camera_link"
        self._pub_image.publish(ros_image)

        if self._show_preview:
            preview = frame.copy()
            with self._lock:
                objects = list(self._last_objects)
                overlay = list(self._overlay_lines)
            _draw_detections(preview, objects)
            mode = "Gemini Live"
            if self._snapshot_client is not None:
                mode = f"Snapshot ({self._snapshot_client.model})"
            lines = [f"Camera: {self._camera_label}", f"MODE: {mode}"]
            if overlay:
                lines.extend(overlay)
            _draw_status_overlay(preview, lines)
            cv2.imshow("pick_and_place_camera_live", preview)
            cv2.waitKey(1)

    def _run_snapshot_fallback(self) -> None:
        """Si Live échoue (modèle invalide, quota), utilise detect_objects snapshot."""
        self._snapshot_client = GeminiVisionClient()
        self._on_live_status("snapshot_fallback", self._snapshot_client.model)
        while not self._snapshot_stop.is_set():
            frame = self._get_frame()
            if frame is None:
                time.sleep(0.2)
                continue
            self._on_live_status("analyzing", self._snapshot_client.model)
            try:
                objects = self._snapshot_client.detect_objects(frame)
                self._on_objects(objects)
                self._on_live_status("ok", f"{len(objects)} objets (snapshot)")
            except QuotaExceededError as exc:
                wait, daily = parse_quota_info(exc)
                detail = (
                    "quota journalier"
                    if daily
                    else f"retry {int(wait)}s"
                )
                self._on_live_status("quota_exceeded", detail)
                time.sleep(max(5.0, wait))
                continue
            except Exception as exc:
                self.get_logger().error(f"Snapshot fallback: {exc}")
                self._on_live_status("error", str(exc)[:120])
            if self._snapshot_stop.wait(timeout=self._snapshot_interval):
                break

    def _on_trigger_detection(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        response.success = True
        response.message = "live stream actif — prochaine analyse automatique"
        return response

    def destroy_node(self) -> None:
        self._stop_async.set()
        self._snapshot_stop.set()
        if self._cap is not None and self._cap.isOpened():
            self._cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionLiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
