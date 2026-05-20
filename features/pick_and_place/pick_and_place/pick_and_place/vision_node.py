#!/usr/bin/env python3
"""Node ROS2 : caméra + détection objets réels (bounding boxes)."""

from __future__ import annotations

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
)
from pick_and_place.gemini_vision import (
    GeminiVisionClient,
    QuotaExceededError,
    parse_quota_info,
)


def _object_display_name(obj: dict) -> str:
    return str(obj.get("name_fr") or obj.get("name") or "?").strip()


def _draw_detections(preview, objects: list[dict]) -> None:
    h, w = preview.shape[:2]
    if objects:
        names = [_object_display_name(o) for o in objects]
        banner = "OBJETS: " + ", ".join(names)
        cv2.rectangle(preview, (0, 0), (w, 32), (40, 40, 40), -1)
        cv2.putText(
            preview,
            banner[: max(60, w // 8)],
            (8, 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 255),
            2,
        )
    for obj in objects:
        x1 = int(obj["x_min"] * w / 100)
        y1 = int(obj["y_min"] * h / 100)
        x2 = int(obj["x_max"] * w / 100)
        y2 = int(obj["y_max"] * h / 100)
        name = _object_display_name(obj)
        conf = obj.get("confidence", 0)

        cv2.rectangle(preview, (x1, y1), (x2, y2), (0, 255, 0), 2)
        label = f"{name} {conf:.0%}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
        cv2.rectangle(preview, (x1, y1 - th - 8), (x1 + tw + 4, y1), (0, 255, 0), -1)
        cv2.putText(
            preview,
            label,
            (x1 + 2, y1 - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 0, 0),
            2,
        )


def _draw_status_overlay(preview, lines: list[str]) -> None:
    y = 28
    for line in lines:
        cv2.putText(
            preview,
            line,
            (10, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 0, 255),
            2,
        )
        cv2.putText(
            preview,
            line,
            (10, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            1,
        )
        y += 24


class VisionNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_node")

        self.declare_parameter("camera_id", CAMERA_ID)
        self.declare_parameter("camera_device", "")
        self.declare_parameter("prefer_v4l2", True)
        self.declare_parameter("allow_builtin_fallback", True)
        self.declare_parameter("camera_open_retries", 3)
        self.declare_parameter("require_camera", False)
        self.declare_parameter("show_preview", True)
        self.declare_parameter("analysis_interval", ANALYSIS_INTERVAL_SEC)
        self.declare_parameter("frame_width", FRAME_WIDTH)
        self.declare_parameter("frame_height", FRAME_HEIGHT)

        camera_id = int(self.get_parameter("camera_id").value)
        camera_device = str(self.get_parameter("camera_device").value).strip()
        prefer_v4l2 = bool(self.get_parameter("prefer_v4l2").value)
        self._camera_label = ""
        self._show_preview = bool(self.get_parameter("show_preview").value)
        self._interval = float(self.get_parameter("analysis_interval").value)
        fw = int(self.get_parameter("frame_width").value)
        fh = int(self.get_parameter("frame_height").value)

        self._bridge = CvBridge()
        self._gemini = GeminiVisionClient()
        self._lock = threading.Lock()
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._last_objects: list[dict] = []
        self._status_text = "Pret"
        self._status_detail = ""
        self._overlay_lines: list[str] = []
        self._quota_blocked_until = 0.0
        self._quota_daily = False
        self._pending = False
        self._stop = threading.Event()
        self._wake = threading.Event()

        self._pub_image = self.create_publisher(Image, "camera/image_raw", 10)
        self._pub_objects = self.create_publisher(String, "detected_objects", 10)
        self._pub_status = self.create_publisher(String, "vision/status", 10)
        self._srv_trigger = self.create_service(
            Trigger, "trigger_detection", self._on_trigger_detection
        )

        allow_builtin = bool(self.get_parameter("allow_builtin_fallback").value)
        open_retries = int(self.get_parameter("camera_open_retries").value)
        require_camera = bool(self.get_parameter("require_camera").value)

        self._cap = None
        self._camera_label = ""
        probe_log: list[str] = []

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
                self.get_logger().warn(
                    f"Caméra indisponible, nouvel essai dans 2s "
                    f"({attempt + 2}/{open_retries})..."
                )
                time.sleep(2.0)

        if self._cap is None:
            hint = (
                f"device={camera_device!r} index={camera_id}"
                if camera_device
                else (
                    f"index={camera_id} — essayez camera_id:=-1 ou "
                    "camera_device:=/dev/video2 (v4l2-ctl --list-devices)"
                )
            )
            msg = f"Impossible d'ouvrir la caméra ({hint})"
            if require_camera:
                raise RuntimeError(msg)
            self.get_logger().error(msg)
            self.get_logger().warn("Vision désactivée — le bras peut quand même bouger.")
            self._publish_status("no_camera", hint)
            return

        self._timer_cam = self.create_timer(0.033, self._on_camera_tick)
        self._timer_vision = self.create_timer(self._interval, self._request_analysis)

        self._worker = threading.Thread(target=self._analysis_worker, daemon=True)
        self._worker.start()
        # Première analyse dès que la caméra a une frame (phase 2 orchestrateur ~10s)
        self._pending = True
        self._wake.set()

        self.get_logger().info(
            f"Vision node — caméra {self._camera_label}, modèle {self._gemini.model}, "
            f"intervalle {self._interval}s"
        )
        self._publish_status("ready")

    def _publish_status(self, status: str, detail: str = "") -> None:
        with self._lock:
            self._status_text = status
            self._status_detail = detail
        msg = String()
        msg.data = json.dumps({"status": status, "detail": detail})
        self._pub_status.publish(msg)

    def _set_overlay(self, lines: list[str]) -> None:
        with self._lock:
            self._overlay_lines = lines

    def _is_quota_blocked(self) -> bool:
        return time.monotonic() < self._quota_blocked_until

    def _quota_wait_sec(self) -> float:
        return max(0.0, self._quota_blocked_until - time.monotonic())

    def _on_camera_tick(self) -> None:
        if self._cap is None:
            return
        ok, frame = self._cap.read()
        if not ok:
            self.get_logger().warn("Échec lecture caméra", throttle_duration_sec=2.0)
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
            cam_line = [f"Camera: {self._camera_label}"]
            if overlay:
                cam_line.extend(overlay)
            _draw_status_overlay(preview, cam_line)
            cv2.imshow("pick_and_place_camera", preview)
            cv2.waitKey(1)

    def _on_trigger_detection(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self._is_quota_blocked():
            wait = int(self._quota_wait_sec())
            response.success = False
            response.message = f"quota blocked ({wait}s remaining)"
            return response
        self._pending = True
        self._wake.set()
        response.success = True
        response.message = "analysis queued"
        return response

    def _request_analysis(self) -> None:
        if self._is_quota_blocked():
            return
        self._pending = True
        self._wake.set()

    def _handle_quota(self, exc: Exception | QuotaExceededError) -> None:
        if isinstance(exc, QuotaExceededError):
            wait = exc.retry_after_sec
            daily = exc.daily_limit
        else:
            wait, daily = parse_quota_info(exc)

        self._quota_blocked_until = time.monotonic() + wait
        self._quota_daily = daily

        if daily:
            lines = [
                "QUOTA JOURNALIER EPUSE",
                "Cle API gratuite: ~20 images/jour",
                "Solution: nouvelle cle sur aistudio.google.com",
                "ou export GEMINI_API_KEY=votre_cle",
            ]
            detail = "quota journalier epuise"
        else:
            lines = [
                f"LIMITE TEMPORAIRE - attente {int(wait)}s",
                f"modele: {self._gemini.model}",
            ]
            detail = f"retry dans {int(wait)}s"

        self._set_overlay(lines)
        self.get_logger().error(detail)
        self._publish_status("quota_exceeded", detail)

    def _analysis_worker(self) -> None:
        while not self._stop.is_set():
            if not self._pending:
                self._wake.wait(timeout=0.05)
                self._wake.clear()
                continue

            if self._is_quota_blocked():
                self._pending = False
                continue

            self._pending = False

            with self._frame_lock:
                frame = (
                    None
                    if self._latest_frame is None
                    else self._latest_frame.copy()
                )

            if frame is None:
                continue

            self._set_overlay(["Analyse Gemini...", self._gemini.model])
            self._publish_status("analyzing", self._gemini.model)
            try:
                objects = self._gemini.detect_objects(frame)
                with self._lock:
                    self._last_objects = objects

                self._quota_blocked_until = 0.0
                self._quota_daily = False
                self._set_overlay([])

                msg = String()
                msg.data = json.dumps(objects, ensure_ascii=False)
                self._pub_objects.publish(msg)

                names = [o.get("name", "?") for o in objects]
                self.get_logger().info(
                    f"Détecté {len(objects)} objet(s): {', '.join(names) or 'aucun'}"
                )
                self._publish_status("ok", f"{len(objects)} objets")
            except QuotaExceededError as exc:
                self._handle_quota(exc)
            except Exception as exc:
                err = str(exc)
                if "429" in err or "RESOURCE_EXHAUSTED" in err:
                    self._handle_quota(exc)
                else:
                    self.get_logger().error(f"Erreur Gemini: {exc}")
                    self._set_overlay(["ERREUR GEMINI", err[:70]])
                    self._publish_status("error", err[:120])

    def destroy_node(self) -> None:
        self._stop.set()
        self._wake.set()
        if self._cap.isOpened():
            self._cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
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
