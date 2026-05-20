#!/usr/bin/env python3
"""Bridge topics between dexia_pick_and_place (MTC/Gemini ER) and moveit_bridge orchestrator."""

from __future__ import annotations

import json
from typing import Any, List

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def _objects_to_detected_json(objects: List[dict]) -> str:
    out: List[dict] = []
    for ob in objects:
        if not isinstance(ob, dict):
            continue
        name = str(ob.get("name") or ob.get("catalog_id") or ob.get("label") or "?").strip()
        if not name:
            continue
        try:
            conf = float(ob.get("confidence", 0.5))
        except (TypeError, ValueError):
            conf = 0.5
        # Bbox centre par defaut si absente (catalogue MTC / reponses Gemini ER).
        x_min = float(ob.get("x_min", 40.0))
        y_min = float(ob.get("y_min", 40.0))
        x_max = float(ob.get("x_max", 60.0))
        y_max = float(ob.get("y_max", 60.0))
        out.append(
            {
                "name": name,
                "name_fr": str(ob.get("name_fr") or ob.get("label") or name),
                "confidence": conf,
                "x_min": x_min,
                "y_min": y_min,
                "x_max": x_max,
                "y_max": y_max,
            }
        )
    return json.dumps(out, ensure_ascii=False)


class PickPlaceTopicBridge(Node):
    def __init__(self) -> None:
        super().__init__("pick_place_topic_bridge")

        self.declare_parameter("pick_command_topic", "/pick_place/command")
        self.declare_parameter("detected_objects_topic", "/detected_objects")
        self.declare_parameter("trigger_pick_topic", "/trigger_pick_place")
        self.declare_parameter("nl_command_topic", "/nl_command")
        self.declare_parameter("gemini_answer_topic", "/gemini_vision_answer")

        pick_topic = str(self.get_parameter("pick_command_topic").value)
        det_topic = str(self.get_parameter("detected_objects_topic").value)
        trig_topic = str(self.get_parameter("trigger_pick_topic").value)
        nl_topic = str(self.get_parameter("nl_command_topic").value)
        ans_topic = str(self.get_parameter("gemini_answer_topic").value)

        self._pick_pub = self.create_publisher(String, pick_topic, 10)
        self._det_pub = self.create_publisher(String, det_topic, 10)

        self.create_subscription(String, trig_topic, self._on_trigger_pick, 10)
        self.create_subscription(String, nl_topic, self._on_forward_command, 10)
        self.create_subscription(String, ans_topic, self._on_gemini_answer, 10)

        self.get_logger().info(
            f"Pont actif: {trig_topic} + {nl_topic} -> {pick_topic} | "
            f"{ans_topic} -> {det_topic}"
        )

    def _forward_pick_command(self, raw: str) -> None:
        cmd = (raw or "").strip()
        if not cmd:
            return
        msg = String()
        msg.data = cmd
        self._pick_pub.publish(msg)
        self.get_logger().info(f"-> {self._pick_pub.topic_name}: {cmd!r}")

    def _on_trigger_pick(self, msg: String) -> None:
        self._forward_pick_command(msg.data)

    def _on_forward_command(self, msg: String) -> None:
        self._forward_pick_command(msg.data)

    def _on_gemini_answer(self, msg: String) -> None:
        try:
            data: dict[str, Any] = json.loads(msg.data or "{}")
        except json.JSONDecodeError:
            return
        if not data.get("ok"):
            return

        objects = data.get("objects")
        if not isinstance(objects, list) or not objects:
            oid = data.get("object_id")
            if oid:
                objects = [
                    {
                        "catalog_id": str(oid),
                        "label": str(data.get("answer") or oid),
                        "confidence": data.get("confidence", 0.5),
                    }
                ]
            else:
                return

        detected: List[dict] = []
        for ob in objects:
            if not isinstance(ob, dict):
                continue
            name = str(ob.get("catalog_id") or ob.get("object_id") or ob.get("label") or "").strip()
            if not name:
                continue
            pt = ob.get("point")
            x_min, y_min, x_max, y_max = 40.0, 40.0, 60.0, 60.0
            if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                try:
                    u = float(pt[0]) * 100.0 if float(pt[0]) <= 1.0 else float(pt[0])
                    v = float(pt[1]) * 100.0 if float(pt[1]) <= 1.0 else float(pt[1])
                    x_min = max(0.0, u - 8.0)
                    x_max = min(100.0, u + 8.0)
                    y_min = max(0.0, v - 8.0)
                    y_max = min(100.0, v + 8.0)
                except (TypeError, ValueError):
                    pass
            detected.append(
                {
                    "name": name,
                    "name_fr": str(ob.get("label") or name),
                    "confidence": ob.get("confidence", 0.5),
                    "x_min": x_min,
                    "y_min": y_min,
                    "x_max": x_max,
                    "y_max": y_max,
                }
            )

        if not detected:
            return

        out = String()
        out.data = _objects_to_detected_json(detected)
        self._det_pub.publish(out)
        self.get_logger().info(
            f"-> {self._det_pub.topic_name}: {[d['name'] for d in detected]}"
        )

        if str(data.get("intent", "")).lower() == "pick":
            oid = data.get("object_id")
            if oid:
                self._forward_pick_command(str(oid))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickPlaceTopicBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
