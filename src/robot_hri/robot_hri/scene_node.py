import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Pose


class SceneNode(Node):
    """Publie tables + objets via le service MoveIt (apply_planning_scene).

    move_group doit être actif (ex. demo.launch.py), sinon RViz ne reçoit pas
    /monitored_planning_scene et rien n'apparaît.
    """

    def __init__(self):
        super().__init__("scene_setup_node")
        self._apply = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self._pending_apply = False
        self._last_object_count: list = []
        # Timer lent : evite d'inonder move_group / DDS avec des PlanningScene complets
        # (erreur frequente « sequence size exceeds remaining buffer » sur /monitored_planning_scene).
        self.timer = self.create_timer(3.0, self.publish_scene)
        self.publish_count = 0
        self._last_apply_ok_time = None
        self.get_logger().info(
            "Scene node pret. Requiert move_group (demo.launch.py) pour /apply_planning_scene."
        )

    def publish_scene(self):
        if self._pending_apply:
            return

        now = self.get_clock().now()
        if self._last_apply_ok_time is not None:
            dt_s = (now - self._last_apply_ok_time).nanoseconds * 1e-9
            # Scene statique : ne pas reappliquer toutes les secondes (bruit DDS + charge move_group).
            if dt_s < 45.0:
                return

        self.publish_count += 1
        if not self._apply.service_is_ready():
            self.get_logger().warn(
                "move_group absent: /apply_planning_scene indisponible. "
                "Terminal 1 — lancer puis laisser tourner: "
                "ros2 launch moveit_resources_panda_moveit_config demo.launch.py",
                throttle_duration_sec=5.0,
            )
            return

        if self.publish_count <= 3 or self.publish_count % 20 == 0:
            self.get_logger().info(f"Envoi de la scene (tentative {self.publish_count})...")

        scene = self._build_planning_scene()
        req = ApplyPlanningScene.Request()
        req.scene = scene

        self._pending_apply = True
        fut = self._apply.call_async(req)
        fut.add_done_callback(self._on_apply_done)

    def _on_apply_done(self, fut):
        self._pending_apply = False
        try:
            resp = fut.result()
            if resp.success:
                self._last_apply_ok_time = self.get_clock().now()
                if self.publish_count <= 3 or self.publish_count % 20 == 0:
                    n = len(self._last_object_count)
                    self.get_logger().info(f"Scene appliquee par move_group ({n} objets collision).")
            else:
                self._last_apply_ok_time = None
                self.get_logger().warn("apply_planning_scene: success=false (verifier les logs move_group).")
        except Exception as exc:
            self._last_apply_ok_time = None
            self.get_logger().error(f"apply_planning_scene: {exc}")

    def _build_planning_scene(self) -> PlanningScene:
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        scene.robot_state.joint_state.name = []
        scene.robot_state.joint_state.position = []

        wood = ColorRGBA(r=0.45, g=0.25, b=0.1, a=1.0)
        metal = ColorRGBA(r=0.2, g=0.2, b=0.2, a=1.0)
        red = ColorRGBA(r=1.0, g=0.1, b=0.1, a=1.0)
        blue = ColorRGBA(r=0.1, g=0.3, b=1.0, a=1.0)

        table_h = 0.10
        table_w = 0.18
        top_thick = 0.015
        leg_size = 0.015
        table_top_w = table_w * 1.5

        # pick_x assez grand pour que les pieds (coin ~0.07, 0.02) sortent du cylindre
        # collision de base_link (r=0.12 m dans mon_robot_description/urdf/robot.urdf).
        pick_x, pick_y = 0.30, 0.15
        # Meme decalage +X que la table pick : evite table_place_leg_* dans r=0.12 (base_link).
        place_x, place_y = 0.30, -0.15

        def add_box(obj_id, w, d, h, x, y, z, color=None):
            obj = CollisionObject()
            obj.id = obj_id
            obj.header.frame_id = "base_link"
            obj.operation = CollisionObject.ADD
            prim = SolidPrimitive()
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [float(w), float(d), float(h)]
            obj.primitives.append(prim)
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = float(z)
            pose.orientation.w = 1.0
            obj.primitive_poses.append(pose)
            scene.world.collision_objects.append(obj)
            if color:
                scene.object_colors.append(ObjectColor(id=obj_id, color=color))

        add_box("table_pick_top", table_top_w, table_top_w, top_thick,
                pick_x, pick_y, table_h + top_thick / 2, wood)
        pick_off = table_top_w / 2 - leg_size / 2
        for i, (sx, sy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
            add_box(f"table_pick_leg_{i}", leg_size, leg_size, table_h,
                    pick_x + sx * pick_off, pick_y + sy * pick_off, table_h / 2, metal)

        add_box("table_place_top", table_top_w, table_top_w, top_thick,
                place_x, place_y, table_h + top_thick / 2, wood)
        place_off = table_top_w / 2 - leg_size / 2
        for i, (sx, sy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
            add_box(f"table_place_leg_{i}", leg_size, leg_size, table_h,
                    place_x + sx * place_off, place_y + sy * place_off, table_h / 2, metal)

        surf_z = table_h + top_thick
        obj_h = 0.025
        objects_spec = [
            ("box_blue_1", pick_x - 0.03, pick_y + 0.03, blue),
            ("box_red_5", pick_x + 0.03, pick_y + 0.03, red),
            ("circle_blue_4", pick_x - 0.03, pick_y - 0.03, blue),
            ("circle_red_0", pick_x + 0.03, pick_y - 0.03, red),
        ]
        for obj_id, ox, oy, color in objects_spec:
            add_box(obj_id, 0.025, 0.025, obj_h, ox, oy, surf_z + obj_h / 2, color)

        self._last_object_count = scene.world.collision_objects
        return scene


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(SceneNode())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
