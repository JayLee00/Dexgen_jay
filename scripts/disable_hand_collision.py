"""모든 KISTAR 4지 핸드 link 의 collision 을 ACM 에서 비활성화.

MoveIt planning_scene 의 AllowedCollisionMatrix 에 hand link 들을
'default_entry=true' (모든 충돌 허용) 로 추가. 한 번 호출하면 planning_scene
살아있는 동안 영구 적용.

사용:
  python scripts/disable_hand_collision.py

복원:
  scene 재시작 또는 launch 재시작 시 자동으로 원복
  (ACM 변경은 영구 저장 안 함, runtime 만)
"""

from __future__ import annotations

import sys

import rclpy
from moveit_msgs.msg import AllowedCollisionMatrix, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node

HAND_LINK_PREFIXES = (
    "kistar_hand",
    "index_",
    "middle_",
    "ring_",
    "thumb_",
)


class HandCollisionDisabler(Node):
    def __init__(self):
        super().__init__("hand_collision_disabler")
        import os
        self.get_logger().info(
            f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '(unset, default 0)')}")
        self.get_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.apply_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        for name, c in [("get", self.get_cli), ("apply", self.apply_cli)]:
            self.get_logger().info(f"waiting for /{name}_planning_scene (30s)...")
            if not c.wait_for_service(timeout_sec=30.0):
                raise RuntimeError(
                    f"/{name}_planning_scene service unavailable. "
                    f"확인: 같은 셸에서 'ros2 service list | grep planning_scene' "
                    f"실행 → 서비스 보이는지. 안 보이면 ROS_DOMAIN_ID 미스매치 또는 "
                    f"setup_env.sh 재 sourcing 필요.")

    def run(self) -> int:
        req = GetPlanningScene.Request()
        req.components.components = (
            req.components.ALLOWED_COLLISION_MATRIX
        )
        fut = self.get_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        if fut.result() is None:
            self.get_logger().error("get_planning_scene failed")
            return 1

        acm: AllowedCollisionMatrix = fut.result().scene.allowed_collision_matrix
        existing = list(acm.entry_names)
        existing_default = list(acm.default_entry_names)
        existing_default_vals = list(acm.default_entry_values)

        hand_links = [
            n for n in existing
            if any(n.startswith(p) for p in HAND_LINK_PREFIXES)
        ]
        if not hand_links:
            self.get_logger().warn(
                f"no hand-prefix links found in ACM (entries: {len(existing)}). "
                f"prefixes={HAND_LINK_PREFIXES}")
            self.get_logger().warn(f"first 10 entries: {existing[:10]}")
            return 1

        self.get_logger().info(f"disabling collision for {len(hand_links)} hand links")
        for hl in hand_links:
            self.get_logger().info(f"  - {hl}")

        # Set default_entry=true for each hand link → all collisions allowed
        new_default_names = list(existing_default)
        new_default_vals = list(existing_default_vals)
        for hl in hand_links:
            if hl in new_default_names:
                idx = new_default_names.index(hl)
                new_default_vals[idx] = True
            else:
                new_default_names.append(hl)
                new_default_vals.append(True)

        scene = PlanningScene()
        scene.is_diff = True
        scene.allowed_collision_matrix.entry_names = list(acm.entry_names)
        scene.allowed_collision_matrix.entry_values = list(acm.entry_values)
        scene.allowed_collision_matrix.default_entry_names = new_default_names
        scene.allowed_collision_matrix.default_entry_values = new_default_vals

        apply_req = ApplyPlanningScene.Request()
        apply_req.scene = scene
        fut2 = self.apply_cli.call_async(apply_req)
        rclpy.spin_until_future_complete(self, fut2, timeout_sec=10.0)
        if fut2.result() is None or not fut2.result().success:
            self.get_logger().error("apply_planning_scene failed")
            return 1

        self.get_logger().info("ACM updated — hand collision disabled")
        return 0


def main():
    rclpy.init()
    node = HandCollisionDisabler()
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
