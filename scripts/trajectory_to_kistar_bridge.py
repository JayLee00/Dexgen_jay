"""(Planning PC) MoveIt FollowJointTrajectory → KISTAR /franka/arm_target/{side} stream.

흐름:
  MoveIt → /fr3_arm_controller/follow_joint_trajectory (action)
       → 이 노드: 매 waypoint time_from_start 에 맞춰 보간 + publish at --rate Hz
       → /franka/arm_target/{side}  (FrankaArmTarget = float64[7] joint, uint8 arm_id)
       → 옆 PC /shm_ros2_bridge 가 받아서 KISTAR 컨트롤러로 forward

옆 PC 에는 추가 launch 불필요 (이미 떠있는 /shm_ros2_bridge 만 있으면 됨).

Run:
  source 환경 (README §6.1)
  python scripts/trajectory_to_kistar_bridge.py --side right --rate 100

Args:
  --side {left,right}   default right, arm_id=0
  --rate Hz             publish rate (50~200 Hz 권장)
  --max-vel SCALE       0.0~1.0, 입력 trajectory 의 시간을 늘려 천천히 실행 (안전)
  --dry-run             publish 안 하고 로그만 (네트워크/MoveIt 연결 검증용)
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from typing import List, Sequence

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


# expected joint order for KISTAR arm (FR3 7-DOF)
KISTAR_JOINT_ORDER = [
    "fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4",
    "fr3_joint5", "fr3_joint6", "fr3_joint7",
]


def _t_to_s(d) -> float:
    return d.sec + d.nanosec * 1e-9


def _interpolate(points, t: float, n: int = 7) -> List[float]:
    if t <= 0:
        return list(points[0].positions[:n])
    for i in range(len(points)):
        t_i = _t_to_s(points[i].time_from_start)
        if t_i >= t:
            if i == 0:
                return list(points[0].positions[:n])
            t_prev = _t_to_s(points[i - 1].time_from_start)
            if t_i - t_prev < 1e-6:
                return list(points[i].positions[:n])
            a = (t - t_prev) / (t_i - t_prev)
            p0 = points[i - 1].positions
            p1 = points[i].positions
            return [(1 - a) * p0[j] + a * p1[j] for j in range(n)]
    return list(points[-1].positions[:n])


class TrajectoryBridge(Node):
    def __init__(self, side: str, rate_hz: float, max_vel: float, dry_run: bool,
                 action_name: str = "/fr3_arm_controller/follow_joint_trajectory"):
        super().__init__("trajectory_to_kistar_bridge")
        from kistar_hand_ros2.msg import FrankaArmState, FrankaArmTarget
        self.FrankaArmTarget = FrankaArmTarget

        self.side = side
        self.arm_id = 0 if side == "right" else 1
        self.dt = 1.0 / rate_hz
        self.max_vel = max(1e-3, min(1.0, max_vel))
        self.dry_run = dry_run
        self.cb = ReentrantCallbackGroup()

        self.target_pub = self.create_publisher(
            FrankaArmTarget, f"/franka/arm_target/{side}", 10)
        self.last_state = None
        self.state_sub = self.create_subscription(
            FrankaArmState, f"/franka/arm_state/{side}",
            self._state_cb, 10, callback_group=self.cb)

        self._action = ActionServer(
            self, FollowJointTrajectory, action_name,
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb,
        )
        self.get_logger().info(
            f"bridge ready: action={action_name} → /franka/arm_target/{side} "
            f"@ {rate_hz:.0f}Hz, max_vel={self.max_vel:.2f}{', DRY-RUN' if dry_run else ''}")

    def _state_cb(self, msg):
        self.last_state = msg

    def _goal_cb(self, goal_request):
        n = len(goal_request.trajectory.points)
        names = list(goal_request.trajectory.joint_names)
        if names[:7] != KISTAR_JOINT_ORDER:
            self.get_logger().error(
                f"joint name mismatch! got {names[:7]}, expected {KISTAR_JOINT_ORDER}")
            return GoalResponse.REJECT
        if self.last_state is None and not self.dry_run:
            self.get_logger().warn(
                "no /franka/arm_state/{side} received yet — accepting anyway")
        self.get_logger().info(f"goal accepted: {n} points")
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        self.get_logger().warn("cancel requested — will hold last position")
        return CancelResponse.ACCEPT

    def _publish(self, positions: Sequence[float]):
        if self.dry_run:
            return
        msg = self.FrankaArmTarget()
        msg.joint_targets = list(positions[:7])
        msg.arm_id = self.arm_id
        self.target_pub.publish(msg)

    def _execute_cb(self, goal_handle):
        traj = goal_handle.request.trajectory
        points = traj.points
        result = FollowJointTrajectory.Result()
        if not points:
            goal_handle.abort()
            return result

        duration = _t_to_s(points[-1].time_from_start) / self.max_vel
        self.get_logger().info(
            f"executing {len(points)} pts, scaled duration={duration:.2f}s "
            f"(max_vel={self.max_vel:.2f})")

        t_start = time.time()
        while True:
            if goal_handle.is_cancel_requested:
                self._publish(_interpolate(points, (time.time() - t_start) * self.max_vel))
                goal_handle.canceled()
                return result
            elapsed_real = time.time() - t_start
            elapsed_traj = elapsed_real * self.max_vel
            if elapsed_real >= duration:
                break
            positions = _interpolate(points, elapsed_traj)
            self._publish(positions)
            time.sleep(self.dt)

        # final hold for 50ms — KISTAR controller settling
        final = list(points[-1].positions[:7])
        for _ in range(5):
            self._publish(final)
            time.sleep(self.dt)

        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        self.get_logger().info(f"trajectory done in {time.time()-t_start:.2f}s")
        return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", choices=["left", "right"], default="right")
    ap.add_argument("--rate", type=float, default=100.0)
    ap.add_argument("--action-name", type=str,
                    default="/fr3_arm_controller/follow_joint_trajectory",
                    help="ActionServer 이름. 동일 도메인에 ros2_control fr3_arm_controller "
                         "있을 때는 다른 이름 (예: /whitepc/follow_joint_trajectory) 사용 필수")
    ap.add_argument("--max-vel", type=float, default=0.3,
                    help="velocity scale 0.0~1.0 (lower = slower for safety)")
    ap.add_argument("--dry-run", action="store_true",
                    help="don't publish to KISTAR — log only (validate MoveIt + bridge)")
    args = ap.parse_args()

    rclpy.init()
    try:
        node = TrajectoryBridge(args.side, args.rate, args.max_vel, args.dry_run,
                                action_name=args.action_name)
    except ImportError as e:
        print(f"FAIL: kistar_hand_ros2 messages unavailable — {e}")
        print("source dex_ros first: source /mnt/grasp_data/dex_ros/isaac-ros/kistar_ws/install/setup.bash")
        rclpy.shutdown()
        sys.exit(1)
    exe = MultiThreadedExecutor()
    exe.add_node(node)
    try:
        exe.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
