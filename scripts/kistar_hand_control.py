"""KISTAR 4-finger hand open/close 제어 (16-DOF).

publish: /hand_target  (kistar_hand_ros2/HandTarget)
subscribe (옵션): /hand_state (kistar_hand_ros2/HandState)

사용 예:
  python scripts/kistar_hand_control.py open       # 펼침
  python scripts/kistar_hand_control.py close      # 닫음
  python scripts/kistar_hand_control.py grasp      # 닫음 + state monitor (force feedback)
  python scripts/kistar_hand_control.py custom --joints 0 0 ... 0   # 16개 직접

joint_targets 값은 int16 으로 KISTAR 컨트롤러가 정의한 각도 단위. 실제 open/close
config 는 핸드 캘리브레이션 후 아래 OPEN_CONFIG / CLOSE_CONFIG 에 채워넣어야 함.
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node


# ===== TODO: KISTAR 핸드 실측치로 교체 (16 joints in int16, 0=fully open assumed) =====
OPEN_CONFIG  = [0]    * 16   # placeholder
CLOSE_CONFIG = [3000] * 16   # placeholder — small grip force config 권장
# 4 finger × 4 DOF (base_motor, link_0, link_1, link_2) per finger
# 실제 ordering 은 kistar_hand_ros2 README 또는 launch param 확인 필요


class HandController(Node):
    def __init__(self, hand_id: int = 0):
        super().__init__("kistar_hand_controller")
        from kistar_hand_ros2.msg import HandTarget, HandState
        self.HandTarget = HandTarget
        self.HandState = HandState
        self.pub = self.create_publisher(HandTarget, "/hand_target", 10)
        self.last_state = None
        self.sub = self.create_subscription(
            HandState, "/hand_state", self._state_cb, 10)
        self.hand_id = hand_id
        time.sleep(0.5)  # let publisher discover

    def _state_cb(self, msg):
        self.last_state = msg

    def send(self, joints: list[int], duration: float = 2.0):
        if len(joints) != 16:
            raise ValueError(f"need 16 joints, got {len(joints)}")
        msg = self.HandTarget()
        msg.joint_targets = list(map(int, joints))
        msg.movement_duration = float(duration)
        msg.hand_id = int(self.hand_id)
        self.pub.publish(msg)
        self.get_logger().info(
            f"sent HandTarget hand_id={self.hand_id}, duration={duration:.2f}s, "
            f"joints[0:4]={joints[:4]}...")

    def open_hand(self, duration: float = 2.0):
        self.send(OPEN_CONFIG, duration)

    def close_hand(self, duration: float = 2.0):
        self.send(CLOSE_CONFIG, duration)

    def grasp_with_monitor(self, duration: float = 2.5, settle_s: float = 1.0):
        """Close + watch tactile/kinesthetic sensors for grip confirmation."""
        self.close_hand(duration)
        deadline = time.time() + duration + settle_s
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_state is not None:
                tac = list(self.last_state.tactile_sensors)
                kin = list(self.last_state.kinesthetic_sensors)
                self.get_logger().info(
                    f"tac max={max(tac):>5d}, kin max={max(kin):>5d}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["open", "close", "grasp", "custom"])
    ap.add_argument("--hand-id", type=int, default=0, help="0=right, 1=left")
    ap.add_argument("--duration", type=float, default=2.0)
    ap.add_argument("--joints", type=int, nargs=16, default=None)
    args = ap.parse_args()

    rclpy.init()
    try:
        node = HandController(hand_id=args.hand_id)
    except ImportError as e:
        print(f"FAIL: kistar_hand_ros2 messages not available — {e}")
        print("source dex_ros kistar_ws first: source /mnt/grasp_data/dex_ros/isaac-ros/kistar_ws/install/setup.bash")
        rclpy.shutdown()
        sys.exit(1)
    try:
        if args.cmd == "open":
            node.open_hand(args.duration)
        elif args.cmd == "close":
            node.close_hand(args.duration)
        elif args.cmd == "grasp":
            node.grasp_with_monitor(args.duration)
        else:
            if args.joints is None:
                print("--joints required for custom"); sys.exit(2)
            node.send(args.joints, args.duration)
        # let pub finish
        end = time.time() + args.duration + 0.5
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
