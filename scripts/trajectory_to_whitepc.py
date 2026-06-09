"""executor 가 발행한 trajectory 를 받아 → 사용자 Enter 입력 시 →
   white PC 의 FollowJointTrajectory ActionClient 로 전송.

흐름:
  1. grasp_executor 가 motion 성공 시 /grasp_executor/last_trajectory 발행
  2. 이 노드가 cache (가장 최근 1 개)
  3. 콘솔에서 Enter 누름
  4. ActionClient 가 /fr3_arm_controller/follow_joint_trajectory 으로 goal 전송
  5. white PC 의 ActionServer 가 받아서 실제 FR3 제어
  6. 결과 (success / error_code) 콘솔 출력

장점 (action 패턴):
  - atomic delivery (한번 보내면 끝)
  - white PC 에서 path/goal tolerance 검사 자동
  - 중간 cancel 가능
  - feedback 으로 진행 상태 받을 수 있음

토픽/액션:
  Subscribe: /grasp_executor/last_trajectory   (trajectory_msgs/JointTrajectory)
  Action:    /fr3_arm_controller/follow_joint_trajectory
             (control_msgs/FollowJointTrajectory)
"""

from __future__ import annotations

import argparse
import sys
import threading

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from trajectory_msgs.msg import JointTrajectory


class TrajectoryActionForwarder(Node):
    def __init__(self,
                 in_topic: str = "/grasp_executor/last_trajectory",
                 action_name: str = "/fr3_arm_controller/follow_joint_trajectory"):
        super().__init__("trajectory_action_forwarder")
        qos = QoSProfile(depth=1,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._latest: JointTrajectory | None = None
        self._lock = threading.Lock()
        self.create_subscription(JointTrajectory, in_topic, self._on_traj, qos)

        self.action_client = ActionClient(self, FollowJointTrajectory, action_name)
        self.in_topic = in_topic
        self.action_name = action_name
        self.get_logger().info(
            f"subscribed {in_topic} | action client → {action_name}")

    def _on_traj(self, msg: JointTrajectory):
        with self._lock:
            self._latest = msg
        n = len(msg.points)
        if n:
            t = msg.points[-1].time_from_start
            dur_str = f"{t.sec}.{t.nanosec // 10**6:03d}s"
        else:
            dur_str = "0s"
        self.get_logger().info(f"◀◀ trajectory 수신 ({n} 포인트, {dur_str})")

    def send_latest(self) -> bool:
        with self._lock:
            traj = self._latest
        if traj is None:
            print("[forwarder] 아직 수신된 trajectory 없음. executor 동작 후 재시도.")
            return False

        if not self.action_client.wait_for_server(timeout_sec=3.0):
            print(f"[forwarder] ✗ ActionServer ({self.action_name}) 응답 없음.")
            print(f"             → white PC 의 action server 가 떠있는지 확인.")
            print(f"             → ros2 action list | grep follow_joint_trajectory")
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        print(f"[forwarder] ▶▶ goal send ({len(traj.points)} 포인트) → {self.action_name}")
        send_future = self.action_client.send_goal_async(
            goal, feedback_callback=self._on_feedback)
        send_future.add_done_callback(self._on_goal_response)
        return True

    def _on_goal_response(self, future):
        gh = future.result()
        if not gh.accepted:
            print("[forwarder] ✗ Goal rejected by white PC")
            return
        print("[forwarder] ✓ Goal accepted by white PC, 실행 중...")
        result_future = gh.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, fb_msg):
        # FollowJointTrajectory feedback: header, joint_names, desired, actual, error
        # 너무 자주 출력되니 진행률은 무시. 필요하면 여기서 logging.
        pass

    def _on_result(self, future):
        result = future.result().result
        ec = result.error_code
        if ec == FollowJointTrajectory.Result.SUCCESSFUL:
            print(f"[forwarder] ✓ 실행 완료 (white PC 에서 motion 종료)")
        else:
            err_str = (result.error_string or f"code={ec}")
            print(f"[forwarder] ✗ 실행 실패: {err_str}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--in-topic", default="/grasp_executor/last_trajectory",
                    help="executor 가 발행하는 trajectory 토픽")
    ap.add_argument("--action", default="/fr3_arm_controller/follow_joint_trajectory",
                    help="white PC 의 action 이름")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = TrajectoryActionForwarder(in_topic=args.in_topic, action_name=args.action)

    spin_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    print()
    print("=" * 60)
    print(f"  사용법: Enter = cached trajectory 를 white PC 로 전송 (action)")
    print(f"          q + Enter 또는 Ctrl-C = 종료")
    print(f"  In:  {args.in_topic}")
    print(f"  Act: {args.action}")
    print("=" * 60)
    print()

    try:
        while rclpy.ok():
            line = input("[forwarder] Enter 로 전송 > ")
            if line.strip().lower() == "q":
                break
            node.send_latest()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
