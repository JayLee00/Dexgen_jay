"""Simple ROS2 grasp executor (worker-thread pattern).

Motion 시퀀스 (--approach-offset 으로 pregrasp 거리 조정, 기본 0.10 m):
  1. HOME (joint goal, point-to-point) — 매 /grasp_targets 마다 출발점 통일
  2. PRE-GRASP (pose goal, point-to-point) — grasp 에서 EE -z 축으로 offset 뒤
  3. GRASP (cartesian, **직선**) — pre-grasp 에서 +z 직선으로 grasp 까지
                                  fraction < 0.95 면 reject (장애물/jump)

State machine:
  startup → home 이동 → "위치 전송 대기중"
  /grasp_targets 수신:
    → home 이동
    → goal-set 순차 시도 (점수 내림차순):
        IK(grasp) ✓ AND IK(pregrasp) ✓
        plan+execute(pregrasp) ✓
        plan+execute(grasp) ✓ → 성공, break
        실패 → 다음 후보
    → 모두 실패 시 home 복귀 후 대기
"""

from __future__ import annotations

import argparse
import math
import queue
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Vector3
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint,
                             MotionPlanRequest, OrientationConstraint,
                             PositionConstraint)
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PLANNING_GROUP = "fr3_arm"
EE_LINK = "fr3_link8"
REF_FRAME = "fr3_link0"

# reach-ready over table (joint1 +y bias, wrist down)
HOME_Q = [math.pi / 4, 0.2, 0.0, -math.pi / 2,
          0.0, math.pi / 2 + 0.2, math.pi / 4]


def _quat_to_R(q) -> np.ndarray:
    """geometry_msgs Quaternion → 3×3 rotation matrix."""
    x, y, z, w = q.x, q.y, q.z, q.w
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])


def offset_pose_local_z(pose: Pose, dz: float) -> Pose:
    """pose 의 로컬 z 축으로 dz 만큼 이동한 새 Pose 반환 (orientation 유지).

    dz > 0 = approach 방향(앞), dz < 0 = approach 반대(뒤). EE link 기준.
    """
    R = _quat_to_R(pose.orientation)
    z_axis = R[:, 2]
    out = Pose()
    out.position.x = float(pose.position.x + dz * z_axis[0])
    out.position.y = float(pose.position.y + dz * z_axis[1])
    out.position.z = float(pose.position.z + dz * z_axis[2])
    out.orientation = pose.orientation
    return out


def wait_future(future, timeout: float = 30.0) -> bool:
    """Poll-based wait — does NOT recursively spin; safe from worker thread."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        if future.done():
            return True
        time.sleep(0.02)
    return False


class GraspExecutor(Node):
    def __init__(self, planning_time: float = 10.0, vel_scale: float = 0.3,
                 approach_offset: float = 0.10, time_scale: float = 1.0,
                 jump_threshold: float = 5.0, joint1_tol: float = 0.0):
        super().__init__("grasp_executor")
        self.planning_time = planning_time
        self.vel_scale = vel_scale
        self.approach_offset = approach_offset
        self.time_scale = max(1e-3, float(time_scale))
        self.jump_threshold = float(jump_threshold)
        self.joint1_tol = float(joint1_tol)
        self.cb = ReentrantCallbackGroup()

        # MoveGroup action (plan + execute, terminal 1 controller follows)
        self.move_group = ActionClient(self, MoveGroup, "/move_action",
                                       callback_group=self.cb)
        self.get_logger().info("waiting for /move_action server...")
        if not self.move_group.wait_for_server(timeout_sec=15.0):
            raise RuntimeError("/move_action unavailable — terminal 1 launch?")

        # IK service for pre-validation
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik",
                                            callback_group=self.cb)
        self.ik_client.wait_for_service(timeout_sec=10.0)

        # Cartesian path service (직선 EE 모션, pregrasp→grasp 용)
        self.cart_client = self.create_client(GetCartesianPath,
                                              "/compute_cartesian_path",
                                              callback_group=self.cb)
        self.cart_client.wait_for_service(timeout_sec=10.0)
        # Trajectory execute action (cartesian path 결과 실행)
        self.exec_traj = ActionClient(self, ExecuteTrajectory,
                                      "/execute_trajectory",
                                      callback_group=self.cb)
        self.exec_traj.wait_for_server(timeout_sec=10.0)

        # Subscriber: just enqueue, never block
        qos = QoSProfile(depth=1,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseArray, "/grasp_targets",
                                 self._enqueue, qos,
                                 callback_group=self.cb)

        # 최근 plan 결과 trajectory 캐시 (forwarder 가 사용)
        self._last_planned_traj: JointTrajectory | None = None
        # Forwarder 용 trajectory publisher (성공 시 pregrasp+grasp 합쳐서 발행)
        traj_qos = QoSProfile(depth=1,
                              reliability=QoSReliabilityPolicy.RELIABLE,
                              durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.traj_pub = self.create_publisher(
            JointTrajectory, "/grasp_executor/last_trajectory", traj_qos)

        # Joint state cache for IK seed
        self._joints: list[float] | None = None
        self.create_subscription(JointState, "/joint_states",
                                 self._on_joint_state, 10,
                                 callback_group=self.cb)

        # Queue: callback enqueues, worker drains. Always keep only latest.
        self._msg_q: "queue.Queue[PoseArray]" = queue.Queue()
        self._stop = threading.Event()

        self.get_logger().info("subscribed /grasp_targets")

    # ────────────────────────── ROS callbacks ──────────────────────────

    def _on_joint_state(self, msg: JointState):
        idx = []
        for j in [f"fr3_joint{i+1}" for i in range(7)]:
            try:
                idx.append(msg.name.index(j))
            except ValueError:
                return
        self._joints = [float(msg.position[i]) for i in idx]

    def _enqueue(self, msg: PoseArray):
        # drain stale msgs, keep only latest
        while not self._msg_q.empty():
            try:
                self._msg_q.get_nowait()
            except queue.Empty:
                break
        self._msg_q.put(msg)
        self.get_logger().info("◀◀ /grasp_targets 수신 — 큐에 등록")

    # ────────────────────────── building blocks ────────────────────────

    def _joint_goal(self, q: list[float]) -> Constraints:
        c = Constraints()
        for i, qi in enumerate(q):
            jc = JointConstraint()
            jc.joint_name = f"fr3_joint{i+1}"
            jc.position = qi
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        return c

    def _pose_goal(self, pose: Pose, ori_tol: float = 0.4) -> Constraints:
        ps = PoseStamped()
        ps.header.frame_id = REF_FRAME
        ps.pose = pose

        c = Constraints()
        pc = PositionConstraint()
        pc.header = ps.header
        pc.link_name = EE_LINK
        pc.target_point_offset = Vector3(x=0.0, y=0.0, z=0.0)
        bv = BoundingVolume()
        sp = SolidPrimitive()
        sp.type = SolidPrimitive.SPHERE
        sp.dimensions = [0.01]
        bv.primitives.append(sp)
        bv.primitive_poses.append(ps.pose)
        pc.constraint_region = bv
        pc.weight = 1.0
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header = ps.header
        oc.link_name = EE_LINK
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = ori_tol
        oc.absolute_y_axis_tolerance = ori_tol
        oc.absolute_z_axis_tolerance = ori_tol
        oc.weight = 1.0
        c.orientation_constraints.append(oc)
        return c

    def _check_ik(self, pose: Pose) -> bool:
        """Pre-flight IK check (no collision check)."""
        req = GetPositionIK.Request()
        req.ik_request.group_name = PLANNING_GROUP
        req.ik_request.ik_link_name = EE_LINK
        ps = PoseStamped()
        ps.header.frame_id = REF_FRAME
        ps.pose = pose
        req.ik_request.pose_stamped = ps
        req.ik_request.timeout.sec = 2
        req.ik_request.avoid_collisions = False
        if self._joints is not None:
            seed = JointState()
            seed.name = [f"fr3_joint{i+1}" for i in range(7)]
            seed.position = self._joints
            req.ik_request.robot_state.joint_state = seed
        fut = self.ik_client.call_async(req)
        if not wait_future(fut, timeout=4.0):
            return False
        res = fut.result()
        return res is not None and res.error_code.val == 1

    def _cartesian_execute(self, target: Pose, label: str,
                           min_fraction: float = 0.95
                           ) -> tuple[bool, float]:
        """현재 자세 → target 까지 직선 EE 모션. (success, achieved_fraction)."""
        req = GetCartesianPath.Request()
        req.header.frame_id = REF_FRAME
        req.group_name = PLANNING_GROUP
        req.link_name = EE_LINK
        req.waypoints = [target]
        req.max_step = 0.005       # 5 mm 보간 간격
        # joint jump 검출 (waypoint 간 IK config 가 wrap-around 하면 reject)
        # 0.0 = 비활성, 5.0 = 평균 변화량의 5배 초과 시 jump 로 간주 (표준값)
        req.jump_threshold = self.jump_threshold
        req.avoid_collisions = True
        if self._joints is not None:
            seed = JointState()
            seed.name = [f"fr3_joint{i+1}" for i in range(7)]
            seed.position = self._joints
            req.start_state.joint_state = seed
            req.start_state.is_diff = False
            # joint1 (base rotation) 의 움직임 제한 (±joint1_tol rad)
            # 0 = 제한 없음. 양수면 현재 위치 ±tol 안에 머물도록
            if self.joint1_tol > 0:
                pc = Constraints()
                jc = JointConstraint()
                jc.joint_name = "fr3_joint1"
                jc.position = float(self._joints[0])
                jc.tolerance_above = self.joint1_tol
                jc.tolerance_below = self.joint1_tol
                jc.weight = 1.0
                pc.joint_constraints.append(jc)
                req.path_constraints = pc

        fut = self.cart_client.call_async(req)
        if not wait_future(fut, timeout=10.0):
            return False, 0.0
        res = fut.result()
        if res is None:
            return False, 0.0
        frac = float(res.fraction)
        if frac < min_fraction:
            return False, frac

        # execute returned trajectory
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = res.solution
        sf = self.exec_traj.send_goal_async(goal)
        if not wait_future(sf, timeout=15.0):
            return False, frac
        gh = sf.result()
        if gh is None or not gh.accepted:
            return False, frac
        rf = gh.get_result_async()
        if not wait_future(rf, timeout=60.0):
            return False, frac
        result = rf.result()
        if result is None:
            return False, frac
        ec = result.result.error_code.val
        if ec == 1:
            self._last_planned_traj = res.solution.joint_trajectory
        return (ec == 1), frac

    def _plan_execute(self, constraints: Constraints, label: str
                      ) -> tuple[bool, int]:
        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = PLANNING_GROUP
        req.allowed_planning_time = self.planning_time
        req.num_planning_attempts = 10
        req.max_velocity_scaling_factor = self.vel_scale
        req.max_acceleration_scaling_factor = self.vel_scale
        req.goal_constraints.append(constraints)
        goal.request = req
        goal.planning_options.plan_only = False  # plan + auto-execute

        sf = self.move_group.send_goal_async(goal)
        if not wait_future(sf, timeout=15.0):
            return False, -999
        gh = sf.result()
        if gh is None or not gh.accepted:
            return False, -1
        rf = gh.get_result_async()
        if not wait_future(rf, timeout=self.planning_time + 60.0):
            return False, -998
        result = rf.result()
        if result is None:
            return False, -997
        ec = result.result.error_code.val
        if ec == 1:
            self._last_planned_traj = result.result.planned_trajectory.joint_trajectory
        return (ec == 1), ec

    @staticmethod
    def _scale_traj_time(traj: JointTrajectory, scale: float) -> JointTrajectory:
        """trajectory 의 시간축을 scale 배. velocities 는 1/scale, accel 은 1/scale^2."""
        if traj is None or scale == 1.0:
            return traj
        out = JointTrajectory()
        out.header = traj.header
        out.joint_names = list(traj.joint_names)
        inv = 1.0 / scale
        inv2 = inv * inv
        for p in traj.points:
            np_ = JointTrajectoryPoint()
            np_.positions = list(p.positions)
            np_.velocities = [v * inv for v in p.velocities] if p.velocities else []
            np_.accelerations = [a * inv2 for a in p.accelerations] if p.accelerations else []
            np_.effort = list(p.effort) if p.effort else []
            old_ns = p.time_from_start.sec * 10**9 + p.time_from_start.nanosec
            new_ns = int(old_ns * scale)
            np_.time_from_start.sec = new_ns // 10**9
            np_.time_from_start.nanosec = new_ns % 10**9
            out.points.append(np_)
        return out

    @staticmethod
    def _concat_traj(a: JointTrajectory | None,
                     b: JointTrajectory | None) -> JointTrajectory | None:
        """두 trajectory 합치기 (b 의 time_from_start 를 a 의 끝 시각만큼 offset)."""
        if a is None:
            return b
        if b is None:
            return a
        out = JointTrajectory()
        out.header = a.header
        out.joint_names = list(a.joint_names)
        out.points = list(a.points)
        if not a.points:
            out.points = list(b.points)
            return out
        last = a.points[-1].time_from_start
        last_ns = last.sec * 10**9 + last.nanosec
        for p in b.points:
            np_ = JointTrajectoryPoint()
            np_.positions = list(p.positions)
            np_.velocities = list(p.velocities)
            np_.accelerations = list(p.accelerations)
            np_.effort = list(p.effort) if p.effort else []
            new_ns = last_ns + p.time_from_start.sec * 10**9 + p.time_from_start.nanosec
            np_.time_from_start.sec = new_ns // 10**9
            np_.time_from_start.nanosec = new_ns % 10**9
            out.points.append(np_)
        return out

    def go_home(self) -> bool:
        ok, ec = self._plan_execute(self._joint_goal(HOME_Q), "home")
        if ok:
            self.get_logger().info("  → home 도달")
        else:
            self.get_logger().error(f"  → home 실패 (code={ec})")
        return ok

    # ────────────────────────── worker loop ────────────────────────────

    def worker_loop(self):
        # Startup: go home
        self.get_logger().info("[startup] HOME 이동 중...")
        if self.go_home():
            self.get_logger().info("======================================")
            self.get_logger().info("  위치 전송 대기중...")
            self.get_logger().info("======================================")
        else:
            self.get_logger().error("[startup] HOME 실패. 검증 후 재시작 필요.")

        while not self._stop.is_set() and rclpy.ok():
            try:
                msg = self._msg_q.get(timeout=0.5)
            except queue.Empty:
                continue
            if not msg.poses:
                self.get_logger().warn("빈 PoseArray 수신")
                continue

            n_candidates = len(msg.poses)
            best = msg.poses[0]
            self.get_logger().info(
                f"▶ Goal-set 수신: {n_candidates}개 후보 "
                f"(best xyz={best.position.x:+.3f}, "
                f"{best.position.y:+.3f}, {best.position.z:+.3f})")

            # 1. go home (always first)
            self.get_logger().info("  [1/3] HOME 이동...")
            if not self.go_home():
                self.get_logger().error("HOME 이동 실패. 대기 상태로 복귀.")
                self._wait_msg()
                continue

            # 2. iterate through goal-set: IK check → pregrasp move → grasp move
            self.get_logger().info(
                f"  [2/3] Goal-set 순차 시도 (pregrasp -z {self.approach_offset:.2f} m → grasp)...")
            success = False
            ik_fail_count = 0
            plan_fail_count = 0
            for rank, target in enumerate(msg.poses):
                x, y, z = target.position.x, target.position.y, target.position.z
                pre_target = offset_pose_local_z(target, -self.approach_offset)
                self.get_logger().info(
                    f"    [#{rank+1}/{n_candidates}] grasp xyz=("
                    f"{x:+.3f}, {y:+.3f}, {z:+.3f}) IK 검증...")
                if not self._check_ik(target):
                    ik_fail_count += 1
                    self.get_logger().info(f"      → grasp IK 해 없음, 다음 후보로")
                    continue
                if not self._check_ik(pre_target):
                    ik_fail_count += 1
                    self.get_logger().info(
                        f"      → pregrasp IK 해 없음 (-z {self.approach_offset:.2f}), 다음 후보로")
                    continue
                self.get_logger().info(
                    f"    [#{rank+1}/{n_candidates}] IK 통과 → pregrasp 이동 "
                    f"(grasp 자세에서 -z {self.approach_offset:.2f} m 뒤)...")
                self._last_planned_traj = None
                ok, ec = self._plan_execute(self._pose_goal(pre_target),
                                            f"pregrasp#{rank+1}")
                if not ok:
                    plan_fail_count += 1
                    self.get_logger().info(
                        f"      → pregrasp 경로 생성 실패 (code={ec}), HOME 복귀 후 다음 후보로")
                    self.go_home()
                    continue
                pregrasp_traj = self._last_planned_traj
                self.get_logger().info(
                    f"    [#{rank+1}/{n_candidates}] pregrasp 도달 → grasp 직선 이동 (cartesian)...")
                self._last_planned_traj = None
                ok, frac = self._cartesian_execute(target, f"grasp#{rank+1}")
                if ok:
                    grasp_traj = self._last_planned_traj
                    combined = self._concat_traj(pregrasp_traj, grasp_traj)
                    if combined is not None and combined.points:
                        # 송출 전 time_scale 적용 (white PC 진동 완화 / 천천히 motion)
                        scaled = self._scale_traj_time(combined, self.time_scale)
                        self.traj_pub.publish(scaled)
                        dur = scaled.points[-1].time_from_start
                        self.get_logger().info(
                            f"      ▶▶ trajectory publish "
                            f"({len(scaled.points)} 포인트, "
                            f"{dur.sec}.{dur.nanosec//10**6:03d}초, "
                            f"time_scale={self.time_scale:.2f}) "
                            f"on /grasp_executor/last_trajectory")
                    success = True
                    self.get_logger().info(
                        f"  [3/3] ✓ #{rank+1} 성공 (pregrasp + cartesian grasp, "
                        f"fraction={frac:.2f})")
                    break
                plan_fail_count += 1
                self.get_logger().info(
                    f"      → grasp cartesian 경로 부족 (fraction={frac:.2f} < 0.95), "
                    f"HOME 복귀 후 다음 후보로")
                self.go_home()

            if not success:
                self.get_logger().error(
                    f"❌ {n_candidates}개 모두 실패 "
                    f"(IK 실패={ik_fail_count}, 경로 실패={plan_fail_count})")
                self.get_logger().info("HOME 으로 복귀 후 대기...")
                self.go_home()
                self._wait_msg()
                continue

            self.get_logger().info("======================================")
            self.get_logger().info(
                f"  ✓ 경로 전송 완료 (#{rank+1}/{n_candidates}). 위치 수신 대기...")
            self.get_logger().info("======================================")

    def _wait_msg(self):
        """Helper for log section break after error."""
        self.get_logger().info("======================================")
        self.get_logger().info("  위치 전송 대기중...")
        self.get_logger().info("======================================")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--planning-time", type=float, default=10.0)
    ap.add_argument("--vel-scale", type=float, default=0.3)
    ap.add_argument("--approach-offset", type=float, default=0.10,
                    help="pregrasp = grasp 의 EE -z 축으로 이만큼 뒤 (m). 기본 0.10")
    ap.add_argument("--time-scale", type=float, default=1.0,
                    help="송출 trajectory 의 시간축 스케일. >1 = 천천히 (예: 3.0 = 3배 시간). "
                         "white PC 진동 완화용. 기본 1.0")
    ap.add_argument("--jump-threshold", type=float, default=5.0,
                    help="cartesian path 의 joint wrap-around 검출 임계값. "
                         "0 = 비활성, 5.0 = 평균 변화의 5배 초과 시 reject. 기본 5.0")
    ap.add_argument("--joint1-tol", type=float, default=0.0,
                    help="cartesian path 동안 fr3_joint1 (base rotation) 움직임 제한 (rad). "
                         "0 = 제한 없음, 0.3 = ±17° 안에 머물도록. 기본 0.0")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = GraspExecutor(planning_time=args.planning_time,
                         vel_scale=args.vel_scale,
                         approach_offset=args.approach_offset,
                         time_scale=args.time_scale,
                         jump_threshold=args.jump_threshold,
                         joint1_tol=args.joint1_tol)

    # Worker thread runs blocking ops; main thread spins ROS executor
    worker = threading.Thread(target=node.worker_loop, daemon=True)
    worker.start()

    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop.set()
        worker.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
