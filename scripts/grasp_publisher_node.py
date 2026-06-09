"""ROS2 publisher: D435 capture → SAM2 → GraspGen → publish PoseArray on /grasp_targets.

Frame: fr3_link0 (= our cam_to_base.yaml "base" frame, matches dex_ros default).

Run:
  source /opt/ros/humble/setup.bash
  source /mnt/grasp_data/dex_ros/isaac-ros/kistar_ws/install/setup.bash
  source /mnt/grasp_data/graspgen/GraspGen/.venv/bin/activate
  export PATH="$HOME/.local/bin:/usr/local/cuda-12.1/bin:$PATH"
  export CUDA_HOME=/usr/local/cuda-12.1
  python scripts/grasp_publisher_node.py --point 340 290

Then in RViz:  Add → PoseArray → topic /grasp_targets → fixed frame fr3_link0.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))


def R_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    m = R
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        return np.array([(m[2,1]-m[1,2])/s, (m[0,2]-m[2,0])/s, (m[1,0]-m[0,1])/s, 0.25*s])
    if (m[0,0] > m[1,1]) and (m[0,0] > m[2,2]):
        s = np.sqrt(1.0 + m[0,0] - m[1,1] - m[2,2]) * 2
        return np.array([0.25*s, (m[0,1]+m[1,0])/s, (m[0,2]+m[2,0])/s, (m[2,1]-m[1,2])/s])
    if m[1,1] > m[2,2]:
        s = np.sqrt(1.0 + m[1,1] - m[0,0] - m[2,2]) * 2
        return np.array([(m[0,1]+m[1,0])/s, 0.25*s, (m[1,2]+m[2,1])/s, (m[0,2]-m[2,0])/s])
    s = np.sqrt(1.0 + m[2,2] - m[0,0] - m[1,1]) * 2
    return np.array([(m[0,2]+m[2,0])/s, (m[1,2]+m[2,1])/s, 0.25*s, (m[1,0]-m[0,1])/s])


class GraspPublisher(Node):
    def __init__(self, frame_id: str = "fr3_link0", topic: str = "/grasp_targets"):
        super().__init__("grasp_publisher")
        self.frame_id = frame_id
        # latched-style QoS so RViz that subscribes late still receives
        qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(PoseArray, topic, qos)
        self.get_logger().info(f"publishing PoseArray on {topic} (frame={frame_id}, latched)")

    def publish_grasps(self, grasps_4x4: np.ndarray, scores: np.ndarray, top_k: int) -> int:
        if len(grasps_4x4) == 0:
            self.get_logger().warn("no grasps to publish")
            return 0
        order = np.argsort(-scores)[:top_k]
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        for idx in order:
            T = grasps_4x4[idx].astype(np.float64)
            q = R_to_quat_xyzw(T[:3, :3])
            p = Pose()
            p.position.x = float(T[0, 3])
            p.position.y = float(T[1, 3])
            p.position.z = float(T[2, 3])
            p.orientation.x = float(q[0])
            p.orientation.y = float(q[1])
            p.orientation.z = float(q[2])
            p.orientation.w = float(q[3])
            msg.poses.append(p)
        self.pub.publish(msg)
        self.get_logger().info(
            f"published {len(msg.poses)} poses (top score={scores[order[0]]:.3f}, "
            f"reach |t|=[{np.linalg.norm(grasps_4x4[order,:3,3], axis=1).min():.2f},"
            f"{np.linalg.norm(grasps_4x4[order,:3,3], axis=1).max():.2f}] m)"
        )
        return len(msg.poses)


def run_pipeline(prompt) -> tuple[np.ndarray, np.ndarray]:
    from pipeline.capture import D435Capturer
    from pipeline.segmenter import SAM2Segmenter
    from pipeline.pc_extractor import PointCloudExtractor
    from pipeline.grasp_inference import GraspGenInference
    from pipeline.frame_adapter import FrameAdapter
    from pipeline.main import load_extrinsics

    cap = D435Capturer()
    seg = SAM2Segmenter()
    extractor = PointCloudExtractor(num_points=2048)
    gi = GraspGenInference(num_grasps=200, return_topk=100, score_threshold=0.8)
    fa = FrameAdapter.from_yaml(str(REPO / "config" / "fr3_4f_hand_offset.yaml"))
    T_cam_to_base = load_extrinsics()

    rgb, depth, K = cap.get_frame()
    cap.close()
    if len(prompt) == 2:
        mask = seg.segment_by_point(rgb, tuple(prompt))
    else:
        mask = seg.segment_by_box(rgb, tuple(prompt))
    pc = extractor.extract(mask, depth, K, T_cam_to_base)
    pc_centered = pc - pc.mean(axis=0, keepdims=True)
    grasps_r, scores = gi.predict(pc_centered)
    if len(grasps_r) == 0:
        return np.zeros((0, 4, 4), dtype=np.float32), np.zeros((0,), dtype=np.float32)
    grasps_r[:, :3, 3] += pc.mean(axis=0)
    grasps_f = fa.transform(grasps_r)
    return grasps_f, scores


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--point", type=int, nargs=2, default=None)
    ap.add_argument("--box", type=int, nargs=4, default=None)
    ap.add_argument("--top-k", type=int, default=10,
                    help="N grasps to publish (RViz visualization)")
    ap.add_argument("--frame-id", type=str, default="fr3_link0")
    ap.add_argument("--hold", type=float, default=10.0,
                    help="seconds to keep node alive after publish (so latched QoS reaches subs)")
    args = ap.parse_args()

    if args.point is None and args.box is None:
        print("ERROR: provide --point x y  OR  --box x1 y1 x2 y2")
        sys.exit(2)
    prompt = args.point or args.box

    rclpy.init()
    node = GraspPublisher(frame_id=args.frame_id)
    try:
        node.get_logger().info(f"running pipeline with prompt={prompt}")
        t0 = time.time()
        grasps, scores = run_pipeline(prompt)
        node.get_logger().info(f"pipeline done in {time.time()-t0:.2f}s, {len(grasps)} grasps")
        n = node.publish_grasps(grasps, scores, args.top_k)
        if n == 0:
            sys.exit(3)
        node.get_logger().info(f"holding for {args.hold}s so subscribers can latch")
        end = node.get_clock().now() + Duration(seconds=args.hold)
        while rclpy.ok() and node.get_clock().now() < end:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
