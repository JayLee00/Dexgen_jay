#!/usr/bin/env bash
# T1 — RealSense D435 publisher (front cam, 표준 namespace /front_cam/front).
# 운영 표준: /mnt/grasp_data/REALSENSE_SHARING.md
#
# 사용:
#   bash scripts/dev_publisher.sh
#   GG_DOMAIN=42 bash scripts/dev_publisher.sh                  # 격리 domain
#   RS_SERIAL=_903223051091 bash scripts/dev_publisher.sh       # 특정 카메라 시리얼 명시 (다중 D435 환경)
#
# 카메라 시리얼 확인:
#   lsusb -v 2>/dev/null | grep -B 4 -i realsense | grep -i serial

# 디폴트 9 (옆 PC 와 통신, 운영). 격리 테스트 시 GG_DOMAIN=42 명시.
GG_DOMAIN="${GG_DOMAIN:-9}"
export ROS_DOMAIN_ID="$GG_DOMAIN"

# 카메라 시리얼 — 디폴트 빈 값 (연결된 첫 D435 자동 사용).
# 카메라 자주 교체되거나 공용일 때 그대로 두기. 다중 D435 환경에서만 RS_SERIAL 명시.
RS_SERIAL="${RS_SERIAL:-}"

source /opt/ros/humble/setup.bash

echo "[publisher] ROS_DOMAIN_ID=$ROS_DOMAIN_ID  RS_SERIAL=${RS_SERIAL:-(any)}"

# realsense2_camera v4.57+ 의 새 parameter 이름:
#   color_width/height/fps → rgb_camera.color_profile=WxHxFPS
#   depth_width/height/fps → depth_module.depth_profile=WxHxFPS
ARGS=(
    camera_namespace:=front_cam
    camera_name:=front
    base_frame_id:=camera_link
    align_depth.enable:=true
    pointcloud.enable:=true
    rgb_camera.color_profile:=640x480x15
    depth_module.depth_profile:=640x480x15
    initial_reset:=true
)
if [[ -n "$RS_SERIAL" ]]; then
    ARGS+=(serial_no:="'${RS_SERIAL}'")
fi

exec ros2 launch realsense2_camera rs_launch.py "${ARGS[@]}"
