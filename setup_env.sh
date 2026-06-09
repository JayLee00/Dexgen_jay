#!/bin/bash
# graspgen_fr3 환경 설정. 새 터미널에서:
#   source /mnt/grasp_data/graspgen/graspgen_fr3/setup_env.sh
# 또는 ~/.bashrc 에 alias 등록:
#   alias gg='source /mnt/grasp_data/graspgen/graspgen_fr3/setup_env.sh'

# 1) miniconda PATH 제거 (rosidl 빌드/run 충돌 방지)
PATH=$(echo "$PATH" | tr ':' '\n' | grep -v miniconda | paste -sd:)
unset PYTHONPATH
unset CONDA_PREFIX
export PATH

# 2) ROS2 stack
source /opt/ros/humble/setup.bash
source /home/js/franka_ros2_ws/install/setup.bash 2>/dev/null
source /mnt/grasp_data/dex_ros/isaac-ros/kistar_ws/install/setup.bash 2>/dev/null

# 3) graspgen venv (uv-managed Python 3.10)
source /mnt/grasp_data/graspgen/GraspGen/.venv/bin/activate

# 4) CUDA 12.1 toolkit
export CUDA_HOME=/usr/local/cuda-12.1
export PATH="$HOME/.local/bin:/usr/local/cuda-12.1/bin:$PATH"
export LD_LIBRARY_PATH="/usr/local/cuda-12.1/lib64:${LD_LIBRARY_PATH}"

# 5) ROS_DOMAIN_ID
#    - 9 : 옆 PC (KISTAR /shm_ros2_bridge) 와 통신할 때
#    - 42: 격리 (fake hw 시뮬, 옆 PC 영향 없음)
#    환경변수 GG_DOMAIN 으로 외부에서 override 가능. 기본 42 (안전).
export ROS_DOMAIN_ID="${GG_DOMAIN:-9}"

# 6) 작업 디렉토리
cd /mnt/grasp_data/graspgen/graspgen_fr3

echo "[graspgen_fr3] env ready"
echo "  ROS_DOMAIN_ID=$ROS_DOMAIN_ID  (export GG_DOMAIN=9 before sourcing → 옆 PC mode)"
echo "  python:        $(which python)"
echo "  cwd:           $(pwd)"
