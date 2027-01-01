#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "找不到 ROS 2 Humble：/opt/ros/humble/setup.bash" >&2
  exit 2
fi
if [[ ! -f "${project_dir}/install/setup.bash" ]]; then
  echo "找不到 ${project_dir}/install/setup.bash" >&2
  echo "请先在工作区构建 fr_auto_stack_task 包。" >&2
  exit 2
fi
if [[ ! -x "${project_dir}/tools/fr5_joint_stream/fr5-joint-stream" ]]; then
  echo "只读关节流启动器不存在或不可执行：" >&2
  echo "${project_dir}/tools/fr5_joint_stream/fr5-joint-stream" >&2
  exit 2
fi

source /opt/ros/humble/setup.bash
source "${project_dir}/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-137}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
cd "${project_dir}"

exec ros2 launch fr_auto_stack_task site_preview.launch.py \
  live:=true "$@"
