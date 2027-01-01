#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="/opt/ros/humble/setup.bash"
driver_overlay="${project_dir}/build/fairino_driver_035/install/local_setup.bash"
project_setup="${project_dir}/install/setup.bash"
runner="${project_dir}/tools/bottle2_pick_place.py"

if [[ ! -f "${ros_setup}" ]]; then
  echo "找不到 ROS 2 Humble：${ros_setup}" >&2
  exit 2
fi
if [[ ! -f "${driver_overlay}" ]]; then
  echo "找不到 Fairino 驱动 overlay：${driver_overlay}" >&2
  exit 2
fi
if [[ ! -f "${project_setup}" ]]; then
  echo "找不到项目安装环境：${project_setup}" >&2
  echo "请先在工作区构建项目包。" >&2
  exit 2
fi
if [[ ! -f "${runner}" ]]; then
  echo "找不到一键抓放编排器：${runner}" >&2
  exit 2
fi

source "${ros_setup}"
source "${driver_overlay}"
source "${project_setup}"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-137}"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/fr_auto_stack_ros_log}"
mkdir -p "${ROS_LOG_DIR}"

cd "${project_dir}"
exec /usr/bin/python3 "${runner}" "$@"
