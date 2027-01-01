#!/usr/bin/env bash
set -euo pipefail

tool_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sdk_root="${FAIRINO_SDK_ROOT:-}"
if [[ -z "${sdk_root}" ]]; then
  echo "请设置 FAIRINO_SDK_ROOT 指向 Fairino SDK 根目录（包含 include/robot.h 与 lib/x86/lib/libfairino.so）。" >&2
  exit 2
fi
sdk_root="$(cd -- "${sdk_root}" && pwd)"
lib_dir="${sdk_root}/lib/x86/lib"

if [[ ! -f "${sdk_root}/include/robot.h" ]]; then
  echo "找不到 Fairino SDK 头文件：${sdk_root}/include/robot.h" >&2
  echo "可用 FAIRINO_SDK_ROOT=/path/to/libfairino 指定 SDK 根目录。" >&2
  exit 2
fi
if [[ ! -e "${lib_dir}/libfairino.so" ]]; then
  echo "找不到 Fairino 动态库：${lib_dir}/libfairino.so" >&2
  exit 2
fi

mkdir -p "${tool_dir}/bin"
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic \
  -I"${sdk_root}/include" \
  "${tool_dir}/fr5_joint_stream.cpp" \
  -L"${lib_dir}" \
  -Wl,-rpath,"${lib_dir}" \
  -lfairino \
  -o "${tool_dir}/bin/fr5-joint-stream"

echo "已构建：${tool_dir}/bin/fr5-joint-stream" >&2
