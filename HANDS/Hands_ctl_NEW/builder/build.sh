#!/usr/bin/env bash
# =============================================================================
#  build.sh —— Hands_ctl_NEW 的唯一构建入口
#
#  用法：
#    ./builder/build.sh              # Release 构建
#    ./builder/build.sh debug        # Debug 构建
#    ./builder/build.sh clean        # 删掉 build/ 重新构建
#    ./builder/build.sh selftest     # 构建后跑全部离线自测
#
#  只做编译，不碰任何硬件。
# =============================================================================
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

BUILD_DIR="build"
MODE="release"
RUN_SELFTEST=0

for arg in "$@"; do
  case "$arg" in
    debug)     MODE="debug" ;;
    release)   MODE="release" ;;
    clean)     rm -rf "$BUILD_DIR"; MODE="release" ;;
    selftest)  RUN_SELFTEST=1 ;;
    -h|--help)
      # 只打印开头的连续注释块，遇到第一行非注释即停（避免把 set -euo pipefail 打出来）
      awk 'NR>1 { if ($0 !~ /^#/) exit; sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
      exit 0
      ;;
    *)
      echo "未知参数：$arg（用 --help 看用法）" >&2
      exit 2
      ;;
  esac
done

if [ "$MODE" = "debug" ]; then
  CMAKE_TYPE="Debug"
else
  CMAKE_TYPE="Release"
fi

echo "==> 配置（$CMAKE_TYPE）"
cmake -S . -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE="$CMAKE_TYPE" >/dev/null

echo "==> 编译"
cmake --build "$BUILD_DIR" -j"$(nproc)"

echo
echo "✅ 构建完成：$ROOT/$BUILD_DIR"
ls -1 "$BUILD_DIR" | grep -E '^(selftest|test_|claw_menu|claw_demo)' | sed 's/^/   /'

if [ "$RUN_SELFTEST" -eq 1 ]; then
  echo
  echo "==> 离线自测（不接触任何硬件）"
  for t in selftest_codec selftest_logic selftest_position selftest_sim; do
    if [ -x "$BUILD_DIR/$t" ]; then
      echo "--- $t"
      "$BUILD_DIR/$t" | tail -3
    fi
  done
fi
