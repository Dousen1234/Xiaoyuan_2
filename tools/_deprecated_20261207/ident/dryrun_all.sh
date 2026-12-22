#!/usr/bin/env bash
# 全量离线预检：8 个关节的 S1 + 2 条腿的 S2，逐条打印余量与峰速。
# 不加 --execute，不打开任何设备。改完轨迹先跑这个。
set -u
RUNNER=${RUNNER:-/tmp/identbuild/ident_runner}
HERE=$(cd "$(dirname "$0")" && pwd)
fail=0
for leg in A B; do
  out=$("$RUNNER" --config "$HERE/configs/leg$leg.conf" --traj "$HERE/traj/${leg}_park.csv" 2>&1)
  echo "$out" | grep -q "预检通过" && echo "  ${leg}_park 归零轨迹 ✓" || { echo "  ✗ ${leg}_park"; fail=1; }
done
for leg in A B; do
  for j in 1 2 3 4; do
    n="$leg$j"
    out=$("$RUNNER" --config "$HERE/configs/leg$leg.conf" --only "$n" \
          --traj "$HERE/traj/${n}_s1.csv" 2>&1)
    if echo "$out" | grep -q "预检通过"; then
      echo "$out" | grep -E "^  $n " | sed "s/^/  /"
    else
      echo "  ✗ $n 预检失败"; echo "$out" | grep -E "✗|拒绝" | sed 's/^/     /'; fail=1
    fi
  done
done
for leg in A B; do
  out=$("$RUNNER" --config "$HERE/configs/leg$leg.conf" --only "${leg}2,${leg}3" \
        --traj "$HERE/traj/${leg}23_s2.csv" 2>&1)
  if echo "$out" | grep -q "预检通过"; then
    echo "$out" | grep -E "^  ${leg}[23] " | sed "s/^/  /"
  else
    echo "  ✗ ${leg}23 耦合预检失败"; fail=1
  fi
done
echo
[ $fail -eq 0 ] && echo "全部通过" || echo "有失败项"
exit $fail
