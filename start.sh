#!/usr/bin/env bash
# 启动 Delta 机械臂底层和控制前端
# 用法：./start.sh [--sim] [--build]
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BOTTOM="$ROOT/delta_bottom/build/delta_bottom"
MODE="live"
BUILD=0
BOTTOM_PID=""
PANEL_PID=""
for arg in "$@"; do
  case "$arg" in
    --sim) MODE="sim" ;;
    --build) BUILD=1 ;;
    -h|--help) echo "用法: $0 [--sim] [--build]"; echo "  --sim    只启动模拟前端，不连接真实底层"; echo "  --build  启动前先重新编译底层"; exit 0 ;;
    *) echo "未知参数: $arg" >&2; exit 2 ;;
  esac
done
cd "$ROOT"
if [[ "$MODE" == live ]]; then
  if (( BUILD )) || [[ ! -x "$BOTTOM" ]]; then
    echo "==> 编译底层"
    (cd "$ROOT/delta_bottom" && ./build.sh)
  fi
  echo "==> 启动底层"
  (cd "$ROOT/delta_bottom" && exec "$BOTTOM") &
  BOTTOM_PID=$!
  trap 'echo; echo "==> 正在停止服务"; kill "$BOTTOM_PID" "$PANEL_PID" 2>/dev/null || true; wait 2>/dev/null || true' EXIT INT TERM
  for ((i=0; i<50; i++)); do
    [[ -e /dev/shm/delta_arm ]] && break
    sleep 0.1
  done
  if ! kill -0 "$BOTTOM_PID" 2>/dev/null; then
    echo "底层启动失败，请检查硬件、串口权限和配置文件" >&2
    wait "$BOTTOM_PID" || true
    exit 1
  fi
  [[ -e /dev/shm/delta_arm ]] || { echo "底层未创建共享内存，请检查硬件和权限" >&2; exit 1; }
  echo "==> 启动实机前端"
  python3 dashboard/server.py --live &
else
  echo "==> 启动模拟前端"
  trap 'kill "$PANEL_PID" 2>/dev/null || true; wait 2>/dev/null || true' EXIT INT TERM
  python3 dashboard/server.py &
fi
PANEL_PID=$!
echo "==> 控制台已启动：http://127.0.0.1:8765"
echo "按 Ctrl+C 停止底层和前端"
wait "$PANEL_PID"
