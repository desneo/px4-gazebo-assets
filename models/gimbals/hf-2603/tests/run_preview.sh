#!/usr/bin/env bash
# 启动 hf-2603 头朝上竖直放置的 Gazebo 预览世界，并将浏览灵敏度设为 0.1。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODEL_DIR="$(cd "$HERE/.." && pwd)"
GIMBALS_DIR="$(cd "$MODEL_DIR/.." && pwd)"

export GZ_SIM_RESOURCE_PATH="${GIMBALS_DIR}${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${MODEL_DIR}/controller/build/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"

(
  sleep 2
  gz service --service /gui/camera/view_control/sensitivity \
    --reqtype gz.msgs.Double --reptype gz.msgs.Boolean \
    --timeout 2000 --req 'data: 0.1' >/dev/null 2>&1 || true
) &

exec gz sim -r "$HERE/preview.world.sdf" "$@"
