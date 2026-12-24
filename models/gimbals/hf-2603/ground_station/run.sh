#!/usr/bin/env bash
# 使用项目虚拟环境启动 hf-2603 地面站，并原样传递命令行参数。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$HERE/../../../.." && pwd)"
PYTHON="${HF_2603_PYTHON:-$REPO_DIR/.venv-linux/bin/python}"

if [[ ! -x "$PYTHON" ]]; then
  echo "缺少可执行的 Python：$PYTHON" >&2
  echo '请准备仓库根目录的 .venv-linux 环境，或通过 HF_2603_PYTHON 指定已安装地面站依赖的 Python 路径。' >&2
  exit 1
fi

exec "$PYTHON" "$HERE/main.py" "$@"
