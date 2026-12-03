#!/usr/bin/env bash
# 创建项目虚拟环境并安装 Python 依赖（含 BreezySLAM）。不需要 sudo。
# 先运行 setup/install.sh 装好系统依赖（python3-dev、pigpiod 等）。
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
if [ ! -d .venv ]; then
  python3 -m venv --system-site-packages .venv
fi
.venv/bin/pip install -r requirements.txt
.venv/bin/python -c "from breezyslam.algorithms import RMHC_SLAM; print('BreezySLAM OK')"
