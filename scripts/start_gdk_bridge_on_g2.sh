#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# 在 Agibot G2 机载 Python 3.10 `gdk` 环境中启动 GDK TCP NDJSON Bridge。
# 默认只读；显式传 `--allow-write` / `--allow-chassis` 才放开写入。
# 用法:
#   ./scripts/start_gdk_bridge_on_g2.sh --host 0.0.0.0 --port 19850
#   ./scripts/start_gdk_bridge_on_g2.sh --host 127.0.0.1 --port 19850 --allow-write

set -eo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -f /home/agi/app/env.sh ]]; then
  # env.sh 会读取 $1 作为 app 目录，必须显式传参
  source /home/agi/app/env.sh /home/agi/app
else
  echo "[g2-bridge] 未找到 /home/agi/app/env.sh，请确认在 G2 机载环境运行。" >&2
  exit 1
fi

export GLOG_log_dir="${GLOG_log_dir:-/tmp/agibot_g2_bridge_logs}"
mkdir -p "${GLOG_log_dir}"

GDK_PY="${GDK_PYTHON:-/home/agi/anaconda3/envs/gdk/bin/python}"
if [[ ! -x "${GDK_PY}" ]]; then
  GDK_PY="$(command -v python3)"
fi

export PYTHONPATH="${ROOT_DIR}/src:${PYTHONPATH:-}"
exec "${GDK_PY}" "${ROOT_DIR}/src/robots_agibot_g2/bridge_server.py" "$@"
