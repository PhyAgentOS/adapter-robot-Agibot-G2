#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# 从 G2 机器人同步权威 URDF (G2_t2v2_crsB_omnipicker.urdf) 及其引用的 STL meshes 到 assets/urdf/。
# 用法: ./scripts/sync_urdf_from_g2.sh agi@192.168.12.135

set -euo pipefail

REMOTE="${1:-agi@192.168.12.135}"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${ROOT_DIR}/assets/urdf"
REMOTE_DESC="/home/agi/app/share/genie_robot_description"
REMOTE_URDF="${REMOTE_DESC}/urdf/G2_t2v2_crsB/G2_t2v2_crsB_omnipicker.urdf"

mkdir -p "${OUT_DIR}/meshes"
echo "[sync] pulling ${REMOTE_URDF} ..."
scp "${REMOTE}:${REMOTE_URDF}" "${OUT_DIR}/G2_t2v2_crsB_omnipicker.urdf"

echo "[sync] extracting referenced mesh list ..."
MESH_LIST="$(python3 - "${OUT_DIR}/G2_t2v2_crsB_omnipicker.urdf" <<'PY'
import sys, xml.etree.ElementTree as ET
root = ET.parse(sys.argv[1]).getroot()
prefix = "package://genie_robot_description/"
paths = sorted({
    m.attrib["filename"][len(prefix):]
    for m in root.findall(".//mesh")
    if m.attrib.get("filename", "").startswith(prefix)
})
print("\n".join(paths))
PY
)"

echo "[sync] syncing $(echo "${MESH_LIST}" | wc -l) referenced meshes via rsync ..."
printf '%s\n' "${MESH_LIST}" | rsync -av --files-from=- "${REMOTE}:${REMOTE_DESC}/" "${OUT_DIR}/"

echo "[sync] rewriting package:// paths to relative ./meshes/ paths ..."
python3 - "${OUT_DIR}/G2_t2v2_crsB_omnipicker.urdf" <<'PY'
import sys
from pathlib import Path
p = Path(sys.argv[1])
p.write_text(p.read_text(encoding="utf-8").replace("package://genie_robot_description/", ""), encoding="utf-8")
PY

echo "[sync] done -> ${OUT_DIR}/G2_t2v2_crsB_omnipicker.urdf"
