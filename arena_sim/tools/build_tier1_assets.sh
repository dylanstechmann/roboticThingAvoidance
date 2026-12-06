#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARENA_SIM_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BLENDER_BIN="${BLENDER_BIN:-$(command -v blender || echo /usr/bin/blender)}"

if [[ ! -x "${BLENDER_BIN}" ]]; then
  echo "ERROR: Blender binary not found or not executable: ${BLENDER_BIN}" >&2
  exit 1
fi

echo "==> Building 18 procedural Tier-1 PBR .glb assets via ${BLENDER_BIN}..."
# Prefer /usr/bin on PATH so system Blender resolves its bundled Python runtime cleanly.
PATH="/usr/bin:/bin:${PATH}" "${BLENDER_BIN}" \
  --background \
  --factory-startup \
  --python-exit-code 1 \
  --python "${ARENA_SIM_ROOT}/assets_pipeline/build_assets.py" \
  -- "$@"

echo "==> Tier-1 procedural PBR .glb build complete."
