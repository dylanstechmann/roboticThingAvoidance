#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PROJECT_DIR="${REPO_ROOT}/project"
WEB_SRC_DIR="${REPO_ROOT}/web"
DIST_ROOT="${REPO_ROOT}/dist"

TARGET="web"
CACHE_BASE="${GODOT_CACHE_DIR:-${XDG_CACHE_HOME:-${HOME}/.cache}/godot}"
SKIP_IMPORT=0

usage() {
  cat <<'EOF'
Usage: arena_sim/tools/export_all.sh [--target web|linux|windows|macos|desktop|all] [--out-dir DIR] [--cache-dir DIR] [--skip-import]

Exports Arena Sim builds using the pinned Godot 4.7.2-stable binary
and export presets in arena_sim/project/export_presets.cfg.

Targets:
  web       Export dual WebAssembly bundles: Web_ST (dist/web/st/) + Web_MT (dist/web/mt/)
            with deduplicated shared pack (dist/web/shared/index.pck),
            install & verify pinned @mujoco/mujoco@4.1.0 WASM (dist/web/vendor/mujoco/) +
            web/mujoco-worker.js, copy web/index.html + web/coi-serviceworker.js,
            and write .nojekyll & build-manifest.json.
  linux     Export Linux x86_64 native build to dist/linux/arena-sim.x86_64.
  windows   Export Windows x86_64 native build to dist/windows/arena-sim.exe.
  macos     Export macOS universal build archive to dist/macos/arena-sim.zip.
  desktop   Export linux + windows + macos builds.
  all       Export web + linux + windows + macos builds.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --target)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --target requires an argument" >&2
        exit 2
      fi
      TARGET="$2"
      shift 2
      ;;
    --out-dir)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --out-dir requires a directory argument" >&2
        exit 2
      fi
      DIST_ROOT="$2"
      shift 2
      ;;
    --cache-dir)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --cache-dir requires a directory argument" >&2
        exit 2
      fi
      CACHE_BASE="$2"
      shift 2
      ;;
    --skip-import)
      SKIP_IMPORT=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

case "${TARGET}" in
  web|linux|windows|macos|desktop|all) ;;
  *)
    echo "ERROR: Invalid --target '${TARGET}' (expected web|linux|windows|macos|desktop|all)" >&2
    exit 2
    ;;
esac

DIST_ROOT="$(python3 -B -c 'import os, sys; print(os.path.abspath(sys.argv[1]))' "${DIST_ROOT}")"
CACHE_BASE="$(python3 -B -c 'import os, sys; print(os.path.abspath(sys.argv[1]))' "${CACHE_BASE}")"

echo "[export_all] Checking offline synced repo catalog data..."
python3 -B "${SCRIPT_DIR}/sync_repo_data.py" --check --offline

echo "[export_all] Verifying MuJoCo 4.1.0 soft-contact benches..."
if command -v uv >/dev/null 2>&1; then
  if ! uv run --offline "${REPO_ROOT}/soft_contact/verify_mjcf.py" --check; then
    uv run "${REPO_ROOT}/soft_contact/verify_mjcf.py" --check
  fi
else
  python3 -B "${REPO_ROOT}/soft_contact/verify_mjcf.py" --check
fi

echo "[export_all] Verifying pinned Godot 4.7.2-stable binary and export templates..."
GODOT_BIN="${GODOT_BIN:-$("${SCRIPT_DIR}/install_godot.sh" --check --cache-dir "${CACHE_BASE}")}"
if [[ ! -x "${GODOT_BIN}" ]]; then
  echo "ERROR: Godot binary not executable at ${GODOT_BIN}" >&2
  exit 1
fi

if [[ "${SKIP_IMPORT}" -eq 0 ]]; then
  echo "[export_all] Importing Godot project resources headlessly..."
  "${GODOT_BIN}" --headless --path "${PROJECT_DIR}" --import --quit
fi

export_web() {
  local web_dir="${DIST_ROOT}/web"
  local st_dir="${web_dir}/st"
  local mt_dir="${web_dir}/mt"
  local shared_dir="${web_dir}/shared"
  local mj_vendor_dir="${web_dir}/vendor/mujoco"

  echo "[export_all] Installing & verifying self-hosted @mujoco/mujoco@4.1.0 WASM runtime..."
  bash "${SCRIPT_DIR}/install_mujoco_wasm.sh" >/dev/null
  bash "${SCRIPT_DIR}/install_mujoco_wasm.sh" --check >/dev/null

  rm -rf "${web_dir}"
  mkdir -p "${st_dir}" "${mt_dir}" "${shared_dir}" "${mj_vendor_dir}"

  echo "[export_all] Exporting Web_ST (single-threaded WASM-SIMD) -> ${st_dir}/index.html..."
  "${GODOT_BIN}" --headless --path "${PROJECT_DIR}" --export-release "Web_ST" "${st_dir}/index.html"

  echo "[export_all] Exporting Web_MT (multi-threaded WASM) -> ${mt_dir}/index.html..."
  "${GODOT_BIN}" --headless --path "${PROJECT_DIR}" --export-release "Web_MT" "${mt_dir}/index.html"

  for raw_pck in "${st_dir}/index.pck" "${mt_dir}/index.pck"; do
    if [[ ! -s "${raw_pck}" ]]; then
      echo "ERROR: Missing or empty exported PCK before deduplication: ${raw_pck}" >&2
      exit 1
    fi
  done

  echo "[export_all] Deduplicating index.pck -> ${shared_dir}/index.pck..."
  cp "${st_dir}/index.pck" "${shared_dir}/index.pck"
  rm -f "${st_dir}/index.pck" "${mt_dir}/index.pck"

  cp "${WEB_SRC_DIR}/index.html" "${web_dir}/index.html"
  cp "${WEB_SRC_DIR}/coi-serviceworker.js" "${web_dir}/coi-serviceworker.js"
  cp "${WEB_SRC_DIR}/mujoco-worker.js" "${web_dir}/mujoco-worker.js"
  cp "${WEB_SRC_DIR}/vendor/mujoco/mujoco.js" "${mj_vendor_dir}/mujoco.js"
  cp "${WEB_SRC_DIR}/vendor/mujoco/mujoco.wasm" "${mj_vendor_dir}/mujoco.wasm"
  if [[ -f "${WEB_SRC_DIR}/vendor/mujoco/LICENSE" ]]; then
    cp "${WEB_SRC_DIR}/vendor/mujoco/LICENSE" "${mj_vendor_dir}/LICENSE"
  fi
  : > "${web_dir}/.nojekyll"

  for required in \
    "index.html" \
    "coi-serviceworker.js" \
    "mujoco-worker.js" \
    "vendor/mujoco/mujoco.js" \
    "vendor/mujoco/mujoco.wasm" \
    "shared/index.pck" \
    "st/index.html" \
    "st/index.js" \
    "st/index.wasm" \
    "mt/index.html" \
    "mt/index.js" \
    "mt/index.wasm"
  do
    if [[ ! -s "${web_dir}/${required}" ]]; then
      echo "ERROR: Missing or empty web build artifact: ${web_dir}/${required}" >&2
      exit 1
    fi
  done

  if [[ -e "${st_dir}/index.pck" || -e "${mt_dir}/index.pck" ]]; then
    echo "ERROR: Duplicate index.pck was not removed from st/ or mt/" >&2
    exit 1
  fi

  if find "${st_dir}" -maxdepth 1 -name '*.worker.js' | grep -q .; then
    echo "ERROR: Unexpected .worker.js file in Web_ST export (thread_support must remain false)" >&2
    exit 1
  fi

  python3 -B - "${web_dir}" <<'PY'
import hashlib, json, os, sys

web_dir = sys.argv[1]
shared_pack_rel = "./shared/index.pck"
shared_pack_full = os.path.join(web_dir, "shared", "index.pck")
shared_pack_size = os.path.getsize(shared_pack_full)


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        while True:
            chunk = fh.read(65536)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


shared_pack_sha256 = sha256_file(shared_pack_full)
precache_rel_paths = [
    "index.html",
    "mujoco-worker.js",
    "vendor/mujoco/mujoco.js",
    "vendor/mujoco/mujoco.wasm",
    "shared/index.pck",
]
for subdir in ("st", "mt"):
    sub_full = os.path.join(web_dir, subdir)
    for fname in sorted(os.listdir(sub_full)):
        if fname.endswith((".html", ".js", ".wasm")):
            precache_rel_paths.append(f"{subdir}/{fname}")

asset_hashes = {}
for rel in sorted(precache_rel_paths):
    full = os.path.join(web_dir, rel)
    if os.path.isfile(full):
        asset_hashes[f"./{rel}"] = {
            "bytes": os.path.getsize(full),
            "sha256": sha256_file(full),
        }

manifest_hash = hashlib.sha256(
    json.dumps(asset_hashes, sort_keys=True, separators=(",", ":")).encode("utf-8")
).hexdigest()

file_sizes = {
    shared_pack_rel: shared_pack_size,
    "./st/index.wasm": os.path.getsize(os.path.join(web_dir, "st", "index.wasm")),
    "./mt/index.wasm": os.path.getsize(os.path.join(web_dir, "mt", "index.wasm")),
}

manifest = {
    "schema": "arena-sim/web-build-manifest/2",
    "manifestHash": manifest_hash,
    "sharedPack": shared_pack_rel,
    "sharedPackSha256": shared_pack_sha256,
    "sharedPackBytes": shared_pack_size,
    "fileSizes": file_sizes,
    "assets": asset_hashes,
    "precacheUrls": ["./", "./build-manifest.json"] + [f"./{r}" for r in precache_rel_paths],
}
for mode in ("st", "mt"):
    manifest[mode] = {
        "fileSizes": {
            f"./{mode}/index.wasm": file_sizes[f"./{mode}/index.wasm"],
            shared_pack_rel: shared_pack_size,
        }
    }

with open(os.path.join(web_dir, "build-manifest.json"), "w", encoding="utf-8") as f:
    json.dump(manifest, f, indent=2, sort_keys=True)
    f.write("\n")
PY

  echo "[export_all] OK: Dual WebAssembly bundle ready at ${web_dir} (shared index.pck)"
  ls -lh "${web_dir}" "${shared_dir}" "${st_dir}" "${mt_dir}" "${mj_vendor_dir}"
}

export_linux() {
  local out_dir="${DIST_ROOT}/linux"
  rm -rf "${out_dir}"
  mkdir -p "${out_dir}"
  local bin_out="${out_dir}/arena-sim.x86_64"
  echo "[export_all] Exporting Linux x86_64 -> ${bin_out}..."
  "${GODOT_BIN}" --headless --path "${PROJECT_DIR}" --export-release "Linux" "${bin_out}"
  chmod +x "${bin_out}"
  for required in "arena-sim.x86_64" "arena-sim.pck"; do
    if [[ ! -s "${out_dir}/${required}" ]]; then
      echo "ERROR: Missing or empty Linux artifact: ${out_dir}/${required}" >&2
      exit 1
    fi
  done
  echo "[export_all] OK: Linux build ready at ${out_dir}"
  ls -lh "${out_dir}"
}

export_windows() {
  local out_dir="${DIST_ROOT}/windows"
  rm -rf "${out_dir}"
  mkdir -p "${out_dir}"
  local exe_out="${out_dir}/arena-sim.exe"
  echo "[export_all] Exporting Windows x86_64 -> ${exe_out}..."
  "${GODOT_BIN}" --headless --path "${PROJECT_DIR}" --export-release "Windows" "${exe_out}"
  for required in "arena-sim.exe" "arena-sim.pck"; do
    if [[ ! -s "${out_dir}/${required}" ]]; then
      echo "ERROR: Missing or empty Windows artifact: ${out_dir}/${required}" >&2
      exit 1
    fi
  done
  echo "[export_all] OK: Windows build ready at ${out_dir}"
  ls -lh "${out_dir}"
}

export_macos() {
  local out_dir="${DIST_ROOT}/macos"
  rm -rf "${out_dir}"
  mkdir -p "${out_dir}"
  local zip_out="${out_dir}/arena-sim.zip"
  echo "[export_all] Exporting macOS universal -> ${zip_out}..."
  "${GODOT_BIN}" --headless --path "${PROJECT_DIR}" --export-release "macOS" "${zip_out}"
  if [[ ! -s "${zip_out}" ]]; then
    echo "ERROR: Missing or empty macOS artifact: ${zip_out}" >&2
    exit 1
  fi
  echo "[export_all] OK: macOS build ready at ${out_dir}"
  ls -lh "${out_dir}"
}

case "${TARGET}" in
  web)
    export_web
    ;;
  linux)
    export_linux
    ;;
  windows)
    export_windows
    ;;
  macos)
    export_macos
    ;;
  desktop)
    export_linux
    export_windows
    export_macos
    ;;
  all)
    export_web
    export_linux
    export_windows
    export_macos
    ;;
esac
