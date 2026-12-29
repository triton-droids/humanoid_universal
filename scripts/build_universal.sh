#!/usr/bin/env bash
# Build the 12 universal ROS 2 packages, optionally combined with platform-specific
# ROS packages into a single colcon workspace.
#
# Usage:
#   scripts/build_universal.sh [--extra-ros-dir DIR ...] [--extra-pkgs p1,p2]
#                              [--workspace-dir DIR] [--sequential] [--dry-run] [-- colcon args...]
set -euo pipefail

UNI_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
MANIFEST="$UNI_ROOT/platforms/universal_packages.txt"

WORKSPACE_DIR="$UNI_ROOT"
SEQUENTIAL=false
DRY_RUN=false
EXTRA_ROS_DIRS=()
EXTRA_PKGS=()
EXTRA_COLCON_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --extra-ros-dir)
      EXTRA_ROS_DIRS+=("$2")
      shift 2
      ;;
    --extra-pkgs)
      IFS=',' read -r -a _parsed <<< "$2"
      for p in "${_parsed[@]}"; do
        [[ -n "$p" ]] && EXTRA_PKGS+=("$p")
      done
      shift 2
      ;;
    --workspace-dir)
      WORKSPACE_DIR="$2"
      shift 2
      ;;
    --sequential)
      SEQUENTIAL=true
      shift
      ;;
    --dry-run)
      DRY_RUN=true
      shift
      ;;
    --)
      shift
      EXTRA_COLCON_ARGS+=("$@")
      break
      ;;
    -h|--help)
      sed -n '2,8p' "$0"
      exit 0
      ;;
    *)
      EXTRA_COLCON_ARGS+=("$1")
      shift
      ;;
  esac
done

PKGS=()
while IFS= read -r pkg; do
  [[ -n "$pkg" ]] && PKGS+=("$pkg")
done < <(grep -vE '^\s*(#|$)' "$MANIFEST")
PKGS+=("${EXTRA_PKGS[@]}")

BASE_PATHS=("$UNI_ROOT" "${EXTRA_ROS_DIRS[@]}")
CMD=(
  colcon build --symlink-install
  --base-paths "${BASE_PATHS[@]}"
  --build-base "$WORKSPACE_DIR/build"
  --install-base "$WORKSPACE_DIR/install"
)
if [[ "$SEQUENTIAL" == "true" ]]; then
  CMD+=(--executor sequential --parallel-workers 1)
fi
CMD+=(--packages-select "${PKGS[@]}")
if [[ "$SEQUENTIAL" == "true" ]]; then
  HAS_BUILD_TYPE=false
  for a in "${EXTRA_COLCON_ARGS[@]}"; do
    [[ "$a" == *"CMAKE_BUILD_TYPE"* ]] && HAS_BUILD_TYPE=true
  done
  if [[ "$HAS_BUILD_TYPE" == "false" ]]; then
    CMD+=(--cmake-args -DCMAKE_BUILD_TYPE=Release)
  fi
fi
CMD+=("${EXTRA_COLCON_ARGS[@]}")

if [[ "$DRY_RUN" == "true" ]]; then
  if [[ "$SEQUENTIAL" == "true" ]]; then
    printf 'MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 %s\n' "${CMD[*]}"
  else
    printf '%s\n' "${CMD[*]}"
  fi
  exit 0
fi

mkdir -p "$WORKSPACE_DIR"
cd "$WORKSPACE_DIR"
if [[ "$SEQUENTIAL" == "true" ]]; then
  MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 "${CMD[@]}"
else
  "${CMD[@]}"
fi
echo ""
echo "Build complete. Source with:"
echo "  source ${WORKSPACE_DIR}/install/setup.bash"
