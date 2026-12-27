#!/usr/bin/env bash
# Run check_taurus_usd.py inside the Isaac Lab container.
#   VER=5 ./run_check.sh        headless check, writes Taurus_USD_v5/joint_check_report.txt
#   VER=5 ./run_check.sh gui    same, then opens a window and waves the joints
#                               (run from an Open OnDemand Desktop terminal)
# Edit PROJ / SIF / LOCAL below only if your folders differ.
set -euo pipefail

VER="${VER:?Set the version number, for example:  VER=5 ./run_check.sh}"
MODE="${1:-headless}"
PROJ="$HOME/mimicTaur/IsaacSim"
SIF="$PROJ/isaac-lab_2.3.2.sif"
USD_DIR="Taurus_USD_v$VER"
USD_REL="$USD_DIR/usd/taurus.usd"
URDF_REL="$USD_DIR/taurus.urdf"                  # the check reads the link tree from this file

LOCAL="/scratch.local/$USER/taurus-isaac"
CACHE="$LOCAL/isaac-cache"
OVERLAY="$LOCAL/isaac-overlay.img"

export APPTAINER_TMPDIR="$LOCAL/apptainer-tmp"
export APPTAINER_CACHEDIR="$LOCAL/apptainer-cache"
export OMNI_KIT_ACCEPT_EULA=Y
export ACCEPT_EULA=Y

command -v apptainer >/dev/null || { echo "Error: Apptainer not available." >&2; exit 1; }
[[ -s "$SIF" ]] || { echo "Error: missing or empty $SIF" >&2; exit 1; }
[[ -f "$PROJ/$USD_REL" ]] || { echo "Error: missing $PROJ/$USD_REL (run VER=$VER ./run_convert.sh first)" >&2; exit 1; }
[[ -f "$PROJ/$URDF_REL" ]] || { echo "Error: missing $PROJ/$URDF_REL" >&2; exit 1; }
[[ -f "$PROJ/check_taurus_usd.py" ]] || { echo "Error: missing check_taurus_usd.py in $PROJ" >&2; exit 1; }

EXTRA=()
if [[ "$MODE" == "gui" ]]; then
    [[ -n "${DISPLAY:-}" ]] || { echo "Error: DISPLAY is empty. Use an Open OnDemand Desktop terminal for gui mode." >&2; exit 1; }
else
    EXTRA=(--headless)
fi

mkdir -p "$APPTAINER_TMPDIR" "$APPTAINER_CACHEDIR" \
    "$CACHE"/{kit,ov,pip,glcache,computecache,logs,data,documents,kit-data,kit-logs}
if [[ ! -f "$OVERLAY" ]]; then
    echo "Creating this node's writable overlay..."
    apptainer overlay create --size 16384 --sparse "$OVERLAY"
fi

echo "Node: $(hostname)  mode: $MODE  version: $VER"
nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader || true

apptainer exec --nv \
    --overlay "$OVERLAY" \
    --bind "$PROJ:/workspace/taurus" \
    --bind "$CACHE/kit:/isaac-sim/kit/cache" \
    --bind "$CACHE/kit-data:/isaac-sim/kit/data" \
    --bind "$CACHE/kit-logs:/isaac-sim/kit/logs" \
    --bind "$CACHE/ov:$HOME/.cache/ov" \
    --bind "$CACHE/pip:$HOME/.cache/pip" \
    --bind "$CACHE/glcache:$HOME/.cache/nvidia/GLCache" \
    --bind "$CACHE/computecache:$HOME/.nv/ComputeCache" \
    --bind "$CACHE/logs:$HOME/.nvidia-omniverse/logs" \
    --bind "$CACHE/data:$HOME/.local/share/ov/data" \
    --bind "$CACHE/documents:$HOME/Documents" \
    "$SIF" \
    /isaac-sim/python.sh /workspace/taurus/check_taurus_usd.py ${EXTRA[@]+"${EXTRA[@]}"} \
        --usd "/workspace/taurus/$USD_REL" \
        --urdf "/workspace/taurus/$URDF_REL" \
        --report "/workspace/taurus/$USD_DIR/joint_check_report.txt"

echo
echo "Report: $PROJ/$USD_DIR/joint_check_report.txt"
