#!/usr/bin/env bash
# Run the Taurus demo (left arm, then right arm, looping) in the Isaac Sim GUI.
# Run from a terminal inside an Open OnDemand Desktop session on a GPU node.
#   ./run_demo.sh                    normal speed
#   ./run_demo.sh --speed 2 --amp 0.5    extra options are passed to the script
set -euo pipefail

PROJ="$HOME/mimicTaur/IsaacSim"
SIF="$PROJ/isaac-lab_2.3.2.sif"
USD_REL="Taurus_USD_v4/usd/taurus.usd"

LOCAL="/scratch.local/$USER/taurus-isaac"
CACHE="$LOCAL/isaac-cache"
OVERLAY="$LOCAL/isaac-overlay.img"

export APPTAINER_TMPDIR="$LOCAL/apptainer-tmp"
export APPTAINER_CACHEDIR="$LOCAL/apptainer-cache"
export OMNI_KIT_ACCEPT_EULA=Y
export ACCEPT_EULA=Y

[[ -n "${DISPLAY:-}" ]] || { echo "Error: DISPLAY is empty. Use an Open OnDemand Desktop terminal." >&2; exit 1; }
command -v apptainer >/dev/null || { echo "Error: Apptainer not available." >&2; exit 1; }
[[ -s "$SIF" ]] || { echo "Error: missing or empty $SIF" >&2; exit 1; }
[[ -f "$PROJ/$USD_REL" ]] || { echo "Error: missing $PROJ/$USD_REL" >&2; exit 1; }
[[ -f "$PROJ/demo_taurus.py" ]] || { echo "Error: missing demo_taurus.py in $PROJ" >&2; exit 1; }

mkdir -p "$APPTAINER_TMPDIR" "$APPTAINER_CACHEDIR" \
    "$CACHE"/{kit,ov,pip,glcache,computecache,logs,data,documents,kit-data,kit-logs}
[[ -f "$OVERLAY" ]] || apptainer overlay create --size 16384 --sparse "$OVERLAY"

echo "Node: $(hostname)"
nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader || true
echo "Starting the demo (first start on a node can take several minutes)..."

exec apptainer exec --nv \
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
    /isaac-sim/python.sh /workspace/taurus/demo_taurus.py \
        --usd "/workspace/taurus/$USD_REL" "$@"
