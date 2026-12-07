#!/usr/bin/env bash
# Open the full Isaac Sim application (no script) and load taurus.usd.
# Run from a terminal INSIDE an Open OnDemand Desktop session on a GPU node.
set -euo pipefail

PROJ="$HOME/mimicTaur/IsaacSim"
SIF="$PROJ/isaac-lab_2.3.2.sif"
USD_REL="Taurus_USD/usd/taurus.usd"

LOCAL="/scratch.local/$USER/taurus-isaac"
CACHE="$LOCAL/isaac-cache"
OVERLAY="$LOCAL/isaac-overlay.img"

export APPTAINER_TMPDIR="$LOCAL/apptainer-tmp"
export APPTAINER_CACHEDIR="$LOCAL/apptainer-cache"
export OMNI_KIT_ACCEPT_EULA=Y
export ACCEPT_EULA=Y

[[ -n "${DISPLAY:-}" ]] || { echo "Error: DISPLAY is empty. Use an Open OnDemand Desktop terminal." >&2; exit 1; }
[[ -s "$SIF" ]] || { echo "Error: missing or empty $SIF" >&2; exit 1; }
[[ -f "$PROJ/$USD_REL" ]] || { echo "Error: missing $PROJ/$USD_REL" >&2; exit 1; }

mkdir -p "$APPTAINER_TMPDIR" "$APPTAINER_CACHEDIR" \
    "$CACHE"/{kit,ov,pip,glcache,computecache,logs,data,documents,kit-data,kit-logs}
[[ -f "$OVERLAY" ]] || apptainer overlay create --size 16384 --sparse "$OVERLAY"

BINDS=(
    --bind "$PROJ:/workspace/taurus"
    --bind "$CACHE/kit:/isaac-sim/kit/cache"
    --bind "$CACHE/kit-data:/isaac-sim/kit/data"
    --bind "$CACHE/kit-logs:/isaac-sim/kit/logs"
    --bind "$CACHE/ov:$HOME/.cache/ov"
    --bind "$CACHE/pip:$HOME/.cache/pip"
    --bind "$CACHE/glcache:$HOME/.cache/nvidia/GLCache"
    --bind "$CACHE/computecache:$HOME/.nv/ComputeCache"
    --bind "$CACHE/logs:$HOME/.nvidia-omniverse/logs"
    --bind "$CACHE/data:$HOME/.local/share/ov/data"
    --bind "$CACHE/documents:$HOME/Documents"
)

# Which launcher scripts does this image actually have?
echo "Launchers in the image:"
apptainer exec --nv --overlay "$OVERLAY" "${BINDS[@]}" "$SIF" bash -c 'ls /isaac-sim/*.sh 2>/dev/null || echo "  (none found in /isaac-sim)"'

echo "Starting Isaac Sim with the Taurus USD (first start can take several minutes)..."
exec apptainer exec --nv --overlay "$OVERLAY" "${BINDS[@]}" "$SIF" \
    /isaac-sim/isaac-sim.sh "/workspace/taurus/$USD_REL"
