#!/usr/bin/env bash
# Run the URDF -> USD conversion inside the Isaac Lab container (no GUI needed).
# Adapted from run_mira_gui.sh.
#
#   VER=5 ./run_convert.sh        converts Taurus_USD_v5/taurus.urdf
#                                 -> Taurus_USD_v5/usd/taurus.usd
#
# Edit PROJ / SIF / LOCAL below only if your folders differ.
set -euo pipefail

VER="${VER:?Set the version number, for example:  VER=5 ./run_convert.sh}"
PROJ="$HOME/mimicTaur/IsaacSim"                  # folder holding this script + the Taurus_USD_vX folders
SIF="$PROJ/isaac-lab_2.3.2.sif"                  # symlink to the container image
USD_DIR="Taurus_USD_v$VER"
URDF_REL="$USD_DIR/taurus.urdf"                  # written by prep_urdf.py, relative to PROJ

LOCAL="/scratch.local/$USER/taurus-isaac"        # node-local, writable
CACHE="$LOCAL/isaac-cache"
OVERLAY="$LOCAL/isaac-overlay.img"

export APPTAINER_TMPDIR="$LOCAL/apptainer-tmp"
export APPTAINER_CACHEDIR="$LOCAL/apptainer-cache"
export OMNI_KIT_ACCEPT_EULA=Y
export ACCEPT_EULA=Y

command -v apptainer >/dev/null || { echo "Error: Apptainer not available." >&2; exit 1; }
[[ -s "$SIF" ]] || { echo "Error: missing or empty $SIF" >&2; exit 1; }
[[ -f "$PROJ/$URDF_REL" ]] || { echo "Error: missing $PROJ/$URDF_REL (run prep_urdf.py with --dst $USD_DIR first)" >&2; exit 1; }
[[ -f "$PROJ/convert_urdf_to_usd.py" ]] || { echo "Error: missing convert_urdf_to_usd.py in $PROJ" >&2; exit 1; }

mkdir -p "$APPTAINER_TMPDIR" "$APPTAINER_CACHEDIR" \
    "$CACHE"/{kit,ov,pip,glcache,computecache,logs,data,documents,kit-data,kit-logs}

if [[ ! -f "$OVERLAY" ]]; then
    echo "Creating this node's writable overlay..."
    apptainer overlay create --size 16384 --sparse "$OVERLAY"
fi

echo "Node: $(hostname)   version: $VER"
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
    /isaac-sim/python.sh /workspace/taurus/convert_urdf_to_usd.py --headless \
        --urdf "/workspace/taurus/$URDF_REL" \
        --usd_dir "/workspace/taurus/$USD_DIR/usd"
