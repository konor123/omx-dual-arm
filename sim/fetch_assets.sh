#!/usr/bin/env bash
# Copy the upstream OMX-F meshes (ROBOTIS open_manipulator, Apache-2.0) into sim/assets/omx_f.
# Usage: sim/fetch_assets.sh [open_manipulator folder]
# Without an argument it looks in ~/open_manipulator, then clones the upstream repository (sparse, ~6 MB).
set -eu
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="$HERE/assets/omx_f"
TAIL=open_manipulator_description/meshes/omx_f
mkdir -p "$DEST"
for src in "${1:-}" "$HOME/open_manipulator" "$HOME/open_manipulator/open_manipulator"; do
    if [ -n "$src" ] && [ -d "$src/$TAIL" ]; then
        cp "$src/$TAIL"/follower_*.stl "$DEST/"
        echo "meshes copied from $src/$TAIL"
        exit 0
    fi
done
tmp="$(mktemp -d)"
git clone --depth 1 --filter=blob:none --sparse https://github.com/ROBOTIS-GIT/open_manipulator "$tmp/om"
git -C "$tmp/om" sparse-checkout set "$TAIL"
cp "$tmp/om/$TAIL"/follower_*.stl "$DEST/"
rm -rf "$tmp"
echo "meshes cloned into $DEST"
