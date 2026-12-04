#!/bin/sh
# Copies Ison's engine (core/) from a checkout of github.com/Akashic-Trance-Machines/Ison into core/ here:
#   sh tools/sync-core.sh ../Ison
set -e
SRC="${1:?usage: sh tools/sync-core.sh <path to the Ison repository>}"
cd "$(dirname "$0")/.."
cp "$SRC/core/dronedsp.c" "$SRC/core/drone_presets.c" "$SRC/core/include/dronedsp.h" core/
cp "$SRC/fm1-base/include/fastmath.h" core/
echo "core/ now: $(cd "$SRC" && git rev-parse --short HEAD 2>/dev/null)"
