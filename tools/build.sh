#!/bin/sh
# Builds Ison for VIBE FM: dist/ison.wasm (drop it onto the Playground) and dist/ison.zip (drop it onto VIBE FM VST),
# then runs the SDK's vibe-check. Needs git, curl, node (for the check) and Zig 0.13.0 - fetched into .zig/ if it is
# not on the PATH (or set ZIG=/path/to/zig). The VIBE FM SDK is fetched into .sdk/ at the commit below.
set -e
cd "$(dirname "$0")/.."
ROOT=$(pwd)
SDK_REPO=https://github.com/Vibe-FM-SDK/vibe-fm-sdk.git
SDK_COMMIT=1c7b938          # SDK 29, 27 November 2026
ZIG_VERSION=0.13.0

if [ ! -d .sdk/.git ]; then git clone -q "$SDK_REPO" .sdk; fi
(cd .sdk && { git cat-file -e "$SDK_COMMIT^{commit}" 2>/dev/null || git fetch -q origin; } && git checkout -q "$SDK_COMMIT")

if [ -z "$ZIG" ]; then
  if command -v zig >/dev/null 2>&1 && [ "$(zig version)" = "$ZIG_VERSION" ]; then ZIG=zig
  else
    case "$(uname -s)-$(uname -m)" in
      Darwin-arm64) Z=macos-aarch64 ;; Darwin-x86_64) Z=macos-x86_64 ;;
      Linux-x86_64) Z=linux-x86_64 ;; Linux-aarch64) Z=linux-aarch64 ;;
      *) echo "no Zig for $(uname -s) $(uname -m) here: install Zig $ZIG_VERSION and set ZIG"; exit 1 ;;
    esac
    D=".zig/zig-$Z-$ZIG_VERSION"
    if [ ! -x "$D/zig" ]; then
      mkdir -p .zig
      echo "fetching Zig $ZIG_VERSION ($Z)"
      curl -sSfL -o ".zig/zig.tar.xz" "https://ziglang.org/download/$ZIG_VERSION/zig-$Z-$ZIG_VERSION.tar.xz"
      WANT=$(curl -sSfL https://ziglang.org/download/index.json | python3 -c "import json,sys; print(json.load(sys.stdin)['$ZIG_VERSION']['${Z#*-}-${Z%-*}']['shasum'])")
      GOT=$(shasum -a 256 .zig/zig.tar.xz 2>/dev/null || sha256sum .zig/zig.tar.xz); GOT=${GOT%% *}
      [ "$WANT" = "$GOT" ] || { echo "Zig's checksum does not match"; exit 1; }
      tar -xf .zig/zig.tar.xz -C .zig && rm .zig/zig.tar.xz
    fi
    ZIG="$ROOT/$D/zig"
  fi
fi
export ZIG

sh .sdk/tools/build.sh "$ROOT/ison"
mkdir -p dist
cp .sdk/build/ison.wasm .sdk/build/ison.zip dist/ && cp ison/firmware.json dist/ison.json
echo "dist/ison.wasm, dist/ison.zip"
if [ "$1" != "--no-check" ] && command -v node >/dev/null 2>&1; then node .sdk/tools/vibe-check.mjs dist/ison.wasm --manifest ison/firmware.json; fi
