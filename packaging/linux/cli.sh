#!/usr/bin/env bash
# Builds flow5 (incremental), then the command line tool flow5-cli. Runs inside the flow5-build container
# (see docker/dev.sh).
#
#   packaging/linux/cli.sh [release|debug]
#
# Output: build/<config>/flow5-cli/flow5-cli. Run it with
#   LD_LIBRARY_PATH=build/<config>/XFoil-lib:build/<config>/flow5-lib:build/<config>/flow5-io-lib
set -euo pipefail

CONFIG="${1:-release}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD="${BUILD_DIR:-$ROOT/build/$CONFIG}"

"$ROOT/packaging/linux/build.sh" "$CONFIG"

case "$CONFIG" in
    release) QCONFIG=(CONFIG+=release CONFIG-=debug) ;;
    debug)   QCONFIG=(CONFIG+=debug   CONFIG-=release) ;;
esac

# rerun qmake every time, to pick up new source files
mkdir -p "$BUILD/flow5-cli"
cd "$BUILD/flow5-cli"
qmake "$ROOT/flow5-cli/flow5-cli.pro" "${QCONFIG[@]}" "QMAKE_LFLAGS+=-fuse-ld=mold" >/dev/null
make -j"$(nproc)"
echo "built $BUILD/flow5-cli/flow5-cli"
