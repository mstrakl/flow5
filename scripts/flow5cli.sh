#!/usr/bin/env bash
# Run the flow5 command line tool from a build tree inside the build container.
#
#   scripts/flow5cli.sh [--cfg release|debug] [--root <repo-or-worktree>] -- <flow5-cli args>
#
# The repo (or worktree) root is mounted at its host path, so file arguments can be host
# paths below it or in /tmp (also mounted). Build first: ./docker/dev.sh build && ./docker/dev.sh cli
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CFG=release
while [[ $# -gt 0 ]]; do
    case "$1" in
        --cfg)  CFG="$2"; shift 2 ;;
        --root) ROOT="$(cd "$2" && pwd)"; shift 2 ;;
        --)     shift; break ;;
        *)      break ;;
    esac
done
IMAGE="${FLOW5_IMAGE:-flow5-build:latest}"
BIN="$ROOT/build/$CFG"
[[ -x "$BIN/flow5-cli/flow5-cli" ]] || { echo "no CLI in $BIN: ./docker/dev.sh cli $CFG" >&2; exit 1; }
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$ROOT:$ROOT" -v /tmp:/tmp -w "$PWD" \
    -e LD_LIBRARY_PATH="$BIN/XFoil-lib:$BIN/flow5-lib:$BIN/flow5-io-lib" \
    "$IMAGE" "$BIN/flow5-cli/flow5-cli" "$@"
