#!/usr/bin/env bash
# Render the GUI test screenshots (OpenGL 3D views) on a private Xvfb server.
#
#   scripts/gui_screens.sh [--cfg release|debug] [--root <repo-or-worktree>] [--out <dir>] [test function...]
#
# Starts Xvfb on a free display, runs build/<cfg>/tests/gui/tst_gui in the build container with the xcb
# platform (the offscreen platform has no OpenGL, so the screenshot tests skip there), stops Xvfb and lists
# the PNGs. Default test function: stripOverlayScreenshots. Default output: <root>/build/<cfg>/tests/gui_screens;
# the tests write to <out>/screens/, which is emptied first so that the listing is that of this run.
# Build first: ./docker/dev.sh test (or build + the tests' qmake build).
# Exit code: that of tst_gui (0 all passed); 2 usage error or missing binary/Xvfb.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CFG=release
OUT=""
FUNCS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --cfg)  CFG="$2"; shift 2 ;;
        --root) ROOT="$(cd "$2" && pwd)"; shift 2 ;;
        --out)  OUT="$2"; shift 2 ;;
        -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
        -*)     echo "unknown option $1" >&2; exit 2 ;;
        *)      FUNCS+=("$1"); shift ;;
    esac
done
[[ ${#FUNCS[@]} -gt 0 ]] || FUNCS=(stripOverlayScreenshots)
IMAGE="${FLOW5_IMAGE:-flow5-build:latest}"
BIN="$ROOT/build/$CFG"
OUT="${OUT:-$BIN/tests/gui_screens}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"

[[ -x "$BIN/tests/gui/tst_gui" ]] || { echo "no $BIN/tests/gui/tst_gui: ./docker/dev.sh test $CFG" >&2; exit 2; }
command -v Xvfb >/dev/null || { echo "Xvfb not found on the host" >&2; exit 2; }

# a free display number in 100..199, so as not to clash with other servers or parallel runs
DISP=""
for n in $(shuf -i 100-199); do
    if [[ ! -e /tmp/.X11-unix/X$n && ! -e /tmp/.X$n-lock ]]; then DISP=":$n"; break; fi
done
[[ -n "$DISP" ]] || { echo "no free X display in :100..:199" >&2; exit 2; }

Xvfb "$DISP" -screen 0 1600x1000x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XPID=$!
trap 'kill $XPID 2>/dev/null || true; wait $XPID 2>/dev/null || true' EXIT
for _ in $(seq 50); do
    xdpyinfo -display "$DISP" >/dev/null 2>&1 && break
    sleep 0.1
done
xdpyinfo -display "$DISP" >/dev/null 2>&1 || { echo "Xvfb $DISP did not start, see $OUT/xvfb.log" >&2; exit 2; }

rm -rf "$OUT/screens"
set +e
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$ROOT:$ROOT" -v "$OUT:$OUT" -v /tmp/.X11-unix:/tmp/.X11-unix \
    -e DISPLAY="$DISP" -e QT_QPA_PLATFORM=xcb ${FLOW5_TEST_EVIS:+-e FLOW5_TEST_EVIS} -w "$OUT" \
    -e LD_LIBRARY_PATH="$BIN/XFoil-lib:$BIN/flow5-lib:$BIN/flow5-io-lib" \
    "$IMAGE" "$BIN/tests/gui/tst_gui" "${FUNCS[@]}" >"$OUT/tst_gui.log" 2>&1
RC=$?
set -e

grep -E "^(PASS|FAIL|SKIP|Totals)|Loc:" "$OUT/tst_gui.log" || true
echo "log: $OUT/tst_gui.log"
echo "screenshots:"
ls -1 "$OUT"/screens/*.png 2>/dev/null || echo "  none"
exit $RC
