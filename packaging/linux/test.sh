#!/usr/bin/env bash
# Builds flow5 and the automated tests, then runs the tests headless (Qt offscreen platform).
# Runs inside the flow5-build container (see docker/dev.sh).
#
#   packaging/linux/test.sh [release|debug]
#
#   TESTS="lib gui cli"  which test programs to build and run (default: all). CI uses
#                     TESTS=lib: the GUI tests are run locally only.
#
# Output: build/<config>/tests/; the exit status is non-zero if a test fails.
set -euo pipefail

CONFIG="${1:-release}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD="${BUILD_DIR:-$ROOT/build/$CONFIG}"

"$ROOT/packaging/linux/build.sh" "$CONFIG"

case "$CONFIG" in
    release) QCONFIG=(CONFIG+=release CONFIG-=debug) ;;
    debug)   QCONFIG=(CONFIG+=debug   CONFIG-=release) ;;
esac

read -ra SUITES <<< "${TESTS:-lib gui cli}"
for s in "${SUITES[@]}"; do
    case "$s" in
        lib|gui|cli) ;;
        *) echo "unknown test program '$s' in TESTS (use lib, gui and/or cli)" >&2; exit 2 ;;
    esac
done

# rerun qmake every time: the GUI tests link the app's object files, listed when qmake runs
for s in "${SUITES[@]}"; do
    mkdir -p "$BUILD/tests/$s"
    (cd "$BUILD/tests/$s" && qmake "$ROOT/tests/$s/$s.pro" "${QCONFIG[@]}" "QMAKE_LFLAGS+=-fuse-ld=mold" >/dev/null && make -j"$(nproc)")
done

export LD_LIBRARY_PATH="$BUILD/XFoil-lib:$BUILD/flow5-lib:$BUILD/flow5-io-lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export QT_QPA_PLATFORM=offscreen
# keep the tests' settings and files out of the user's home
export HOME="$BUILD/tests/home" XDG_CONFIG_HOME="$BUILD/tests/home/.config"
mkdir -p "$XDG_CONFIG_HOME"

status=0
cd "$BUILD/tests"
for s in "${SUITES[@]}"; do
    case "$s" in
        lib) t=lib/tst_flow5lib ;;
        gui) t=gui/tst_gui ;;
        cli) t=cli/tst_cli ;;
    esac
    echo "=== $t"
    "./$t" || status=1
done
exit $status
