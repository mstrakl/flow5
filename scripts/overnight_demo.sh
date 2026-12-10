#!/usr/bin/env bash
# Demo of every viscous extension option on a project (default: EvisMk2_v0.43.fl5), run in the build container.
#
#   scripts/overnight_demo.sh --root <repo-or-worktree with built CLI> --out <result dir> [--project <fl5>] [--work <dir>]
#
# The project is copied to the work dir (default /tmp/flow5_overnight_demo, must be visible to the container:
# below --root or /tmp); the input is never written. Raw outputs (csv, json, err, log, no .fl5) are copied to
# <out>/raw, then scripts/overnight_demo_summary.py writes summary.json, summary.md and the plots into <out>.
# Idempotent: the work dir is rebuilt on each run.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
OUT="$ROOT/results/overnight/demo"
PROJECT="$ROOT/projects/EvisMk2_v0.43.fl5"
WORK=/tmp/flow5_overnight_demo
while [[ $# -gt 0 ]]; do
    case "$1" in
        --root)    ROOT="$(cd "$2" && pwd)"; shift 2 ;;
        --out)     mkdir -p "$2"; OUT="$(cd "$2" && pwd)"; shift 2 ;;
        --project) PROJECT="$(cd "$(dirname "$2")" && pwd)/$(basename "$2")"; shift 2 ;;
        --work)    WORK="$2"; shift 2 ;;
        *) echo "unknown argument $1" >&2; exit 2 ;;
    esac
done
[[ -f "$PROJECT" ]] || { echo "project not found: $PROJECT" >&2; exit 2; }
PLANE=Evis_Mk2_0.41
POLAR=T2-TriUniform-ThinSurf
COMMIT="$(git -C "$ROOT" rev-parse --short HEAD)"
CLI="$HERE/flow5cli.sh --root $ROOT --"
ILLUS_STRUCT="$HERE/../results/overnight/item15/struct_illustrative.json"
ILLUS_PROPS="$HERE/../results/overnight/item8/prop.json"

rm -rf "$WORK"; mkdir -p "$WORK" "$OUT"
cd "$WORK"
cp "$PROJECT" evis.fl5
cp "$ILLUS_STRUCT" in_struct.json
cp "$ILLUS_PROPS" in_props.json
TRANSCRIPT="$WORK/transcript_cmds.txt"; : > "$TRANSCRIPT"

# run <case> <polar> <alpha list> <extra run-polar args...>: writes <case>.{json,err,csv,strips.csv,log,fl5}
run() {
    local name="$1" polar="$2" values="$3"; shift 3
    local cmd=(run-polar evis.fl5 --plane "$PLANE" --polar "$polar" --values "$values" --save "$name.fl5"
               --csv "$name.csv" --strip-csv "${name}_strips.csv" --log "$name.log" --threads 8 --force "$@")
    echo "\$ scripts/flow5cli.sh --root <tree> -- ${cmd[*]}" >> "$TRANSCRIPT"
    $CLI "${cmd[@]}" > "$name.json" 2> "$name.err"
    echo $? > "$name.exit"
    echo "$name exit=$(cat "$name.exit")"
}

A_OFF=-4,-2,0,2,4,6,8,10,12,14
A_12=0,2,4,6,8,10,12

# on-the-fly clone of the polar: XML export, XFoil_OnTheFly=true, import under another name
$CLI polar get evis.fl5 --plane "$PLANE" --polar "$POLAR" -o t2.xml --force > polar_get.json 2> polar_get.err
sed 's#<XFoil_OnTheFly>false</XFoil_OnTheFly>#<XFoil_OnTheFly>true</XFoil_OnTheFly>#' t2.xml > t2otf.xml
grep -q '<XFoil_OnTheFly>true' t2otf.xml || { echo "OTF flag not set in XML" >&2; exit 1; }
$CLI polar put evis.fl5 t2otf.xml --save evis_otf.fl5 --plane "$PLANE" --name T2-OTF --force > polar_put.json 2> polar_put.err
echo "polar put exit=$?"
cp evis.fl5 evis_in.fl5

run off          "$POLAR" "$A_OFF"
run sweep        "$POLAR" "$A_OFF" --ext sweep=1
run diag         "$POLAR" "$A_OFF" --ext diag=1
run tailwake     "$POLAR" "$A_OFF" --ext tailwake=1,tailwake_apply=1
run decamber     "$POLAR" "$A_12"  --ext decamber=1
run decamber_hyst "$POLAR" "$A_12" --ext decamber=1,hysteresis=1
run elastic      "$POLAR" "$A_OFF" --ext elastic=1 --elastic in_struct.json
run props        "$POLAR" "$A_OFF" --props in_props.json
run bodybl       "$POLAR" "$A_OFF" --ext bodybl=1
run sweep_diag   "$POLAR" "$A_OFF" --ext sweep=1,diag=1
run combined     "$POLAR" 0,4,8    --ext sweep=1,diag=1,tailwake=1,tailwake_apply=1

# OTF cases run on the project with the T2-OTF polar
cp evis_otf.fl5 evis.fl5
run otf_off      T2-OTF 2,6
run otf_bl       T2-OTF 2,6 --ext bl=1 --bl-csv otf_bl_bl.csv
run otf_band     T2-OTF 2,6 --ext ncrit_band=dlr,tu=calm

mkdir -p "$OUT/raw"
find "$WORK" -maxdepth 1 -type f ! -name '*.fl5' -exec cp {} "$OUT/raw/" \;
echo "$COMMIT" > "$OUT/raw/commit.txt"
python3 "$HERE/overnight_demo_summary.py" --raw "$OUT/raw" --out "$OUT" --commit "$COMMIT" --plane "$PLANE" --polar "$POLAR"
