#!/usr/bin/env python3
"""Extract UIUC LSAT polar blocks (SD7003, E387) into validation CSVs.

Input : unzipped UIUC archives (volume01 = LIFT01.TXT/DRAG01.TXT for SD7003,
        volume05 = e387_lift.dat/e387_drag.dat for E387), read-only.
Output: <out>/<airfoil>_re<k>k_{lift,drag}.csv
Usage : python3 -I scripts/extract_uiuc_lsat.py --src <dir with volume01, volume05> --out tests/data/validation
"""
import argparse
import re
from pathlib import Path

TARGET_RE = (60e3, 100e3, 200e3)
MAX_RE_MISMATCH = 0.05  # accept a block if |Re - target| / target is below this

CITE = {
    "sd7003": ("Selig, M.S., Guglielmo, J.J., Broeren, A.P., Giguere, P., Summary of Low-Speed "
               "Airfoil Data, Vol. 1, SoarTech Publications, Virginia Beach, VA, 1995 (archive file ",
               "model builder M. Allen; clean"),
    "e387": ("Williamson, G.A., McGranahan, B.D., Broughton, B.A., Deters, R.W., Brandt, J.B., "
             "Selig, M.S., Summary of Low-Speed Airfoil Data, Vol. 5, 2012 (archive file ",
             "model builder Y. Tinel; clean"),
}


def blocks(lines, ncol):
    """Yield (Re_avg, rows) for each 'Average Reynolds #' block of a polar file."""
    i = 0
    while i < len(lines):
        if lines[i].strip().startswith("Average Reynolds"):
            re_avg = float(lines[i + 1].split()[0])
            n = int(lines[i + 3].split()[0])
            rows = [[float(v) for v in ln.split()[:ncol]] for ln in lines[i + 5:i + 5 + n]]
            yield re_avg, rows
            i += 5 + n
        else:
            i += 1


def write(path, kind, re_avg, rows, cols, af, srcfile):
    cite, extra = CITE[af]
    hdr = [
        f"# dataset: {af.upper()} {kind} polar, average Re = {re_avg:.0f}",
        f"# source: {cite}{srcfile}); online https://m-selig.ae.illinois.edu/uiuc_lsat.html",
        "# archive: https://m-selig.ae.illinois.edu/pd/pub/lsat/ (volume0N.zip)",
        "# licence: UIUC LSAT data are copyrighted but free to copy and use with citation of the volume and the",
        "#   UIUC Low-Speed Airfoil Test program; no restrictions on recipients (README0N.TXT / GPL.TXT in archive)",
        f"# conditions: UIUC low-speed wind tunnel, 1-ft chord model; {extra}; Tu not stated in data file",
        "# units: alpha in deg; cl, cd, cm dimensionless (as given in source)",
        "# extraction: scripts/extract_uiuc_lsat.py; numbers copied unchanged from source tables",
        ",".join(cols),
    ]
    body = [",".join(f"{v:g}" for v in r) for r in rows]
    Path(path).write_text("\n".join(hdr + body) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--src", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    src, out = Path(a.src), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = []
    for kind, fn, ncol, cols in (("lift", "LIFT01.TXT", 2, ["alpha_deg", "cl"]),
                                 ("drag", "DRAG01.TXT", 3, ["alpha_deg", "cl", "cd"])):
        txt = (src / "volume01" / fn).read_text(errors="replace")
        m = re.search(r"SD7003\.(?:LFT|DRG)\n::::::::::::::\n(.*?)(?=\n::::::::::::::|\Z)", txt, re.S)
        jobs.append(("sd7003", kind, m.group(1).splitlines(), ncol, cols, fn))
    for kind, fn, cols in (("lift", "e387_lift.dat", ["alpha_deg", "cl", "cm"]),
                           ("drag", "e387_drag.dat", ["alpha_deg", "cl", "cd"])):
        lines = (src / "volume05" / fn).read_text(errors="replace").splitlines()
        jobs.append(("e387", kind, lines, 3, cols, fn))
    for af, kind, lines, ncol, cols, fn in jobs:
        for re_avg, rows in blocks(lines, ncol):
            for t in TARGET_RE:
                if abs(re_avg - t) / t < MAX_RE_MISMATCH:
                    write(out / f"{af}_re{int(t / 1e3):03d}k_{kind}.csv", kind, re_avg, rows, cols, af, fn)


if __name__ == "__main__":
    main()
