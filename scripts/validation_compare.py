#!/usr/bin/env python3
"""Compare a simulated curve with a reference curve (e.g. cl(alpha)).

The simulation is linearly interpolated onto the reference x values that lie inside the
overlap of both x ranges (no extrapolation). Reports RMS and max absolute deviation
(sim - ref), in the units of the y column.

CSV files: '#' comment lines are skipped; first non-comment line is the header.
Exit codes: 0 ok, 2 usage/input error (no overlap, missing column, NaN/inf, non-monotonic x).

Examples:
  python3 scripts/validation_compare.py --ref tests/data/validation/sd7003_re100k_lift.csv \
      --sim run/polar.csv --x alpha_deg --y cl --out results/val/sd7003_cl.png
  python3 scripts/validation_compare.py --self-test
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

EXIT_INPUT_ERROR = 2
SELF_TEST_TOL = 1e-12  # numerical tolerance for exactly linear synthetic data


def load_columns(path, xname, yname):
    """Return (x, y) sorted by x from a CSV with '#' comments. Raises ValueError on bad input."""
    with open(path, newline="") as fh:
        rows = [r for r in csv.reader(line for line in fh if line.strip() and not line.startswith("#"))]
    if not rows:
        raise ValueError(f"{path}: no data rows")
    header = [h.strip() for h in rows[0]]
    for name in (xname, yname):
        if name not in header:
            raise ValueError(f"{path}: column '{name}' not found; columns are {header}")
    ix, iy = header.index(xname), header.index(yname)
    try:
        data = np.array([[float(r[ix]), float(r[iy])] for r in rows[1:]])
    except (ValueError, IndexError) as exc:
        raise ValueError(f"{path}: non-numeric or short row ({exc})") from exc
    if data.size == 0 or not np.all(np.isfinite(data)):
        raise ValueError(f"{path}: empty or contains NaN/inf")
    data = data[np.argsort(data[:, 0], kind="stable")]
    if np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(f"{path}: x column '{xname}' has duplicate values")
    return data[:, 0], data[:, 1]


def compare(x_ref, y_ref, x_sim, y_sim):
    """Return dict with n, x_min, x_max, rms, max_abs, max_abs_at_x over the overlapping range."""
    lo, hi = max(x_ref[0], x_sim[0]), min(x_ref[-1], x_sim[-1])
    mask = (x_ref >= lo) & (x_ref <= hi)
    if lo > hi or not np.any(mask):
        raise ValueError(f"no overlap: ref x [{x_ref[0]}, {x_ref[-1]}], sim x [{x_sim[0]}, {x_sim[-1]}]")
    xs = x_ref[mask]
    diff = np.interp(xs, x_sim, y_sim) - y_ref[mask]
    k = int(np.argmax(np.abs(diff)))
    return {
        "n_points": int(mask.sum()),
        "x_min": float(xs[0]),
        "x_max": float(xs[-1]),
        "rms": float(np.sqrt(np.mean(diff**2))),
        "max_abs": float(np.abs(diff[k])),
        "max_abs_at_x": float(xs[k]),
    }


def plot(path, x_ref, y_ref, x_sim, y_sim, xname, yname, label_ref, label_sim):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6, 4.5))
    ax.plot(x_ref, y_ref, "o", color="black", label=label_ref)
    ax.plot(x_sim, y_sim, "-", color="tab:blue", label=label_sim)
    ax.set_xlabel(xname.replace("_deg", " [deg]"))
    ax.set_ylabel(yname)
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def run(args):
    x_ref, y_ref = load_columns(args.ref, args.x, args.y)
    x_sim, y_sim = load_columns(args.sim, args.x_sim or args.x, args.y_sim or args.y)
    res = compare(x_ref, y_ref, x_sim, y_sim)
    res.update({"ref": str(args.ref), "sim": str(args.sim), "x": args.x, "y": args.y})
    print(f"{args.y}({args.x}): n={res['n_points']} range=[{res['x_min']:g}, {res['x_max']:g}] "
          f"RMS={res['rms']:.4g} max|d|={res['max_abs']:.4g} at x={res['max_abs_at_x']:g}")
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        plot(out, x_ref, y_ref, x_sim, y_sim, args.x, args.y, f"ref: {Path(args.ref).name}",
             f"sim: {Path(args.sim).name}")
        out.with_suffix(".json").write_text(json.dumps(res, indent=2, sort_keys=True) + "\n")
    return 0


def self_test():
    """Known-truth checks: constant offset and partial overlap on linear data."""
    x_ref = np.linspace(-4.0, 10.0, 15)
    y_ref = 0.1 * x_ref + 0.3
    x_sim = np.linspace(-2.0, 12.0, 8)  # different grid, overlap [-2, 10]
    y_sim = 0.1 * x_sim + 0.3 + 0.05
    res = compare(x_ref, y_ref, x_sim, y_sim)
    assert abs(res["rms"] - 0.05) < SELF_TEST_TOL, res
    assert abs(res["max_abs"] - 0.05) < SELF_TEST_TOL, res
    assert res["x_min"] == -2.0 and res["x_max"] == 10.0 and res["n_points"] == 13, res
    try:
        compare(x_ref, y_ref, x_ref + 100.0, y_ref)
    except ValueError:
        pass
    else:
        raise AssertionError("expected ValueError for non-overlapping ranges")
    print("self-test OK")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", help="reference CSV")
    ap.add_argument("--sim", help="simulation CSV")
    ap.add_argument("--x", help="x column name, e.g. alpha_deg")
    ap.add_argument("--y", help="y column name, e.g. cl")
    ap.add_argument("--x-sim", help="x column name in sim CSV if different")
    ap.add_argument("--y-sim", help="y column name in sim CSV if different")
    ap.add_argument("--out", help="plot PNG path; summary JSON is written next to it")
    ap.add_argument("--self-test", action="store_true", help="run on synthetic data")
    args = ap.parse_args(argv)
    if args.self_test:
        return self_test()
    if not (args.ref and args.sim and args.x and args.y):
        ap.error("--ref, --sim, --x, --y are required (or use --self-test)")
    try:
        return run(args)
    except (ValueError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return EXIT_INPUT_ERROR


if __name__ == "__main__":
    sys.exit(main())
