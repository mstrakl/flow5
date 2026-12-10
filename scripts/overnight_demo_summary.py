#!/usr/bin/env python3
"""Summary of scripts/overnight_demo.sh: reads <raw>, writes summary.json, summary.md, transcript.txt and plots to <out>.

Usage: overnight_demo_summary.py --raw <dir> --out <dir> --commit <hash> [--plane <name>] [--polar <name>]
Needs matplotlib (host python3). The coefficients are those of the CLI csv (wind axes, polar reference
dimensions; Cm about the polar CoG, nose up), so see the conventions string in any run json.
"""
import argparse
import csv
import json
import math
import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ALPHA_REF_DEG = 4.0  # alpha of the comparison table; nearest available point is used (ties: lower)

# run-polar case -> (label, reference case, plot group)
CASES = [
    ("off", "off (upstream)", None),
    ("sweep", "sweep=1", "off"),
    ("diag", "diag=1", "off"),
    ("tailwake", "tailwake=1,apply=1", "off"),
    ("decamber", "decamber=1", "off"),
    ("decamber_hyst", "decamber=1,hysteresis=1 (up)", "off"),
    ("elastic", "elastic=1", "off"),
    ("props", "--props", "off"),
    ("bodybl", "bodybl=1", "off"),
    ("sweep_diag", "sweep+diag", "off"),
    ("combined", "sweep+diag+tailwake(+apply)", "off"),
    ("otf_off", "OTF T2-OTF (off)", None),
    ("otf_bl", "OTF bl=1", "otf_off"),
    ("otf_band", "OTF ncrit_band=dlr,tu=calm", "otf_off"),
]
FLAG_BITS = {"clamped": 1, "stall_cell": 2, "le_stall": 4, "sweep": 8, "bl": 16, "cl_margin": 32, "decambered": 64}


def fnum(s):
    try:
        v = float(s)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def read_csv(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def nearest(rows, alpha):
    """rows of the nearest alpha_deg (ties: lower alpha), as a list; empty if no rows."""
    vals = sorted({fnum(r["alpha_deg"]) for r in rows if fnum(r["alpha_deg"]) is not None})
    if not vals:
        return []
    a = min(vals, key=lambda v: (abs(v - alpha), v))
    return [r for r in rows if fnum(r["alpha_deg"]) == a]


def up_rows(rows):
    return [r for r in rows if r.get("branch", "up") in ("up", "")]


def coeffs(rows, alpha):
    """CL, CD, Cm and the alpha used, at the point nearest to alpha."""
    pt = nearest(up_rows(rows), alpha)
    if not pt:
        return None
    r = pt[0]
    return {"alpha_deg": fnum(r["alpha_deg"]), "CL": fnum(r["CL"]), "CD": fnum(r["CD"]), "Cm": fnum(r["Cm"])}


def stats(vals):
    v = [x for x in vals if x is not None]
    return (min(v), max(v)) if v else None


def fmt(v, n=4):
    return "-" if v is None else f"{v:.{n}f}"


def fmt_rng(rng, n=3):
    return "-" if rng is None else f"{rng[0]:.{n}f}..{rng[1]:.{n}f}"


def key_numbers(case, strips, csvrows, alpha):
    """Item specific numbers from the strip CSV at the alpha nearest to ALPHA_REF_DEG (case alpha for OTF)."""
    rows = nearest(up_rows(strips), alpha)
    out = {}
    if not rows:
        return out
    flags = [int(fnum(r["flags"]) or 0) for r in rows]
    out["n_strips"] = len(rows)
    if "sweep" in case or case == "combined":
        out["n_sweep_corrected"] = sum(1 for f in flags if f & FLAG_BITS["sweep"])
        out["max_abs_sweep_deg"] = max((abs(fnum(r["sweep_deg"]) or 0) for r in rows), default=None)
    if "diag" in case or case == "combined":
        out["n_flagged_strips"] = sum(1 for f in flags if f)
        out["n_stall_cell"] = sum(1 for f in flags if f & FLAG_BITS["stall_cell"])
        out["n_le_stall"] = sum(1 for f in flags if f & FLAG_BITS["le_stall"])
        out["n_cl_margin"] = sum(1 for f in flags if f & FLAG_BITS["cl_margin"])
        lesp = stats([fnum(r["lesp"]) for r in rows])
        out["lesp_range"] = lesp
    if case in ("tailwake", "combined"):
        eta = [fnum(r["eta_t"]) for r in rows if fnum(r["eta_t"])]
        out["eta_t_range"] = stats(eta)
        out["n_strips_eta_t"] = len(eta)
    if case == "elastic":
        tw = [(abs(fnum(r["y_m"]) or 0), fnum(r["elastic_twist_deg"]), r["wing"]) for r in rows if r["wing"] == rows[0]["wing"]]
        if tw:
            tip = max(tw, key=lambda t: t[0])
            out["tip_twist_deg"] = tip[1]
            out["tip_wing"] = tip[2]
        out["tip_deflection_m"] = max((fnum(r["bend_defl_m"]) for r in rows if fnum(r["bend_defl_m"]) is not None),
                                      key=abs, default=None)
    if case == "props":
        vr = [fnum(r["v_ratio"]) for r in rows]
        out["v_ratio_max"] = max((v for v in vr if v is not None), default=None)
    if case.startswith("decamber"):
        d1 = [abs(fnum(r["decamber1_deg"])) for r in rows if fnum(r["decamber1_deg"]) is not None]
        d2 = [abs(fnum(r["decamber2_deg"])) for r in rows if fnum(r["decamber2_deg"]) is not None]
        out["max_abs_delta1_deg"] = max(d1, default=None)
        out["max_abs_delta2_deg"] = max(d2, default=None)
        out["n_decambered"] = sum(1 for f in flags if f & FLAG_BITS["decambered"])
        if case == "decamber_hyst":
            branches = {}
            for r in strips:
                branches.setdefault(r.get("branch", ""), set()).add(r["alpha_deg"])
            out["branches"] = {k: len(v) for k, v in branches.items()}
            up = {r["alpha_deg"]: fnum(r["CL"]) for r in csvrows if r.get("branch") == "up"}
            dn = {r["alpha_deg"]: fnum(r["CL"]) for r in csvrows if r.get("branch") == "down"}
            diffs = [abs(up[a] - dn[a]) for a in up if a in dn and up[a] is not None and dn[a] is not None]
            out["max_abs_CL_up_minus_down"] = max(diffs, default=None)
    if case == "otf_bl":
        out["xtr_top_range"] = stats([fnum(r["xtr_top"]) for r in rows])
        out["xsep_top_range"] = stats([fnum(r["xsep_top"]) for r in rows])
        out["xsep_bot_range"] = stats([fnum(r["xsep_bot"]) for r in rows])
        out["n_bl_captured"] = sum(1 for f in flags if f & FLAG_BITS["bl"])
        out["n_bubble_top"] = sum(1 for r in rows if (fnum(r["bubble_len_top"]) or 0) > 0)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--commit", required=True)
    ap.add_argument("--plane", default="Evis_Mk2_0.41")
    ap.add_argument("--polar", default="T2-TriUniform-ThinSurf")
    a = ap.parse_args()
    title_id = f"{a.plane} / {a.polar} / flow5 {a.commit}"

    data = {}
    for name, label, ref in CASES:
        p = os.path.join(a.raw, name)
        js = read_json(p + ".json")
        exit_s = ""
        try:
            exit_s = open(p + ".exit").read().strip()
        except OSError:
            pass
        task = js.get("task") or {}
        msgs = task.get("messages", []) if isinstance(task, dict) else []
        data[name] = {
            "label": label, "ref": ref, "exit": int(exit_s) if exit_s.isdigit() else None,
            "elapsed_s": js.get("elapsed_s"), "ok": js.get("ok"),
            "n_warnings": len(js.get("warnings") or []), "n_task_messages": len(msgs),
            "task_messages_head": [m for m in msgs if "clamped" not in m][:5],
            "values": js.get("values"), "ext": js.get("ext"),
            "csv": read_csv(p + ".csv"), "strips": read_csv(p + "_strips.csv"),
        }
    if any(d["exit"] != 0 for d in data.values()):
        print("WARNING: failed cases:", [n for n, d in data.items() if d["exit"] != 0], file=sys.stderr)

    rows_out = []
    for name, label, ref in CASES:
        d = data[name]
        is_otf = name.startswith("otf")
        alpha_ref = ALPHA_REF_DEG
        c = coeffs(d["csv"], alpha_ref)
        base = coeffs(data[ref]["csv"], c["alpha_deg"]) if (ref and c) else None
        if c and base and base["alpha_deg"] != c["alpha_deg"]:
            base = None
        r = {"case": name, "label": label, "exit": d["exit"], "elapsed_s": d["elapsed_s"],
             "n_warnings": d["n_warnings"], "n_task_messages": d["n_task_messages"],
             "alpha_deg": c["alpha_deg"] if c else None, "CL": c and c["CL"], "CD": c and c["CD"], "Cm": c and c["Cm"],
             "dCL": None, "dCD": None, "dCm": None}
        if c and base:
            for k in ("CL", "CD", "Cm"):
                if c[k] is not None and base[k] is not None:
                    r["d" + k] = c[k] - base[k]
        if c:
            r["key"] = key_numbers(name, data[name]["strips"], data[name]["csv"], c["alpha_deg"])
        else:
            r["key"] = {}
        if name == "bodybl":
            offrows = {x["alpha_deg"]: x for x in data["off"]["csv"]}
            diffs = [abs(fnum(x["CL"]) - fnum(offrows[x["alpha_deg"]]["CL"])) for x in data[name]["csv"] if x["alpha_deg"] in offrows]
            logtxt = ""
            try:
                logtxt = open(os.path.join(a.raw, "bodybl.log")).read()
            except OSError:
                pass
            r["key"]["max_abs_dCL_all_alpha"] = max(diffs, default=None)
            r["key"]["log_lines_with_bodybl"] = [l.strip() for l in logtxt.splitlines() if re.search(r"body ?bl|body boundary", l, re.I)][:3]
        if name == "otf_band":
            pt = nearest(d["csv"], alpha_ref)
            if pt and "CD_lo" in pt[0]:
                r["key"]["CD_band"] = [fnum(pt[0]["CD_lo"]), fnum(pt[0]["CD_hi"])]
                r["key"]["CL_band"] = [fnum(pt[0]["CL_lo"]), fnum(pt[0]["CL_hi"])]
                r["key"]["Cm_band"] = [fnum(pt[0]["Cm_lo"]), fnum(pt[0]["Cm_hi"])]
        rows_out.append(r)

    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump({"commit": a.commit, "plane": a.plane, "polar": a.polar, "alpha_ref_deg": ALPHA_REF_DEG,
                   "cases": rows_out}, f, indent=1)

    # ---- summary.md
    L = [f"Demo of the viscous extension options: {title_id}. Coefficients at alpha nearest {ALPHA_REF_DEG:g} deg "
         "(ties: lower); d = on - reference (off for the interpolated T2 cases, T2-OTF off for the OTF cases).", "",
         "| case | exit | t (s) | warn | alpha (deg) | CL | CD | Cm | dCL | dCD | dCm | key numbers |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]

    def keytxt(k):
        parts = []
        for key, v in k.items():
            if isinstance(v, (list, tuple)) and len(v) == 2 and all(isinstance(x, (int, float)) or x is None for x in v):
                parts.append(f"{key} {fmt_rng(v, 4)}")
            elif isinstance(v, float):
                parts.append(f"{key} {v:.4g}")
            elif isinstance(v, list):
                parts.append(f"{key} {v}")
            elif isinstance(v, dict):
                parts.append(f"{key} {v}")
            elif v is not None:
                parts.append(f"{key} {v}")
        return "; ".join(parts)

    for r in rows_out:
        L.append(f"| {r['label']} | {r['exit']} | {r['elapsed_s']} | {r['n_warnings']}+{r['n_task_messages']} | "
                 f"{fmt(r['alpha_deg'], 0) if r['alpha_deg'] is not None else '-'} | {fmt(r['CL'])} | {fmt(r['CD'], 5)} | {fmt(r['Cm'])} | "
                 f"{fmt(r['dCL'])} | {fmt(r['dCD'], 5)} | {fmt(r['dCm'])} | {keytxt(r['key'])} |")
    L += ["", "warn = op-point warnings in the json (viscous clamps etc.) + task log messages; elapsed = CLI wall time, 8 threads."]
    with open(os.path.join(a.out, "summary.md"), "w") as f:
        f.write("\n".join(L) + "\n")

    # ---- plots
    colors = plt.get_cmap("tab20").colors
    cidx = {n: colors[i % 20] for i, (n, _, _) in enumerate(CASES)}

    def curve(name, key, branch_up=True):
        rows = up_rows(data[name]["csv"]) if branch_up else data[name]["csv"]
        pts = sorted((fnum(r["alpha_deg"]), fnum(r[key])) for r in rows if fnum(r["alpha_deg"]) is not None and fnum(r[key]) is not None)
        return [p[0] for p in pts], [p[1] for p in pts]

    def overlay(key, ylabel, fname, otf_sep=True):
        fig, axs = plt.subplots(1, 2, figsize=(13, 5), sharey=False)
        for ax, group in zip(axs, ("interpolated T2", "on-the-fly XFoil clone T2-OTF")):
            for name, label, ref in CASES:
                is_otf = name.startswith("otf")
                if is_otf != (group != "interpolated T2"):
                    continue
                x, y = curve(name, key)
                if x:
                    ax.plot(x, y, marker="o", ms=3, lw=1.3, color=cidx[name], label=label,
                            ls="--" if name in ("elastic",) else "-")
            ax.set_xlabel("angle of attack alpha (deg)")
            ax.set_ylabel(ylabel)
            ax.set_title(group)
            ax.grid(alpha=0.3)
            ax.legend(fontsize=7)
        fig.suptitle(f"{ylabel} vs alpha, {title_id}", fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, fname), dpi=130)
        plt.close(fig)

    overlay("CL", "lift coefficient CL (-)", "cl_alpha.png")
    overlay("Cm", "pitching moment coefficient Cm (-, about polar CoG, nose up)", "cm_alpha.png")
    overlay("CD", "drag coefficient CD (-)", "cd_alpha.png")

    fig, ax = plt.subplots(figsize=(8, 5))
    for name in ("off", "sweep", "props", "elastic"):
        rows = nearest(up_rows(data[name]["strips"]), ALPHA_REF_DEG)
        if not rows:
            continue
        wing = rows[0]["wing"]
        pts = sorted((fnum(r["y_m"]), fnum(r["Cl"])) for r in rows if r["wing"] == wing)
        ax.plot([p[0] for p in pts], [p[1] for p in pts], marker=".", color=cidx[name], label=f"{data[name]['label']} ({wing})")
    ax.set_xlabel("spanwise position y (m)")
    ax.set_ylabel("section lift coefficient Cl (-)")
    ax.set_title(f"Spanwise Cl at alpha {ALPHA_REF_DEG:g} deg, {title_id}", fontsize=9)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "span_cl_alpha4.png"), dpi=130)
    plt.close(fig)

    # ---- transcript: commands and first json line (<= 300 chars) and stderr warnings of 4 representative runs
    cmds = {}
    try:
        for line in open(os.path.join(a.raw, "transcript_cmds.txt")):
            m = re.search(r"--save (\S+)\.fl5", line)
            if m:
                cmds[m.group(1)] = line.rstrip()
    except OSError:
        pass
    T = [f"# flow5 overnight demo transcript, commit {a.commit}; model {a.plane}, polar {a.polar}",
         "# <tree> = the pinned build worktree; inputs are copies in the work dir, never projects/", ""]
    for name in ("off", "sweep_diag", "otf_bl", "props"):
        T.append(f"## {name}")
        T.append(cmds.get(name, "(command not found)"))
        try:
            first = open(os.path.join(a.raw, name + ".json")).readline().rstrip("\n")
        except OSError:
            first = ""
        T.append("stdout (json, first 300 chars): " + first[:300])
        try:
            errs = [l.rstrip() for l in open(os.path.join(a.raw, name + ".err"))]
        except OSError:
            errs = []
        w = [l for l in errs if re.search(r"warn", l, re.I)]
        T.append(f"stderr: {len(errs)} lines, {len(w)} with 'warning'")
        T += ["  " + l[:300] for l in (w or errs)[:8]]
        T.append("")
    with open(os.path.join(a.out, "transcript.txt"), "w") as f:
        f.write("\n".join(T) + "\n")
    print(open(os.path.join(a.out, "summary.md")).read())


if __name__ == "__main__":
    main()
