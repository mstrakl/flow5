# Overnight report: ideas_for_the_future.md (2026-12-09/10, branch feature/cli)

32 local commits (including this report) on `feature/cli` after `2b76185`, not pushed. Diff: 121 files, +21.3k/−78 lines.
Every new option is off by default. With all options off, results are bit-identical to `2b76185` (evidence in E1).
User documentation is in `meta/doc/viscous_extensions.md`.

## 1. Finished

| Item | What | CLI key (`run-polar --ext`) | GUI |
|---|---|---|---|
| 1 | Sweep correction of the polar lookup (VLM, panels, on-the-fly XFoil, LLT); simple sweep theory | `sweep=1` | dialog, span graphs, 3D overlay |
| 2 | Two-mode decambering (alpha shift + aft flap camber) with Newton, branch detection, hysteresis sweep (up/down) | `decamber=1`, `hysteresis=1` | dialog, span graphs |
| 3 | Ncrit/Tu band: DLR two-value + Mack correlations, Tu presets; band polars `<polar> Ncrit=x` | `ncrit_band=dlr,tu=calm\|…` | dialog, band polars in graphs |
| 4 | BL capture from on-the-fly XFoil (Cf, H, δ*, θ, transition, laminar separation/reattachment, bubble length); generic per-strip 3D overlay + bubble lines | `bl=1`, `--bl-csv` | 3D overlay combo, bubble lines |
| 5 | Wing viscous wake at the tail (Squire–Young θ, Gaussian deficit), η_t per tail strip, optional apply | `tailwake=1[,tailwake_apply=1]` | dialog, overlay |
| 6 | Stall diagnostics: 2D dCl/dα<0 (stall cell), LESP (A0 from strip Cl and camber), Cl margin to Clmax, per-strip clamp flag, per-point summary | `diag=1,lesp_crit=0.2` | overlay (categorical flags), span graphs |
| 8 | Propeller slipstream: actuator disk + slipstream tube coupled into the panel RHS, swirl with vortex core | `--props p.json` (`prop`, `prop_forces`) | dialog table, V/V∞ overlay |
| 9 | Fuselage BL: Thwaites/Mangler + Michel + Head, Squire–Young, base drag; replaces flat-plate fuse drag | `bodybl=1[,bodybl_xtr=x]` | dialog |
| 13 | NeuralFoil C++ port ("medium", MIT) as a fallback for unconverged on-the-fly XFoil strips; `foil surrogate` CLI | `surrogate=1` | dialog |
| 15 | Static aeroelastic twist (torsion beam, root clamped), stiffness from JSON | `--elastic e.json` | dialog |
| §6 | UIUC SD7003/E387 validation set (Re 60k–200k), `scripts/validation_compare.py` | — | — |
| infra | `--strip-csv`; `scripts/flow5cli.sh`, `scripts/gui_screens.sh` (Xvfb screenshots), `scripts/overnight_demo.sh`; `THIRD_PARTY_NOTICES.md` shipped in all 3 packages | | |

**Not implemented** (design, interfaces and effort estimates are in `meta/doc/viscous_roadmap.md`):
- 7: strip-wise IBL/VII
- 10: ML-corrected LLT
- 11: IBL3
- 12: crossflow
- 14: unsteady
- 16: FLOWUnsteady benchmark

Each is weeks to months of research work and can't be finished and validated in one night.

## 2. Worked around, and why

- **No .fl5 change (your decision).**
  - Options live in a `ViscExtOptions` static plus QSettings in the GUI, and in `--ext` on the CLI.
  - Propeller and stiffness inputs are JSON files.
  - Per-strip extension results are runtime-only, so they are lost on save/reload.
- **Ncrit band only for on-the-fly polars.** The upstream polar-mesh lookup ignores Ncrit (it would mix Ncrit values), so interpolated mode is refused with a message (U3).
- **Mutual exclusions** (refused with a message, CLI exit 2):
  - decamber + prop
  - elastic + decamber
  - elastic + prop
- **GUI screenshots.** The offscreen platform has no OpenGL, so screenshots run under a private Xvfb on the host with the container's xcb platform (`scripts/gui_screens.sh`).
  - This caught a real bug: the strip overlay was never drawn (bad `QOpenGLBuffer::size()` check). Fixed, with a pixel-difference test.
- **Merges.**
  - Agents worked in worktrees; I cherry-picked their commits.
  - Automatic conflict resolution lost three closing braces in the test files; all were found by the compiler and fixed in separate commits.
  - Commit 30bbfca also contains an unrelated small `docker/dev.sh`/`docker/README.md` change (passing `FLOW5_TEST_EVIS`), swept in by mistake.
- **Agents were sometimes denied `git commit`.** I committed their work myself (per your OK for this run).
- **No validation data for bubbles or finite wings.** LSB positions (McGranahan & Selig) and finite-wing low-Re polars exist only as plots; nothing was digitised (A5).

## 3. Waiting on your decision (riskiest first; full list in `docs/overnight/assumptions.md`)

1. **Propeller results (A19): do not trust them yet.**
   - On Evis with an illustrative prop (T 8 N, Q 0.4 N.m), Cm rises with α, so the model looks statically unstable.
   - About half of that comes from the V-tail root sitting inside a straight, undeflected jet (a hand estimate agrees).
   - The other half is a swirl pressure couple on the elevator that remains unexplained after adding a vortex core.
   - CDi is flagged `cdi_valid=false`.
   - Decide: deflect the tube by the wing downwash, use BEM loading, and set a trust level before use.
2. **Sweep correction drag convention (A10).** I assumed Cd = Cd_n with no cos factor. Evis CDv goes up 7–9 % with `sweep=1`; with Cd_n·cos Λ it would go down instead.
3. **Upstream bug U1 (A6).** In the T6 viscous loop on multi-wing planes, the tail reads wing 1's virtual twist because `iStation` is never advanced per wing. Not fixed, because a fix changes existing T6 results.
4. **Upstream U2 (A16).** `getZeroLiftAngle` gives −13.5° for the Evis NACA 4412 polars (expected about −4°). This affects the upstream α-driven viscous lookup. Check the 4412 polar data and/or the scan.
5. **A1: persist options/results in .fl5?** That needs a format bump.
6. **A7: `tailwake_apply` does not reach T7 trim or derivatives.** Should η_t be propagated into the stability path?
7. **Medium-risk constants.**
   - Schlichting wake constants from memory (A8).
   - Body BL Squire–Young axisymmetric form and Hoerner base drag from memory; only tested on the fixture fuse (no project has a fuselage) (A17).
   - Decambering hinge at 0.8c (A20).
   - Surrogate confidence threshold 0.5 (A23).
   - Elastic axis at 0.35c (A22).
   - DLR Tu read in percent (A14).
8. **Licences.** UIUC coordinate .dat files have no explicit licence (A4). viiflow and DUST licences are not verified (A3).

## 4. Evidence

| # | What | Result | Where |
|---|---|---|---|
| E1 | Options off vs a pre-run build (2b76185); identical commands, Evis copy: T2 α −4..14, T7-c, `modes` | CSV, JSON (minus timings/paths) and saved .fl5 **byte-identical** | `results/overnight/identity/README.md` |
| E2 | Full test suite on HEAD with `FLOW5_TEST_EVIS` | HEAD b89170a: lib 133/0, gui 13/0 (+2 skip offscreen: the two GL screenshot tests), cli 53/0/0 skip; screenshot tests under Xvfb (`scripts/gui_screens.sh`): pass | `./docker/dev.sh test` |
| E3 | All options on your Evis model (14 cases, all exit 0): table and CL/CD/Cm/spanwise plots; CLI transcript | see summary | `results/overnight/demo/summary.md`, `cl_alpha.png`, `cm_alpha.png`, `cd_alpha.png`, `span_cl_alpha4.png`, `transcript.txt` |
| E4 | GUI screenshots (Xvfb, real render) on Evis α 6 deg on-the-fly: laminar separation + bubble lines, x_tr, LESP, Cl margin, sweep, flags, span graphs, dialog | rendered and pixel-checked in tests | `results/overnight/gui/evis_*.png` |
| E5 | Per-item demos: decambering CL/Cm(α), Ncrit band CD, BL bubble vs span, propeller decomposition, surrogate vs XFoil vs UIUC, elastic twist | plots and tables | `results/overnight/item{2,3,4,8,13,15}/` |
| E6 | Surrogate port vs original NeuralFoil: Cl/Cd/Cm/XTr to 4e-12 relative; RMS vs UIUC similar to XFoil (SD7003 Re 1e5: Cl 0.061 vs 0.051) | lib test + table | `results/overnight/item13/rms_table.md` |

Key numbers on Evis (T2, α = 4°, from E3):

| Case | CL | CD | Cm | Note |
|---|---|---|---|---|
| off | 0.8162 | 0.05870 | −0.0168 | upstream |
| sweep=1 | 0.8162 | 0.05998 | −0.0167 | sweep −18…+42° |
| tailwake+apply | 0.8164 | 0.05870 | −0.0172 | η_t 0.986–1.000 |
| decamber=1 | 0.8204 | 0.05936 | −0.0048 | no hysteresis (polars end at Cl 1.29) |
| elastic (illustrative GJ 20 N.m²) | 0.8147 | 0.05854 | −0.0168 | tip twist −0.034° |
| props (illustrative) | 1.1407 | 0.04420 | +0.3431 | **unreliable, see 3.1** |

## Housekeeping

- **Worktrees.** Agent worktrees and branches `worktree-agent-*` are left in `.claude/worktrees/`. All their work is merged; remove them with `git worktree remove` and delete the branches when you're happy.
- **Untracked.** `STATUS.md` (run log), `results/` and `projects/` are not committed.
- **Not checked by hand.** The interactive GUI on a real desktop: the Evis 3D view in the screenshots is cropped at the left edge (camera only).
