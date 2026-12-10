# Viscous extensions (opt-in)

Optional corrections and diagnostics for the viscous plane analyses (VLM, panel and LLT methods) of the Axis fork:
sweep correction, two-mode decambering, Ncrit/Tu band, boundary layer visualisation, tail wake, stall diagnostics,
propeller slipstream, body boundary layer, polar surrogate and static aeroelastic twist.

- **Opt-in.** Every extension is off by default. With all of them off the results are those of upstream flow5, bit for
  bit, except for the two upstream bug fixes U1 and U2, which are always on (`meta/doc/upstream_fixes.md`). The bit
  identity was verified on 7e77952 (`results/overnight/identity/README.md`), before the options were stored in the
  project and before U1/U2; not re-run since. See *Defaults and recommended settings*.
- **Stored with the plane polar in the .fl5 project** (and in the polar XML, see Storage). Each plane polar has its own options,
  including the propellers and the wing stiffness tables; the analyses of the polar use them. They are written in a
  versioned block appended at the end of the .fl5 file, only if a polar has options other than the defaults or an
  operating point has extension results: a project without extensions is byte-identical to that of upstream flow5,
  and upstream flow5 opens a project with the block (it ignores it). Format: `flow5-io-lib/api/fl5forkblock.h`.
- **Strip results are saved with the operating points** (when the operating points are saved), in the same block:
  all per-strip results (including the captured boundary layers), the aeroelastic summary and the body boundary layer.
  A block that cannot be read, or results that no longer match their operating point, are skipped with a warning in
  the log; the project itself always loads.

## How the options are set

- **GUI**: menu *Analysis* (plane module) -> *Viscous extensions...*. The dialog shows the options of the current
  plane polar; OK applies them to that polar (the project is then modified). The last used options are also kept in
  the application settings and are the starting values of polars defined afterwards (duplicates and edited polars
  keep their own options). If the polar has results and its options change, OK asks before deleting them; the dialog
  title names the polar. Without a current polar, OK only keeps them as the last used options.
  *Restore defaults* turns every extension off.
- **CLI** (`flow5-cli run-polar`; `flow5-cli --help` lists all options):
  - The run starts from the options stored with the polar (the GUI settings are not used). `--ext key=value[,...]`
    (keys of the table below) changes only the keys it lists; `--ext-clear` starts from all off (upstream results).
    The effective options are written into the polar, so `--save` stores them. The JSON output has an `"ext"` entry
    with all the options whenever they differ from the defaults, and `"ext_source"` = `polar`, `command line` or
    `polar+command line`. Conflict messages name the options that come from the stored polar. `flow5-cli info` shows
    `ext`, `ext_propellers`, `ext_elastic_wings`.
  - `--props <file.json>`: propellers of item 8, replace the stored ones; turns the slipstream on.
  - `--elastic <structure.json>`: wing stiffness of item 15, replaces the stored one; turns the aeroelastic twist on.
  - `--strip-csv <file.csv>`: one row per (point, wing, strip) with the span distribution and the extension columns.
  - `--bl-csv <file.csv>`: the boundary layers captured with `bl=1` (item 4).
  - `flow5-cli foil surrogate ...`: NeuralFoil polar of a foil, optionally against XFoil (item 13).

An unknown key or an invalid value is refused with a message that names it and the allowed values (CLI exit code 2).
Boolean values: `1/0`, `true/false`, `on/off`.

### Storage

- Per plane polar: `PlanePolar::viscExt()` (`ViscExtOptions`, propellers and elastic tables included).
- .fl5: fork block at the end of the file, magic `FL5AXFK1`, versioned (`flow5-io-lib/api/fl5forkblock.h`). Written only
  if a polar has non-default options or an operating point has extension results; upstream flow5 ignores it; old files
  load with everything off. Unmatched or corrupt records are skipped with a log line.
- Polar XML: `<Viscous_Extensions>` with `<Options>` (key=value text), `<Propellers>` and `<Elastic_Model>` (JSON text);
  the elastic file path is not kept in the XML.
- Operating points: per-strip results (`StripExt`, boundary layers included), the aeroelastic and body BL summaries are
  saved with them (only when operating points are saved) and restored on load.
- Option numbers are parsed locale-independently (decimal point, whatever `LC_NUMERIC` is).

### Key table

Effect on results: yes = changes the forces, moments or drag of the stored operating points; no = output, extra
points or extra polars only. Keys and value ranges are those of `ViscExtOptions::fromKeyValues`
(`flow5-lib/objects3d/analysis3d/viscext.cpp`).

| Key | Values | Default | Item | Effect on results | Compatible modes |
|---|---|---|---|---|---|
| `sweep` | bool | 0 | 1 Sweep correction | yes | viscous VLM/panel polars; LLT (library, GUI); the CLI run-polar refuses LLT polars |
| `decamber` | integer 0 or 1: 0 = upstream virtual twist loop, 1 = two-mode decambering with Newton | 0 | 2 Decambering | yes | viscous T1, T2, T6 (T7 and others: not applied); not with `prop`, `elastic` |
| `hysteresis` | bool; CLI run-polar only: values up, then down on a copy "<polar> down" | 0 | 2 Decambering (hysteresis sweep, listed as item 6) | no (extra points on the copy) | CLI only; meaningful with `decamber=1` |
| `bl` | bool | 0 | 4 BL visualisation | no | viscous polars with XFoil on the fly; not LLT |
| `tailwake` | bool, eta_t output only | 0 | 5 Tail wake | no | viscous analyses; not LLT |
| `tailwake_apply` | bool, scale the elevator forces by eta_t; needs `tailwake=1` | 0 | 5 Tail wake | yes | as `tailwake` |
| `diag` | bool | 0 | 6 Stall diagnostics | no | viscous polars (interpolated or XFoil on the fly); not LLT |
| `lesp_crit` | number > 0 | 0.2 | 6 Stall diagnostics | no (flag threshold only) | with `diag=1` |
| `ncrit_band` | `off`, `dlr` | `off` | 3 Ncrit/Tu band | no for the nominal polar; adds two band polars | viscous T1 to T7 polars with XFoil on the fly; refused for interpolated, inviscid, LLT and external polars |
| `tu` | percent > 0, or `tunnel` (0.05), `calm` (0.1), `thermal` (0.5), `propwash` (2) | 0.1 (`calm`) | 3 Ncrit/Tu band | no | with `ncrit_band=dlr` |
| `prop` | bool; needs propellers (CLI `--props`, which also sets it) | 0 | 8 Propeller slipstream (**experimental**) | yes | T1 to T5, quad or uniform-triangle panels, no vorton wake; not with `decamber`, `elastic`; not LLT |
| `prop_forces` | bool, add thrust and torque to the forces | 0 | 8 Propeller slipstream | yes | with `prop=1` |
| `bodybl` | bool | 0 | 9 Body BL | yes (fuselage drag) | viscous polars with *Include fuselage drag* |
| `bodybl_xtr` | number 0 to 1; forced transition x/L, 0 = Michel's criterion | 0 | 9 Body BL | yes (with `bodybl=1`) | with `bodybl=1` |
| `elastic` | bool; needs the structure file (CLI `--elastic`, which also sets it) | 0 | 15 Static aeroelastic twist | yes | T1, T2, T3; VLM, quad panels, uniform triangles; not with `decamber`, `prop` |
| `surrogate` | bool | 0 | 13 Polar surrogate | yes, only where XFoil on the fly does not converge on a strip | viscous polars with XFoil on the fly; not interpolated polars or LLT |

### Mutual exclusions

| Combination | Refused by | Reason |
|---|---|---|
| `decamber=1` with `prop=1` / `--props` | `fromKeyValues` (when `prop` is a key), CLI run-polar (exit 2); the library task warns and does not decamber if both are set | both re-solve the linear system with their own onset field; the decambering's 3D evaluations ignore the slipstream |
| `elastic=1` / `--elastic` with `decamber=1` or with `prop=1` / `--props` | CLI run-polar (exit 2); the task aborts with a message | their loops re-solve the panel system after the aeroelastic loop and would discard its twist |
| `elastic=1` with T4 to T8 or the linear triangle method | CLI run-polar; GUI runs rigid with a warning | not implemented |
| `ncrit_band=dlr` with interpolated, inviscid, LLT or external polars | CLI (exit 1), GUI (log message, polar run without the band) | the interpolated lookups ignore the foil polars' Ncrit |
| `prop=1`/`prop_forces=1` without propellers, `elastic=1` without a structure file | CLI run-polar (exit 2) | no input |

## Defaults and recommended settings

### What is on without the user doing anything (checked 2026-12-10)

| Where | Default | Notes |
|---|---|---|
| Library (`ViscExtOptions`) | all off | `tu` = 0.1 %, `lesp_crit` = 0.2 and `bodybl_xtr` = 0 are used only when their item is on |
| CLI `run-polar` | the options stored with the polar; all off for a polar without stored options | `--ext-clear` forces all off; the JSON `"ext"` entry shows the effective options |
| Project load (.fl5, polar XML) | the stored options; all off for files without them | old files and upstream files load with all off |
| GUI, new plane polar | **the last used options**, kept in the application settings across sessions | one log line names them; *Restore defaults* in the dialog turns all off. An option switched on once (e.g. `prop`, `surrogate`) is also on for every polar defined later, in any project, until switched off |
| Upstream fixes U1, U2 | **always on**, no setting | U1: T6 viscous loop, second and later wings, own virtual twist. U2: zero-lift angle from the crossing nearest alpha = 0. Change results against upstream flow5; `meta/doc/upstream_fixes.md` |
| Log messages | always | EXPERIMENTAL banner with `prop`; T7 note with `tailwake_apply`; note when `bodybl` cannot be applied. No effect on numbers |

Recommended change (not implemented, owner decision): new GUI polars start with all extensions off, as the library
and the CLI; the last used options are offered in the dialog instead of applied silently. Trade-off: the options must
be re-selected for each new polar.

### Recommended settings by purpose

Recommendations by the maturity of each item (validation sections below); they are not defaults.

| Purpose | Settings | Why |
|---|---|---|
| Comparison with upstream flow5, regression runs | all off (`--ext-clear`) | upstream results (apart from U1, U2) |
| Routine design polars | `diag=1`, `tailwake=1`; `sweep=1` if a lifting surface has \|Lambda\| > about 10 deg | `diag` and `tailwake` (without apply) are output only; `sweep` is standard simple sweep theory with the approved conventions (Evis: CDv +7 to 9 %) |
| On-the-fly XFoil polars at low Re (tips, tails, Re < about 1e5) | add `surrogate=1` | changes only points XFoil does not converge on, otherwise discarded; each such strip is flagged with its confidence (>= 0.5) |
| Transition sensitivity | `ncrit_band=dlr`, `tu=` the expected condition (`calm`, `thermal`, ...) | adds two band polars; no effect on the nominal polar; 3 runs |
| Laminar bubbles, transition location | `bl=1` (XFoil on the fly) | output only; memory grows with the number of strips and points |
| Near and past stall (CLmax, hysteresis) | `decamber=1`, `hysteresis=1`, with `diag=1` | validated on synthetic polars only; needs foil polars with a post-stall branch (the Evis polars end at Cl 1.29); results near stall are indicative |
| Fuselage profile drag | `bodybl=1` (planes with a fuselage and *Include fuselage drag*) | validated on the flat-plate limit and a spheroid only; compare with the flat-plate value before trusting it |
| Wing twist under load | `--elastic` with measured or computed stiffness | the beam model is verified analytically; results only as good as the GJ, EI and x_ea tables |

Keep off unless studying the effect itself:

| Setting | Reason |
|---|---|
| `tailwake_apply=1` | wake constants from memory (+-10 to 20 % in the deficit), not in the T7 derivatives, neutral point or modes |
| `prop=1`, `prop_forces=1`, `--props` | **experimental**: Cm with swirl not explained, CDi invalid; trends only, not for design or stability decisions |

## Per-strip results

The extensions add per-strip results to the span distributions of the operating points (`SpanDistribs::m_Ext`,
`StripExt` in `flow5-lib/api/viscext.h`): local sweep (deg), Reynolds number normal to the quarter-chord line,
2D lift slope dCl/dalpha (1/deg), leading edge suction parameter LESP, tail dynamic pressure ratio eta_t, decambering angles
delta1 and delta2 (deg), and a bitmask of flags (1 clamped polar lookup, 2 stall cell, 4 leading edge stall, 8 sweep corrected,
16 BL captured, 32 small Cl margin, 64 decambered, 128 surrogate used).

- They are saved with the operating points in the .fl5 fork block (see the top of this page).
- GUI: 3D view *Strip overlay* (see item 4); span-distribution graph variables *Local sweep (deg)*, *Reynolds normal to c/4*,
  *2D dCl/dalpha (1/deg)*, *LESP*, *Tail dyn. pressure ratio eta_t*, *Cl margin to 2D Clmax*, *Stall flags (bitmask)*,
  *Slipstream speed ratio V/Vinf*, *Decambering delta1 (deg)*, *Decambering delta2 (deg)*; the curves are empty when no
  extension computed them.
- CLI: `run-polar ... --strip-csv <file.csv>` writes one row per (operating point, wing, strip) with the polar's
  variable, wing name, strip index, `y_m`, `chord_m`, `Re`, `Cl`, `ICd`, `PCd`, `XTrTop`, `XTrBot` (fractions of the
  chord), `VTwist_deg`, `converged`, then `sweep_deg`, `re_normal`, `dclda2d` (1/deg), `lesp`, `cl_margin`, `eta_t`, `v_ratio`
  (item 8), `flags`, then the BL columns of item 4, then `decamber1_deg`, `decamber2_deg` (item 2), and `branch` with
  `hysteresis=1`.
  The extension columns are empty cells when not computed. `converged` is `SpanDistribs::m_bConverged` as upstream
  sets it: meaningful for on-the-fly XFoil polars only; with interpolated foil polars it stays 0 for every strip.

## 1 Sweep correction

Option `sweep` (CLI `--ext sweep=1`; GUI *Viscous extensions...*). Off: upstream results, bit for bit.

The 2D polar lookups of a strip are made for the section normal to the strip's quarter-chord line (simple sweep theory),
so that swept wings (flying wings, sailplanes) are not looked up as if they were unswept.

### Definitions (owner-approved 2026-12-09)

- **Lambda**: local quarter-chord sweep of the strip: angle between the strip's c/4 line and the spanwise direction,
  measured in the plane containing x and the spanwise direction (the segment is projected on that plane, so dihedral does
  not count as sweep). Positive aft. The corrections use |Lambda|.
  - VLM/panel strips: c/4 points at the strip's two sides (from the surface corner points, `Surface::getPanel`);
    spanwise direction = the y-z direction of that segment.
  - LLT: between the neighbouring LLT stations, Lambda = atan(d(offset + c/4)/dy) (central difference, one-sided at
    the outermost stations). The LLT works on the planform, there is no dihedral.
- Streamwise chord c and streamwise Re = QInf c / nu are kept for everything that is not a polar lookup (`SpanDistribs::m_Re`
  stays the streamwise Re).
- Normal section: Re_n = Re cos(L); Cl_n = Cl / cos^2(L) (Cl-driven lookups); alpha_n = alpha_0n + (alpha - alpha_0) / cos(L)
  (alpha-driven lookups; alpha_0n is the zero-lift angle at Re_n); back-conversion Cl = Cl_n cos^2(L).
- Cd = Cd_n (profile drag unscaled), XTrTop/XTrBot = values of the normal section (owner decision 2026-12-10). See the
  alternatives below.
- |Lambda| < 1e-6 rad: the code path is skipped, the lookup is the uncorrected one (identity, no floating noise).
- |Lambda| > 60 deg (`sweepcorrection::MAX_SWEEP_DEG`, ASSUMPTION): clamped to 60 deg, the strip's `Clamped` flag is set
  and a message is written to the task log.

### Where it is applied

| Site | Change |
|---|---|
| `PlaneTask::computeViscousDrag`, Cl-driven | Cd, XTr looked up at (Re_n, Cl_n) |
| `PlaneTask::computeViscousDrag`, alpha-driven | looked up at (Re_n, alpha_n) |
| `PlaneTask::updateVirtualTwist` | Cl_visc = cos^2(L) Cl(Re_n, alpha_n) |
| `PlaneTask::computeSurfaceDragOTF` (on-the-fly XFoil) | XFoil run at Re_n and Cl_n; Cd, XTr taken as they come |
| `LLTTask` (iterate, computeWing, alphaLoop) | `LLTTask::lookup`: Cl, Cd, XTr, Cm, XCp at (Re_n, alpha_n); Cl back-converted |

Per-strip results (`StripExt`, strip CSV columns `sweep_deg`, `re_normal`, `flags`): signed sweep used (after clamping),
Re_n, flags `SweepCorrected` (8) when the correction was applied and `Clamped` (1) when Lambda was clamped. For unswept
strips with the option on: sweep 0, Re_n = Re, no flag. The values are written by the drag step (`computeViscousDrag`,
on-the-fly, LLT); analyses without viscous lookups (inviscid polars) leave them empty.

### Effective angle in the viscous loop

In the alpha-driven branches the VLM strip Cl is converted to an effective angle. Upstream uses alpha_eff = alpha_0 +
Cl/(2 pi). With sweep the inviscid lift slope of the strip is 2 pi cos(L), so the effective angle is alpha_0 + Cl/(2 pi cos L)
(`SweepSection::angleFromLift_deg`); then alpha_n = alpha_0n + (alpha_eff - alpha_0)/cos L gives Cl_n = Cl/cos^2 L in the
linear range, and the correction is the identity on the lift there (the virtual twist only reacts to non-linearity).
Applying 1/cos L to Cl/(2 pi) directly would lower the lift by cos L even in the linear range.

### Conventions and assumptions

| Item | Choice | Alternative / risk |
|---|---|---|
| Cd | Cd = Cd_n (independence principle; friction based on the total velocity roughly unchanged). Owner decision 2026-12-10. Consequence: Cd_n is read at the lower Re_n, so CDv of swept strips rises (Evis: +7..9 %) | Cd_n cos L, or Cd_n cos^3 L (normal-velocity scaling: Cd c q_n^2/q^2 style); these reduce the profile drag of swept strips |
| alpha_n | scales the angle from zero lift, alpha_0n at Re_n | alpha/cos L from the chord line: wrong at zero lift for cambered foils |
| Clamp | 60 deg, ASSUMPTION | |
| Cm, XCp (LLT) | normal-section values, not scaled | Cm_n cos^2 L would be the consistent scaling for Cm about the c/4 |
| Outboard side (VLM) | the side farther from y = 0; vertical surfaces: the higher side | sign only, |Lambda| is used |

### Limitations

- Simple sweep theory: no spanwise boundary layer flow, no root/tip effects, no change of transition mechanism
  (cross-flow), no 3D stall delay. The LLT lifting line is on the c/4 locus (known limitation for swept wings).
- The viscous-loop log message for a clamped sweep is written once by `computeViscousDrag`, not in every loop iteration.

### Validation

- `tst_flow5lib`: identity for Lambda < 1e-6 rad, known values for Lambda = +-30 deg, linear-range identity, clamp and flags,
  strip sweep against the surface corner points, LLT sweep for a 30 deg swept synthetic planform.
- `tst_cli` `runPolarSweepViscous` (needs `FLOW5_TEST_EVIS`, a copy of `EvisMk2_v0.43.fl5`): finite results, sweep column,
  Re_n = Re cos(L), flags.
- Option off: `run-polar` T2 alpha 0, 4 CSV byte-identical with and without the code change (see the item report).

## 2 Decambering

Option `decamber` (CLI `--ext decamber=1`; GUI *Viscous extensions...*, *Viscous loop method: Two-mode decambering, Newton*).
`decamber=0` (default): upstream virtual twist loop, results bit for bit those of upstream.

With `decamber=1` each strip gets two decambering angles, solved so that the strip's lift **and** pitching moment match the
foil polars. This gives post-linear Cm (pitching moment and hinge moments from the decambered pressures, used by T6) and
progressive spanwise stall, and exposes multiple solutions near stall.

### Model

Two-mode decambering after Mukherjee & Gopalarathnam (J. Aircraft 43(3), 2006) and the Newton iteration schemes of Paul &
Gopalarathnam (2014). **ASSUMPTION**: neither paper was accessible when this was written (publisher/ResearchGate refused); the
equations below are the standard thin-airfoil two-mode form, not checked against the papers' equation numbers.
The accessible later paper (Hosangadi & Gopalarathnam, arXiv 2006.00107, sec. 4 and 6.4) uses Cl and Cm residuals about c/4,
rotates the panel normals in place and reuses the influence matrix, as done here.

- delta1: rotation of the whole strip chord (the upstream virtual twist), degrees, positive = more lift.
- delta2: rotation of the strip aft of the hinge x_h/c = 0.8 (`decambering::HINGE_XC`, ASSUMPTION), as a plain flap, degrees,
  positive trailing edge down = more lift. Decambering after stall gives delta2 < 0 (and/or delta1 < 0).
- Thin-airfoil flap theory (Katz & Plotkin, *Low-Speed Aerodynamics*, 2nd ed., sec. 5.4; Abbott & von Doenhoff, sec. 8.4),
  theta_h = acos(1 - 2 x_h/c) = 2.214 rad for x_h/c = 0.8, per radian:
  - dCl/d(delta1) = 2 pi, dCm_c4/d(delta1) = 0
  - dCl/d(delta2) = 2 (pi - theta_h + sin theta_h) = 3.455
  - dCm_c4/d(delta2) = -1/2 sin theta_h (1 - cos theta_h) = -0.640
- Effective angle of the strip (as the upstream virtual twist loop, `updateVirtualTwist`): the 3D strip lift without the lift
  of the decambering, as an angle from zero lift:
  alpha_eff = alpha_0 + Cl_3D / a - delta1 - dCl/d(delta2) / (2 pi) delta2, a = 2 pi per radian (2 pi cos(Lambda) with `sweep=1`).
- Residuals per strip: R_Cl = Cl_3D - Cl_2D(alpha_eff, Re), R_Cm = Cm_3D - Cm_2D(alpha_eff, Re). Cl_3D is the strip lift
  coefficient of the far-field force (`inducedForce`, as the upstream loop), Cm_3D the strip pitching moment about its c/4 from
  the panel pressures (`panel3/4ComputeStrips`, `SpanDistribs::m_CmC4`). Cl_2D, Cm_2D are interpolated on the polar mesh
  (`Objects2d::getPlrPointFromAlpha`, variables CL and CM); with `sweep=1` through the same normal-section conversion as the
  other lookups (Cm_2D of the normal section, not scaled, as the LLT).

### How it enters the linear problem

As the upstream virtual twist: the onset velocity of the strip's panels is rotated (delta1 for all panels of the strip, plus
delta2 for the panels whose centroid is aft of x_h/c), which is to first order the boundary condition of panels rotated the
other way. The rotation axis is the strip's span axis (chord x normal), so that the sign is "more lift" on every surface; the
matrix and its LU factorisation are unchanged, one 3D evaluation = one RHS + one back-substitution + far-field forces + Cp.
Strips of surfaces within 60 deg of vertical (fins, |n_z| < 0.5, ASSUMPTION) are not decambered: their Cl (lift) does not
respond to the rotation and the Newton matrix would be singular.

### Newton solver

Unknowns: [delta1; delta2] of all decambered strips together (2n). Jacobian J = J3D - [dCl_2D/dalpha; dCm_2D/dalpha] d(alpha_eff)/d(delta):

- J3D = d[Cl_3D; Cm_3D]/d[delta1; delta2], by forward differences of the full 3D solution (2n + 1 back-substitutions with the
  same LU, step 1 deg). Chosen instead of the Paul & Gopalarathnam diagonal approximation because the strip-to-strip coupling is
  strong: a single strip's lift responds to its own rotation at about 0.01 /deg on the Evis wing, against 0.11 /deg in 2D, so a
  diagonal 2D Jacobian would overshoot by a factor of about 10. The 3D response is linear in delta, so J3D is computed once per
  operating point (T6: new mesh at each point) or once per run (T1/T2: same mesh; recomputed if a solve does not converge).
  Evis (78 strips): 157 solutions, about 10 s.
- 2D slopes: central differences on the polar mesh, +-0.25 deg.
- Damping: largest change 5 deg per step; backtracking line search on |R|_2 (halving to 1/16, Armijo 1e-4); angles bounded
  to +-45 deg. Convergence: max |R_Cl| < 1e-4 and max |R_Cm| < 1e-4; at most 40 iterations. Constants in `decambering.h`.
- Residual history (max(|R_Cl|/1e-4, |R_Cm|/1e-4) per iteration) in the task log and the CLI JSON.

### Start guesses, branches

At each operating point Newton is started from: *continuation* (the previous point's angles, when not all zero), *attached*
(delta = 0), *2D* (delta1 of each strip from its 2D Cl at its attached effective angle) and *stalled* (the same at at least 2 deg
beyond the strip's 2D stall angle). Converged solutions whose strip-integrated CL differ by more than 1e-3 are distinct branches;
the stored operating point is the first converged in the order continuation, attached, 2D, stalled (so a sweep follows its
branch). With more than one distinct branch the log says "the result depends on the start guess" and a task warning is set.
Branch CL and Cm in the reports are strip estimates (sum of strip lifts, and strip Cm_c4 plus lift moment about the CoG along x);
the stored point has the full forces and moments.

### Effective angle and zero-lift angle

`decamber=1` uses the zero-lift angle of the attached branch of the interpolated 2D polar: the sign change of Cl found walking
from alpha = 0 towards zero lift (0.25 deg steps, +-25 deg). Upstream `Objects2d::getZeroLiftAngle` takes the first sign change from
the start of each polar, which on the Evis project picks a negative-stall crossing for NACA 6412/4412 at low Re (alpha_0 = -13.7
deg instead of about -4.4 deg), shifting alpha_eff by about 9 deg. The drag lookup of a decambered strip (alpha-driven branch of
`computeViscousDrag`) uses the stored alpha_eff of the decambering solution.

### Where it is applied

| Analysis | decamber=1 |
|---|---|
| T6 (viscous, viscous loop on) | replaces `updateVirtualTwist` in the viscous loop: one multi-start Newton per point, then single-start continuation at each loop iteration until the angles change by less than the viscous loop precision (speed balancing of adjusted-velocity polars kept) |
| T1, T2 (viscous, no vorton wake) | new loop after the linear solution: Newton at the point's speed; T2: fixed point on the balance speed (relative tolerance 1e-4, 10 iterations) |
| T7 | not affected: trim and derivatives use the linear solution; the viscous drag lookup is unchanged |
| T3-T5, T8, LLT, inviscid | not applied; the task log says so |

Cp, Cm, hinge moments and the span distributions of the stored point are those of the decambered solution. Stability
derivatives of T1/T2 points stay those of the linear solution.

### Hysteresis sweep (item 6)

`run-polar ... --range a b s --ext decamber=1,hysteresis=1`: the values are run in increasing order on the polar, then in
decreasing order on a copy named "<polar> down" (spec copied, saved in the project; refused if it already exists), starting
from the angles of the last up point (continuation). JSON: `"results"` and `"up"` (increasing), `"down"` (decreasing),
`"down_polar"`, `"missing_values_down"`; each point has `"branch"` and, with decambering, `"decamber"`:
`{"branches":[{"start","CL","Cm","converged","distinct","iterations"}], "stored_start", "start_dependent", "residual_history", "clamped_strips"}`.
CSV and strip CSV get a last column `branch` (up/down). Without `hysteresis` the CSV has no branch column.

### Per-strip results

`StripExt::m_Decamber1_deg`, `m_Decamber2_deg` (span graph variables *Decambering delta1 (deg)*, *Decambering delta2 (deg)*;
strip CSV `decamber1_deg`, `decamber2_deg`), flag `Decambered` (64), and `Clamped` (1) when the 2D lookup at the solution was
outside the polar mesh.

### Conventions and assumptions

| Item | Choice | Risk if wrong |
|---|---|---|
| Hinge x_h/c | 0.8 (ASSUMPTION) | changes the split between delta1 and delta2 and the Cm sensitivity (-0.64/rad); CL little affected |
| Model equations | thin-airfoil two-mode form, papers not checked (ASSUMPTION) | formulation details (e.g. Cm reference) may differ from the papers |
| alpha_eff | upstream convention alpha_0 + Cl/(2 pi) - delta terms; alpha_0 of the attached branch | a wrong alpha_0 shifts every strip's operating point |
| 3D Cm | panel pressures about the strip c/4 (inviscid) | coarse chordwise meshes put the load centre aft (Evis: Cm_3D about -0.08 Cl from c/4); the decambering absorbs it as delta2 |
| Fins | not decambered (|n_z| < 0.5) | sideslip post-stall of fins not modelled |
| Clamping | outside the polar mesh the lookup is clamped (flat Cl, Cm): beyond the last polar point there is no stall drop to find | post-stall needs polars computed past Clmax |

### Limitations

- The decambering corrects only the strip-wise lift and moment; drag, transition and Cp shape are not from a boundary layer.
- Results past the polar mesh are clamped (strip flag 1, count in the log and JSON `clamped_strips`).
- Multiple solutions: only the four start guesses are tried; unstable branches are not searched for.
- The decambering angles are saved with the operating points (as all extension results).
- Not combined with the propeller slipstream or the aeroelastic twist (see the exclusion table).

### Validation

- `tst_flow5lib`: thin-airfoil sensitivities (theta_h, 3.455, -0.640); dense solver; synthetic lifting-line wing with a linear polar
  converges back to delta = 0 from a wrong start; synthetic stall polar with a strong drop gives two distinct branches, the
  stalled one with delta1 < 0 and CL below the linear value; fixture plane viscous T1: decamber=0 runs identical and without strip
  results; linear 2D polar keeps CL within 1e-3 of decamber=0; stall polar at alpha 16 lowers CL and gives delta1 < 0.
- `tst_cli`: `runPolarHysteresisShape` (up/down arrays, branch columns, down polar, refusal), `runPolarDecamberViscous`
  (FLOW5_TEST_EVIS; branches, residual history, strip columns).
- Demo on the Evis copy: results/overnight/item2/ (table and figures; see the item report).

## 3 Ncrit/Tu band

The transition of the on-the-fly XFoil calculations uses the e^N criterion with the polar's critical amplification
factor Ncrit. Ncrit depends on the free stream turbulence Tu, which is rarely known in flight. With the band on, the
polar is run three times, at the same operating points: at its own Ncrit (nominal, the unchanged analysis), and at the
low and high Ncrit that a two-value correlation gives for the chosen Tu. At low Reynolds numbers the spread of the
results is a real uncertainty of the prediction, not numerical noise.

**Correlations** (Tu in the unit shown; Ncrit dimensionless):

| Name | Equation | Tu unit | Source | Use |
|---|---|---|---|---|
| DLR low (start of transition) | Ncrit1 = 2.13 - 6.18 log10(Tu) | percent | van Ingen (2008), as given by Heintz & Scholz, *Exp. Fluids* 64:76 (2023), eq. 12, <https://elib.dlr.de/194486/> | band low |
| DLR high (end of transition) | Ncrit2 = 5 - 6.18 log10(Tu) | percent | same, eq. 13 | band high |
| Mack | Ncrit = -8.43 - 2.4 ln(Tu) | fraction | XFoil documentation (xfoil_doc.txt) | information only |

The paper does not restate the unit next to eqs. 12-13; percent follows from its wind tunnel Tu of 0.075-0.2 %, which
it maps to Ncrit of about 7-9 (eq. 14, fig. 10); as a fraction, the same Tu would give Ncrit ~ 20. Check values:
Tu = 0.07 % gives Ncrit1 = 9.27, Ncrit2 = 12.14 and Mack (Tu = 0.0007) 9.00.

**Presets** (owner-approved assumptions) and their band:

| Preset (`tu=`) | Tu (%) | Ncrit low | Ncrit high | Mack (info) |
|---|---|---|---|---|
| `tunnel` (quiet wind tunnel) | 0.05 | 10.17 | 13.04 | 9.81 |
| `calm` (calm air, default) | 0.1 | 8.31 | 11.18 | 8.15 |
| `thermal` | 0.5 | 3.99 | 6.86 | 4.29 |
| `propwash` (propeller wash) | 2.0 | 0.5 (clamped from 0.27) | 3.14 | 0.96 |

**Clamping.** The band values are clamped to [0.5, 14] (`ncritband::NCRIT_MIN/NCRIT_MAX`, ASSUMPTION: the range
in which XFoil's e^N amplification factor is meaningful; XFoil's documentation gives 4-8 for noisy and 9-14 for quiet
environments). A clamped band is reported (CLI warning, GUI log).

**Nominal is the polar's Ncrit**, not a correlation value: the band brackets the uncertainty of Tu, it does not
replace the analysis. For high Tu the nominal Ncrit (often 9) can lie outside [low, high]; the results then show by
how much the polar's assumption differs from the chosen environment.

**Only for on-the-fly XFoil polars.** A polar with interpolated foil polars is refused (CLI: error, exit 1; GUI: log
message, the polar is run without the band). Reason: the interpolated lookups (`Objects2d::getPlrPointFromCl`,
`getPlrPointFromAlpha`, `getZeroLiftAngle`, `getLinearizedPolar`, objects2d.cpp) select the foil polars by foil
name and type (fixed speed, T1) and then by Reynolds number only; they ignore the foil polars' Ncrit and would mix
foil polars of different Ncrit if a project had them. A band for interpolated polars needs foil polar meshes at the
band Ncrit values and an Ncrit filter in these lookups; not implemented. Inviscid polars, LLT and external polars are
refused too. The polar's other settings are copied unchanged, so a band on a polar with forced transition (XTr < 1)
only moves the free transition ahead of the trip.

**Band polars.** Each band run is a copy of the polar's definition (`ncritband::makeBandPolar`), named
`<polar> Ncrit=<value with 2 decimals>` (e.g. `T2-OTF Ncrit=8.31`), with the polar's colour and a dashed line. The
polar itself is not changed. The band polars are ordinary plane polars: they are saved with the project, show in the
polar graphs as two extra curves, and can be deleted like any other polar. A band polar of the same name is replaced:
silently by the CLI (on its copy of the project, with a warning), after a question by the GUI.

### CLI

`run-polar ... --ext ncrit_band=dlr,tu=calm` (or `tu=0.07`):

- JSON: an `"ncrit_band"` object (`tu_pct`, `tu_preset`, `ncrit_low`, `ncrit_nominal`, `ncrit_high`, `ncrit_mack_info`,
  `clamped`, the band polars with their stored point counts) and, per result point, `"band": {"ncrit": [lo, nom, hi],
  "CL": [..], "CD": [..], "Cm": [..]}`; a value is `null` when a band run has no converged point at that value
  (warning). CD = CDi + CDv as in the `CD` column, Cm about the polar's CoG.
- CSV: the extra columns `CL_lo, CL_hi, CD_lo, CD_hi, Cm_lo, Cm_hi` after the usual ones, only when the band is on;
  with `ncrit_band=off` the CSV is unchanged byte for byte.
- The saved project holds the two band polars with their operating points.
- Cost: three times the run time of the polar.

### GUI

*Analysis* → *Viscous extensions...* → *Ncrit / Tu band*: checkbox, preset combo (or custom), Tu in %, and
the resulting Ncrit low/high (and Mack) shown live. With the band on, *Analyze* on a panel/VLM polar with on-the-fly
XFoil runs the polar, then the two band polars one after the other, with the same operating points
(`XPlane::prepareNcritBand`, `launchNextNcritBand`, flow5-app/modules/xplane/xplane_ncritband.cpp). Cancelling an
analysis skips the band polars not yet run. The analysis window shows the log of the run in progress only.

### Validation

Lib tests: correlation values (Tu 0.07 % and 1 %, Mack at Tu 0.0007), presets, parsing, clamping,
band polar copy. CLI test: refusals, `ncrit_band=off` CSV identical to a run without `--ext`, a band run of the fixture
plane (on-the-fly, alpha 2 deg): finite and distinct CL/CD/Cm at the three Ncrit, CSV columns, band polars in the
saved project. GUI test: dialog round trip and band label. The GUI analysis chain was not exercised interactively.

Demo (Evis Mk2 0.41, T2 polar with on-the-fly XFoil, NCrit 9, no viscous loop): CL is the same at all Ncrit (the
T2 polar takes CL from the potential flow; Ncrit acts on CDv and the viscous Cm only). CD - CD(nominal), in drag
counts (1e-4), at alpha 0 / 4 / 8 deg: calm (8.31 / 11.18) -2.2 / -3.9 / -4.9 and +8.1 / +19.4 / no point
(XFoil did not converge on three tip strips, Re ~ 6e4, the point was discarded as upstream does); thermal
(3.99 / 6.86) -2.4 / -13.8 / -9.6 and -5.0 / -10.1 / -12.8. CD is not monotonic in Ncrit here: at these Reynolds
numbers (~6e4 to 2e5) a longer laminar run also means larger laminar separation bubbles.

### Limitations

Not for interpolated foil polars (see above). Each band run is a full analysis (no reuse of the
potential-flow solution). The low/high labels refer to Ncrit, not to the order of the CL/CD values. The correlations
are for streamwise (Tollmien-Schlichting) transition in low-turbulence flow; they say nothing about bypass transition
at high Tu (propeller wash), where the band is only indicative.

## 4 BL visualisation

Option `bl` (GUI: *Viscous extensions...*, group *Boundary layer*). Keeps the boundary layer (BL) of the XFoil
on-the-fly calculations of each strip and shows it on the wings ("virtual oil flow"). **No new physics, no change
of the results**: the capture only reads the converged XFoil solution (the lib test `blCaptureOnTheFly` checks that
CL, CD and the strip drags are identical with the option off and on).

**Needs a viscous polar with XFoil on-the-fly calculations** (polar dialog, viscous, "on the fly"). With an
interpolated or inviscid polar the analysis log says once that no BL is captured, and nothing else happens.
Not available for LLT polars.

What is captured, per strip (`StripExt::m_BL`, `StripBL` in `flow5-lib/api/stripbl.h`; flag 16 *BL captured*):

| Quantity | Definition |
|---|---|
| x | chordwise position x/c along the chord line from the LE, as XFoil's transition position (xoctr) |
| Cf | tau_wall / (1/2 rho Qinf^2): based on the free stream dynamic pressure, as XFoil's BL plots; Cf < 0 = reversed flow |
| H | dstar/theta |
| dstar, theta | displacement and momentum thickness / chord |
| Ue | edge velocity / Qinf |
| xtr | transition position x/c (XFoil xoctr), top and bottom |
| xsep | laminar separation: first Cf crossing from + to - at a station upstream of or at the transition station (the first station with x >= xtr); linear interpolation in x; -1 if none |
| xreat | reattachment: the next Cf crossing from - to + after xsep, anywhere downstream (bubbles usually reattach turbulent); -1 if none (open separation to the TE) |
| bubble length | xreat - xsep, -1 if there is no closed bubble |
| theta_TE | (theta_top + theta_bot)/c at the trailing edge (for the tail wake item) |
| H_TE | (dstar_top + dstar_bot)/(theta_top + theta_bot) at the trailing edge |

The arrays run from the stagnation point to the trailing edge (XFoil stations 2..iblte; wake excluded).

**Strips between two foils** (tau = relative position between the surface's foil A at 0 and foil B at 1, as for the
strip drag): XFoil runs at each end foil with the strip's Cl and Re. The arrays are those of the **nearer foil**
(tau < 0.5: A), because the two foils' x grids differ and interpolating the profiles would create artificial ones.
The scalars (xtr, xsep, xreat, theta_TE, H_TE) are interpolated linearly in tau, like the strip's drag and
transitions, so `xtr_top` equals the span distribution's XTrTop. A separation or reattachment that exists for only one
of the two foils is taken from the nearer foil.

How it is read: `XFoilTask::setConvergedCallback()` is called after each converged point of the on-the-fly Cl list
(`processClList`) and of its retry (`processCl`), before the XFoil instance is reused for the next strip;
`stripbl::fromXFoil()` reads the arrays as `XFoil::createXBL` and `XFoilTask::addXFoilData` index them. A strip whose
XFoil point only converged through the fallback (interpolation in a Cl sweep) has no BL: the log lists it.

### CLI

`run-polar ... --ext bl=1 --strip-csv strips.csv` adds the columns `xtr_top, xsep_top, xreat_top,
bubble_len_top, xtr_bot, xsep_bot, xreat_bot, bubble_len_bot, theta_te, h_te` (x/c; -1 = none; empty when not
captured). `--bl-csv bl.csv` writes the full arrays, one row per (point, wing, strip, side, station): columns
`<variable>, wing, strip, side (top/bot), x, cf, h, dstar, theta, ue`. Without captured BL the file has only its
header and the JSON has a warning.

### GUI

(plane operating point, 3D view, *Display* tab):

- *Strip overlay* combo box: colours each strip, both sides, with a per-strip quantity, with a colour legend (name
  and unit). Entries: local sweep (deg), Re normal to c/4, 2D dCl/dalpha (1/deg), LESP, eta_t, Cl margin,
  flags, x_tr top/bottom, laminar separation top, bubble length top/bottom (x/c), theta_TE/c, H_TE. *Flags* is
  categorical: each strip takes the colour of its highest-priority flag, by increasing priority BL captured,
  sweep corrected, polar clamped, Cl margin below the limit, stall cell, LE stall; the legend lists the flag names.
  The sweep, Re normal, dCl/dalpha, LESP, eta_t and Cl margin arrays are 0 on strips where their option did not
  compute them (e.g. Cl margin 0 does not mean "at stall" unless the stall diagnostics are on). Strips
  without a value are not coloured; with no data at all the legend says "no data". Off at start, not saved.
  Choosing an overlay turns off the Cp/Gamma/pressure colour maps (one legend). The table of entries is
  `stripoverlay::variables()` in `flow5-app/modules/xplane/glview/stripoverlay.cpp`: other items add a line there.
- *Separation bubbles* check box: laminar separation lines (red) and reattachment lines (blue), across each strip,
  top and bottom; a bubble shows as a band between them.

### Limitations

- XFoil's bubble lengths at low Re are typically 0.05c-0.10c shorter than measured (oil flow); the positions inherit
  this. Not validated against measurements here.
- One BL per strip at the strip's Cl and Re; no spanwise BL flow (strip theory).
- Saved with the operating points. Not available for interpolated polars or LLT.
- No per-strip BL graph in the GUI yet; use `--bl-csv`.

### Validation

Lib tests `stripBLFindBubble` (synthetic Cf), `stripBLBlend`, `blCaptureOnTheFly` (fixture plane,
10 m/s, alpha 4 deg: arrays non-empty, 0 <= xtr <= 1, 1.3 < H_TE < 10, bubble consistent with the sign of Cf,
results identical with the option off); CLI test of the CSV headers; GUI tests (overlay with empty data;
`stripOverlayScreenshots`: on an OpenGL platform the overlays and the bubble lines must change at least 5000 and
100 pixels of the view against the plain wing; sweep, LESP, eta_t and flags are checked with synthetic values;
run with `scripts/gui_screens.sh`, which starts a private Xvfb, screenshots in `build/release/tests/gui_screens/screens/`).

## 5 Tail wake

The profile-drag wake of the main wing lowers the dynamic pressure at the elevator. The option computes the ratio
eta_t = q_local / q_inf on every elevator strip, and optionally applies it to the elevator's forces.
Implementation: `flow5-lib/analysis3d/tailwake.cpp`, `flow5-lib/api/tailwake.h`.

| Key | Effect |
|---|---|
| `tailwake=1` | computes eta_t (`SpanDistribs::m_Ext.m_EtaT`); **output only**, all forces unchanged |
| `tailwake=1,tailwake_apply=1` | also scales the elevator forces by eta_t (`tailwake_apply` alone does nothing) |

Needs a **viscous** analysis (the source is the strip profile drag `m_PCd`). In a non-viscous analysis a warning is
logged and nothing is computed. GUI: *Viscous extensions...* dialog, group "5 Tail wake". CLI: `--ext tailwake=1[,tailwake_apply=1]`;
the JSON results and the `--csv` get an `eta_t` column (strip-area weighted mean over the elevator strips), and the strip CSV has
`eta_t` per strip. The task log has one line per elevator: mean and minimum eta_t, strips in the wake, mean downwash angle.

### Model

1. **Source.** For every strip of a main wing (wing type *Main*; fins and other wings are not sources) with profile drag
   coefficient Cd_p and local chord c, the far-wake momentum thickness per unit span is, in the momentum form of the
   Squire-Young relation, theta_inf = Cd_p c / 2 (the drag per unit span is D' = 2 q theta_inf).
   TODO: refine with the trailing-edge theta and H from the boundary layer capture (item 4): theta_inf = theta_TE (U_TE/U_inf)^((H+5)/2) [Squire and Young, 1937].
2. **Wake centreline.** From the trailing edge point P_TE of the strip, along the free stream direction d_w (x aft, wind axes from alpha, beta)
   turned down by the downwash angle eps at the tail strip: d = d_w cos(eps) - n_w sin(eps), with n_w the wind normal (up).
   eps = atan(-w / V), w the induced velocity of the strip's downwash `SpanDistribs::m_Vd` of the tail strip (evaluated by the VLM/panel
   analysis at the mid-wake point of the tail strip, a half of the Trefftz-plane value, i.e. about the downwash at the tail), projected on n_w.
   For the tail strip's c/4 point T: s = (T - P_TE).d is the distance downstream along the wake,
   zeta = (T - P_TE).n the offset normal to it in the x-z plane (up positive), n = n_w cos(eps) + d_w sin(eps).
   In wind axes at small angles this is z_w(x) = z_TE - (x - x_TE) tan(eps).
3. **Deficit.** Gaussian far wake (Schlichting): u_d/V = A exp(-zeta^2 / (2 sigma^2)). The momentum balance
   integral(u_d (V - u_d) dz) = V^2 theta_inf gives A sigma sqrt(2 pi) - A^2 sigma sqrt(pi) = theta_inf, solved **exactly** (quadratic):
   A = (1 - sqrt(1 - 2 sqrt(2) k)) / sqrt(2), k = theta_inf / (sigma sqrt(2 pi)); A is limited to 1/sqrt(2) when k is larger
   (logged: the tail is then too close to the trailing edge for a far-wake model).
4. **Width.** sigma(s) = K sqrt(theta_inf s) + 2 theta_inf, with K = 0.25 sqrt(2) / sqrt(2 ln 2) = 0.300 from
   b_half = 0.25 sqrt(s c_D d), c_D d = 2 theta_inf, deficit exp(-0.693 (y / b_half)^2) (Schlichting and Gersten, *Boundary-Layer Theory*,
   2D turbulent wake, mixing-length solution). The peak then follows u_d/V = 1.33 sqrt(theta_inf / s), close to the
   book's 0.98 (s / (c_D d))^-1/2 = 1.39 sqrt(theta_inf / s).
5. **Spanwise.** A tail strip at span position y takes the wake of the wing strip nearest in y (c/4 points); outside the wing's span
   (more than half a strip spacing beyond the outermost strip) there is no deficit. Several main wings: deficits add.
6. **eta.** eta(y) = (1 - u_d/V)^2, evaluated at the tail strip's c/4 point (the tail is a thin surface). Elevator eta_t = strip-area
   weighted mean. Fins: eta = 1 (message in the log). Typical values: 0.9 to 1.0 without a propeller; exactly 1 where the tail is outside the wake,
   which is the usual case when the tail sits clearly above the wake (see the demo below).

### Apply

With `tailwake_apply=1` the forces of every elevator strip are scaled by its eta in the sums (this is **post hoc**: the circulation
is not re-solved and the downwash on the tail is unchanged):

- pressure force and moment: the panel force of the strip (`StripExt::m_PanelForce`, `m_PanelMoment`, `m_PanelM0`, kept by `panel3/4ComputeStrips`):
  `Fsum`, far-field force (CL, CDi), `Mi` (Cm), `M0` (x_cp) and the elevator's own results change by (eta - 1) times the strip's value;
- viscous drag: the strip drag and its moment about the polar's CoG by (eta - 1) times the strip's value;
- strip results of the elevator (`m_Cl`, `m_ICd`, `m_PCd`, `m_F`, `m_Cm*`, `m_BendingMoment`) are multiplied by eta; `m_Gamma` is not.

Sign of the effect on Cm (nose up positive): the elevator's pitching moment about the CoG is M_y = r_z F_x - r_x F_z (x aft, z up).
Behind the CoG (r_x > 0) a tail with negative lift gives M_y > 0; eta < 1 reduces it, so **Cm decreases** (and for a tail with positive lift Cm increases).
dCm = (eta - 1) Cm_tail, dCL = (eta - 1) CL_tail. With a downforce tail a lower eta_t therefore lowers the stabilising dCm/dalpha, and
the static margin would drop (not computed, see T7 below). Without `tailwake_apply` all forces are those of upstream.
**T7: not propagated.** The trim angle, the neutral point `x_np` and the stability derivatives/modes of a T7 point come from the
unmodified stability analysis (T7 demo: alpha_trim and x_np identical with and without apply); only the stored forces of the point (CL, Cm, ...) are scaled.
So the static margin is not changed by this option. Owner decision 2026-12-10: kept so (eta_t is a post-hoc force scaling,
not a re-solved circulation, so derivatives built on it would be inconsistent); a T7 run with `tailwake_apply` writes a
warning to the task log.

### Assumptions and limitations

| ASSUMPTION | Cost if wrong |
|---|---|
| Schlichting wake constants (0.25, 0.693) from memory, not checked against the book | wake width and depth, about 10 to 20 % in the deficit |
| sigma_0 = 2 theta_inf at the trailing edge | only near-wake tails (s < 10 theta) |
| the wake is deflected by the downwash at the tail strip (not the average along the path) | the wake height at the tail; large if the tail is near the wake edge |
| wake from the strip with the same y, no lateral displacement (sideslip, wing sweep rolled up wake) | tails with sideslip |
| the strip's whole profile drag is wake momentum loss (laminar bubble, separated flow not treated) | deficit at high alpha |
| eta from the strip pressure force for the far-field force too (Fff, CDi) | second order: induced drag of the tail |

- Wake roll-up, contraction, the wing's vortex sheet and the tail's own downwash on the wake are not modelled; no added downwash by the wake.
- Strip forces come from the strip sum of the panel pressures; for TRILINEAR panel methods the strip sum uses the vertex-averaged Cp (as upstream's strips), so the delta is approximate (< 1 % of the tail force).
- No propeller wash (item 8). eta_t is saved with the operating points (.fl5 fork block).
- Not available for LLT (refused by the CLI; the LLT task does not use the option).

## 6 Stall diagnostics

Output-only indicators per strip, from the strip results of a viscous analysis. With `diag=1` the forces and moments
are bit-identical to `diag=0` (checked by a test). Computed after the viscous lookup in `PlaneTask::computeStallDiagnostics`
(`flow5-lib/objects3d/analysis3d/stalldiag.cpp`), for the interpolated polars and for XFoil on the fly.

Effective angle for the 2D slope: alpha_eff = alpha_0L + Cl/(2 pi) - virtual twist, in degrees from the chord line, the one the viscous
lookup uses (`computeViscousDrag`, alpha branch), with the strip's 3D Cl. LESP does not use it (see below).

| Quantity | Definition | Flag |
|---|---|---|
| `dclda2d` (1/deg) | dCl/dalpha of the 2D polar mesh at (strip Re, alpha_eff): central difference, step 0.5 deg, foil A/B blended with tau. At the edge of the polar's alpha range: one-sided difference, flag Clamped; beyond the range: 0, Clamped | StallCell (2) if < 0 (Spalart 2014, AIAA J. 52(8): the uniform spanwise solution is unstable where the section slope is negative) |
| `lesp` | thin airfoil A0 = Cl_strip/(2 pi) - A1/2 (from Cl = 2 pi (A0 + A1/2)), A1 = (2/pi) int_0^pi (dz/dx) cos(theta) dtheta, x = c/2 (1 - cos theta), camber line of the foil (A/B blended with tau); independent of the polar's zero-lift angle | LEStall (4) if abs(LESP) > `lesp_crit` (Ramesh et al., JFM 751, 2014) |
| `cl_margin` | Clmax_2D(Re) - Cl_strip; Clmax = max Cl of each polar, linear in Re between the two polars enclosing Re (first/last polar outside), A/B blended | StallMargin (32) if < 0.1 |
| flags | bit 1 Clamped: viscous lookup clamped at the strip (Re or alpha outside the mesh, or Cl unavailable) or the slope difference one-sided | |

Per operating point summary: strips and strip-area fractions with StallCell / LEStall / StallMargin, clamped strips, and
the flagged strip with the lowest |y| ("first to stall"). It is written to the task log and, in the CLI, to the
`"stall_diagnostics"` entry of each point of the `run-polar` JSON (only with `diag=1`).

GUI: *Analysis > Viscous extensions > Stall diagnostics* (check box and critical LESP); span graph variables
*2D dCl/dalpha (1/deg)*, *LESP*, *Cl margin to 2D Clmax*, *Stall flags (bitmask)* (flags as an integer).

ASSUMPTIONs: LESP_crit 0.2 is case specific (Ramesh et al.: SD7003, Re 20k); the Cl margin threshold 0.1 and the 0.5 deg
step are engineering choices (named constants in `stalldiag.h`). A0 uses the unflapped base camber line of the foil
(flap deflection ignored) and the thin-airfoil Cl relation, so LESP is approximate for thick or strongly swept
sections. The camber slope is piecewise constant (foil mid line points).

### Limitations

LLT is not covered (LLT stations are not the strips; the CLI refuses LLT). With XFoil on the fly, dCl/dalpha and
the Cl margin are computed only if polars of the foils exist in the polar mesh, otherwise the log says so and they stay zero.
The hysteresis sweep is not part of this item. The flags are in the span graph and CSV only, not coloured in the 3D view.

### Validation

Unit tests of the A0 integral (flat plate, z = h x^2, symmetric parabola, NACA 2412 mean line against the
analytic 0.00449 rad), of the slope and Clmax on a synthetic polar mesh, and of force identity with `diag` on and off.

## 8 Propeller slipstream

> **EXPERIMENTAL — not validated (owner decision 2026-12-10).** Use only for qualitative trends (where the slipstream
> reaches, the sign of the effect on the wing loading). Do not use its CL, CD, Cm or trim for design, sizing or stability
> decisions. Known problems: on Evis Cm rises with alpha (statically unstable), about half from the tail root inside an
> undeflected jet and half from an unexplained swirl pressure couple on the elevator; CDi is invalid (`cdi_valid=false`);
> the tube is straight (not deflected by the downwash) and the disk loading is uniform (no BEM). Every run with `prop=1`
> writes an EXPERIMENTAL warning to the task log. Details: Assumptions and limitations below, `docs/overnight/assumptions.md` A19.

Adds the slipstream of one or more propellers (actuator disks) to the onset flow of the panel analysis and re-solves the
potential problem with it, so that the wing loading, the strip forces, the pressure moments and the viscous strip lookups see
the faster and swirling flow behind the propellers. The propellers' own thrust and torque are reported separately and are
added to the plane's forces only on request.
Implementation: `flow5-lib/api/propslipstream.h`, `flow5-lib/analysis3d/propslipstream.cpp` (model),
`flow5-lib/analysis3d/planetask_prop.cpp` (coupling), `flow5-io-lib/io/propjson.cpp` (JSON).

| Key | Effect |
|---|---|
| `prop=1` | adds the slipstream of the propellers (needs propellers: `--props` in the CLI, the table in the GUI) |
| `prop_forces=1` | also adds the thrust and the torque reaction of the propellers to the plane's forces and moments |

**Propellers are stored with the plane polar's options** in the .fl5 fork block. They are defined
- CLI: `run-polar ... --props <file.json>`; `--props` turns the slipstream on. `--ext prop=1` or `prop_forces=1` without
  `--props` is refused (exit 2), as is any error in the file (exit 2, message naming the file, the propeller and the key).
- GUI: *Viscous extensions...* dialog, group "Propeller slipstream": check box, `prop_forces` check box, one table row per
  propeller. Stored with the polar; also kept as last used in the application settings (`ViscExtDlg/Propellers`, the JSON text below).

JSON (SI units, body axes of the plane as used by flow5: **x aft** from the nose to the tail, y to the right wing, z up;
the free stream at alpha = beta = 0 is +x):

```json
{"propellers": [
  {"name": "nose", "hub_m": [-0.05, 0.0, 0.0], "axis": [-1, 0, 0], "diameter_m": 0.25, "hub_diameter_m": 0.03,
   "rotation": 1, "thrust_N": 8.0, "torque_Nm": 0.4},
  {"name": "wing", "hub_m": [0.0, 0.5, 0.0], "diameter_m": 0.2, "CT": 0.1, "CP": 0.05, "rpm": 8000}
]}
```

| Field | Meaning |
|---|---|
| `hub_m` | hub centre, m |
| `axis` | direction of the **thrust**, default `[-1, 0, 0]` = tractor or pusher in forward flight (the air goes through the disk towards +x) |
| `diameter_m`, `hub_diameter_m` | D > 0, 0 <= d < D; no swirl inside the hub radius |
| `rotation` | +1: right-handed rotation about the thrust axis (seen from behind a tractor with axis -x: clockwise), -1 left-handed |
| `thrust_N`, `torque_Nm` | thrust T and shaft torque Q >= 0; or |
| `CT`, `CP`, `rpm` | T = CT rho n^2 D^4, P = CP rho n^3 D^5 = 2 pi n Q, n = rpm/60 (propeller convention, e.g. UIUC data) |

### Model

1. **Actuator disk, momentum theory** (Glauert; McCormick, *Aerodynamics, Aeronautics and Flight Mechanics*, 2nd ed. 1995, sec. 6.2).
   V = free stream component through the disk, V = -V_inf . axis (> 0.1 m/s, else the point is skipped with a message: no static thrust).
   A = pi D^2/4. T = 2 rho A V^2 a (1 + a)  =>  a = (sqrt(1 + 2T/(rho A V^2)) - 1)/2. Far slipstream: V (1 + 2a).
   Thrust below the momentum limit -rho A V^2/2 (windmilling brake state) is refused. Loading: **uniform** over the disk
   (a Conway or Prandtl-like radial distribution is not implemented).
2. **Slipstream tube** (straight, along -axis; semi-infinite vortex cylinder of a uniformly loaded disk, McCormick 1995 sec. 6.2;
   Veldhuis, *Propeller wing aerodynamic interference*, PhD thesis TU Delft 2005, sec. 3.3). With s the distance downstream of the disk:
   - axial velocity, uniform over the section: u(s) = a V (1 + s/sqrt(s^2 + R^2)); u(-inf) = 0, u(0) = aV, u(+inf) = 2aV;
   - tube radius from mass conservation: R_s(s)^2 (V + u(s)) = R^2 V (1 + a);
   - radial velocity from continuity with a uniform u: v_r = -(r/2) du/ds = -(r/2) a V R^2/(s^2 + R^2)^(3/2) (contraction);
   - swirl behind the disk (s > 0): free vortex (McCormick 1995 sec. 6.3) with a Lamb-Oseen type core so that v_theta stays
     bounded near the axis: r v_theta = K (1 - exp(-r_d^2/r_c^2)), constant along the streamlines (angular momentum conserved),
     r_d = r R/R_s the streamline's radius at the disk, core radius r_c = max(R_h, 0.25 R) (`SWIRL_CORE_FRACTION`, ASSUMPTION:
     real propellers carry little torque inboard of about 0.2-0.3 R; not fitted). K from the angular momentum flux through the
     annulus R_h..R: Q = rho V(1+a) 2 pi K [ (R^2 - R_h^2)/2 + r_c^2/2 (exp(-R^2/r_c^2) - exp(-R_h^2/r_c^2)) ]; a lib test
     integrates rho (V+u) v_theta r 2 pi r dr over the tube numerically at three stations and finds Q.
     sense: the air turns with the propeller, v_theta along rotation (axis x e_r). No swirl inside the contracted hub radius.
   - total pressure jump behind the disk: dH = T/A.
   - **outside the tube nothing** (tube model: the axial velocity jumps at the tube boundary, which is the vortex sheet of the
     cylinder; the potential flow induced by the disk outside the tube is neglected). Several propellers: superposition.
3. **Coupling to the panel solve** (`PlaneTask::solvePropSlipstream`). For each operating point the induced velocity w_i = v_prop/V_inf is
   evaluated at the collocation point of every panel. A second right-hand side with the onset field w alone, -w_i.n_i, and the
   sources of the thick panels sigma_k = -w_k.n_k/(4 pi) (`PanelAnalysis::m_bLocalSourceField`; upstream's `makeRHS` takes the source of
   every panel from the row's velocity, exact only for uniform fields), is back-substituted with the LU factors of the upstream
   matrix and added to the unit-speed solution: mu = mu(V_inf) + mu(w). The free stream solution is unchanged (bit for bit) and with
   T = Q = 0 the result equals that without propeller (test, 1e-12; in fact identical).
   T2/T3 polars: the slipstream depends on the speed and the speed on the lift: fixed point iteration on the balance speed
   (relative tolerance 1e-7, at most 50 iterations, else the point is skipped with a message), then a last solve at the converged speed.
4. **Forces** (what is and is not included):
   - Far field force (CL, CDi, strip Cl, strip force): Kutta-Joukowski with the **local** onset velocity at the strip's quarter
     chord point, F = rho Gamma (V_inf + v_prop) x l (`StripExt::m_VSlip`). Its component along the free stream from the swirl
     (lift tilted forward on the up-going blade side) appears in CDi as a negative contribution (swirl recovery).
     The Trefftz-plane induced drag is upstream's (wake panels with V_inf; the interaction of the slipstream with the wake is not modelled).
   - **CDi with the slipstream is not valid for performance** (and CD inherits it): it adds the far-field Trefftz drag of the
     wake in the free stream to a near-field term, the streamwise Kutta-Joukowski force of the slipstream velocities
     (V_inf x Gamma has no streamwise part, so this term is the slipstream's alone). The two are computed apart
     (`PlaneTask::computePropInducedForces`) and written to the task log per point
     (`CDi = ...: Trefftz plane ..., slipstream Kutta-Joukowski term ...`); the CLI JSON has `"cdi_valid": false` per point and
     in the top-level `"propellers"` object, with a `"cdi_note"`. A consistent induced drag (Trefftz plane of the jet, or a
     near-field drag of all the surfaces) is not implemented.
   - Panel pressures (Cm, Cl roll, Cn, fuselage forces, strip pressure moments): Cp = (p - p_inf)/q_inf = 1 + dH/q_inf - |V_surface|^2/V_inf^2
     with V_surface = V_inf + w + the doublet perturbation of both solutions. For thin surfaces only the difference across the
     surface counts and dH cancels.
   - Viscous strip lookups (interpolated polar mesh): Re_local = Re VRatio, Cl_local = Cl/VRatio^2 (Cl and the alpha of the lookup),
     and the strip profile drag referred to q_inf, Cd = Cd_local VRatio^2. VRatio = |V_inf + v_prop|/V_inf at the strip's c/4.
     XFoil on the fly: **not** coupled (logged), the strips use the free stream Re.
   - Prop wash turbulence: not coupled. With item 3 (`ncrit_band`), `tu=propwash` (2 %) may be chosen by hand for planes
     where most of the lift is in the slipstream.
5. **Per-strip output**: `StripExt::m_VRatio` (1 outside the slipstream): span graph variable *Slipstream speed ratio V/Vinf*,
   strip CSV column `v_ratio`, 3D strip overlay *V/V_inf*.
6. **Propeller forces**: thrust and torque per point in the task log and in the CLI JSON (`"propellers"` per point: `thrust_N`,
   `torque_Nm`, `v_axial_ms`, `induction_a`; top level `"propellers"` with the file, the count and `forces_included`).
   Per point, `"wings"` gives each wing's share of CL, CDi and Cmi (inviscid pitching moment from the panel pressures), referred
   to the polar's reference area and chord, so that the change of Cm can be split into wing and tail.
   Not added to the aero coefficients by default (they are an input; the drag polar stays the airframe's). With `prop_forces=1`:
   F += T axis, M += (hub - CoG) x T axis - rotation Q axis (the torque reaction turns the plane against the propeller),
   both divided by q_inf, in the far field force (so CL and CD include the thrust components) and in Mi.

Applicability: T1 to T5 polars (and T8 in the library), quad panel and uniform-triangle panel methods, wings (not STL planes),
no vorton wake. Otherwise the option is ignored with a message in the log and a warning (VLM: the VLM panel forces use the free
stream Kutta-Joukowski in `WingXfl::panel4ComputeInviscidForces`, not coupled yet; TRILINEAR: not done). The stability derivatives
(T1-T5 with derivatives, T7) are computed without the slipstream (logged).

### Assumptions and limitations

| ASSUMPTION | Cost if wrong |
|---|---|
| Uniform disk loading, uniform axial velocity across the tube | spanwise shape of the load inside the slipstream (real props: peak near 0.7 R, little at the hub) |
| No induced velocity outside the tube; step at the tube edge | trailing vortices at the tube edges are sharper than real; the wing just outside the tube sees no upwash/downwash from the disk |
| Straight tube along the thrust axis, not deflected by the wing nor by the angle of attack (the axis does not follow the flow) | at high alpha the slipstream position on the wing; for low-wing/high-wing aircraft the part of the wing immersed |
| Infinite slipstream height (no finite-slipstream correction of J064764) | over-predicts the lift increase for slipstreams small compared with the chord (low aspect ratio of the immersed part) |
| Swirl: free vortex with a Lamb-Oseen core of radius max(R_h, 0.25 R), full value just behind the disk | the radial distribution of the swirl (a BEM radial load is the proper input); before the core (free vortex down to the hub) the Evis demo had v_theta/V_local about 1.2 at r = 0.02 m and over-predicted the swirl terms in CDi, Cm and the root strip loads |
| Total pressure jump dH = T/A (swirl energy not included) | Cp level on thick panels inside the tube (no net force on closed bodies) |
| Linear superposition of several propellers, no mutual interaction | closely spaced propellers |
| The wing does not act back on the propeller (no upwash at the disk, no change of T or Q) | propeller in strong upwash ahead of the wing |

- The slipstream does not change the wake geometry nor the Trefftz-plane induced drag.
- BEM (blade geometry, chord/twist/foil per radius) is not implemented: next step, to get T, Q and the radial load from the
  propeller geometry and the local inflow, with a Conway distribution of the slipstream.
- The finite slipstream-height correction of the AIAA J. paper J064764 ("Fast numerical modeling of propeller-wing aerodynamic
  interactions") is not implemented; the NCSU low-order prop-VLM work reports good agreement for wing lift with CFD at slipstream
  Re ~ 0.8e6. At Re ~ 3e4 the wing may separate near the LE in the prop wash (JSASS 2024): potential models are weak there.
- The propellers are stored with the polar (.fl5 fork block, polar XML), so a saved project keeps them; keep the JSON too for reuse with other polars.
- Not available for LLT. The 3D view does not draw the slipstream tube.

### Validation

Unit tests (`tests/lib`): momentum identities (T = 2 rho A V^2 a (1+a), far-wake speed V(1+2a)), field properties (zero
outside the tube, s -> -inf zero, s = 0 half, far wake full induction, swirl sign), JSON parsing and refusals, option off and
zero thrust bit-identical to the run without propellers, CL rises with thrust, twin counter-rotating propellers give the same
rolling moment as the run without propellers, T2 balance speed converges with the slipstream.

Demo (illustrative numbers, not a measured propeller): `Evis_Mk2_0.41`, polar `T2-TriUniform-ThinSurf`, one tractor
propeller D = 0.25 m, hub 0.03 m, hub at (0.21, 0, 0) m (0.05 m ahead of the root LE at x = 0.26 m), axis (-1,0,0),
rotation +1, T = 8 N, Q = 0.4 N.m. Scripts and results: `results/overnight/item8/` (`run_demo.sh`, `table.md`,
`spanwise_cl.png`, `v_ratio.png`).

| alpha (deg) | V off / on (m/s) | CL off / on | CD off / on | Cm off / on | Cl (roll) on |
|---|---|---|---|---|---|
| 0 | 15.22 / 13.33 | 0.493 / 0.643 | 0.0321 / 0.0196 | 0.044 / 0.318 | -0.021 |
| 4 | 11.83 / 10.00 | 0.816 / 1.141 | 0.0587 / 0.0375 | -0.017 / 0.538 | -0.035 |
| 8 | 10.05 / 8.24 | 1.130 / 1.684 | 0.0978 / 0.0865 | -0.073 / 0.825 | -0.047 |

This table was computed before the swirl core was added (free vortex down to the hub); the "with the core" rows of the
diagnosis below give the current values (CL changes by < 0.003, Cm and CDi more).
Thrust and torque are not included (`prop_forces=0`). The slipstream raises V/V_inf to 1.49-1.73 over |y| < 0.11 m of the
wing (a = 0.29 at alpha 0, 0.62 at alpha 8, the T2 speed falling with the higher CL). The swirl adds lift on one side and
removes it on the other, giving a rolling moment.

Diagnosis of CDi and Cm (same plane, cases: T = 0; T = 8 N without torque "Q0"; T = 8 N, Q = 0.4 N.m "on"; CLI `"wings"`
and log; scripts `run_diag2.sh`, `decomp.py`):

| alpha (deg) | case | CDi | Trefftz | KJ slipstream | Cm | wing Cmi | elevator Cmi | elevator CL |
|---|---|---|---|---|---|---|---|---|
| 0 | T = 0 | 0.0177 | 0.0177 | 0 | 0.044 | -0.129 | 0.173 | -0.084 |
| 0 | Q0 | 0.0263 | 0.0267 | -0.0004 | 0.170 | -0.176 | 0.345 | -0.173 |
| 0 | on, free vortex (before the core) | -0.0024 | 0.0626 | -0.0650 | 0.318 | -0.213 | 0.530 | -0.172 |
| 0 | on, with the core | 0.0014 | 0.0551 | -0.0537 | 0.234 | -0.186 | 0.418 | -0.172 |
| 4 | T = 0 | 0.0408 | 0.0408 | 0 | -0.017 | -0.141 | 0.124 | -0.060 |
| 4 | Q0 | 0.0733 | 0.0607 | 0.0126 | 0.177 | -0.219 | 0.396 | -0.201 |
| 4 | on, free vortex (before the core) | 0.0026 | 0.1494 | -0.1468 | 0.538 | -0.319 | 0.857 | -0.198 |
| 4 | on, with the core | 0.0106 | 0.1325 | -0.1219 | 0.343 | -0.247 | 0.590 | -0.198 |
| 8 | T = 0 | 0.0750 | 0.0750 | 0 | -0.073 | -0.151 | 0.077 | -0.035 |
| 8 | Q0 | 0.1582 | 0.1087 | 0.0494 | 0.177 | -0.260 | 0.437 | -0.223 |
| 8 | on, free vortex (before the core) | 0.0334 | 0.2667 | -0.2333 | 0.825 | -0.440 | 1.266 | -0.215 |
| 8 | on, with the core | 0.0461 | 0.2386 | -0.1925 | 0.488 | -0.313 | 0.802 | -0.216 |

- CDi: without swirl CDi rises with the slipstream, as expected (at alpha > 0 the KJ term is positive: the jet is along the
  body x axis, so the lift of the immersed strips is tilted back by alpha). The negative CDi comes from the swirl's KJ term
  (-0.065 to -0.233), which outweighs the Trefftz increase. Its sign is physical (swirl recovery), its size is not: it is
  driven by the free-vortex core and by the high illustrative torque (Q = 0.4 N.m at T = 8 N and 13 m/s is about 30 %
  propulsive efficiency at 8000 rpm). Hence `cdi_valid = false`.
- Cm, jet without swirl (+0.13 to +0.25): almost all on the elevator. The V-tail root (z = 0.02 m) lies on the propeller axis;
  about half of its area is inside the contracted tube (radius 0.11 m), and its download doubles (CL_elev -0.084 to -0.173 at
  alpha 0). Hand estimate: in-jet area fraction 0.54 x q ratio (1+2a)^2 = 2.5 gives a tail force factor 0.46 + 0.54 x 2.5 = 1.8,
  so elevator Cmi 0.17 to 0.31; computed 0.35, the rest from the higher wing downwash. Physical for a straight tube on this
  layout, but the real slipstream is deflected down by the wing: with the mean downwash 2 CL/(pi AR) = 5 deg at alpha 0
  (AR 5.6) the tube axis is about 0.05 m lower at the tail, the in-jet fraction drops to roughly 0.35, and the tail term to
  about +0.09 (estimate). Tube deflection is not modelled.
- Cm, swirl (another +0.15 to +0.65): also on the elevator, but with no change of the elevator CL, i.e. a pure pitching couple
  from the panel pressures on a V-tail whose root sits in the swirl core (v_theta about 1.2 V_local at r = 0.02 m). Not
  understood, probably an artefact of the 1/r core in the panel pressures (Cp from the local onset field, while CL comes from
  the strip Kutta-Joukowski forces); treat Cm with swirl as **not reliable**, especially with a tail on or near the axis.
  With the swirl core the swirl part of Cm falls to +0.06 to +0.31 (about 40 % of before) and CDi stays positive, but the
  elevator couple (Cmi up, CL unchanged) remains: it is not only the 1/r singularity. Open.
At alpha 4 and 8 the slipstream raises the local Cl above the foil polar range (clamped, reported as warnings).

## 9 Body BL

Replaces the flat-plate fuselage drag (form factor x wetted area x Cf(Re), `PlanePolar::fuseDrag`) by the drag of an
axisymmetric-equivalent body boundary layer. Option `bodybl=1`; `bodybl_xtr=0.35` forces the transition at x/L = 0.35
(default 0: Michel's criterion). Only active for viscous plane polars with *Include fuselage drag* on. With `bodybl=0`
nothing changes (the fuselage drag is the flat-plate value). Code: `flow5-lib/api/bodybl.h`,
`flow5-lib/objects3d/analysis3d/bodybl.cpp`, hook `PlaneTask::applyBodyBL`. GUI: *Viscous extensions...* > group *Body boundary layer*
(checkbox and *Transition x/L* field, "Michel" = 0).
The body BL summary is saved with the operating points (fork block). The moment about the CoG is computed as for the flat-plate drag (force along the wind
direction at the fuselage CoG).

**Chain.**
1. *Body geometry.* The fuselage surface triangles (panel mesh if the polar has body panels, else the fuselage's display
   triangulation) are sliced by 100 planes x = const (cosine spacing). Per slice: perimeter P and area A (fan from the
   centroid). The equivalent body of revolution has the **radius r = P/2pi** (equal perimeter, so the wetted area is
   preserved; r = sqrt(A/pi) would preserve the cross-section instead). All fuselage types that have a triangulation or
   a panel mesh are supported (XFL, sections, flat faces, OCC, STL). If neither exists the flat-plate drag is kept, with a
   message in the task log.
2. *Edge velocity.* Triangle-panel methods with fuselage panels: Ue/V = sqrt(1 - Cp), Cp averaged (weighted by length)
   over each slice, from the Cp at the vertices of the panels; floored at 0.05 and smoothed with two 3-point passes. **If more than 10 % of the stations have Ue/V > 1.5
   (panel Cp contaminated by a wing wake or by junction panels), the panel Cp is not trusted: Ue = V is used for the whole
   body and the log says "panel Cp unreliable at N stations, using Ue = V".** Below that fraction, single values are limited
   to 1.5 with a log warning. Otherwise (VLM/quad methods, body panels ignored): Ue = V, logged ("Ue source" line).
3. *Laminar*, Thwaites with the Mangler transformation for axisymmetric flow, along the meridian arc length s:
   r^2 Ue^6 theta^2 = 0.45 nu int_0^s r^2 Ue^5 ds, lambda = theta^2 (dUe/ds)/nu, cf = 2 l(lambda)/Re_theta
   (the Mangler factors cancel in lambda and cf; White, *Viscous Fluid Flow*, 3rd ed., sect. 4.6 and sect. 4.7,
   with l and H fits of sect. 4.6). Laminar separation at lambda < -0.09: the boundary layer is made turbulent there
   (short-bubble assumption, logged).
4. *Transition.* Michel: Re_theta,tr = 1.174 (1 + 22400/Re_x) Re_x^0.46, Re_x = Ue s/nu (White, sect. 6.8 / Michel 1951), or forced
   at x/L = `bodybl_xtr`. Reported x/L is the midpoint of the transition interval (natural) or the station (forced).
5. *Turbulent*, Head's entrainment method with axisymmetric terms (White sect. 6.? and Cebeci & Cousteix):
   d theta/ds = cf/2 - theta (H+2)/Ue dUe/ds - theta/r dr/ds;  d(r Ue theta H1)/ds = r Ue F(H1),
   F = 0.0306 (H1-3)^-0.6169, H1 = 3.3 + 0.8234 (H-1.1)^-1.287 (H <= 1.6), 3.3 + 1.5501 (H-0.6778)^-3.064 (H > 1.6);
   Ludwieg-Tillmann cf = 0.246 10^(-0.678 H) Re_theta^-0.268. Heun integration. Shape factor H = 1.4 at the start.
   H >= 2.4 is flagged as turbulent separation (logged, `x_sep_over_L`).
6. *Drag.* Squire-Young at the **tail station** (last station with r >= 5 % of the maximum radius):
   D/q = 4 pi r_te theta_te (Ue_te/V)^((H_te+5)/2), i.e. D = rho V^2 (2 pi r) theta_inf. A pointed tail is
   therefore evaluated slightly ahead of the tip, where r theta is still meaningful. A blunt base (r_te >= 5 % of
   r_max) adds Hoerner's base drag Cd_base = 0.029/sqrt(Cd_forebody) on the base area pi r_te^2 (Hoerner,
   *Fluid-Dynamic Drag*, 1965, ch. 3), capped at 0.3. D/q (m^2) replaces the fuselage drag in the plane's total.
   The friction integral int cf (Ue/V)^2 2 pi r ds is logged as a diagnostic.

**JSON** (`run-polar`, per point, only when active): `"body_bl": {"x_tr_over_L" (-1 = laminar), "CD_body", "CD_flatplate"
(both D/q divided by the polar's reference area), "x_sep_over_L" (-1 = none), "Ue_from_cp", "ue_source": "panel_cp" | "freestream_fallback" | "freestream"}`. The task log has the
path taken, transition, separation and Cf at six stations.

**Junction / interference drag (not computed; use Extra drag).** Hoerner, *Fluid-Dynamic Drag* (1965), ch. 8
(interference drag), gives for a wing meeting a body at right angles an extra drag area proportional to the square of the
wing thickness t at the junction: D_junction/q = CD_int t^2 with CD_int = 17 (t/c)^2 - 0.05 (t/c) - 0.003 (c = chord at the
junction; roughly halved with a good fillet). **ASSUMPTION: the coefficients are quoted from memory and not verified against the book; check them
before use.** To use: compute D/q = CD_int t^2 (m^2) for each wing-body and tail-body junction and enter the sum as an
Extra drag item of the polar (drag area in m^2 if the Extra drag dialog offers it, else CD = D/q / reference area).

### Conventions and assumptions

| ASSUMPTION | Cost if wrong |
|---|---|
| r = P/2pi equivalent radius (not sqrt(A/pi)); non-circular sections treated as circles of the same perimeter | low to medium: drag within a few % for fineness > 4 |
| Axisymmetric theory applied to a body at incidence: ring-averaged Cp, no crossflow separation | medium at |alpha| > 8 deg; the drag is underpredicted |
| Squire-Young exponent (H+5)/2 and factor 4 pi r theta for the axisymmetric case: derived from D = rho V^2 2 pi r theta_inf, not checked against a reference | medium |
| Pointed tail: formula applied at the last station with r >= 5 % r_max; separation in the real tail region not modelled | medium: tail drag of boat-tailed bodies is the largest uncertainty |
| Cp3Vtx[3 i + k] is the Cp at vertex k of panel i | high if wrong (Ue wrong); verified only by plausibility |
| Turbulent start H = 1.4; laminar separation -> immediate turbulent attachment; H clamp 3.0 | low |
| Hoerner forebody Cd for the base law based on base area; cap 0.3 | low unless blunt base |
| Wing intersections: the fuselage mesh is used as meshed, slices through the wing root are not corrected; single closed body per fuselage (no twin booms) | low to medium |
| Equation numbers of White not verified (sections cited) | none on results |

### Limitations

No wing-body interference on the BL; Ue is the potential value (no displacement effect); no heat or
roughness; Reynolds number from the polar's viscosity and the point's speed; the CoG moment arm is the fuselage CoG.

### Validation

`tests/lib`, `bodyBL*`: slicing of a spheroid mesh; flat-plate limit (constant radius, Ue = V): laminar Cf
vs Blasius 0.664/sqrt(Re_x) within 2 %, turbulent Cf vs 0.0592 Re_x^-0.2 within 10 %; prolate spheroid l/d = 5, Re = 1.5e7,
frontal-area drag within a band around Hoerner's flat-plate x form-factor estimate; invalid input refused; option off:
no result on the operating points.

## 13 Polar surrogate (fallback)

**What.** A C++ port of NeuralFoil v0.3 (P. D. Sharpe, R. J. Hansman, "NeuralFoil: an airfoil aerodynamics analysis
tool using physics-informed machine learning", arXiv 2503.16323; <https://github.com/peterdsharpe/NeuralFoil>), a neural
network trained on XFoil runs that gives Cl, Cd, Cm, the transition positions and an *analysis confidence* (0..1) from
the foil's CST (Kulfan) parameters, alpha, Re and Ncrit. Used as a **fallback**: with XFoil on the fly, a strip where
XFoil does not converge gets its Cd and XTr from the surrogate instead of the whole operating point being discarded.
No Python at run time; the weights are compiled in.

| Part | File | Notes |
|---|---|---|
| Inference, CST fit, Cl solver | `flow5-lib/api/neuralfoil.h`, `objects2d/analysis2d/neuralfoil.cpp` | ports `get_aero_from_kulfan_parameters`, `get_aero_from_airfoil` (NeuralFoil) and `Airfoil.normalize`, `get_kulfan_parameters(method="least_squares")` (AeroSandbox 4.2) |
| Weights | `objects2d/analysis2d/neuralfoil_weights.cpp` (generated, 435 kB source) | model **"medium"**: 25 inputs, 4 hidden layers of 64, swish activation, 198 outputs; 27 014 float32 parameters; generator `scripts/neuralfoil_export_weights.py` |
| Python reference | `tests/data/neuralfoil/` | 4 foils x 17 cases of the original NeuralFoil 0.3.3, `scripts/neuralfoil_reference.py` |

**Model.** Inputs: 8 upper and 8 lower CST weights, LE modification weight, 50 x TE thickness, sin(2 alpha),
cos(alpha), 1 - cos^2(alpha), (ln Re - 12.5)/3.5, (Ncrit - 9)/4.5, xtr_top, xtr_bot. Dense layers with swish
x/(1+e^-x). The network is evaluated on the foil and on its mirror image at -alpha and the two results are averaged
(symmetry embedding: a symmetric foil gives Cl(0) = 0 and Cl(-a) = -Cl(a) exactly). The confidence logit is reduced by
the squared Mahalanobis distance of the inputs from the training data / 50, then passed through a sigmoid.
Cl = y1/2, Cd = exp(2 (y2 - 2)), Cm = y3/20 (quarter chord), XTr clipped to [0, 1]. The foil's nodes are normalised
(LE = farthest point from the TE midpoint, chord 1, TE on the x axis); alpha, Re and Cm are corrected back as NeuralFoil does.

**Accuracy (NeuralFoil README, test set, vs XFoil, mean absolute error)**: "medium": Cl 0.020, ln(Cd) 0.039 (about
4 % on Cd), Cm 0.003, XTr 0.020. It is a fit **of XFoil**: it inherits XFoil's low-Re biases (laminar bubbles, stall)
and is weakest at transitional Reynolds numbers; treat its values as XFoil-equivalent, not as truth.

**Where it is used.** `PlaneTask::computeSurfaceDragOTF` (XFoil on the fly), after XFoil and its BL-initialised retry:
for each strip and each of its two foils (left A / right B) where XFoil did not converge, the surrogate is solved for
the strip's Cl (`neuralfoil::solveCl`: rising crossing of Cl(alpha) on a 0.5 deg grid from -20 to 25 deg nearest the
zero-lift angle, bisection), at the strip's (sweep-corrected) Re, the polar's Ncrit and forced transitions. The foil
geometry includes the flap deflection. Its Cd, XTrTop, XTrBot replace XFoil's; the strip is then blended between its
two foils as upstream. Interpolated polars (polar mesh lookups) and LLT are not changed.

**Never silent.**
- refused (strip stays unconverged, point discarded as upstream) when the CST fit fails, when the surrogate's Cl range
  does not contain the strip's Cl (|Cl_surrogate - Cl| > 1e-3), or when the confidence is < **0.5**;
- each strip is logged with foil side, Cl, Re, alpha, Cd, XTr, Cm and confidence ("SURROGATE used" / "surrogate refused");
  the CST fit residual is logged once per foil;
- flag `StripExt::Surrogate` = **128**, `StripExt::m_SurrogateConfidence` (lowest of the strip's foils that used it);
- CLI `run-polar --ext surrogate=1`: each point has `"surrogate_strips": n` and a warning when n > 0; `--strip-csv`
  has the column `surrogate_conf` (empty when the extension is off, 0 on strips without surrogate).

### GUI and option

Key `surrogate` (bool, default 0); GUI *Viscous extensions...* group *Polar surrogate*. With 0, upstream
behaviour bit for bit (on the first unconverged point of a foil the retry loop stops and the point is discarded).
With 1, all unconverged points of both foils are retried with XFoil before the surrogate is tried.

### CLI

Comparison command: `flow5-cli foil surrogate <project.fl5> --foil <name> --re <Re> --alpha <start> <end> <step>
[--ncrit n] [--xfoil] [--csv file]`: surrogate Cl, Cd, Cm, XTr and confidence per angle (free transition), the CST fit
(weights, residuals) in `cst_fit`; `--xfoil` adds flow5's XFoil (`XFoilTask`, type 1 polar) at the same angles.

| Assumption | Value | Cost if wrong |
|---|---|---|
| Confidence threshold | 0.5. ASSUMPTION: not given by the authors; midpoint of the sigmoid | refusals too many/few |
| Cl check tolerance | 1e-3, below the model's Cl MAE 0.02 | none in practice (bisection reaches 1e-12) |
| Attached branch | the rising Cl(alpha) crossing nearest the zero-lift angle | a post-stall strip gets a pre-stall Cd |
| Nodes with x/c < 0 after normalisation | taken at x/c = 0 (AeroSandbox gives NaN) and counted in the log | small fit error |
| Model size | "medium" (27k parameters) | larger models are more accurate (xxxlarge Cl MAE 0.012), 3-20x larger source |

### Licence and attribution

NeuralFoil: MIT licence, Copyright (c) 2023-2023 Peter Sharpe; the licence text is in `neuralfoil_weights.cpp` and in
`THIRD_PARTY_NOTICES.md` (repository root), which the Linux, Windows and macOS packaging scripts copy into the packages.
AeroSandbox (CST fit, normalisation), same author, MIT; its licence text is not yet in `THIRD_PARTY_NOTICES.md` (open).

### Validation

- Port vs the original NeuralFoil 0.3.3 (`tests/lib` `neuralFoilMatchesReference`, 4 foils x 17 cases): CST weights within
  1e-14 (test tolerance 1e-9), Cl, Cd, Cm, XTr within 4e-12 relative, confidence within 2.3e-7 relative (tolerance 1e-6).
- CST fit residual (chord fractions): NACA 2412 (399 points) rms 3.9e-5, max 1.9e-4; SD7003 (61 points) rms 1.3e-4,
  max 5.5e-4; E387 (61 points) rms 2.7e-4, max 1.9e-3; SD7003 / E387 repanelled to 160 nodes rms 1.1e-4 / 9.0e-5.
- Symmetric foil (NACA 0012): Cl(0) = 0 and Cl(-a) = -Cl(a) within 1e-12 (`neuralFoilSymmetry`).
- Surrogate and flow5's XFoil vs UIUC LSAT data (`foil surrogate --xfoil`, alpha -4..12 deg, Ncrit 9, foils repanelled
  to 160 nodes; RMS over the upward alpha sweep of the data; `results/overnight/item13/`):

| Foil | Re | Cl RMS surrogate | Cl RMS XFoil | Cd RMS surrogate | Cd RMS XFoil | surrogate - XFoil: Cl RMS / max, Cd rms / max |
|---|---|---|---|---|---|---|
| SD7003 | 1e5 | 0.061 | 0.051 | 0.0025 | 0.0020 | 0.036 / 0.18, 11 % / 58 % |
| SD7003 | 2e5 | 0.100 | 0.094 | 0.0012 | 0.0014 | 0.012 / 0.04, 4 % / 9 % |
| E387 | 1e5 | 0.081 | 0.073 | 0.0057 | 0.0057 | 0.018 / 0.04, 5 % / 16 % |
| E387 | 2e5 | 0.050 | 0.048 | 0.0024 | 0.0026 | 0.010 / 0.02, 4 % / 12 % |

  The surrogate follows XFoil, including XFoil's errors against the experiment (Clmax, the E387 bubble drag at 1e5); the
  largest surrogate-XFoil differences are near Clmax at Re 1e5 (SD7003 stall at 11.5-12 deg).
- Fallback (`surrogateFallbackOnTheFly`, fixture plane at 2 m/s, alpha 2-14 deg): points converged without the
  surrogate are bit-identical with it; a point discarded without it is recovered with flagged strips, confidence >= 0.5.
- Evis Mk2 0.41, clone of T2 with XFoil on the fly and Ncrit 11.18 (the high band of Tu = calm, item 3), alpha 4 and 8 deg:
  without the surrogate alpha 8 is discarded (3 elevator tip strips, Re 5.6e4-6.5e4, unconverged); with it the point is
  kept: 2 of the strips converge in the XFoil retry that upstream skips after the first failure, the outermost strip
  (y = -0.212 m, Cl = -0.063, Re = 55 954) gets Cd = 0.0280 from the surrogate (confidence 0.97). CL 1.1305, CD 0.1003
  (Ncrit 9: CD 0.0985). Alpha 4 is bit-identical with and without.
- Option off: CLI run-polar CSV byte-identical to feature/cli without this item (commit 9abb2a3): T2 interpolated alpha
  -4..14 deg, and the on-the-fly clone at alpha 4, 8 (8 discarded in both).

## 15 Static aeroelastic twist

Static torsion (washout or wash-in) of the wings under load, coupled to the VLM/panel solution, for T1, T2 and T3
polars. Bending is computed for output only. Option `elastic=1`; it needs a **structure file** (JSON, not in the
.fl5 project: owner decision, no format change).

**Input.** CLI: `run-polar ... --elastic <structure.json>` reads the file and turns the option on (`--ext elastic=1`
without a file is refused, exit 2; a bad file is refused, exit 2, with the file, item and expected value). GUI:
*Viscous extensions...* → *Static aeroelastic twist*: checkbox and file path; the file is read at *OK* (a bad file is
reported and the dialog stays open). The tables are stored with the polar; the last used file path is re-read at the next start for the default of new polars (option turned off with a warning if unreadable).

```json
{
  "_comment": "illustrative values",
  "wings": [
    {"name": "Main Wing", "x_ea_over_c": 0.35,
     "y_m": [0.0, 1.5], "GJ_Nm2": [20.0, 20.0], "EI_Nm2": [50.0, 50.0]}
  ]
}
```

| Key | Meaning |
|---|---|
| `name` | The wing's name in the plane (case sensitive). Wings not listed are rigid. Fins are refused. |
| `x_ea_over_c` | Elastic axis, fraction of the local chord from the leading edge, 0 to 1. Default 0.35 (ASSUMPTION: typical spar box, not owner-verified) |
| `y_m` | \|y\| from the wing root along the planform (the strips' span coordinate `m_StripPos`), m, strictly increasing |
| `GJ_Nm2`, `EI_Nm2` | Torsional and flapwise bending stiffness, N.m^2, > 0; arrays of the size of `y_m`, or one number (constant) |

Linear interpolation in the tables; beyond the last row the last value is used (the task log warns when the strips
reach beyond the table). Keys starting with `_` and `comment` are ignored, any other unknown key is an error.

### Model

Each half wing is a cantilever beam along the planform span coordinate, **clamped at the wing root** (the inner edge of
the first strip, y = 0) and free at the tip; one-sided wings have one half. Per strip k (area S, chord c, Cl and
Cm_c/4 from the panel pressures, as `updateVirtualTwist`):

- torsion moment about the elastic axis, positive nose up:
  `M_k = q S c (Cl (x_ea/c - 1/4) + Cm_c/4)`, q = 1/2 rho V^2 of the point (lift at c/4; `wingbeam::stripTorque_Nm`);
- normal force, positive up: `F_k = q S Cl`.

The loads are uniform over each strip. St-Venant torsion and Euler-Bernoulli bending (`wingbeam::solveHalfSpan`):

    T(y) = int_y^tip m(s) ds,          theta(y) = int_0^y T/GJ ds          (GJ theta')' = -m, theta(0)=0, GJ theta'(tip)=0
    V(y) = int_y^tip f(s) ds,  M_b(y) = int_y^tip V ds,  w' = int_0^y M_b/EI,  w = int_0^y w'     (EI w'')'' = f, w(0)=w'(0)=0

T, V and M_b are integrated exactly; theta, w' and w by the trapezoidal rule with 16 sub-steps per strip (exact for
theta with piecewise constant loads and GJ; error O((dy/16)^2) on w). Strip edges from the station mid-points
(`WingXfl::computeStations`): e_k = 2 y_k - e_k-1, e_0 = 0.

**Coupling.** theta(y) is added to each strip's incidence through the virtual-twist velocity field of the viscous
loop (`PlaneTask::addTwistedVelField`, the mechanism of `m_gamma`; small-angle transpiration, the mesh is not
deformed). It enters as an increment of the right hand side over the rigid one,
`dRHS = RHS(V_twisted) - RHS(V_rigid)`, back-substituted with the factorized matrix and added to the rigid doublet
strengths and local velocities: theta = 0 reproduces the rigid solution exactly. The elastic twist is kept separate
from `m_gamma`, so the viscous lookups see the twisted Cl as a geometric incidence. Per point
(`PlaneTask::solveAeroelastic`): solve -> speed (T2 balance, T3 glide, T1 fixed) -> strip loads -> beam -> theta_new;
theta <- theta + 0.7 (theta_new - theta); converged when max|theta_new - theta| < 0.001 deg.

| Setting (`planetask.h`) | Value | Why |
|---|---|---|
| `s_ElasticRelax` | 0.7 | the fixed point theta = theta_0 + K theta converges for -1.86 < K < 1 |
| `s_ElasticTol_deg` | 0.001 deg | twist change between iterations |
| `s_ElasticMaxIter` | 100 | then *unconverged* |
| `s_ElasticTwistMax_deg` | 30 deg | *diverged*: beyond the small-angle range |
| `s_ElasticGrowthIters` | 5 | *diverged*: the twist change grew 5 times in a row |

A diverged, unconverged or failed point is **not stored**; the task log says why (`Aeroelastic error: DIVERGED ...`,
with the iteration history), and the CLI reports the value as missing (exit 1). Torsional divergence (K -> 1: lift
ahead of the elastic axis, soft GJ, high q) shows as a growing twist.

**Outputs.**
- `StripExt::m_ElasticTwist_deg` (deg, nose up > 0) and `m_BendDefl_m` (m, up > 0), on the elastic wings only.
- `PlaneOpp::m_Aeroelastic`: converged, iterations, last max twist change, tip twist and tip deflection per elastic
  wing (y > 0 tip), iteration log.
- CLI: per point `"aeroelastic": {"converged", "iterations", "max_dtheta_deg", "wings": [{"wing", "tip_twist_deg",
  "tip_deflection_m"}]}`; `--csv` columns `tip_twist_deg`, `tip_defl_m` (first elastic wing), `elastic_iter`;
  `--strip-csv` columns `elastic_twist_deg`, `bend_defl_m`; `"elastic_file"` in the JSON.
- GUI: span graph variables *Elastic twist (deg)*, *Bending deflection*; 3D strip overlay *Elastic twist*, *Bending deflection*.

### Conventions and assumptions

| Item | Convention | Cost if wrong |
|---|---|---|
| theta | rotation about the elastic axis, positive nose up (leading edge up), deg in outputs | sign of the effect; covered by tests |
| Torsion moment | about the elastic axis, nose up > 0, same sign as flow5's Cm (body axes x aft, y right, z up: +My); Cm_c/4 from `SpanDistribs::m_CmC4` | sign of the Cm0 contribution |
| x_ea default 0.35 c | ASSUMPTION (typical spar box) | magnitude of the twist; give it in the file |
| Lift point | quarter chord of the strip | small: the strip Cm_c/4 carries the rest |
| Span coordinate | planform length from the root (includes dihedral), clamp at y = 0 | small for wings with a centre section |
| Force for bending | q S Cl (lift normal to the wind, taken normal to the planform) | cos(dihedral), cos(alpha) |
| Twist in the solve | transpiration: rotation of the strip's free stream in the x-z plane at beta = 0 for the increment | small angles only (< 30 deg refused) |

### Limitations

- No bending-dihedral feedback: w is output only, the mesh is not deformed (no change of dihedral, effective
  span or lateral derivatives).
- No dynamic aeroelasticity (flutter), no inertia or gravity relief (no mass per span), no bending-torsion coupling of
  swept wings (sweep twist from bending is not modelled).
- Linear beam, root clamped (a fuselage is rigid), the elastic axis is a straight line at a fixed x/c.
- T1, T2, T3 only, with the VLM, quad panel or uniform triangle methods; T4 to T8 and the linear triangle method are
  refused by the CLI, and run rigid with a warning in the GUI. The stability derivatives (computed at each point) are
  those of the rigid wing about the elastic equilibrium.
- Thick panel methods: the twist increment of the RHS does not include the wake's Dirichlet term (as the viscous loop).
- Not combined with the decambering (`decamber=1`) or the propeller slipstream (`prop=1`, `--props`): refused (CLI exit 2,
  task aborted with a message), because their loops re-solve the panel system after the aeroelastic loop.

### Validation

`tests/lib`: `elasticBeamAnalytic` (uniform cantilever: theta(y) = m/GJ (L y - y^2/2) within 1e-12 rad, tip twist
m L^2/(2 GJ); w(y) and the tip deflection f L^4/(8 EI) within 0.1 %; a GJ table vs a fine reference within 1e-5; strip
torque signs; refusals), `elasticJsonReader` (format, defaults, refusals), `elasticCoupledWing` (fixture plane, T1,
alpha 6 deg: option off with a model is bit-identical to no model; x_ea = 0.5 c: tip twists nose up and CL increases,
monotonically less as GJ grows, twist ~ 1/GJ, GJ = 1e9 gives the rigid CL within 1e-6; x_ea = 0.1 c: nose-down twist
and lower CL; a very soft wing with x_ea = 0.9 c diverges and the point is not stored; an unknown wing name stops the task).

**Demo** (Evis copy, plane `Evis_Mk2_0.41`, polar `T2-TriUniform-ThinSurf`, `--threads 8`; ILLUSTRATIVE stiffness
GJ = 20 N.m^2, EI = 50 N.m^2 constant, x_ea = 0.35 c on `Wing_1`; results/overnight/item15/):

| alpha (deg) | CL rigid | CL elastic | Cm rigid | Cm elastic | V rigid (m/s) | V elastic (m/s) | tip twist (deg) | tip deflection (m) | iterations |
|---|---|---|---|---|---|---|---|---|---|
| 4 | 0.8162 | 0.8147 | -0.0168 | -0.0168 | 11.830 | 11.841 | -0.035 | 0.0026 | 4 |
| 8 | 1.1305 | 1.1304 | -0.0731 | -0.0731 | 10.052 | 10.052 | -0.002 | 0.0026 | 2 |

The twist is small and nose down: with x_ea = 0.35 c the lift moment Cl (0.35 - 0.25) is nearly cancelled by the
foil's negative Cm_c/4 (about -0.11 at alpha 8). Option off: `--csv` rows at alpha 0 and 4 byte-identical to the
feature/cli baseline (same thread count).

## Conventions and assumptions (all items)

Approved by the owner on 2026-12-09 unless marked ASSUMPTION; the item sections give the details and the cost if wrong.

| Item | Quantity | Convention |
|---|---|---|
| all | Axes, units | Body axes: x aft, y right, z up; SI units, angles in deg in inputs and outputs; wind-axes CL/CD; Cl/Cm/Cn about the polar's CoG |
| 1 | Sweep angle Lambda | Local quarter-chord sweep of the strip, in the plane of x and the spanwise direction, positive aft; \|Lambda\| used, clamped to 60 deg (ASSUMPTION) |
| 1 | Simple sweep theory | Re_n = Re cos(Lambda), Cl_n = Cl / cos^2(Lambda), alpha_n = alpha_0n + (alpha - alpha_0) / cos(Lambda), Cl = Cl_n cos^2(Lambda). ASSUMPTION: Cd = Cd_n (not scaled; owner decision 2026-12-10, A10), Cm and XCp of the normal section not scaled |
| 2 | Decambering | delta1 = rotation of the whole strip chord, delta2 = flap aft of x_h/c = 0.8 (ASSUMPTION), both deg, positive = more lift; thin-airfoil two-mode form, papers not checked (ASSUMPTION); fins (\|n_z\| < 0.5) not decambered |
| 2 | Effective angle | alpha_eff = alpha_0 + Cl_3D / a - delta1 - dCl/d(delta2) delta2 / (2 pi); alpha_0 = zero-lift angle of the attached branch |
| 3 | Ncrit from Tu (DLR) | Ncrit1 = 2.13 - 6.18 log10(Tu), Ncrit2 = 5 - 6.18 log10(Tu), Tu in percent (consistent with the tunnel values of Heintz and Scholz 2023) |
| 3 | Ncrit from Tu (Mack) | Ncrit = -8.43 - 2.4 ln(Tu), Tu as a fraction; information only |
| 3 | Band clamping, presets | Ncrit clamped to [0.5, 14] (ASSUMPTION: meaningful range of XFoil's Ncrit). Tu presets: wind tunnel 0.05 %, calm air 0.1 %, thermal 0.5 %, propeller wash 2 %. Nominal = the polar's own Ncrit |
| 4 | BL quantities | Cf = tau_wall / (1/2 rho Qinf^2), free stream based as XFoil's BL plots; x as x/c along the chord line from the LE; arrays from stagnation point to TE |
| 4 | Separation, reattachment | First Cf +/- crossing at or upstream of the transition station; next -/+ crossing; -1 = none |
| 4 | Strips between two foils | Arrays of the nearer foil (tau < 0.5: A); scalars interpolated in tau |
| 5 | eta_t | Tail dynamic pressure ratio q_tail / q_inf; output only unless `tailwake_apply=1`; Gaussian far wake, Schlichting constants from memory (ASSUMPTION) |
| 6 | LESP_crit, flags | Critical leading edge suction parameter 0.2, settable (`lesp_crit`), case specific (ASSUMPTION); Cl margin threshold 0.1 and slope step 0.5 deg (engineering choices); dCl/dalpha per degree |
| 8 | Propellers | `axis` = thrust direction ((-1,0,0) tractor); rotation +1 right-handed about the thrust axis; actuator disk, momentum theory, uniform loading, straight tube; swirl core 0.25 R (ASSUMPTION); strip Cl and Cd referred to q_inf; v_ratio = \|V_inf + v_prop\| / V_inf |
| 9 | Body BL | Equivalent radius r = P / 2 pi; Michel transition or forced `bodybl_xtr`; Squire-Young at the tail station (r >= 5 % r_max); coefficients of Hoerner's interference drag quoted from memory (ASSUMPTION) |
| 13 | Surrogate | NeuralFoil "medium"; confidence threshold 0.5 (ASSUMPTION), Cl check 1e-3; attached branch = rising Cl(alpha) crossing nearest the zero-lift angle |
| 15 | Elastic twist | theta = rotation about the elastic axis, nose up positive, deg; torsion moment about the elastic axis nose up > 0 (same sign as Cm); x_ea default 0.35 c (ASSUMPTION); lift at c/4; cantilever clamped at y = 0 |

### Differences found between sections and code (checked 2026-12-10)

- The merged copies of this table disagreed on alpha_n (`alpha / cos(Lambda)` against `alpha_0n + (alpha - alpha_0) / cos(Lambda)`) and on whether Tu is in percent. The code and section 1 use the zero-lift form; section 3 settles on percent.
- Item 15 refuses `decamber=1` and `prop` (CLI and task); the item 2 section did not say so (now in the exclusion table).
