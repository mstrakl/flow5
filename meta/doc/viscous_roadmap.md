# Viscous / low-Re roadmap: items 7, 10-16

Status: plan only, nothing implemented or verified. Source: `ideas_for_the_future.md` (rev. 2, 2026-12-09; references in brackets are from its list, abstracts only, read the full papers before implementing) and `docs/overnight/codemap.md` (commit 2b76185; line numbers approximate, grep the symbol).

Common rules for every item:
- Opt-in only. Each item adds one field to `ViscExtOptions` (`flow5-lib/api/viscext.h`, struct being created in parallel). With the field off, results are bit-identical to upstream.
- CLI: `flow5-cli run-polar --ext key=value` (parsed in `flow5-cli/src/cmd_run.cpp`, `parseArgs` near :383).
- Per-strip results are runtime-only (decision in codemap section 3): new arrays go into `SpanDistribs` (`api/spandistribs.h`, `resizeResults`) and were first run-time only; since the .fl5 fork block (`flow5-io-lib/api/fl5forkblock.h`) they are saved with the operating points, and the options with the plane polar. Polar XML unchanged.
- Computation in `flow5-lib` (no Qt); plots and checkboxes in `flow5-app`. Keep CRLF in `planetask.cpp`, `xplane.cpp`, `planeopp.cpp`, `mainframe.cpp`; LF in `llttask.cpp`, `planetask.h`, `spandistribs.h`.
- Every fallback or clamp is logged and flagged on the strip (`m_bConverged`, `m_bViscClamped`), never silent.
- Scope: planes only.

Existing hooks used repeatedly:
- `PlaneTask::computeViscousDrag` (planetask.cpp ~:3285) and `computeViscousDragOTF` (~:3643, per-surface `computeSurfaceDragOTF` -> `computeSectionDragOTF` -> `XFoilTask::processCl`).
- `PlaneTask::updateVirtualTwist` (~:1113), called inside `isViscous() && bViscousLoop()` in the T6 loop (~:938).
- `Objects2d::getPlrPointFromAlpha / getPlrPointFromCl / getZeroLiftAngle / getLinearizedPolar` (`api/objects2d.h`).
- `LLTTask::iterate` (llttask.cpp ~:477-549), `setLinearSolution` (~:396), `computeWing` (~:191).
- `BLData` (`api/bldata.h`: `s`, `Qi`, `Qv`, `dstar`, `massDefect()`, `sigma()`), filled from `XFoilTask::XFoilInstance()` (xfoiltask.h:93, `addXFoilData` ~:926-1014); `BLXFoil` (`api/blxfoil.h`) is the BL port.

---

## Item 7: strip-wise integral BL with transpiration coupling (quasi-3D VII)

**Goal.** Feed BL displacement back into the 3D panel/VLM solution so decambering, bubbles and TE separation change Cp, Cm and control effectiveness, instead of the current post-processing + alpha-only virtual twist.

Physics/numerics:
- Edge velocity `Ue(s)` per chordwise strip from the panel solution (Cp -> `Ue = QInf*sqrt(1-Cp)`, incompressible), on the strip's surface panels.
- 2D BL per strip: XFoil two-equation integral BL (momentum + shape-parameter/kinetic-energy equations, lag-dissipation closure for turbulent flow) with e^N transition (Ncrit). Already ported (`BLXFoil`, `XFoilTask`).
- Transpiration source `sigma = d(Ue*delta*)/ds` on the surface and a wake source line (same definition as `BLData::sigma`). This is the Lighthill equivalent-source formulation; the repo already computes it per node.
- Coupling: quasi-simultaneous (Veldman-type interaction law) rather than direct iteration, because direct iteration fails at separation [Groningen quasi-simultaneous 3D wing VII]. Alternative: inverse formulation as in viiflow [Ranneberg 2019] or mfoil's global Newton [Fidkowski 2023]. Which converges better in a 3D influence-matrix setting is open (unverified).
- Quasi-3D corrections (spanwise flow, strip-normal vs freestream-aligned Ue) along the lines of Q3UIC [Ramos-Garcia et al., coupled there to a free-wake panel code]. Details unverified.
- Strips at tips, junctions or strong sweep are flagged invalid, not computed.

**Integration.**
- Option: `ViscExtOptions::stripVII` (bool); CLI `--ext strip_vii=1`. Tunables: `vii_relax`, `vii_maxiter`, `vii_tol` (names suggested).
- New files in `flow5-lib/analysis3d/`: `stripvii.cpp` + `api/stripvii.h`. Class `StripVII` owns per-strip BL state (`BLXFoil`/`XFoilTask` instances, reused across iterations as warm start).
- Data flow: panel solve -> `Ue` per strip from `panel4ComputeStrips`/`panel3ComputeStrips` (wingxfl.cpp ~:1812/:1948) -> `StripVII::solveStrip` (BL) -> `sigma_i` -> added to the RHS of the panel system as a transpiration boundary condition (touches `P4Analysis`/`P3Analysis` RHS assembly; to be located by grep at start) -> re-solve -> repeat until `max |delta(Ue*delta*)|` < tol.
- Replaces the `updateVirtualTwist` branch when on; `computeViscousDrag*` takes Cd from the converged BL (Squire-Young at wake end) instead of polar lookup. Capture BL before the XFoil task is deleted (planetask.cpp ~:3556).
- Results changed: Cl, Cm, Cd, Cp, XTr, per-strip `m_Vd`; adds `m_dStarTE`, `m_Hshape`, `m_bBubble` arrays (runtime only). Unconverged strip: flagged, op point reported unconverged (existing OTF behaviour discards it; keep that).
- GUI: per-strip BL curves in `XPlane::createWOppCurves` (xplane.cpp ~:731); depends on the BL visualization (idea 4).
- Files likely touched: `planetask.cpp/.h`, `p4analysis.cpp`, `p3analysis.cpp`, `spandistribs.*`, `cmd_run.cpp`.

**Interface sketch.**
```cpp
struct StripBLState {            // per strip, per side; warm start between VII iterations
    std::vector<double> s, Ue, dstar, theta, H, Cf; // SI, s from stagnation point
    double xTrTop=1, xTrBot=1;   // x/c
    bool converged=false, invalid=false; std::string why;
};
class StripVII {
public:
    StripVII(const ViscExtOptions &o, double nu_m2s);
    // Ue_mps: edge speed on this strip's panels; returns transpiration sigma per panel [m/s]
    bool solveStrip(int iStrip, const StripEdge &edge, double Re, double NCrit,
                    StripBLState &st, std::vector<double> &sigma_mps, std::string &log);
    double Cd(const StripBLState &st) const;   // Squire-Young
};
// in PlaneTask
bool PlaneTask::viiLoop(double QInf, double &err, std::string &log);
```

**Validation.**
- 2D degenerate: constant-chord wing, very high AR, symmetric BCs, vs XFoil 2D polar of the same airfoil: Cl within 2 %, Cd within 5 % (target; proposal).
- Item-2 style decambering results (virtual twist loop) on same wing: trend agreement.
- UIUC SD7003/E387 bubble positions [McGranahan & Selig 2003]; NACA 0018 finite wing [Toppings et al. 2021]: known limitation that strip theory moves the bubble with local alpha.
- Option off: bitwise identical to current.

**Risks.** Convergence near separation and at control-surface gaps; BL tied to chordwise panel strips (needs structured strips, so P3 triangle meshes need strip extraction); cost (an XFoil BL solve per strip per iteration, ~O(100) strips); bias inherited from XFoil at low Re.

**Effort / prerequisites.** 8-12 person-weeks. Prerequisites: validation suite (section 6 of ideas), BL visualization (4), data capture from `XFoilTask`, ideally item 2 (decambering) as comparison baseline.

**Licence.** mfoil: MIT (per ideas file, from Fidkowski's code page; not re-verified here). Porting from XFoil-lib already in tree. viiflow: see licence section.

---

## Item 10: ML-corrected LLT ("data-informed LLT")

**Goal.** Cheap LLT answers corrected to panel-method accuracy for low AR / high sweep, where LLT assumptions fail [Sharma, Actor, Bosler 2026].

Physics/numerics:
- Base: existing nonlinear LLT (`LLTTask`), unchanged.
- Learn `delta = f(geometry, alpha, Re, ...)` for global CL, CD_i, Cm (and optionally per-station circulation), with training targets from flow5's own VLM/P4 runs.
- Small MLP, inputs non-dimensional: AR, taper, sweep (c/4), dihedral, twist, alpha, section Cl_alpha, lambda-like parameters. Exact input set in the reference not read (unverified).
- Constraint: correction vanishes when AR -> large (LLT limit), enforced by multiplicative form `1 + g(x)*h(AR)`; physics-informed constraint, my proposal.
- Out-of-range inputs: no correction applied, strip/op flagged (never extrapolate silently).

**Integration.**
- Option: `ViscExtOptions::lltMlCorrection` (bool; plus `lltMlModelPath` string). CLI: `--ext llt_ml=1 --ext llt_ml_model=path`. Note: `run-polar` currently refuses T8/LLT (codemap section 1); this item needs that refusal relaxed (scope change, ask owner first).
- New: `flow5-lib/analysis3d/lltcorrection.cpp` + `api/lltcorrection.h`; weights in a plain text/JSON file loaded at runtime (no ML framework dependency; hand-written forward pass of a few dense layers).
- Hook: end of `LLTTask::computeWing` / before `createPlaneOpp` (llttask.cpp ~:757-873): scale CL/CD/Cm and per-station `m_Cl`, `m_Ai`; record `m_bConverged=false` outside the training envelope.
- Training pipeline: Python script in `scripts/` (not in the app build) driving `flow5-cli run-polar` on sampled planes (fixture-like parametric wings) -> CSV -> train -> export weights. Training data goes to `results/`, never in git.
- Changes: LLT results only; VLM/panels untouched.

**Interface sketch.**
```cpp
struct LltFeatures { double AR, taper, sweepC4_deg, dihedral_deg, twistTip_deg, alpha_deg, Re; };
struct LltCorrection { double fCL=1, fCDi=1, dCm=0; bool inEnvelope=false; };
class LltMlModel {
public:
    bool load(const std::string &path, std::string &err);
    LltCorrection evaluate(const LltFeatures &f) const;      // pure, deterministic
    const FeatureBounds &trainedRange() const;
};
```

**Validation.** Hold-out planes not in training; target: global CL error vs VLM below 2 % (proposal) inside envelope, and never worse than raw LLT on a hold-out set; check AR -> 20 limit unchanged; sweep 0-45 deg, AR 2-10. Compare also against MachUpX/AVL (ideas section 6).

**Risks.** Generalisation outside training; reproducibility of training (fixed seeds, versioned weights); user trust in a black-box correction; viscous part still inherits 2D polars; VLM is itself inviscid, so correction targets inviscid-flow 3D effects, not viscous ones.

**Effort / prerequisites.** 4-6 person-weeks. Prerequisites: CLI run of LLT; sweep correction (idea 1) so the base is sensible; validation suite. Lower priority than the VII track.

**Licence.** In-house; any ML library used only offline for training.

---

## Item 11: full 3D integral BL (IBL3)

**Goal.** Remove strip-theory limits (tips, junctions, sweep, bodies) with a 3D BL on the surface mesh [Drela 2013, 2014 slides].

Physics/numerics:
- Four-equation 3D integral BL (two momentum components, kinetic energy, lateral growth/lag for Reynolds stress), with built-in transition from wave-envelope growth; formulated without curvilinear surface coordinates; FEM, strongly (Newton) coupled [Drela 2013].
- Follow-on: discontinuous Galerkin discretization, captured transition (recommended over fitted for 3D), NN closures [Zhang et al. 2020, 2022; Zhang PhD 2022].
- Coupling to the panel solution via transpiration `sigma = div(Ue*delta*-vector)` on panels, Newton on (BL unknowns, panel strengths) or quasi-simultaneous interaction as in item 7.
- Equation-level details beyond the abstract-level summary are unverified; read Drela 2013 fully before sizing.

**Integration.**
- Option: `ViscExtOptions::ibl3` (bool); CLI `--ext ibl3=1`. Mutually exclusive with `stripVII` (error message if both).
- New module `flow5-lib/analysis3d/ibl3/` (surface FEM mesh from P3 triangles `Panel3`; P4 quads would need triangulation), classes `IBL3Mesh`, `IBL3Solver`. Panel solve provides `Ue` vector field via surface gradient of potential; `PlaneTask` gets `ibl3Loop`.
- Results changed: whole 3D viscous drag distribution, Cp, separation lines; per-panel outputs for 3D view (storage is per-strip today: needs a per-panel runtime array in `PlaneOpp`, runtime only).
- Reuse: `BLXFoil` closures as a reference for 2D limit checks only.

**Interface sketch.**
```cpp
struct IBL3State { std::vector<double> theta11, theta22, H, Hk_lag, ctau, n_amp; /* per node */ };
class IBL3Solver {
public:
    IBL3Solver(const Panel3Mesh &mesh, const ViscExtOptions &o);
    bool solve(const std::vector<Vector3d> &Ue, double Re, IBL3State &st, std::string &log);
    void transpiration(const IBL3State &st, std::vector<double> &sigma) const;
};
```

**Validation.** Must reduce to item 7 / 2D XFoil on an unswept high-AR wing; infinite swept wing vs swept-flat-plate and 2D swept theory; then tip regions vs Toppings et al. 2021 data; compare to item 7 on flagged strips.

**Risks.** Very large (research-grade); closure and transition for 3D unvalidated in low Re RC range; mesh quality for FEM; Newton robustness; no reference implementation licensed for reuse located.

**Effort / prerequisites.** 6-12 person-months. Prerequisites: item 7 (coupling machinery), BL visualization, per-panel result storage.

**Licence.** Drela's implementation is not public (to my knowledge, unverified); implement from papers.

---

## Item 12: crossflow transition

**Goal.** Capture crossflow-instability transition on swept wings (flying wings), which e^N on 2D streamwise N misses.

Physics/numerics:
- Two instability mechanisms: Tollmien-Schlichting (streamwise, existing e^N) and crossflow (stationary vortices from the inflectional crossflow profile).
- Integral approach: crossflow N-factor from a crossflow Reynolds number / shape-factor correlation (C1-type criteria) evaluated from the 3D BL profile family; in IBL3 it comes with the wave-envelope transition treatment [Drela 2013].
- At low Re on RC wings the TS/bubble mechanism usually dominates; crossflow relevance is limited (assessment, unverified).
- Without IBL3 (strip theory): approximate the streamwise/crossflow split using sweep-based `Re_n` and a correlation; physical fidelity limited.

**Integration.**
- Option: `ViscExtOptions::crossflowTransition` (bool), `crossflowNCrit` (double); CLI `--ext cf_trans=1 --ext cf_ncrit=...`.
- Item-11 route: inside `IBL3Solver` transition module. Interim route: after item 7, a post-processor in `StripVII` using local sweep from successive `m_PtC4` (no per-strip sweep exists; codemap section 5) to apply an early-transition criterion.
- Changes: `m_XTrTop/m_XTrBot`, hence Cd on swept wings. Forced-transition flags (`bTransAtHinge`, `XTrTop/Bot` of `Polar3d`) take precedence.

**Interface sketch.**
```cpp
struct CrossflowResult { double Ncf; bool transitioned; double xTr; };
CrossflowResult crossflowTransition(const std::vector<double> &s, const std::vector<double> &Ue,
                                    const std::vector<double> &Wcf_over_Ue, double nu, double NcfCrit);
```

**Validation.** Swept flat plate / infinite swept wing with known transition location from literature (to be selected; none named in the ideas file); null check: zero sweep gives zero crossflow effect.

**Risks.** No dataset in the ideas list; correlation constants unverified; likely invisible at Re < 500k.

**Effort / prerequisites.** 2-4 person-weeks interim, subsumed by item 11. Prerequisites: item 7 (or 11); per-strip sweep.

**Licence.** In-house.

---

## Item 13: NeuralFoil-type polar surrogate

**Goal.** Fast section polars and a logged fallback when XFoil fails or the polar mesh lacks coverage [Sharpe & Hansman 2025].

Physics/numerics:
- Network predicts Cl, Cd, Cm, transition locations, BL quantities (per the paper's abstract) from airfoil shape parameters (Kulfan/CST), alpha, Re, Ncrit; trained on tens of millions of XFoil runs; few % of XFoil, 8x-1000x faster; weakest in the transitional Re range.
- Inherits XFoil's low-Re biases; flag as XFoil-equivalent, not truth.
- Two uses: (a) fallback in the chain XFoil OTF -> polar mesh -> surrogate -> invalid (ideas section 6); (b) initial guess to speed XFoil convergence (alpha, BL state).
- Needs CST fit of the flow5 `Foil` (`api/foil.h`); fit error must be reported and bounded.

**Integration.**
- Option: `ViscExtOptions::surrogateFallback` (bool); `surrogateMode` (`fallback`|`primary`). CLI `--ext surrogate=fallback`.
- Implementation choice: port the network forward pass to C++ (weights are published; format to check) vs embed Python. Recommended: C++ port in `flow5-lib/objects2d/neuralfoil.cpp` + `api/neuralfoil.h`, weights loaded from a file shipped under `packaging/`. No Python in the three required packages (AppImage, Windows, macOS).
- Hooks: `Objects2d::getPlrPointFromAlpha/FromCl` (miss path), `computeSectionDragOTF` (XFoil non-convergence), `LLTTask::iterate` out-of-range messages (~:290-310). The clamp/miss summary (`m_ViscClampSummary`) gets an entry "surrogate used on N strips" and `PlaneOpp::m_bOut` marks it.
- Changes: only strips that would otherwise be clamped or invalid; nothing when all lookups succeed.

**Interface sketch.**
```cpp
struct SurrogatePoint { double Cl, Cd, Cm, xTrTop, xTrBot; double conf; bool ok; };
class FoilSurrogate {
public:
    bool loadWeights(const std::string &path, std::string &err);
    bool fitFoil(const Foil &f, std::vector<double> &cst, double &fitErr_m) const;
    SurrogatePoint eval(const std::vector<double> &cst, double alpha_deg, double Re, double NCrit) const;
};
```

**Validation.** On 20+ UIUC airfoils at Re 50k-500k: |dCl| < 0.05, |dCd|/Cd < 15 % vs flow5's XFoil (proposal, XFoil-vs-surrogate only); stall region and bubble regime reported separately; fallback test forcing XFoil failure, strip must be flagged.

**Risks.** Fit error on unusual RC sections (flat plates, thin cambered); network accuracy outside its training Re; invalid silent use; weight file size and licence.

**Effort / prerequisites.** 3-5 person-weeks (C++ forward pass 1-2, CST fit 1, integration and flags 1-2). Prerequisite: none hard; helps items 7, 14.

**Licence.** NeuralFoil: MIT, Peter Sharpe, copyright 2023 (https://github.com/peterdsharpe/NeuralFoil/blob/master/LICENSE.txt, fetched). Weights licence not separately checked.

---

## Item 14: unsteady low-Re / dynamic stall

**Goal.** Time-domain response (gusts, thermal entry, dynamic derivatives) with strip-level dynamic stall.

Physics/numerics:
- Time-accurate wake: flow5 already has vorton free wake; unsteady needs wake shedding each step, Kutta-Joukowski with unsteady term (`dGamma/dt`), added-mass force.
- Strip dynamic stall: Beddoes-Leishman (attached unsteady, separation delay, LE vortex) or Goman-Khrabrov (single separation-point state equation `tau1 dx/dt + x = x0(alpha - tau2 alpha_dot)`) [Goman-Khrabrov: cited by the ideas file only generically; verify source].
- Alternative: LESP-modulated LE vortex shedding (LDVM) [Ramesh et al. 2014; Narsipur et al. 2023]; critical LESP about 0.2 for SD7003 at Re 20k.
- UVLM coupled with 2D viscous data as in DUST [Aeronaut. J. 2024].
- Output: time histories, gust response, dynamic derivatives for T6/T7 (`meta/doc/T7_stability_and_control.md`).

**Integration.**
- Option: `ViscExtOptions::dynamicStall` (enum off|GK|BL|LESP); `unsteadyTimeStep_s`. CLI `--ext dyn_stall=GK`.
- Needs a new analysis type (time-domain task) beside `PlaneTask`: `UnsteadyPlaneTask`, enum values in `api/enums_objects.h` or equivalent (public API change: ask owner). Existing quasi-steady strip path (`computeViscousDrag`) is the static limit and must be recovered when `alpha_dot -> 0`.
- Stall state per strip (`x_sep`, LEV strength) in a runtime array; static lookup `getPlrPointFromAlpha` gives `Cl_static`, `x0(alpha)` derived from Cl_static / thin-airfoil relation (Kirchhoff).
- Changes: new results only; steady analyses unchanged.

**Interface sketch.**
```cpp
struct DynStallState { double xSep=1, lev=0, alphaPrev_deg=0; bool stalled=false; };
class DynStallModel {
public:
    virtual ~DynStallModel() = default;
    virtual void step(double dt_s, double alpha_deg, double Re, const PolarLookup &steady,
                      DynStallState &st, double &Cl, double &Cd, double &Cm) const = 0;
};
class GomanKhrabrovModel : public DynStallModel { /* tau1_s, tau2_s from options */ };
```

**Validation.** Pitching 2D airfoil (SD7003, Re 20k-60k, reduced frequency 0.05-0.2) vs published hysteresis loops [Ramesh et al. 2014; to be selected]; attached-flow limit vs Theodorsen; static limit equals steady polar.

**Risks.** Model constants tuning per airfoil/Re; static polars' own XFoil bias; vorton wake cost; time-step stability; scope (large).

**Effort / prerequisites.** 12-20 person-weeks. Prerequisites: item 13 (fast polars), existing vorton wake maturity, T6/T7 dynamic derivative infrastructure; stall diagnostics (idea 6).

**Licence.** DUST: MIT per project site, repository on GitLab, not GitHub (https://www.dust.polimi.it/, https://www.aero.polimi.it/en/research-projects/dust). Use for reference/benchmark only.

---

## Item 15: aeroelastic coupling

**Goal.** Static (and later dynamic) wing deformation under load: washout, divergence tendency, changed alpha and incidence distribution.

Physics/numerics:
- Euler-Bernoulli beam (bending EI(y)) + St-Venant torsion (GJ(y)) along the elastic axis, from user stiffness distributions. Section stiffness data not currently in flow5 (check `WingXfl`/`WingSection` for any mass/inertia input; `api/inertia.h` is mass only).
- Fixed-point or Newton coupling: loads (`SpanDistribs::m_F`, `m_BendingMoment`, `m_CmC4`) -> structural deflection/twist -> geometry update (`m_Twist`, `m_PtC4`) -> re-solve.
- Static equilibrium per op point; divergence detected by non-convergence of the fixed-point loop (flag).
- Geometry update requires remeshing or transpiration-type "virtual twist"; the latter reuses `m_VTwist` machinery (`updateVirtualTwist`) for small deformations.
- Trim integration: deformed shape changes derivatives in T6/T7; a flexible stability derivative mode is out of the first scope.

**Integration.**
- Option: `ViscExtOptions::aeroelastic` (bool); stiffness inputs in a new `StructProps` struct, not in `.fl5` (decision: no format change; read from a sidecar JSON via `--ext aeroelastic=path/to/struct.json`).
- New: `flow5-lib/analysis3d/wingbeam.cpp` + `api/wingbeam.h`; loop in `PlaneTask` around the T6 loop (~:938), reusing virtual-twist update for deformation (small angles) to avoid remesh.
- Changes: all loads when on; adds `m_Deflection_m`, `m_ElasticTwist_deg` arrays in `SpanDistribs` (runtime only).

**Interface sketch.**
```cpp
struct BeamStation { double y_m, EI_Nm2, GJ_Nm2, xEA_m, mass_kgpm; };
class WingBeam {
public:
    bool setProps(const std::vector<BeamStation> &p, std::string &err);
    // loads per strip: lift_N, moment_Nm about EA; out: w_m, theta_rad per strip
    bool solveStatic(const std::vector<double> &lift_N, const std::vector<double> &mEA_Nm,
                     std::vector<double> &w_m, std::vector<double> &theta_rad) const;
};
```

**Validation.** Uniform cantilever beam under analytic load (tip deflection `qL^4/8EI`, tip twist `mL^2/2GJ`) within 0.1 %; coupled: elliptical load washout vs hand calc; divergence speed on a simple wing vs analytic estimate.

**Risks.** Need for user stiffness data (hard for RC composite wings); sign conventions of twist and elastic axis (ask owner, no guess); coupling with viscous loops (nested loops converge slowly); out of flight-dynamics scope initially.

**Effort / prerequisites.** 6-8 person-weeks static; dynamic much more. Prerequisites: converged T6 loop, ideally items 2 and 7 for realistic loads; owner approval for the `StructProps` input.

**Licence.** In-house.

---

## Item 16: FLOWUnsteady benchmark

**Goal.** External mid-fidelity reference for prop-wing cases; not integrated into flow5.

Physics/numerics:
- Reformulated vortex particle method (FLOWUnsteady, Julia) [Alvarez & Ning].
- Cases: wing in propeller slipstream, gust encounter, wing-only baseline; compare Cl(alpha), Cd, wake downwash at tail location, wing lift distribution.
- Mechanics: script in `scripts/` converts a flow5 plane (planform, sections, foils) to FLOWUnsteady input; results compared as CSV against `flow5-cli run-polar --csv`.
- The comparison is only meaningful for the physics flow5 has: slipstream needs ideas item 8 first; wing-only comparisons are available now.
- Interpretation: differences are code-to-code, not validation against experiment.

**Integration.**
- No `ViscExtOptions` field (benchmark only); suggested `docs/benchmarks/` + `scripts/bench_flowunsteady.py`; results not committed (`results/`).
- Reuses `run-polar --csv` (`cmd_run.cpp` ~:503-545 via `oppColumns`).

**Interface sketch.**
```text
scripts/bench_flowunsteady.py --plane projects/x.fl5 --polar T1 --out results/bench/
  -> flow5.csv, flowunsteady.csv, compare.json (dCL, dCD, dCm per alpha)
```

**Validation.** Wing-only inviscid VLM vs FLOWUnsteady: CL within 3 % at AR >= 6 (proposal; both inviscid). Prop-wing after item 8.

**Risks.** Julia toolchain and compute cost; mismatch in modelling assumptions (viscous data, wake treatment); maintenance burden.

**Effort / prerequisites.** 2-3 person-weeks wing-only; plus 2-3 for prop-wing. Prerequisites: item 8 (slipstream) for prop-wing; validation-suite infrastructure.

**Licence.** FLOWUnsteady: MIT, BYU FLOW Lab, 2017 (https://github.com/byuflowlab/FLOWUnsteady/blob/master/LICENSE, fetched). Used as external executable, so no linking issue.

---

## Section 6 (cross-cutting) applied to these items

- Validation matrix (UIUC 2D, NACA 0018 finite wing, stall data, prop-wing) is the shared prerequisite; build it before items 7, 10, 13.
- Fallback chain: XFoil OTF -> polar mesh -> surrogate (13) -> invalid; each step logged, shown on 3D view.
- Uncertainty outputs: Ncrit band (idea 3) is applied around 7 and 13; ML correction (10) reports in/out-of-envelope.
- Option off must equal upstream: automated test per item (digit-exact against baseline CSV via `tests/cli/tst_cli.cpp`, `runPolarT1MatchesInProcess` pattern). No viscous CLI test exists yet (codemap section 7): add before item 7.
- Convergence reporting: residual history and flags in `summary.json`-style CLI JSON line.

## Licence findings (web, 2026-12-09)

| Code | Licence | Source |
|---|---|---|
| mfoil | MIT (as stated in ideas file; not re-verified) | https://websites.umich.edu/~kfid/codes.html |
| viiflow | NOT FOUND. github.com/mranneberg/viiflow returned 404, PyPI pages unreadable, search showed no licence. Do not copy code until checked. | https://awesco.tudelft.nl/publication/ranneberg-2019-a/ (paper only) |
| NeuralFoil | MIT, Peter Sharpe 2023 | https://github.com/peterdsharpe/NeuralFoil |
| FLOWUnsteady | MIT, BYU FLOW Lab 2017 | https://github.com/byuflowlab/FLOWUnsteady |
| DUST | MIT per project site; code on GitLab (public.gitlab.polimi.it/DAER/dust), LICENSE file not opened | https://www.dust.polimi.it/ |

GPL compatibility: flow5 is GPL (file headers); MIT code can be included with its notice kept.

## Dependency table

| Item | Needs first | Enables | Effort (pw) |
|---|---|---|---|
| 13 surrogate | validation suite | 7 fallback, 14 speed | 3-5 |
| 10 ML LLT | CLI LLT, idea 1 sweep, validation suite | none | 4-6 |
| 7 strip VII | validation suite, idea 4 BL viz, BL capture, viscous CLI test; idea 2 as baseline | 11, 12, 15 loads | 8-12 |
| 12 crossflow | 7 (interim) or 11 | none | 2-4 |
| 15 aeroelastic | converged T6; stiffness input approval | none | 6-8 |
| 16 FLOWUnsteady | idea 8 for prop-wing; wing-only now | validates 8, 14 | 2-3 (+2-3) |
| 14 unsteady | 13, vorton wake, T6/T7 derivatives, idea 6 | dynamic derivatives | 12-20 |
| 11 IBL3 | 7 | removes strip limits | 24-48 |

## Recommended order

1. Prerequisites outside this document: validation suite, BL visualization, viscous CLI test, ideas items 1-3.
2. 13 (surrogate, also fallback chain) and 16 wing-only baseline in parallel: low risk.
3. 7 (strip VII): main accuracy step.
4. 15 (static aeroelastic): independent of 7 but benefits from better loads; can run in parallel with 7 if staffing allows.
5. 12 (interim crossflow) after 7 if flying-wing validation shows a need.
6. 10 (ML LLT): only if LLT stays a primary use; otherwise skip.
7. 14 (unsteady) after prop slipstream (idea 8) and T7 maturity.
8. 11 (IBL3): research track, start only after 7 validated.

Trade-off: 13 and 16 are cheap and de-risk the later items; 7 gives the accuracy gain but needs convergence engineering; 11 and 14 are separate research projects.
