# Ideas for the future: viscous / low-Re extensions (no full CFD)

Brainstorm, rev. 2, 2026-12-09. Nothing here is implemented or verified. Each item would be an
opt-in option with upstream behaviour unchanged when off. Literature: found by web search over
scholarly sources (arXiv, AIAA, MIT DSpace, ResearchGate, university repositories; Google Scholar
itself not queryable by the tools used). Only abstracts and summaries were read; check the full
papers before implementing. References in brackets, list at the end.

## 1. Current state (from code)

| Method | Inviscid core | Viscous coupling |
|---|---|---|
| LLT (`flow5-lib/analysis3d/llttask.cpp`) | Nonlinear lifting line | Per station 2D XFoil polar lookup: Cl, Cd, Xtr at effective alpha |
| VLM / 3D panels (`planetask.cpp`, `computeViscousDrag`) | Linear potential flow, optional vorton free wake | Strip drag interpolated from polar mesh or XFoil on the fly, from Cl or alpha; post-processing only, no feedback |
| Viscous loop (`PlaneTask::updateVirtualTwist`) | VLM / panels | Per-strip virtual twist gamma iterated so 3D Cl matches 2D viscous Cl (van Dam-type alpha correction); assumes 2*pi slope, alpha shift only, so Cm, hinge moments and chordwise load not corrected |

Gaps for low-Re RC:
- No sweep correction in the 2D polar lookup.
- No propeller slipstream.
- No boundary-layer displacement feedback into the outer flow (decambering, laminar separation bubbles).
- No body boundary layer.
- No viscous wake deficit at the tail.
- 3D XFoil BL data (Cf, H, Re_theta, delta*) discarded.
- No detection of multiple solutions / hysteresis, no stall-cell or leading-edge-stall warning.
- Single deterministic answer although low-Re results depend strongly on transition (Ncrit, Tu).

## 2. What the literature says matters (context for the ideas)

- **XFoil at low Re**: bubble lengths about 0.05c-0.10c shorter than measured; drag
  underpredicted below about Re 200k when bubbles dominate; some cases (SD7003, E387 at low alpha)
  give no meaningful separation/reattachment point [McGranahan & Selig 2003; Flow Turb. Combust.
  2025; mh-aerotools]. So any method built on XFoil inherits this; an error band is honest.
- **Finite-wing bubbles**: on a NACA 0018 finite wing (semi-AR 2.5, Re 125k) the bubble's mean
  position and length stay nearly constant along the span although effective alpha varies, unlike
  the 2D trend [Toppings, Kurelek, Yarusevych 2021]. Strip theory with local effective alpha would
  move the bubble; a known limitation, and a validation case.
- **Freestream turbulence**: higher Tu shortens/suppresses bubbles, lowers lift slope at low alpha,
  raises stall angle and Clmax (NACA 0012, low Re) [Aerosp. Sci. Technol. 2024]. Small UAVs fly
  inside the atmospheric boundary layer, so Tu is not negligible.
- **Ncrit vs Tu**: Mack Ncrit = -8.43 - 2.4 ln(Tu) is poorly constrained below about Tu 0.1 %
  (large scatter); DLR calibration gives a two-value band Ncrit1 = 2.13 - 6.18 log10(Tu),
  Ncrit2 = 5 - 6.18 log10(Tu) [DLR, Heintz 2023]. Supports using a band, not one value.
- **Post-stall multiple solutions**: decambering-type schemes produce multiple solutions at high
  alpha; a Newton scheme can expose them in the residual instead of depending on the start
  guess [Mukherjee & Gopalarathnam 2006; Paul & Gopalarathnam 2014]. Nonlinear LLT/VLM
  reproduce them too [Gallay & Laurendeau 2015].
- **Stall cells**: uniform spanwise solution is unstable where section dCl/dalpha < 0 [Spalart
  2014]; lifting-surface version predicts cell wavelength robustly [AIAA J. 2021, J060107];
  low-order models give onset, not amplitude [arXiv 2602.09052/09053, 2026].
- **Swept LLT**: Goates-Hunsaker numerical LLT converges for sweep, sideslip, dihedral; uses
  thin-airfoil sweep corrections of section properties; lifting line on the locus of
  aerodynamic centres may be wrong [Goates & Hunsaker 2022; MachUpX].

## 3. Tier 1: cheap, high value (days to ~2 weeks each)

1. **Sweep correction in polar lookup.** Re_n = Re*cos(Lambda), alpha_n, Cl = Cl_n*cos^2(Lambda)
   (simple sweep theory); or derive "2.5D polars" from 2D polars as in the nonlinear-VLM stall
   method of [MATEC/EASN 2019]. Optionally adopt the Goates-Hunsaker swept-LLT corrections in
   the LLT. Add tip-stall indicator for swept wings. Matters for flying wings.
2. **Two-mode decambering with Newton solver** (Mukherjee & Gopalarathnam; Paul & Gopalarathnam
   iteration schemes). Replace alpha-only virtual twist with alpha shift + flap-like camber mode
   per strip, matched to 2D Cl and Cm; solve with Newton and report all solution branches.
   Gives post-linear Cm (feeds T6/T7), progressive spanwise stall, hysteresis. Uses existing polars.
3. **Ncrit / Tu uncertainty band.** Run at Ncrit low/nominal/high, show polars as bands. Tu input
   mapped with Mack or the DLR two-value correlation; presets (quiet tunnel, calm air, thermal,
   prop wash). Low-Re result spread is a feature, not noise.
4. **3D BL visualization.** In on-the-fly mode, map per-strip XFoil transition, laminar
   separation, bubble extent, Cf, H onto the wing ("virtual oil flow"). No new physics.
5. **Wing viscous wake at the tail.** Squire-Young theta_inf from TE theta and H, Gaussian wake
   deficit (Schlichting), convected along the computed wake. Gives local q ratio (eta_t, typically
   0.8-1.2 incl. prop wash) and added downwash; today usually a fixed guess (0.95 or 1).
   Affects static margin and trim (T7).
6. **Stall-mode diagnostics (new).** Cheap indicators computed from existing solutions:
   - **Stall-cell warning**: flag spans where the 2D section works on dCl/dalpha < 0 [Spalart 2014].
   - **Leading-edge stall indicator via LESP**: leading-edge suction parameter (thin-airfoil A0)
     per strip vs a critical value (about 0.2 for SD7003 at Re 20k [Ramesh et al.]). Relevant for
     thin and flat-plate RC wings (indoor, foamies) where XFoil struggles.
   - **Hysteresis sweep**: automatic alpha up/down sweep, plot both branches.
   - **Out-of-envelope report**: strips where Re, alpha or Cl were clamped to the polar mesh
     (partly exists: `m_bViscClamped`); make it visible on the 3D view.

## 4. Tier 2: quasi-3D viscous-inviscid interaction (~1-3 months each)

7. **Strip-wise integral BL with transpiration coupling (viscous panel method).**
   - Ue(s) from 3D panel Cp along chordwise strips.
   - Solve XFoil 2-equation lag-dissipation BL + e^N (port exists, `flow5-lib/api/blxfoil.h`).
   - Feed back as transpiration source sigma = d(Ue*delta*)/ds plus wake source line.
   - Couple quasi-simultaneously (interaction law, Veldman-type) rather than direct iteration;
     this is what made 3D wing VII stable [Groningen quasi-simultaneous 3D wing VII].
   - Quasi-3D corrections along the lines of Q3UIC (built for rotors, also coupled to a
     free-wake panel code, MIRAS) [Ramos-Garcia et al.].
   - Solver reference implementations: mfoil (MIT licence, XFoil physics, documented Newton
     coupling) and viiflow (inverse VII, faster at high panel counts) [Fidkowski 2023;
     Ranneberg 2019].
   Adds: real Cp change from decambering, bubbles, TE separation; low-Re control-surface
   effectiveness and hinge moments; viscous wing-body and canard-wing interaction.
   Limits: invalid at tips, junctions, strong sweep; flag those strips. Validate against item 2.
8. **Propeller slipstream.** BEM prop (or QPROP-style data) + slipstream-tube model with
   finite-slipstream correction coupled to VLM [AIAA J. J064764]; low-order prop-VLM shown to
   predict wing lift against CFD at slipstream Re ~0.8e6 [NCSU thesis/paper]. Inside slipstream:
   higher q and Re, swirl, higher Tu (lower Ncrit). Caveat: at Re ~3e4 the wing separates near the
   LE in prop wash [JSASS 2024]; potential models weaker there. Largest physics gap for powered RC.
9. **Body boundary layer and drag.** Streamlines on fuselage panels, Thwaites (laminar) + Head or
   Green (turbulent): friction, form drag, transition, base drag. Empirical junction /
   interference drag (Hoerner) through ExtraDrag.
10. **ML correction of LLT/VLM ("data-informed LLT").** Train a small network to correct fast
    LLT results with panel or higher-fidelity data; shown to capture low-AR and high-sweep 3D
    effects and generalise outside training [Sharma, Actor, Bosler 2026, J. Aircraft]. flow5 can
    generate its own training data (panel method), so the correction stays in-house.

## 5. Tier 3: research / stretch

11. **Full 3D integral BL (IBL3).** Drela 2013: 4-equation 3D IBL with Reynolds-stress lag,
    built-in transition (wave-envelope growth), no curvilinear surface coordinates, FEM, strongly
    coupled; listed as couplable to panel codes [Drela 2013, 2014 slides]. Follow-on: DG
    discretization, captured transition (recommended over fitted for 3D), physics-constrained
    neural-network closures [Zhang et al. 2020, 2022; Zhang PhD 2022]. Removes strip-theory limits.
    Large effort; P3 triangle mesh is a starting point.
12. **Crossflow transition** on swept wings (comes with IBL3 transition treatment). Lower priority.
13. **Neural-network polar surrogate.** NeuralFoil: physics-informed (symmetries, limit cases),
    trained on tens of millions of XFoil runs, 8x-1000x faster at equal accuracy, few % of XFoil,
    worst in the transitional Re range [Sharpe & Hansman 2025]. Use as initial guess and fallback
    when XFoil fails to converge, never silently; it inherits XFoil's low-Re biases.
14. **Unsteady low-Re.** Time-accurate vorton wake + strip-level dynamic stall
    (Beddoes-Leishman, Goman-Khrabrov) or LESP-modulated LE vortex shedding (LDVM)
    [Ramesh et al. 2014; Narsipur et al. 2023]; UVLM coupled with 2D viscous data as in DUST
    [Aeronaut. J. 2024]. Outputs: gust response, dynamic derivatives (T6/T7), tip-stall onset on
    thermal entry.
15. **Aeroelastic coupling.** Bending/torsion beam model; flexible RC wings wash out under load.
16. **Mid-fidelity reference, not integration.** FLOWUnsteady (reformulated vortex particle
    method, open source) as an external benchmark for prop-wing cases [Alvarez & Ning].

## 6. Making it robust (cross-cutting)

- **Validation matrix**, run as a regression suite (`tests/` + CLI):
  - 2D: UIUC low-speed airfoil data (Selig et al.), incl. oil-flow bubble positions
    [McGranahan & Selig 2003] for SD7003, E387.
  - Finite wing: NACA 0018 finite-wing LSB data (pressure, PIV) [Toppings et al. 2021];
    AR 6, Re 60k bubble/tip interaction [RANS study, AIAA].
  - Stall: multi-surface post-stall data used by Mukherjee & Gopalarathnam.
  - Prop-wing: NCSU / TU Delft slipstream data.
  Store "validated range" (Re, AR, sweep, alpha) per method and show it in the GUI.
- **Fallback chain with logging**: XFoil on the fly -> stored polar mesh -> surrogate (13) ->
  mark strip invalid. Every fallback written to the log and shown on the 3D view; never silent.
- **Convergence and solution-branch reporting**: Newton residual history, number of solution
  branches found, flag when result depends on start guess.
- **Uncertainty as output**: Ncrit band (3), XFoil low-Re bias band, out-of-envelope fraction of
  lift. Report CL, CD, Cm as nominal + band.
- **Reference-free checks**: inviscid limit (option off reproduces upstream results exactly),
  Re -> large limit, symmetry (beta = 0 gives zero side force), mesh/strip convergence.
- **Cross-code checks**: compare LLT/VLM against MachUpX (swept LLT) and AVL on shared cases.

## 7. Suggested order

| Order | Item | Effort | Main payoff |
|---|---|---|---|
| 1 | Sweep correction (1), BL visualization (4), stall diagnostics (6) | Small | Flying wings handled; bubbles, transition, stall risk visible |
| 2 | Ncrit/Tu band (3) + validation suite (section 6) | Small-medium | Honest error bars; regression basis for everything after |
| 3 | Two-mode decambering with Newton (2) | Small-medium | Correct Cm and stall, branches; feeds T6/T7 |
| 4 | Propeller slipstream (8) | Medium | Largest physics gap for powered RC |
| 5 | Wing wake at the tail (5) | Small | Trim and static margin accuracy |
| 6 | Quasi-simultaneous strip VII (7) | Large | Main accuracy step |
| Later | IBL3 (11), unsteady (14), aeroelastic (15) | Very large | Valid at tips, junctions, sweep; dynamics |

Trade-off: items 1-5 stay within strip theory and reuse existing polars and XFoil code (cheap,
low risk); item 7 changes the solver itself (main accuracy gain, but convergence and robustness
work). The validation suite comes early so every later step has a reference.

Scope: planes only (sails, boats, hydrofoils out of scope for this fork).
Open: licences of viiflow, FLOWUnsteady, DUST not checked.

## References (as found; verify before use)

- McGranahan, Selig, Surface oil flow measurements on several airfoils at low Re, AIAA 2003-4067.
  https://m-selig.ae.illinois.edu/pubs/McGranahanSelig-2003-AIAA-2003-4067-LRN-Airfoils.pdf
- Prediction of laminar separation bubble on airfoils at low Reynolds number, Flow Turbul.
  Combust. 2025. https://link.springer.com/article/10.1007/s10494-025-00727-7
- M. Hepperle, Design and analysis of airfoils (methods). https://www.mh-aerotools.de/airfoils/methods.htm
- Toppings, Kurelek, Yarusevych, Laminar separation bubble development on a finite wing, 2021.
  https://kurelek.smithengineering.queensu.ca/wp-content/uploads/2024/10/Toppings-Kurelek-Yarusevych_2021_Laminar-Separation-Bubble-Development-on-a-Finite-Wing.pdf
- Laminar separation bubble formation and bursting on a finite wing.
  https://www.researchgate.net/publication/380367768_Laminar_separation_bubble_formation_and_bursting_on_a_finite_wing
- Freestream turbulence effects on low Re NACA 0012 LSB and lift, Aerosp. Sci. Technol. 2024.
  https://www.sciencedirect.com/science/article/abs/pii/S1270963824002785
- Heintz et al. (DLR), Effect of steps on transition, Ncrit-Tu calibration, 2023.
  https://elib.dlr.de/194486/1/ELIB-Eintrag-2023-HeintzA-194486-PaperPublished.pdf
- Mukherjee, Gopalarathnam, Poststall prediction of multiple-lifting-surface configurations
  using a decambering approach. https://scispace.com/pdf/poststall-prediction-of-multiple-lifting-surface-50ra2k6ks6.pdf
- Paul, Gopalarathnam, Iteration schemes for rapid post-stall prediction using decambering.
  https://www.researchgate.net/publication/263672533
- A low-order method for prediction of separation and stall on unswept wings, arXiv 2006.00107.
  https://arxiv.org/abs/2006.00107
- Spalart, Prediction of lift cells for stalling wings by lifting-line theory, AIAA J. 52(8), 2014,
  doi 10.2514/1.J053135.
- Stall cell prediction using a lifting-surface model, AIAA J., doi 10.2514/1.J060107.
- Stall cells over an airfoil, Parts 1-2, arXiv 2602.09052, 2602.09053 (2026).
- Goates, Hunsaker, Modern implementation and evaluation of lifting-line theory for complex
  geometries, J. Aircraft 60(2), 2022. MachUpX: https://machupx.readthedocs.io
- Nonlinear vortex lattice method for stall prediction, MATEC Web Conf. (EASN 2019).
  https://www.matec-conferences.org/articles/matecconf/pdf/2019/53/matecconf_easn2019_02006.pdf
- Quasi-simultaneous viscous-inviscid interaction for 3D turbulent wing flow, Univ. Groningen.
  https://research.rug.nl/en/publications/quasi-simultaneous-viscous-inviscid-interaction-for-three-dimensi/
- Ramos-Garcia et al., A quasi-3D viscous-inviscid interaction code: Q3UIC, J. Phys. Conf. Ser.
  555, 2014. https://iopscience.iop.org/article/10.1088/1742-6596/555/1/012041/pdf
- Fidkowski, mfoil, 2023. https://websites.umich.edu/~kfid/codes.html
- Ranneberg, Viiflow - a new inverse viscous-inviscid interaction method, AIAA 2019.
  https://awesco.tudelft.nl/publication/ranneberg-2019-a/
- Fast numerical modeling of propeller-wing aerodynamic interactions, AIAA J.
  https://arc.aiaa.org/doi/10.2514/1.J064764
- Low-order modeling of propeller-wing interaction (NCSU thesis).
  https://repository.lib.ncsu.edu/bitstream/handle/1840.20/39060/etd.pdf
- Wing within propeller slipstream at low Re, Trans. JSASS 67(1), 2024.
  https://www.jstage.jst.go.jp/article/tjsass/67/1/67_T-23-16/_article
- Sharma, Actor, Bosler, Data-informed lifting line theory, arXiv 2603.29051 (2026), J. Aircraft.
  https://arxiv.org/abs/2603.29051
- Drela, Three-dimensional integral boundary layer formulation for general configurations, AIAA
  2013; slides "Fast 3D viscous calculation methods", 2014.
  https://web.mit.edu/drela/Public/Drela_Boeing_6May14.pdf
- Zhang, Drela et al., Closure modeling for 3D IBL using physics-constrained neural network,
  SciTech 2022; Zhang PhD thesis MIT 2022. https://dspace.mit.edu/handle/1721.1/147502
- Sharpe, Hansman, NeuralFoil, arXiv 2503.16323 (2025). https://arxiv.org/abs/2503.16323
- Ramesh et al., Discrete-vortex method with novel shedding criterion (LESP), JFM 2014;
  Narsipur et al. 2023. https://eprints.gla.ac.uk/298525/1/298525.pdf
- Non-linear unsteady vortex-lattice method for rotorcraft (DUST + 2D viscous data), Aeronaut. J.
  https://www.cambridge.org/core/journals/aeronautical-journal/article/abs/nonlinear-unsteady-vortexlattice-method-for-rotorcraft-applications/724D43C209EC3CE4F7E3692A303940B7
- FLOWUnsteady (BYU). https://github.com/byuflowlab/FLOWUnsteady
