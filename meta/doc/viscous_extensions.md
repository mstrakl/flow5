# Viscous extensions (opt-in)

Optional corrections and diagnostics for the viscous plane analyses (VLM, panel and LLT methods) of the Axis fork.
Every extension is **off by default**; with all of them off, the results are those of upstream flow5, bit for bit.

## How the options are set

The options are application settings, not part of the analysis definition.

- **GUI**: menu *Analysis* (plane module) → *Viscous extensions...*. The options apply to the analyses started
  afterwards; they are saved with the application settings and restored at the next start.
  *Restore defaults* turns every extension off.
- **CLI**: `flow5-cli run-polar ... --ext key=value[,key=value...]`. Without `--ext` every extension is off, whatever
  the GUI settings are. The JSON output has an `"ext"` entry with all the options when at least one extension is on.

| Key | Values | Default | Item |
|---|---|---|---|
| `sweep` | `1/0`, `true/false`, `on/off` | 0 | 1 Sweep correction |
| `decamber` | integer, 0 = upstream virtual twist loop | 0 | 2 Decambering |
| `bl` | bool | 0 | 4 BL visualisation |
| `tailwake` | bool | 0 | 5 Tail wake, eta_t output only |
| `tailwake_apply` | bool | 0 | 5 Tail wake, apply eta_t to the tail forces |
| `diag` | bool | 0 | 6 Stall diagnostics |
| `lesp_crit` | number > 0 | 0.2 | 6 Stall diagnostics |
| `bodybl` | bool | 0 | 9 Body BL |

An unknown key or an invalid value is refused with a message that names it and the allowed values (CLI exit code 2).

**Not stored in the .fl5 project or in the polar XML.** A project computed with extensions on does not record which
extensions were used: keep the CLI JSON output, or note the settings, with the results.

## Per-strip results

The extensions add per-strip results to the span distributions of the operating points (`SpanDistribs::m_Ext`,
`StripExt` in `flow5-lib/api/viscext.h`): local sweep (deg), Reynolds number normal to the quarter-chord line,
2D lift slope dCl/dalpha (1/deg), leading edge suction parameter LESP, tail dynamic pressure ratio eta_t, and a
bitmask of flags (1 clamped polar lookup, 2 stall cell, 4 leading edge stall, 8 sweep corrected, 16 BL captured).

- They are **run-time only, not saved** with the operating points: a reloaded project has none.
- GUI: span-distribution graph variables *Local sweep (deg)*, *Reynolds normal to c/4*, *2D dCl/dalpha (1/deg)*,
  *LESP*, *Tail dyn. pressure ratio eta_t*; the curves are empty when no extension computed them.
- CLI: `run-polar ... --strip-csv <file.csv>` writes one row per (operating point, wing, strip) with the polar's
  variable, wing name, strip index, `y_m`, `chord_m`, `Re`, `Cl`, `ICd`, `PCd`, `XTrTop`, `XTrBot` (fractions of the
  chord), `VTwist_deg`, `converged`, then `sweep_deg`, `re_normal`, `dclda2d` (1/deg), `lesp`, `eta_t`, `flags`.
  The extension columns are empty cells when not computed. `converged` is `SpanDistribs::m_bConverged` as upstream
  sets it: meaningful for on-the-fly XFoil polars only; with interpolated foil polars it stays 0 for every strip.

## 1 Sweep correction

Planned.

## 2 Decambering

Planned.

## 3 Ncrit/Tu band

Planned.

## 4 BL visualisation

Planned.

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
So the static margin is not changed by this option yet.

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
- No propeller wash (item 8). Not saved with the operating points (run-time only).
- Not available for LLT (refused by the CLI; the LLT task does not use the option).

## 6 Stall diagnostics

Planned.

## 8 Propeller slipstream

Planned.

## 9 Body BL

Planned.

## Conventions and assumptions

Approved by the owner on 2026-12-09; each item section gives the details when it is implemented.

| Quantity | Convention |
|---|---|
| Sweep angle Lambda | Local quarter-chord sweep, from the c/4 points of successive strips; degrees |
| Simple sweep theory | Re_n = Re cos(Lambda), alpha_n = alpha / cos(Lambda), Cl = Cl_n cos^2(Lambda). ASSUMPTION: the scaling of Cd from the normal-section polar is not decided yet; documented with item 1 |
| Ncrit from Tu (DLR) | Ncrit1 = 2.13 - 6.18 log10(Tu), Ncrit2 = 5 - 6.18 log10(Tu). ASSUMPTION: Tu in %, to be checked against the paper with item 3 |
| Ncrit from Tu (Mack) | Ncrit = -8.43 - 2.4 ln(Tu), Tu as a fraction |
| Tu presets | wind tunnel 0.05 %, calm air 0.1 %, thermal 0.5 %, propeller wash 2 % |
| eta_t | Tail dynamic pressure ratio q_tail / q_inf; output only unless `tailwake_apply=1` |
| LESP_crit | Critical leading edge suction parameter, default 0.2, settable (`lesp_crit`) |
| dCl/dalpha 2D | Per degree |
