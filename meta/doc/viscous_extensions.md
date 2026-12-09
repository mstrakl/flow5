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

Planned.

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
