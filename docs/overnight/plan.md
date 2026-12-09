# Overnight plan: ideas_for_the_future.md

Owner decisions (2026-12-09): no .fl5/polar-XML change (options = lib statics set by GUI settings
(QSettings) and CLI flags; new per-strip results runtime-only); only ADD to flow5-lib/api; GUI included;
downloads OK; conventions below OK but must be documented; agents commit on worktree branches, orchestrator
merges into feature/cli; no push; max 6 docker jobs; projects/*.fl5 read-only (EvisMk2_v0.43 newest).

## Architecture (foundation, wave 0)
- `flow5-lib/api/viscext.h` (+ .cpp): `struct ViscExtOptions` (all off by default = upstream results
  bit-identical), `struct StripExt` (runtime-only per-strip vectors), stored as `SpanDistribs::m_Ext`
  (not serialized). `PlaneTask::s_ViscExt` static default copied into each task at start (deterministic).
- CLI: `run-polar --ext key=value[,key=value...]` sets options; `--strip-csv <file>` writes per-strip
  results of every op point (SpanDistribs + StripExt columns).
- GUI: `ViscExtDlg` (Analysis menu "Viscous extensions..."), QSettings persistence; StripExt arrays as
  span-distribution graph variables.
- Doc: `meta/doc/viscous_extensions.md`, one section per item + assumptions/conventions table.

## Conventions (owner-approved, document in meta/doc)
- Sweep Lambda = local quarter-chord sweep from successive strip c/4 points. Simple sweep theory:
  Re_n = Re cos L, alpha_n = alpha / cos L, Cl = Cl_n cos^2 L, Cd from normal polar (ASSUMPTION: Cd_n*cos^?; document).
- Ncrit band: DLR Ncrit1 = 2.13 - 6.18 log10(Tu), Ncrit2 = 5 - 6.18 log10(Tu) (Tu as fraction? check paper; ASSUMPTION
  Tu in %, as in Mack form) ; Mack Ncrit = -8.43 - 2.4 ln(Tu) (Tu fraction). Presets Tu: tunnel 0.05 %,
  calm 0.1 %, thermal 0.5 %, prop wash 2 %.
- eta_t (tail q ratio) output only unless `tailwake_apply=1`.
- LESP_crit default 0.2, settable.

## Waves
| Wave | Item | Agent | Notes |
|---|---|---|---|
| 0 | Foundation | opus | must merge before wave 1 |
| 0 | Validation data + reference script (section 6) | sonnet | tests/data/validation, scripts/ |
| 0 | Design notes for 7,10,11,12,13,14,15,16 | sonnet | meta/doc/viscous_roadmap.md |
| 1 | 1 sweep correction (VLM strips + LLT) | sonnet | |
| 1 | 6 stall diagnostics (stall cell, LESP, clamp per strip, hysteresis sweep) | sonnet | |
| 1 | 4 BL capture OTF + 3D overlay | sonnet/opus | generic strip colour overlay in 3D view |
| 1 | 5 wing wake at tail (eta_t, downwash) | sonnet | |
| 2 | 3 Ncrit/Tu band | sonnet | |
| 2 | 2 two-mode decambering Newton | opus | |
| 2 | 9 body BL (Thwaites + Head) | sonnet | |
| 3 | 8 propeller slipstream (BEM + tube) | opus | |
| 3 | stubs for 7,10,13 + evidence run, report | sonnet/haiku | |

Evidence: tests output, CLI transcripts on EvisMk2_v0.43 copy (options off == baseline bit-identical;
on: plots), GUI offscreen screenshots. Baseline outputs: results/overnight/baseline/.
