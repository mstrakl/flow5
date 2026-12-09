# Assumptions and open decisions (ranked by cost if wrong; highest first)

| # | Cost | Item | Assumption / workaround | Where | To decide |
|---|---|---|---|---|---|
| A1 | High | all | New options not stored in .fl5/polar; per-strip extension results runtime-only (lost on save/reload) | viscext.h | Persist in .fl5 (format bump)? |
| A2 | Med | 10 | ML-corrected LLT would need LLT in `run-polar` (currently refused) | roadmap | Allow LLT in CLI? |
| A3 | Low | 16, 7 | viiflow licence not found; DUST licence only from project site | viscous_roadmap.md | Check before reuse |
| A4 | Med | validation | UIUC coordinate .dat files have no explicit licence (polar data: free use with citation); committed in tests/data/validation/coords | tests/data/validation | Keep in repo? |
| A5 | Med | 4, finite wing | No numeric LSB-position tables or finite-wing low-Re CL/CD tables found (only plots); no digitising done | tests/data/validation/README.md | Digitise plots / supply data? |
| A6 | High | upstream | Upstream bug U1 (docs/upstream_issues.md): T6 viscous loop on multi-wing planes uses wing 1's virtual twist for the tail. Not fixed. | planetask.cpp ~:1420 | Fix upstream behaviour (changes T6 results)? |
| A7 | Med | 5 | `tailwake_apply` scales tail strip forces post-hoc (circulation not re-solved); T7 trim, x_np and derivatives NOT affected (stability path unchanged) | tailwake.cpp, meta/doc §5 | Propagate eta_t into T7 derivatives? |
| A8 | Med | 5 | Schlichting far-wake constants (b_half = 0.25 sqrt(x Cd d), 0.693) from memory, not book-checked (±10-20 % deficit); wake deflected by downwash at tail strip; sigma_0 = 2 theta_inf; fins eta = 1; nearest-y wing strip, no sideslip shift | tailwake.cpp | Verify constants |
| A9 | Low | test infra | Stored baseline t2.csv (run with --threads 8) differs from agents' runs at 1e-15 rel.; identity checks are done against same-flag builds instead | results/overnight/baseline | — |
| A10 | High | 1 | Sweep: Cd = Cd_n (no cos factor); alternatives Cd_n cos L / cos^3 L change CDv by several %. Evis: CDv +7..9 % with sweep=1 | sweepcorrection.cpp, meta/doc §1 | Choose Cd convention |
| A11 | Med | 1 | Deviation from brief: alpha_n = alpha_0n + (alpha - alpha_0)/cos L (not alpha/cos L, which gives lift at zero lift for cambered foils); alpha-driven branches use alpha_0 + Cl/(2 pi cos L). LLT Cm/XCp unscaled; clamp 60 deg | sweepcorrection.cpp | Confirm |
| A12 | Low | 1 | Evis strip sweep: -18.4 deg outer wing panels, +10.6 inner, +41.7 outer elevator (sign only cosmetic, |L| used). LLT sweep only unit-tested, no real LLT run | — | Check geometry matches intent |
| A13 | Med | 3 | Ncrit band only for XFoil on-the-fly polars; interpolated mode refused: upstream lookups (getPlrPointFromCl/Alpha, getZeroLiftAngle) don't filter foil polars by Ncrit (would mix) | ncritband.cpp | Add Ncrit filter to lookups (upstream change)? |
| A14 | Med | 3 | DLR correlation Tu read in percent (paper doesn't state unit next to eqs; magnitude check); clamp Ncrit [0.5, 14]; presets 0.05/0.1/0.5/2 % | ncritband.cpp | Confirm |
| A15 | Med | 4 | Laminar separation = first Cf +→− change at/before transition, reattachment = next −→+; turbulent separation not reported; strip between foils keeps nearer foil's arrays. Two small upstream additions: XFoilTask::setConvergedCallback, XFoil::leadingTrailingEdges getter | stripbl.cpp | OK to touch XFoil-lib/xfoiltask? |
| A16 | High | 6 / upstream | getZeroLiftAngle returns -13.5 deg for the Evis NACA 4412 polars (expected ~-4): first-crossing scan likely hits spurious low-alpha points; also affects upstream alpha-driven viscous lookup (alpha_eff = alpha_0L + Cl/2pi). Not inspected in raw polar data | Polar::getZeroLiftAngle | Check 4412 polars / upstream lookup |
