# Assumptions and open decisions (ranked by cost if wrong; highest first)

| # | Cost | Item | Assumption / workaround | Where | To decide |
|---|---|---|---|---|---|
| A1 | High | all | New options not stored in .fl5/polar; per-strip extension results runtime-only (lost on save/reload) | viscext.h | Persist in .fl5 (format bump)? |
| A2 | Med | 10 | ML-corrected LLT would need LLT in `run-polar` (currently refused) | roadmap | Allow LLT in CLI? |
| A3 | Low | 16, 7 | viiflow licence not found; DUST licence only from project site | viscous_roadmap.md | Check before reuse |
| A4 | Med | validation | UIUC coordinate .dat files have no explicit licence (polar data: free use with citation); committed in tests/data/validation/coords | tests/data/validation | Keep in repo? |
| A5 | Med | 4, finite wing | No numeric LSB-position tables or finite-wing low-Re CL/CD tables found (only plots); no digitising done | tests/data/validation/README.md | Digitise plots / supply data? |
