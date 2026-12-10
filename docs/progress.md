# Progress (Axis fork, feature/cli)

Dated milestones, decisions and rationale. Overnight run 2026-12-09/10: docs/overnight_report.md and
docs/overnight/assumptions.md (open decisions register).

## 2026-12-10 — defaults audit and recommended settings

Owner question: are all overnight extensions off unless switched on explicitly. Code read (ViscExtOptions defaults, gating
of the lib changes since 7e77952, CLI, fork block, GUI): library, CLI and project load default to all off. Exceptions:
U1/U2 fixes always on (owner decision); new GUI polars take the last used options from QSettings (A24, recommended
change: start all off). Identity check (results/overnight/identity) not re-run since 7e77952. Documented in
meta/doc/viscous_extensions.md "Defaults and recommended settings", with recommended settings per purpose.
Owner decisions: recommended settings per purpose adopted as guidance (defaults stay off); new GUI polars start with all
extensions off, dialog button "Last used" loads the last used options (A24 resolved).
Full suite with A24 (FLOW5_TEST_EVIS set): lib 142 + 1 skip, gui 14 + 2 skips, cli 56. Identity check stopped, open (STATUS.md).
Release 7.65 = the commit before the v7.66 bump; feature/cli continues at 7.66.

## 2026-12-10 — viscous-extension options and strip results saved in the project (A1)

Commits 8d59ae3..d0887a8 on feature/cli. Full suite at be51504 (pre-rebase hash; rebased onto a517780, c18172d as d0887a8) (FLOW5_TEST_EVIS set): lib 140 + 1 skip, gui 14 + 2 skips,
cli 56. User doc: meta/doc/viscous_extensions.md "Storage".

Owner-approved design:
- Options (ViscExtOptions incl. propellers and elastic model) belong to each PlanePolar; runs use the polar's options.
- One versioned fork block appended at the end of the .fl5 after the upstream data (ArchiveFormat 500754 unchanged):
  magic "FL5AXFK1", block version, length-prefixed sections and versioned records (flow5-io-lib/api/fl5forkblock.h).
  Polars keyed by (plane, polar); opps by polar + index + alpha/ctrl/beta/QInf, checked on load.
- Upstream ignores the block: all load paths (GUI, FileIO::onLoadProject, io::loadProject) use
  FileIO::serializeProjectFl5, which stops after the boat objects without an end check (code read; HEAD loaded a file with
  4 KiB of random bytes appended).

Decisions taken during implementation:
- Block written only if some polar has non-default options or some opp has extension results: projects without
  extensions save byte-identically to upstream.
- PlaneOpp aeroelastic and body-BL summaries are stored too.
- Statics PlaneTask::s_ViscExt, LLTTask::s_ViscExt/defaultViscExt removed; the GUI keeps "last used" in ViscExtDlg.
- CLI: --ext/--props/--elastic apply on top of the stored options and are written into the polar (--save stores them);
  --ext-clear starts from all off; JSON ext_source. Load warnings reach the CLI JSON (keyword filter on the loader log).
- GUI: dialog edits the selected polar; asks before deleting results of a polar whose options change; polars defined
  afterwards take the last used options (always set: the definition dialogs' static polar can carry other options).
- Ncrit band polars inherit the source options with ncrit_band off.
- Option numbers parsed with the classic locale (strtod followed LC_NUMERIC; Qt sets the system locale).

Limitations / not verified:
- No real upstream binary run on a file with the block.
- Comma-locale lib test skips in the container (no locale installed); checked on the host under sl_SI.
- Evis re-save byte identity vs a pre-change build not checked (lib test on the fixture model only).
- GUI not run interactively; the GUI save/reload test waits 300 ms after the threaded load.
- Polar XML does not keep the elastic model's file path (log-only field).
- Ncrit band polars keep hysteresis=1 from their source (harmless, stored).
