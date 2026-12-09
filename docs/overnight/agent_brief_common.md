# Common brief for item agents (overnight run)

## Setup (do first)
- Your worktree may have been created from `main`. Run `git checkout -B <your-branch> feature/cli`
  (or `git reset --hard feature/cli` on your worktree branch) so you start from the current `feature/cli`.
  Verify `git log --oneline -1` shows the latest feature/cli commit and that `flow5-lib/api/viscext.h` exists.
- Read: `CLAUDE.md` (style, CRLF rules, priorities), `docs/overnight/codemap.md`, `meta/doc/viscous_extensions.md`,
  `flow5-lib/api/viscext.h`, and your item in `ideas_for_the_future.md` (untracked; read it from
  /home/m.strakl/Documents/Mitja/flow5/ideas_for_the_future.md).

## Framework (already merged)
- Options: `ViscExtOptions` (viscext.h), one block per idea item. To add an option: field in your item's block,
  key in `toString()`, `fromKeyValues()` and (if it changes results) `anyActive()`. All defaults = off = upstream.
- Per-strip runtime results: `StripExt` = `SpanDistribs::m_Ext` (empty by default; `m_Ext.resize(n)` only when your
  option is active). Flags `StripExt::StripFlag` Clamped 1, StallCell 2, LEStall 4, SweepCorrected 8, BLCaptured 16
  (add new bits at the end if needed). Not serialized (owner decision: no .fl5 change).
- Task options: `PlaneTask::m_ViscExt` (`viscExt()`), copied from `PlaneTask::s_ViscExt` in the constructor.
  LLT: `LLTTask::defaultViscExt()/setDefaultViscExt()`.
- CLI: `run-polar --ext k=v,...` (bad input exit 2), `--strip-csv <file>` (columns in `stripColumns()`,
  flow5-cli/src/stripcsv.cpp; update the exact header string in `TestCli::runPolarExtAndStripCsv`).
- GUI: `ViscExtDlg` (flow5-app/interfaces/editors/analysis3ddef/viscextdlg.{h,cpp}); one group box per item.
  New span graph variable: append name to both lists in planeopp.cpp (static + `setVariableNames`), add a `case`
  in `XPlane::fillWOppCurve` (default falls to case 0, so every index needs a case), update `variableCount()` in tst_gui.
- Run CLI in the container: `scripts/flow5cli.sh --root <your worktree> -- run-polar ...` (after `./docker/dev.sh cli`).
- Test model: copy `/home/m.strakl/Documents/Mitja/flow5/projects/EvisMk2_v0.43.fl5` to a scratch dir (NEVER write to
  projects/). Plane `Evis_Mk2_0.41`, polar `T2-TriUniform-ThinSurf` (viscous, interpolated, NCrit 9, TRIUNIFORM).
  Baseline outputs (options off): /home/m.strakl/Documents/Mitja/flow5/results/overnight/baseline/ (t2.csv, alpha -4..14 step 2).

## Rules
- Option off ⇒ results bit-identical to upstream (check: run-polar T2 alpha 0,4 with and without your change,
  compare --csv byte-for-byte). Add a test for this where practical.
- Only add to flow5-lib/api; no Qt in flow5-lib; computation in lib, dialogs/plots in app. Keep line endings
  (CRLF files: planetask.cpp, xplane.cpp, planeopp.cpp, mainframe.cpp, check others with `file`). No reformatting.
- Named constants with unit + source; `// ASSUMPTION:` comments for any convention not verified; equations referenced.
- Never fail silently: flags + messages in task log; NaN/inf checks.
- Build/test from your worktree root: `./docker/dev.sh build`, `./docker/dev.sh test`, `./docker/dev.sh cli`.
  Redirect logs to files; grep `error|warning:` (touched files) and `Totals|FAIL`. Max one docker job at a time.
- Docs: add your section in `meta/doc/viscous_extensions.md` (replace the "planned" note): what it does, equations,
  conventions/assumptions table rows, CLI keys, GUI location, limitations, validation done.
- Commit in your worktree branch, one commit, `(+) <item>: <what>` ≤ 20 words, no Co-Authored-By/watermark.

## Report back (≤ 400 words)
Branch + commit, files touched, test Totals lines, option-off identity evidence, a short numeric demo on the Evis
copy (table: quantity, off, on, unit), ASSUMPTIONs ranked by cost if wrong, limitations, anything unfinished.
Time limit ~2.5 h. Stuck > 30 min on one problem → stop and report diagnosis.
