# flow5-cli: command line tool

`flow5-cli` is a headless tool (QtCore only, on `flow5-lib` and `flow5-io-lib`) that inspects `.fl5` projects, edits
foils, planes and plane polars, and runs plane analyses as the GUI does. It is meant for scripts and for automated
use, for example by an AI agent.

Status: it is not yet built by `flow5.pro` or shipped in the packages. Build it with `./docker/dev.sh cli`; it uses the
libraries from the main build in `build/<config>/`.

## Build and run

    ./docker/dev.sh build && ./docker/dev.sh cli      # -> build/release/flow5-cli/flow5-cli
    scripts/flow5cli.sh -- --help                     # all commands with usage and description (JSON)
    scripts/flow5cli.sh -- info projects/model.fl5

`scripts/flow5cli.sh [--cfg release|debug] -- <args>` runs the tool in the build container. File arguments must be
below the repository or in `/tmp`, because those are the only paths mounted.

## Rules

- **Input projects are never modified.** Every command that changes a project writes a copy (`--save <out.fl5>`).
  Existing output files are refused unless `--force` is given.
- **Output:** one compact JSON object on stdout (`ok`, `flow5_version`, results, `warnings`, `error`); messages and
  progress go to stderr.
- **Exit codes:** 0 ok, 1 the command failed, 2 usage error (a refused option combination counts as a usage error).
- **Units:** SI (m, kg, m/s), angles in degrees. Foil quantities are fractions of the chord. XML files are written
  and read in SI at full precision.
- **Conventions:** `run-polar` gives wind-axis CL/CD and Cl/Cm/Cn about the polar's CoG; the JSON key `conventions`
  states them in full.

## Commands

| Command | What it does |
|---|---|
| `info <project.fl5>` | foils, foil polars, planes (wings, fuselages, mass, CoG), plane polars |
| `plane get` / `plane put` | write a plane to plane XML / import a plane XML into a copy (`--replace` keeps its polars, emptied) |
| `polar get` / `polar put` | write a plane polar definition (the analysis settings, not results) to XML / add one to a copy |
| `run-polar` | run a T1 to T7 plane polar at `--values` or `--range`. Writes `--csv` with the points, `--strip-csv` with the span distribution, and `--bl-csv` with the boundary layers. Viscous extensions via `--ext k=v,..`, `--props`, `--elastic` (`meta/doc/viscous_extensions.md`). T8 and LLT are refused |
| `modes` | eigenvalues, modes, state matrices and stability derivatives of the stored T7 points (all, or `--ctrl`); see `T7_stability_and_control.md` |
| `foil get` / `foil import` / `foil naca` | export a foil to .dat, import a .dat, make a NACA 4/5-digit foil |
| `foil flap` / `repanel` / `normalize` / `set` / `tegap` / `le` / `interpolate` | foil edits as in the GUI's foil designer. Sources are `<project.fl5> --foil <name>` or a `.dat`; targets are `--save <out.fl5>` and/or `-o <out.dat>` |
| `foil surrogate` | NeuralFoil polar of a foil (optionally next to XFoil, `--xfoil`) |

`scripts/flow5cli.sh -- --help` gives the exact usage and description of every command; this table is only an overview.

Replacing a foil (`foil import --replace`, and the other edits to the same name) deletes its foil polars. It also
deletes the results of planes that use the foil; their polars are kept, emptied. Replacing a plane follows the same rule.

## Example

    P=projects/EvisMk2_v0.53_cad0.1-19.fl5
    scripts/flow5cli.sh -- info $P
    scripts/flow5cli.sh -- run-polar $P --plane Evis_Mk2_0.53_cad0.1-19 --polar T2-TriUniform-ThinSurf \
        --range -4 10 2 --save /tmp/evis_t2.fl5 --csv /tmp/evis_t2.csv
    scripts/flow5cli.sh -- modes /tmp/evis_t7.fl5 --plane Evis_Mk2_0.53_cad0.1-19 --polar T7-TriUniform-ThinSurf --all

## Tests

`TESTS=cli ./docker/dev.sh test` runs `tests/cli`. Some tests need a real project: set `FLOW5_TEST_EVIS` to a copy of
`EvisMk2_v0.43.fl5` (see `docker/README.md`).
