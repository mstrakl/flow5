# flow5
flow5 is a potential flow solver with built-in pre- and post- processing functionalities. Its purpose is to make the preliminary designs of wings, planes, hydrofoils and sails reliable, fast and user-friendly.

It is version 7 of the legacy project xflr5.


# Remaining developments 
- Fix bugs and implement minor improvements depending on user requests
- ~~Either complete or remove currently inoperative features, e.g. plane optimization, advanced editors~~
- Consider adding force location to extra-drag input
- Continue to clean the code and to improve the API 
- Clean the documentation

# Viscous extensions (Axis fork)
Opt-in corrections and diagnostics for viscous plane analyses; all off by default (results identical to upstream). Details, equations, assumptions and limits: [meta/doc/viscous_extensions.md](meta/doc/viscous_extensions.md). The options belong to each plane polar and are saved with the project and the per-strip results (a block appended to the .fl5 that upstream flow5 ignores) and in the polar XML. Set in the GUI (*Analysis* > *Viscous extensions...*, for the selected polar) or on the command line, on top of the polar's stored options:
- `flow5-cli run-polar ... --ext key=value,...`: sweep, decamber, hysteresis, ncrit_band, tu, bl, tailwake, tailwake_apply, diag, lesp_crit, bodybl, bodybl_xtr, prop, prop_forces, elastic, surrogate
- `--ext-clear`: ignore the options stored with the polar (all off, as upstream)
- `--props <file.json>`: propeller slipstream (actuator disks)
- `--elastic <structure.json>`: static aeroelastic twist
- `--strip-csv <file.csv>`: per-strip results of the extensions
- `--bl-csv <file.csv>`: boundary layers captured with `--ext bl=1`
- `flow5-cli foil surrogate <project.fl5> --foil <name> --re <Re> --alpha <start> <end> <step>`: NeuralFoil polar of a foil

The NeuralFoil weights compiled into flow5-lib are MIT licensed; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).


# Versioning
The version is defined in one place only: `MAJOR_VERSION` and `MINOR_VERSION` in [flow5-lib/api/fl5core.h](flow5-lib/api/fl5core.h).

To bump the version, edit those two defines and nothing else. Everything else reads them:
- the GUI (window title, About box, log headers) through `fl5::versionName()`,
- `flow5-app/flow5-app.pro`, which parses the header to set qmake's `VERSION`,
- the packaging scripts, through `packaging/version.sh`.

Release tags must match the header, e.g. `v7.60` for `MAJOR_VERSION 7` / `MINOR_VERSION 60`: CI builds triggered by a tag name the packages after the tag, not the header.

# API 

## Implementation
Please note that the API is still in an experimental state and subject to change. 

The intent is to stabilize both the source code and the API by the end of 2026. 

Even though the main part of the intended refactoring has been completed with v7.57, deprecation or even discontinuation of interfaces are still likely until the end of the year.

## Examples
- XFoilRun: Construction of a NACA foil and calculation of a type 1 polar using XFoil.
- XFoilBatchRun: Construction of a NACA foil and multi-threaded calculation of a 2d polar mesh.
- PlaneRun1: Construction of an xfl-type plane with no fuselage and calculation of a type 2 polar with viscous drag evaluated on the fly. Shows how to use custom units.
- PlaneRun2: Construction of an xfl-type plane with a NURBS type fuselage, construction of a conforming mesh, and calculation of a type 2 polar.
- PlaneRun3: Import of an stl-type plane from a mesh file, configuration of the trailing edge and calculation of a type 1 polar.
- PlaneRun4: Import of a plane and a polar from xml files, construction of a conforming mesh, and calculation of a type 1 polar.
- PlaneRun5: Import of an STL-type fuselage into an xfl-type plane.
- PlaneRun6: Import of a fuselage from a STEP file into an xfl-type plane.
