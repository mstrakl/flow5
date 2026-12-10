/****************************************************************************

    flow5 application
    Copyright (C) 2025 André Deperrois 
    
    This file is part of flow5.

    flow5 is free software: you can redistribute it and/or modify it
    under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License,
    or (at your option) any later version.

    flow5 is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty
    of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
    See the GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with flow5.
    If not, see <https://www.gnu.org/licenses/>.


*****************************************************************************/


#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include "cli.h"
#include "cli_common.h"

namespace
{
    struct CommandInfo
    {
        QString name;
        QString usage;
        QString summary;
    };

    QList<CommandInfo> const &commands()
    {
        static QList<CommandInfo> const list =
        {
            {"info",      "info <project.fl5>",
             "foils, foil polars, planes (wings, fuses, mass, CoG) and plane polars of a project; polars with viscous extension options add ext, ext_propellers, ext_elastic_wings"},
            {"plane get", "plane get <project.fl5> <plane name> -o <file.xml> [--force]",
             "write an xfl plane to a plane XML file (SI units, foils referenced by name)"},
            {"plane put", "plane put <project.fl5> <file.xml> --save <out.fl5> [--replace] [--force]",
             "import a plane XML into a copy of the project; --replace replaces a plane of the same name, keeping its polars emptied"},
            {"polar get", "polar get <project.fl5> --plane <plane name> --polar <polar name> -o <file.xml> [--force]",
             "write the definition of a plane polar (the analysis, not its results) to a polar XML file (SI units)"},
            {"polar put", "polar put <project.fl5> <file.xml> --save <out.fl5> [--plane <name>] [--name <polar name>] [--replace] [--force]",
             "add a plane polar definition to a copy of the project (plane: --plane, else the one named in the XML); --replace replaces a polar of the same name and deletes its operating points"},
            {"run-polar", "run-polar <project.fl5> --plane <plane name> --polar <polar name> (--range <start> <end> <step> | --values v1,v2,..) --save <out.fl5> [--csv <file.csv>] [--strip-csv <file.csv>] [--bl-csv <file.csv>] [--ext k=v,..] [--ext-clear] [--elastic <structure.json>] [--props <file.json>] [--log <file>] [--threads N] [--force]",
             "run a plane polar (T1 to T7, panel/VLM methods) at the given values on a copy of the project, as the GUI does; "
             "values: T1 and T2 and T3 alpha (deg), T4 speed (m/s), T5 beta (deg), T6 and T7 control parameter (dimensionless: T6 interpolates the polar's ranges from min (0) to max (1), T7 scales the flap settings); "
             "the JSON key 'variable' names it; --range includes the end value, --values are merged and sorted, a value already in the polar replaces that operating point; "
             "results in SI, angles in deg, wind-axes CL/CD, Cl/Cm/Cn about the polar CoG; T8 and LLT are refused; --threads sets the panel solver threads (default: the library's, 1); "
             "--strip-csv writes one row per (point, wing, strip) with the span distribution and the viscous extension columns; "
             "--bl-csv writes the boundary layers captured with --ext bl=1 (XFoil on-the-fly polars only), one row per (point, wing, strip, side, station); "
             "--ext sets the opt-in viscous extensions (keys sweep, diag, lesp_crit, bl, tailwake, tailwake_apply, decamber, hysteresis, bodybl, bodybl_xtr, prop, prop_forces, elastic, surrogate, ncrit_band=off|dlr, tu=<percent>|tunnel|calm|thermal|propwash; ncrit_band=dlr also runs the polar at the low and high Ncrit of Tu, stored as the polars \"<polar> Ncrit=<x>\", with a \"band\" per point and CL_lo..Cm_hi CSV columns; all off by default = upstream results; hysteresis=1 runs the values up, then down on a copy \"<polar> down\"; decamber=1 cannot be combined with --props; see meta/doc/viscous_extensions.md); "
             "the run uses the viscous extension options stored with the polar: --ext changes only the keys it lists, --props and --elastic replace the stored propellers and "
             "structure; --ext-clear starts from all off (upstream results) instead of the stored options; the effective options are stored with the polar in the --save project; "
             "the JSON entry 'ext' lists them when they differ from the defaults, 'ext_source' says where they come from (polar, command line, polar+command line); "
             "a conflict with a stored option is a usage error that names it; "
             "--props <file.json> turns on the EXPERIMENTAL propeller slipstream (not validated: trends only, not for design or stability; actuator disks, T1 to T5 polars with the quad or uniform-triangle panel methods) "
             "with the propellers of the file ({\"propellers\": [{\"hub_m\": [x,y,z], \"axis\": [-1,0,0], \"diameter_m\": D, \"hub_diameter_m\": d, \"rotation\": 1, \"thrust_N\": T, \"torque_Nm\": Q}]} or \"CT\", \"CP\", \"rpm\"; body axes x aft, y right, z up); "
             "thrust and torque are reported per point under 'propellers' and added to the forces only with --ext prop_forces=1; "
             "--elastic reads the wing stiffness file and turns on the static aeroelastic twist (key elastic; T1, T2, T3; VLM, quad panels, uniform triangles): "
             "an \"aeroelastic\" object per point (converged, iterations, tip twist in deg nose up > 0, tip deflection in m) and the tip_twist_deg, tip_defl_m, elastic_iter CSV columns; "
             "a diverged or unconverged point is not stored; "
             "exit 1 if not every value gave a stored point (the points that did are saved)"},
            {"modes", "modes <project.fl5> --plane <plane name> --polar <polar name> [--ctrl <value> | --all] [--csv <file.csv>] [--force]",
             "eigenvalues, modes (short period, phugoid, Dutch roll, roll, spiral as flow5 identifies them), eigenvectors, state matrices and stability derivatives of the stored T7 operating points "
             "(all by default); stability axes at the trimmed state, SI, state (u,w,q,theta) and (v,p,r,phi); see meta/doc/T7_stability_and_control.md"},
            {"foil get", "foil get <project.fl5> --foil <name> -o <out.dat> [--force]",
             "export a foil of a project to a .dat file (7 decimals)"},
            {"foil import", "foil import <project.fl5> <file.dat> --save <out.fl5> [--name <name>] [--replace] [--force]",
             "add the foil of a .dat file to a copy of the project"},
            {"foil naca", "foil naca <4 or 5 digits> [--panels N] [--name <name>] [--project <in.fl5>] (--save <out.fl5> | -o <out.dat>) [--replace] [--force]",
             "NACA 4/5 digit foil (default 100 nodes, name 'NACA dddd'); with --save and no --project a new project with this foil is created"},
            {"foil flap", "foil flap <source> (--te|--le) --hinge-x <frac chord> [--hinge-y <frac thickness>] [--angle-deg a] [--permanent] | --off  <targets>",
             "define or remove a flap hinge (angle 0: the deflection comes from the polars); +angle is down; --permanent bakes a TE deflection into the geometry"},
            {"foil repanel", "foil repanel <source> --panels N [--amplitude 0..1] | --xfoil [--cv-par ..]  <targets>",
             "repanel with the foil spline (bunch amplitude) or with XFoil paneling"},
            {"foil normalize", "foil normalize <source> [--derotate] <targets>",
             "chord to length 1 with the leading edge at the origin; --derotate first aligns the chord with x"},
            {"foil set", "foil set <source> [--thickness t] [--x-thickness x] [--camber c] [--x-camber x] <targets>",
             "set max thickness / camber and their positions (fractions of the chord)"},
            {"foil tegap", "foil tegap <source> --gap <frac chord> [--blend <0..0.99>] <targets>",
             "set the trailing edge gap, blended exponentially along the chord"},
            {"foil le", "foil le <source> --radius-factor f [--blend <frac chord>] <targets>",
             "scale the leading edge radius (thickness near the LE) by about f"},
            {"foil interpolate", "foil interpolate (<project.fl5> --foil-a A --foil-b B | <a.dat> <b.dat>) --frac f <targets>",
             "interpolate two foils: (1-f)*A + f*B, same node count required"},
            {"foil surrogate", "foil surrogate <project.fl5> --foil <name> --re <Re> --alpha <start> <end> <step> [--ncrit n] [--xfoil] [--csv <file.csv>] [--force]",
             "NeuralFoil surrogate polar (model 'medium', a fit of XFoil, not of experiments): Cl, Cd, Cm (c/4), XTr top/bot and the confidence 0..1 per alpha (deg), "
             "free transition, default ncrit 9; the CST fit of the foil's nodes and its residuals are in 'cst_fit'; --xfoil adds flow5's XFoil results at the same angles (Cl_xfoil, ..., null where XFoil does not converge)"},
        };
        return list;
    }

    cli::Result helpResult(QString const &only = QString())
    {
        cli::Result r;
        QJsonArray arr;
        for(CommandInfo const &c : commands())
        {
            if(!only.isEmpty() && c.name!=only) continue;
            QJsonObject o;
            o["name"] = c.name;
            o["usage"] = c.usage;
            o["summary"] = c.summary;
            arr.append(o);
        }
        r.json["commands"] = arr;
        r.json["usage"] = "flow5-cli <command> [args]";
        r.json["output"] = "one JSON object on stdout; messages on stderr; exit codes 0 ok, 1 command failed, 2 usage error";
        r.json["units"] = "SI (m, kg, deg); XML files are written and read in SI; foil quantities are fractions of the chord";
        r.json["foil_targets"] = "foil commands need --save <out.fl5> and/or -o <out.dat>; sources: <project.fl5> --foil <name>, or a .dat file";
        return r;
    }

    bool isHelp(QString const &s) {return s=="--help" || s=="-h" || s=="help";}

    cli::Result dispatch(QStringList const &args, cli::Context &ctx)
    {
        if(args.isEmpty())
            return cli::usageError("no command given; run 'flow5-cli --help' for the list of commands");

        QString cmd = args.first();
        QStringList rest = args.mid(1);

        if(isHelp(cmd)) return helpResult();

        if(cmd=="info")
        {
            if(rest.size()==1 && isHelp(rest.first())) return helpResult("info");
            return cli::cmdInfo(rest, ctx);
        }
        if(cmd=="run-polar" || cmd=="modes")
        {
            if(rest.size()==1 && isHelp(rest.first())) return helpResult(cmd);
            return cmd=="modes" ? cli::cmdModes(rest, ctx) : cli::cmdRunPolar(rest, ctx);
        }
        if(cmd=="plane")
        {
            if(rest.isEmpty() || isHelp(rest.first()))
            {
                if(rest.isEmpty()) return cli::usageError("plane: missing subcommand (expected: get or put)");
                return helpResult();
            }
            QString sub = rest.first();
            QStringList subArgs = rest.mid(1);
            if(sub=="get" || sub=="put")
            {
                if(subArgs.size()==1 && isHelp(subArgs.first())) return helpResult("plane "+sub);
                return sub=="get" ? cli::cmdPlaneGet(subArgs, ctx) : cli::cmdPlanePut(subArgs, ctx);
            }
            return cli::usageError(QString("plane: unknown subcommand '%1' (expected: get or put)").arg(sub));
        }
        if(cmd=="polar")
        {
            if(rest.isEmpty()) return cli::usageError("polar: missing subcommand (expected: get or put)");
            if(isHelp(rest.first())) return helpResult();
            QString sub = rest.first();
            QStringList subArgs = rest.mid(1);
            if(sub=="get" || sub=="put")
            {
                if(subArgs.size()==1 && isHelp(subArgs.first())) return helpResult("polar "+sub);
                return sub=="get" ? cli::cmdPolarGet(subArgs, ctx) : cli::cmdPolarPut(subArgs, ctx);
            }
            return cli::usageError(QString("polar: unknown subcommand '%1' (expected: get or put)").arg(sub));
        }
        if(cmd=="foil")
        {
            QString choices = cli::foilSubcommands().join(", ");
            if(rest.isEmpty()) return cli::usageError(QString("foil: missing subcommand (expected: %1)").arg(choices));
            QString sub = rest.first();
            QStringList subArgs = rest.mid(1);
            if(isHelp(sub)) return helpResult();
            if(subArgs.size()==1 && isHelp(subArgs.first()))
            {
                if(!cli::foilSubcommands().contains(sub)) return cli::usageError(QString("foil: unknown subcommand '%1' (expected: %2)").arg(sub, choices));
                return helpResult("foil "+sub);
            }
            return cli::cmdFoil(sub, subArgs, ctx);
        }
        return cli::usageError(QString("unknown command '%1'; run 'flow5-cli --help' for the list of commands").arg(cmd));
    }
}


int cli::run(QStringList const &args, QTextStream &out, QTextStream &err)
{
    setSI(); // the XML files are written and read in the current units: set explicitly, never rely on defaults

    Context ctx(err);
    Result r = dispatch(args, ctx);

    QJsonObject json = r.json;
    json["ok"] = (r.code==EXIT_SUCCEEDED);
    json["flow5_version"] = versionString();
    if(r.code!=EXIT_SUCCEEDED)
    {
        json["error"] = r.error;
        err << "error: " << r.error << "\n";
    }
    if(!ctx.warnings.isEmpty())
    {
        json["warnings"] = QJsonArray::fromStringList(ctx.warnings);
        for(QString const &w : ctx.warnings) err << "warning: " << w << "\n";
    }

    out << QJsonDocument(json).toJson(QJsonDocument::Compact) << "\n";
    out.flush();
    err.flush();
    return r.code;
}
