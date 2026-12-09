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
             "foils, foil polars, planes (wings, fuses, mass, CoG) and plane polars of a project"},
            {"plane get", "plane get <project.fl5> <plane name> -o <file.xml> [--force]",
             "write an xfl plane to a plane XML file (SI units, foils referenced by name)"},
            {"plane put", "plane put <project.fl5> <file.xml> --save <out.fl5> [--replace] [--force]",
             "import a plane XML into a copy of the project; --replace replaces a plane of the same name, keeping its polars emptied"},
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
        r.json["units"] = "SI (m, kg, deg); XML files are written and read in SI";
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
