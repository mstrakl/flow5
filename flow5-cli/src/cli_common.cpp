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


#include <cmath>
#include <filesystem>

#include <QDataStream>
#include <QFile>
#include <QFileInfo>
#include <QJsonObject>

#include <api/api.h>
#include <api/fileio.h>
#include <api/fl5core.h>
#include <api/foil.h>
#include <api/flow5-io.h>
#include <api/objects2d.h>
#include <api/objects3d.h>
#include <api/plane.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/units.h>

#include "cli_common.h"


QJsonValue cli::Context::num(double value, QString const &what)
{
    if(!std::isfinite(value))
    {
        warnings.append(QString("non-finite value replaced by null: %1").arg(what));
        return QJsonValue(QJsonValue::Null);
    }
    return QJsonValue(value);
}


QString cli::polarTypeName(xfl::enumPolarType type)
{
    int idx = int(type);
    if(idx>=int(xfl::T1POLAR) && idx<=int(xfl::T8POLAR)) return QString("T%1").arg(idx-int(xfl::T1POLAR)+1);
    return QString("other");
}


QString cli::parseArgs(QStringList const &args, QStringList const &valueOptions, QStringList const &flagOptions, ParsedArgs &parsed)
{
    parsed = ParsedArgs();
    for(int i=0; i<args.size(); i++)
    {
        QString const &a = args.at(i);
        if(!a.startsWith('-') || a=="-")
        {
            parsed.positionals.append(a);
            continue;
        }

        QString name = a;
        QString value;
        bool bInlineValue = false;
        if(a.startsWith("--") && a.contains('='))
        {
            name  = a.section('=', 0, 0);
            value = a.section('=', 1);
            bInlineValue = true;
        }

        if(valueOptions.contains(name))
        {
            if(!bInlineValue)
            {
                if(i+1>=args.size()) return QString("option %1 needs a value (expected: %1 <value>, found: end of arguments)").arg(name);
                value = args.at(++i);
            }
            if(parsed.options.contains(name)) return QString("option %1 given more than once").arg(name);
            parsed.options.insert(name, value);
        }
        else if(flagOptions.contains(name) && !bInlineValue)
        {
            if(!parsed.flags.contains(name)) parsed.flags.append(name);
        }
        else
        {
            QStringList known = valueOptions + flagOptions;
            return QString("unknown option '%1' (known options: %2)").arg(a, known.isEmpty() ? QString("none") : known.join(", "));
        }
    }
    return QString();
}


QString cli::checkPositionals(ParsedArgs const &parsed, int expected, QString const &description)
{
    if(parsed.positionals.size()!=expected)
        return QString("expected %1 positional argument(s) (%2), found %3").arg(expected).arg(description).arg(parsed.positionals.size());
    return QString();
}


void cli::setSI()
{
    Units::g_LengthUnit   = Units::M;
    Units::g_SpeedUnit    = Units::MS;
    Units::g_AreaUnit     = Units::M2;
    Units::g_MassUnit     = Units::KG;
    Units::g_ForceUnit    = Units::N;
    Units::g_MomentUnit   = Units::NM;
    Units::g_PressureUnit = Units::PA;
    Units::g_InertiaUnit  = Units::KGM2;
    Units::g_FluidUnitType = Units::IS;
    globals::updateUnits();
}


cli::ObjectGuard::ObjectGuard()  {globals::deleteObjects();}
cli::ObjectGuard::~ObjectGuard() {globals::deleteObjects();}


namespace
{
    /** True if a line of the loader's log reports a problem; the other lines are progress messages */
    bool isLoadProblem(QString const &line)
    {
        static QStringList const words = {"warning", "error", "corrupt", "skipped", "ignored", "newer version", "unknown"};
        QString const low = line.toLower();
        for(QString const &w : words) if(low.contains(w)) return true;
        return false;
    }
}


QString cli::loadProjectFile(QString const &path, QStringList &warnings)
{
    QFileInfo fi(path);
    if(!fi.exists())      return QString("project file not found: %1").arg(path);
    if(!fi.isFile())      return QString("project path is not a file: %1").arg(path);

    globals::deleteObjects(); // the loader appends to the object stores

    // the sequence of io::loadProject(), flow5-io.cpp:98, with FileIO used directly to collect its messages, which
    // io::loadProject() discards: the warnings of the fork block (fl5forkblock.h) must reach the user
    QFile fp(path);
    if(!fp.open(QIODevice::ReadOnly)) return QString("could not open the project %1 for reading: %2").arg(path, fp.errorString());
    QDataStream ar(&fp);
    QString log;
    FileIO loader;
    QObject::connect(&loader, &FileIO::displayMessage, [&log](QString const &msg) {log += msg;});
    bool const bLoaded = loader.serializeProjectFl5(ar, false);
    fp.close();

    if(!bLoaded) return QString("could not load the project %1: %2").arg(path, log.trimmed());
    for(QString const &line : log.split('\n'))
        if(isLoadProblem(line)) warnings.append(QString("loading %1: %2").arg(fi.fileName(), line.trimmed()));
    return QString();
}


QString cli::planeNamesList()
{
    QStringList names;
    for(Plane const *pPlane : Objects3d::planes()) names.append(QString::fromStdString(pPlane->name()));
    return names.isEmpty() ? QString("none") : names.join(", ");
}


QString cli::polarNamesList(std::string const &planeName)
{
    QStringList names;
    for(PlanePolar const *pPolar : Objects3d::planePolars())
        if(pPolar->planeName()==planeName) names.append("'"+QString::fromStdString(pPolar->name())+"'");
    return names.isEmpty() ? QString("none") : names.join(", ");
}


int cli::countPolarPOpps(std::string const &planeName, std::string const &polarName)
{
    int n = 0;
    for(PlaneOpp const *pOpp : Objects3d::planeOpps())
        if(pOpp->planeName()==planeName && pOpp->polarName()==polarName) n++;
    return n;
}


QString cli::versionString()
{
    return QString("%1.%2").arg(MAJOR_VERSION).arg(MINOR_VERSION);
}


bool cli::sameFile(QString const &a, QString const &b)
{
    std::error_code ec;
    bool bSame = std::filesystem::equivalent(a.toStdString(), b.toStdString(), ec);
    return !ec && bSame;
}


bool cli::writeFileAtomic(QString const &path, QByteArray const &data, QString &err)
{
    QString tmpPath = path + ".tmp";
    QFile f(tmpPath);
    if(!f.open(QIODevice::WriteOnly)) {err = QString("could not open %1 for writing: %2").arg(tmpPath, f.errorString()); return false;}
    bool bOk = f.write(data)==data.size();
    f.close();
    if(!bOk || f.error()!=QFileDevice::NoError) {QFile::remove(tmpPath); err = QString("error while writing %1").arg(tmpPath); return false;}
    if(QFileInfo::exists(path) && !QFile::remove(path)) {QFile::remove(tmpPath); err = QString("could not overwrite %1").arg(path); return false;}
    if(!QFile::rename(tmpPath, path)) {QFile::remove(tmpPath); err = QString("could not move %1 to %2").arg(tmpPath, path); return false;}
    return true;
}


QString cli::saveProjectAtomic(QString const &path)
{
    std::string log;
    QString tmpPath = path + ".tmp";
    if(!io::saveProject(tmpPath.toStdString(), log))
    {
        QFile::remove(tmpPath);
        return QString("could not save the project: %1").arg(QString::fromStdString(log).trimmed());
    }
    if(QFileInfo::exists(path) && !QFile::remove(path))
    {
        QFile::remove(tmpPath);
        return QString("could not overwrite %1").arg(path);
    }
    if(!QFile::rename(tmpPath, path))
    {
        QFile::remove(tmpPath);
        return QString("could not move the saved project to %1").arg(path);
    }
    return QString();
}


namespace
{
    QJsonObject flapJson(cli::Context &ctx, QString const &foilName, bool bFlap, double xHinge, double yHinge, double angle_deg)
    {
        QJsonObject f;
        f["enabled"] = bFlap;
        f["hinge_x_frac_chord"] = ctx.num(xHinge, foilName+" flap hinge x");
        f["hinge_y_frac_height"] = ctx.num(yHinge, foilName+" flap hinge y");
        f["angle_deg"] = ctx.num(angle_deg, foilName+" flap angle");
        return f;
    }
}


QJsonObject cli::foilJson(Context &ctx, Foil const *pFoil)
{
    QString name = QString::fromStdString(pFoil->name());
    QJsonObject o;
    o["name"] = name;
    o["nodes"] = pFoil->nNodes();
    // thickness, camber, gap and positions are fractions of the chord (chord = 1 in the foil frame)
    o["max_thickness_frac_chord"]   = ctx.num(pFoil->maxThickness(), name+" max thickness");
    o["x_max_thickness_frac_chord"] = ctx.num(pFoil->xThickness(),   name+" x of max thickness");
    o["max_camber_frac_chord"]      = ctx.num(pFoil->maxCamber(),    name+" max camber");
    o["x_max_camber_frac_chord"]    = ctx.num(pFoil->xCamber(),      name+" x of max camber");
    o["te_gap_frac_chord"]          = ctx.num(pFoil->TEGap(),        name+" TE gap");
    o["te_flap"] = flapJson(ctx, name, pFoil->hasTEFlap(), pFoil->TEXHinge(), pFoil->TEYHinge(), pFoil->TEFlapAngle());
    o["le_flap"] = flapJson(ctx, name, pFoil->hasLEFlap(), pFoil->LEXHinge(), pFoil->LEYHinge(), pFoil->LEFlapAngle());
    return o;
}
