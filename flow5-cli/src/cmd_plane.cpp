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


/**
 * "plane get" and "plane put": exports a plane of a project to the plane XML format and imports an edited XML
 * plane into a copy of the project. The input project is never modified.
 * Foils are not written into the XML (bWriteFoils=false): sections reference them by name, and the names are
 * resolved against the foils of the project.
 */

#include <filesystem>
#include <memory>

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>

#include <api/flow5-io.h>
#include <api/objects2d.h>
#include <api/objects3d.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planexfl.h>
#include <api/wingxfl.h>
#include <api/xmlplanewriter.h>

#include "cli_common.h"

namespace
{
    /** True if both paths designate the same existing file (symbolic and hard links included) */
    bool sameFile(QString const &a, QString const &b)
    {
        std::error_code ec;
        bool bSame = std::filesystem::equivalent(a.toStdString(), b.toStdString(), ec);
        return !ec && bSame;
    }

    /** Names of the foils used by the sections of the plane's wings that are not in the project, without duplicates */
    QStringList missingFoils(PlaneXfl const *pPlane)
    {
        QStringList missing;
        for(WingXfl const *pWing : pPlane->wings())
        {
            for(int isec=0; isec<pWing->nSections(); isec++)
            {
                WingSection const &sec = pWing->section(isec);
                for(std::string const &foilName : {sec.leftFoilName(), sec.rightFoilName()})
                {
                    if(!Objects2d::foilExists(foilName))
                    {
                        QString entry = foilName.empty() ? QString("<empty name> (wing %1, section %2)").arg(QString::fromStdString(pWing->name())).arg(isec+1)
                                                         : QString::fromStdString(foilName);
                        if(!missing.contains(entry)) missing.append(entry);
                    }
                }
            }
        }
        return missing;
    }

    int countPolarsOf(std::string const &planeName)
    {
        int n = 0;
        for(PlanePolar const *pPolar : Objects3d::planePolars())
            if(pPolar->planeName()==planeName) n++;
        return n;
    }

    int countPOppsOf(std::string const &planeName)
    {
        int n = 0;
        for(PlaneOpp const *pOpp : Objects3d::planeOpps())
            if(pOpp->planeName()==planeName) n++;
        return n;
    }
}


cli::Result cli::cmdPlaneGet(QStringList const &args, Context &ctx)
{
    ParsedArgs parsed;
    QString err = parseArgs(args, {"-o"}, {"--force"}, parsed);
    if(err.isEmpty()) err = checkPositionals(parsed, 2, "<project.fl5> <plane name>");
    if(err.isEmpty() && !parsed.options.contains("-o")) err = "missing -o <file.xml> (the output file)";
    if(!err.isEmpty()) return usageError("plane get: "+err);

    QString projectPath = parsed.positionals.at(0);
    std::string planeName = parsed.positionals.at(1).toStdString();
    QString outPath = parsed.options.value("-o");

    if(sameFile(projectPath, outPath))
        return fail(QString("the output file %1 is the project file; the project is never overwritten").arg(outPath));
    if(QFileInfo::exists(outPath) && !parsed.hasFlag("--force"))
        return fail(QString("the output file %1 exists; use --force to overwrite it").arg(outPath));

    ObjectGuard guard;
    err = loadProjectFile(projectPath);
    if(!err.isEmpty()) return fail(err);

    Plane const *pPlane = Objects3d::plane(planeName);
    if(!pPlane)
        return fail(QString("plane '%1' not found in %2; available planes: %3").arg(parsed.positionals.at(1), projectPath, planeNamesList()));
    PlaneXfl const *pXfl = dynamic_cast<PlaneXfl const*>(pPlane);
    if(!pXfl || !pPlane->isXflType())
        return fail(QString("plane '%1' is not an xfl plane (it is a mesh plane); only xfl planes can be exported to XML").arg(parsed.positionals.at(1)));

    QFile xmlFile(outPath);
    if(!xmlFile.open(QIODevice::WriteOnly | QIODevice::Text))
        return fail(QString("could not open %1 for writing: %2").arg(outPath, xmlFile.errorString()));

    XmlPlaneWriter writer(xmlFile);
    writer.writeXMLPlane(*pXfl, false);
    bool bWriteError = writer.hasError() || xmlFile.error()!=QFileDevice::NoError;
    xmlFile.close();
    if(bWriteError) return fail(QString("error while writing %1").arg(outPath));

    ctx.err << "plane '" << parsed.positionals.at(1) << "' written to " << outPath << " (units: SI, foils referenced by name)\n";

    Result r;
    r.json["plane"] = parsed.positionals.at(1);
    r.json["file"] = QFileInfo(outPath).absoluteFilePath();
    r.json["units"] = "SI: lengths m, masses kg, angles deg";
    r.json["foils_written"] = false;
    return r;
}


cli::Result cli::cmdPlanePut(QStringList const &args, Context &ctx)
{
    ParsedArgs parsed;
    QString err = parseArgs(args, {"--save"}, {"--replace", "--force"}, parsed);
    if(err.isEmpty()) err = checkPositionals(parsed, 2, "<project.fl5> <file.xml>");
    if(err.isEmpty() && !parsed.options.contains("--save")) err = "missing --save <out.fl5> (the project is never modified in place)";
    if(!err.isEmpty()) return usageError("plane put: "+err);

    QString projectPath = parsed.positionals.at(0);
    QString xmlPath = parsed.positionals.at(1);
    QString savePath = parsed.options.value("--save");
    bool bReplace = parsed.hasFlag("--replace");

    if(!QFileInfo(xmlPath).isFile()) return fail(QString("plane XML file not found: %1").arg(xmlPath));
    if(sameFile(projectPath, savePath))
        return fail(QString("--save %1 is the input project; the input is never modified, give another file").arg(savePath));
    if(QFileInfo::exists(savePath) && !parsed.hasFlag("--force"))
        return fail(QString("--save file %1 exists; use --force to overwrite it").arg(savePath));

    ObjectGuard guard;
    err = loadProjectFile(projectPath);
    if(!err.isEmpty()) return fail(err);

    std::string log;
    std::unique_ptr<PlaneXfl> pNewPlane(io::importPlaneFromXML(xmlPath.toStdString(), log));
    if(!pNewPlane) return fail(QString("could not import %1: %2").arg(xmlPath, QString::fromStdString(log).trimmed()));

    QString planeName = QString::fromStdString(pNewPlane->name());
    if(planeName.trimmed().isEmpty()) return fail(QString("the plane in %1 has no name").arg(xmlPath));

    QStringList missing = missingFoils(pNewPlane.get());
    if(!missing.isEmpty())
        return fail(QString("%1 references foils that are not in the project %2: %3; nothing saved")
                    .arg(xmlPath, projectPath, missing.join(", ")));

    Result r;
    r.json["plane"] = planeName;
    r.json["replaced"] = false;

    std::string stdName = pNewPlane->name();
    if(Objects3d::planeExists(stdName))
    {
        if(!bReplace)
            return fail(QString("plane '%1' already exists in %2; use --replace to replace it (its polars are kept, their results deleted)")
                        .arg(planeName, projectPath));

        int nPolarsKept = countPolarsOf(stdName);
        int nOppsDeleted = countPOppsOf(stdName);
        r.json["replaced"] = true;
        r.json["polars_kept"] = nPolarsKept;
        r.json["operating_points_deleted"] = nOppsDeleted;
        ctx.err << "replacing plane '" << planeName << "': " << nPolarsKept << " polar(s) kept, "
                << nOppsDeleted << " operating point(s) deleted\n";
    }

    // an imported plane has none of its derived data: without this, the plane inertia (structural mass and CoG
    // summed from the wings and fuses) is not computed and the saved project would hold stale values.
    // Same call as the fixture of the tests and the plane editor: thin surfaces, fuse panels, triangular mesh.
    pNewPlane->makePlane(false, false, true);

    // takes ownership: an existing plane of the same name is deleted, its polars are kept and emptied
    Objects3d::addPlane(pNewPlane.release());

    // save to a temporary file first, so that a failure never leaves a truncated project under the requested name
    QString tmpPath = savePath + ".tmp";
    if(!io::saveProject(tmpPath.toStdString(), log))
    {
        QFile::remove(tmpPath);
        return fail(QString("could not save the project: %1").arg(QString::fromStdString(log).trimmed()));
    }
    if(QFileInfo::exists(savePath) && !QFile::remove(savePath))
    {
        QFile::remove(tmpPath);
        return fail(QString("could not overwrite %1").arg(savePath));
    }
    if(!QFile::rename(tmpPath, savePath))
    {
        QFile::remove(tmpPath);
        return fail(QString("could not move the saved project to %1").arg(savePath));
    }

    ctx.err << "project saved to " << savePath << "\n";
    r.json["saved"] = QFileInfo(savePath).absoluteFilePath();
    r.json["planes_in_project"] = Objects3d::nPlanes();
    return r;
}
