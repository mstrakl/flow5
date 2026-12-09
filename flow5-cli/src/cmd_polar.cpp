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
 * "polar get" and "polar put": exports the definition of a plane polar (the analysis, not its results) to the
 * plane polar XML format and imports an XML definition into a copy of the project. The input project is never modified.
 * The XML is written and read in SI units (see cli::setSI() in cli::run()): the writer multiplies by Units::*toUnit()
 * and the reader by the unit factors of the file, which are all 1 in SI.
 */

#include <cmath>
#include <memory>

#include <QFile>
#include <QFileInfo>

#include <api/flow5-io.h>
#include <api/objects3d.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planepolarnamemaker.h>
#include <api/planexfl.h>
#include <api/xmlplanepolarreader.h>
#include <api/xmlplanepolarwriter.h>

#include "cli_common.h"

namespace
{
    constexpr char XML_UNITS[] = "SI: lengths m, areas m2, masses kg, speeds m/s, inertia kg.m2, angles deg";

    /** Names of the polars of a plane, for error messages */
    QString polarNamesList(std::string const &planeName)
    {
        QStringList names;
        for(PlanePolar const *pPolar : Objects3d::planePolars())
            if(pPolar->planeName()==planeName) names.append("'"+QString::fromStdString(pPolar->name())+"'");
        return names.isEmpty() ? QString("none") : names.join(", ");
    }

    int countPOppsOf(std::string const &planeName, std::string const &polarName)
    {
        int n = 0;
        for(PlaneOpp const *pOpp : Objects3d::planeOpps())
            if(pOpp->planeName()==planeName && pOpp->polarName()==polarName) n++;
        return n;
    }

    /** @return the name of the first definition value of the polar that is NaN or infinite, or an empty string if all are finite */
    QString firstNonFiniteField(PlanePolar const &polar)
    {
        QList<QPair<QString, double>> values =
        {
            {"Ground_Height", polar.groundHeight()},       {"Reference_Area", polar.referenceArea()},
            {"Reference_Span_Length", polar.referenceSpanLength()}, {"Reference_Chord_Length", polar.referenceChordLength()},
            {"Viscosity", polar.viscosity()},              {"Density", polar.density()},
            {"NCrit", polar.NCrit()},                      {"XTrTop", polar.XTrTop()}, {"XTrBot", polar.XTrBot()},
            {"Fixed_Velocity", polar.velocity()},          {"Fixed_AOA", polar.alphaSpec()},
            {"Mass", polar.mass()},                        {"CoG x", polar.CoG().x}, {"CoG y", polar.CoG().y}, {"CoG z", polar.CoG().z},
            {"CoG_Ixx", polar.Ixx()}, {"CoG_Iyy", polar.Iyy()}, {"CoG_Izz", polar.Izz()}, {"CoG_Ixz", polar.Ixz()},
            {"Wake ProgressionFactor", polar.wakePanelFactor()}, {"Wake LengthFactor", polar.totalWakeLengthFactor()},
            {"VPW_BufferWakeLength", polar.bufferWakeFactor()},  {"VPW_FirstStep", polar.vortonL0()},
            {"VPW_MaxLength", polar.VPWMaxLength()},             {"Vorton_Core_Size", polar.vortonCoreSize()}
        };
        for(ExtraDrag const &xd : polar.extraDragList())
        {
            values.append({"ExtraDrag area", xd.area()});
            values.append({"ExtraDrag coefficient", xd.coef()});
        }
        for(int iw=0; iw<polar.nFlapCtrls(); iw++)
            for(int k=0; k<polar.flapCtrls(iw).nValues(); k++)
                values.append({QString("Flap_settings Wing_%1 flap_%2").arg(iw+1).arg(k+1), polar.flapCtrls(iw).value(k)});
        for(int ie=0; ie<polar.nAVLCtrls(); ie++)
            for(int k=0; k<polar.AVLCtrl(ie).nValues(); k++)
                values.append({QString("AVL_controls %1 gain %2").arg(ie+1).arg(k+1), polar.AVLCtrl(ie).value(k)});
        for(CtrlRange const &r : polar.m_OperatingRange) values.append({"Operating_range "+QString::fromStdString(r.name()), r.ctrlMin()+r.ctrlMax()});
        for(CtrlRange const &r : polar.m_InertiaRange)   values.append({"Inertia_range "+QString::fromStdString(r.name()),   r.ctrlMin()+r.ctrlMax()});
        for(auto const &wing : polar.m_AngleRange)
            for(CtrlRange const &r : wing) values.append({"Angle_range "+QString::fromStdString(r.name()), r.ctrlMin()+r.ctrlMax()});

        for(auto const &v : values)
            if(!std::isfinite(v.second)) return v.first;
        return QString();
    }
}


cli::Result cli::cmdPolarGet(QStringList const &args, Context &ctx)
{
    ParsedArgs parsed;
    QString err = parseArgs(args, {"--plane", "--polar", "-o"}, {"--force"}, parsed);
    if(err.isEmpty()) err = checkPositionals(parsed, 1, "<project.fl5>");
    if(err.isEmpty() && !parsed.options.contains("--plane")) err = "missing --plane <plane name>";
    if(err.isEmpty() && !parsed.options.contains("--polar")) err = "missing --polar <polar name>";
    if(err.isEmpty() && !parsed.options.contains("-o"))      err = "missing -o <file.xml> (the output file)";
    if(!err.isEmpty()) return usageError("polar get: "+err);

    QString projectPath = parsed.positionals.at(0);
    QString planeName = parsed.options.value("--plane");
    QString polarName = parsed.options.value("--polar");
    QString outPath = parsed.options.value("-o");

    if(sameFile(projectPath, outPath))
        return fail(QString("the output file %1 is the project file; the project is never overwritten").arg(outPath));
    if(QFileInfo::exists(outPath) && !parsed.hasFlag("--force"))
        return fail(QString("the output file %1 exists; use --force to overwrite it").arg(outPath));

    ObjectGuard guard;
    err = loadProjectFile(projectPath);
    if(!err.isEmpty()) return fail(err);

    Plane const *pPlane = Objects3d::plane(planeName.toStdString());
    if(!pPlane)
        return fail(QString("plane '%1' not found in %2; available planes: %3").arg(planeName, projectPath, planeNamesList()));
    PlanePolar const *pPolar = Objects3d::wPolar(pPlane, polarName.toStdString());
    if(!pPolar)
        return fail(QString("polar '%1' not found for plane '%2'; available polars: %3")
                    .arg(polarName, planeName, polarNamesList(pPlane->name())));

    QFile xmlFile(outPath);
    if(!xmlFile.open(QIODevice::WriteOnly | QIODevice::Text))
        return fail(QString("could not open %1 for writing: %2").arg(outPath, xmlFile.errorString()));

    // same call sequence as the "Export analysis definition to xml file" action of the plane view, xplane.cpp:6008
    XmlPlanePolarWriter writer(xmlFile);
    writer.writeXMLWPolar(pPolar);
    bool bWriteError = writer.hasError() || xmlFile.error()!=QFileDevice::NoError;
    xmlFile.close();
    if(bWriteError) return fail(QString("error while writing %1").arg(outPath));

    ctx.err << "polar '" << polarName << "' of plane '" << planeName << "' written to " << outPath << " (units: SI)\n";

    Result r;
    r.json["plane"] = planeName;
    r.json["polar"] = polarName;
    r.json["type"] = polarTypeName(pPolar->type());
    r.json["file"] = QFileInfo(outPath).absoluteFilePath();
    r.json["units"] = XML_UNITS;
    return r;
}


cli::Result cli::cmdPolarPut(QStringList const &args, Context &ctx)
{
    ParsedArgs parsed;
    QString err = parseArgs(args, {"--save", "--plane", "--name"}, {"--replace", "--force"}, parsed);
    if(err.isEmpty()) err = checkPositionals(parsed, 2, "<project.fl5> <file.xml>");
    if(err.isEmpty() && !parsed.options.contains("--save")) err = "missing --save <out.fl5> (the project is never modified in place)";
    if(!err.isEmpty()) return usageError("polar put: "+err);

    QString projectPath = parsed.positionals.at(0);
    QString xmlPath = parsed.positionals.at(1);
    QString savePath = parsed.options.value("--save");
    bool bReplace = parsed.hasFlag("--replace");

    if(!QFileInfo(xmlPath).isFile()) return fail(QString("polar XML file not found: %1").arg(xmlPath));
    if(sameFile(projectPath, savePath))
        return fail(QString("--save %1 is the input project; the input is never modified, give another file").arg(savePath));
    if(QFileInfo::exists(savePath) && !parsed.hasFlag("--force"))
        return fail(QString("--save file %1 exists; use --force to overwrite it").arg(savePath));
    if(parsed.options.contains("--name") && parsed.options.value("--name").trimmed().isEmpty())
        return usageError("polar put: --name is empty");

    ObjectGuard guard;
    err = loadProjectFile(projectPath);
    if(!err.isEmpty()) return fail(err);

    // same call sequence as BatchXmlDlg::readXmlWPolarFile(), batchxmldlg.cpp:943, and io::importAnalysisFromXML(), flow5-io.cpp:1176
    QFile xmlFile(xmlPath);
    if(!xmlFile.open(QIODevice::ReadOnly))
        return fail(QString("could not open %1 for reading: %2").arg(xmlPath, xmlFile.errorString()));

    XmlPlanePolarReader reader(xmlFile);
    reader.readXMLPolarFile();
    if(reader.hasError())
        return fail(QString("could not read %1: %2 (line %3, column %4)").arg(xmlPath, reader.errorString())
                    .arg(reader.lineNumber()).arg(reader.columnNumber()));
    std::unique_ptr<PlanePolar> pPolar(reader.wpolar()); // the reader does not own it
    xmlFile.close();
    if(!pPolar) return fail(QString("%1 holds no <Polar> definition").arg(xmlPath));
    if(!pPolar->isPlanePolar())
        return fail(QString("%1 is not a plane polar (type %2)").arg(xmlPath, polarTypeName(pPolar->type())));

    // the plane: --plane, else the plane named in the XML. The GUI falls back to the current plane when the XML
    // names none or an unknown one (xplane.cpp:6908); there is no current plane in the CLI.
    QString planeName = parsed.options.value("--plane", QString::fromStdString(pPolar->planeName()));
    if(planeName.trimmed().isEmpty())
        return fail(QString("%1 names no plane (empty Plane_Name); give --plane <plane name>").arg(xmlPath));
    Plane *pPlane = Objects3d::plane(planeName.toStdString());
    if(!pPlane)
        return fail(QString("plane '%1' not found in %2; available planes: %3; nothing saved")
                    .arg(planeName, projectPath, planeNamesList()));
    pPolar->setPlaneName(pPlane->name());

    if(parsed.options.contains("--name")) pPolar->setName(parsed.options.value("--name").trimmed().toStdString());
    if(pPolar->name().empty()) pPolar->setName(PlanePolarNameMaker::makeName(pPlane, pPolar.get())); // flow5-io.cpp:1192
    QString polarName = QString::fromStdString(pPolar->name());

    QString nonFinite = firstNonFiniteField(*pPolar);
    if(!nonFinite.isEmpty())
        return fail(QString("%1: the value of %2 is NaN or infinite; nothing saved").arg(xmlPath, nonFinite));

    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(pPlane);
    if(pPlaneXfl)
    {
        // AVL control gains: one per control surface of the plane, flow5-io.cpp:1196
        for(int ie=0; ie<pPolar->nAVLCtrls(); ie++)
        {
            int nOld = pPolar->AVLCtrl(ie).nValues();
            if(nOld!=pPlaneXfl->nAVLGains())
            {
                ctx.warnings.append(QString("AVL control %1 has %2 gains in the XML, the plane has %3 control surfaces: gains resized")
                                    .arg(ie+1).arg(nOld).arg(pPlaneXfl->nAVLGains()));
                pPolar->AVLCtrl(ie).resizeValues(pPlaneXfl->nAVLGains());
            }
        }

        // flap settings must match the plane's wings and flaps, xplane.cpp:6926
        std::string flapLog;
        if(!pPolar->checkFlaps(pPlaneXfl, flapLog))
        {
            // the XML holds flap settings for these types only (T6 polars are resized silently, as the GUI does)
            if(pPolar->isType123458() || pPolar->isType7())
                ctx.warnings.append(QString("the flap settings of the XML do not match the flaps of plane '%1': resized, new flaps set to 0 deg").arg(planeName));
            pPolar->resizeFlapCtrls(pPlaneXfl);
        }

        // T6: the angle ranges must match the controls of the plane, xplane.cpp:5070 and xflexecutor.cpp:626
        if(pPolar->isType6())
        {
            int nBefore = pPolar->nAngleRangeCtrls();
            pPolar->resetAngleRanges(pPlaneXfl);
            if(pPolar->nAngleRangeCtrls()!=nBefore)
                ctx.warnings.append(QString("the angle ranges of the XML do not match the controls of plane '%1': reset to 0 deg").arg(planeName));
        }
    }

    Result r;
    r.json["plane"] = planeName;
    r.json["polar"] = polarName;
    r.json["type"] = polarTypeName(pPolar->type());
    r.json["units"] = XML_UNITS;
    r.json["replaced"] = false;

    std::string stdPolarName = pPolar->name();
    PlanePolar *pOld = Objects3d::wPolar(pPlane, stdPolarName);
    if(pOld)
    {
        if(!bReplace)
            return fail(QString("polar '%1' already exists for plane '%2' in %3; use --replace to replace it (its operating points are deleted)")
                        .arg(polarName, planeName, projectPath));
        int nOpps = countPOppsOf(pPlane->name(), stdPolarName);
        r.json["replaced"] = true;
        r.json["operating_points_deleted"] = nOpps;
        ctx.err << "replacing polar '" << polarName << "' of plane '" << planeName << "': " << nOpps << " operating point(s) deleted\n";
        Objects3d::deletePlanePolar(pOld); // deletes the polar and its operating points
    }

    // the app's Objects3d::insertNewPolar() asks the user to rename on a name clash; here a clash was handled above
    Objects3d::insertPlanePolar(pPolar.release()); // takes ownership, alphabetical order

    err = saveProjectAtomic(savePath);
    if(!err.isEmpty()) return fail(err);

    ctx.err << "project saved to " << savePath << "\n";
    r.json["saved"] = QFileInfo(savePath).absoluteFilePath();
    int nPolars = 0;
    for(PlanePolar const *p : Objects3d::planePolars()) if(p->planeName()==pPlane->name()) nPolars++;
    r.json["polars_of_plane"] = nPolars;
    return r;
}
