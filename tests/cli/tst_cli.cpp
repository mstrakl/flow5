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
 * Headless tests of flow5-cli: the plane XML round trip and the commands info, plane get, plane put and foil,
 * run in-process through cli::run(). Files are written in a temporary directory only.
 */

#include <cmath>
#include <complex>

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QTemporaryDir>
#include <QTest>

#include <api/api.h>
#include <api/foil.h>
#include <api/fuse.h>
#include <api/fusexfl.h>
#include <api/objects2d_globals.h>
#include <api/flow5-io.h>
#include <api/objects2d.h>
#include <api/objects3d.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planexfl.h>
#include <api/serialization.h>
#include <api/viscext.h>
#include <api/xmlplanepolarreader.h>
#include <api/xmlplanepolarwriter.h>
#include <api/xmlplanewriter.h>

#include "../common/fixture.h"
#include "cli.h"
#include "cli_common.h"
#include "stripcsv.h"
#include "planediff.h"


namespace
{
    std::vector<double> const ALPHAS_DEG = {-2.0, 2.0, 6.0};
    constexpr int N_OPPS = 3;                       /**< operating points of the fixture's T1 polar */
    constexpr double TEST_MASS_KG = 0.55+0.05+0.035 + 0.30+0.20+0.50;  /**< wing structural masses + point masses, see tests/common/fixture.cpp */
    constexpr double MASS_TOLERANCE_KG = 1.e-9;     /**< masses are stored as doubles */


    struct CliRun
    {
        int code = -1;
        QJsonObject json;
        QString err;
    };

    CliRun runCli(QStringList const &args)
    {
        QString out, err;
        QTextStream outStream(&out), errStream(&err);
        CliRun r;
        r.code = cli::run(args, outStream, errStream);
        r.err = err;
        QJsonParseError pe;
        QJsonDocument doc = QJsonDocument::fromJson(out.toUtf8(), &pe);
        if(pe.error!=QJsonParseError::NoError || !doc.isObject()) qWarning("stdout is not one JSON object: %s", qPrintable(out));
        r.json = doc.object();
        return r;
    }

    QByteArray fileBytes(QString const &path)
    {
        QFile f(path);
        return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
    }

    QByteArray planeBytes(Plane *pPlane)
    {
        QByteArray ba;
        QDataStream ar(&ba, QIODevice::WriteOnly);
        serial::serializePlaneFl5(pPlane, ar, true);
        return ba;
    }

    void writeText(QString const &path, QString const &text)
    {
        QFile f(path);
        QVERIFY(f.open(QIODevice::WriteOnly | QIODevice::Text));
        f.write(text.toUtf8());
    }

    // ------------------------------------------------------------------------------------ plane polar definitions
    // Values with more digits than any fixed format keeps, in SI units: a polar written to XML and read back must be identical.
    constexpr double D_VELOCITY = 12.3456789012345;   // m/s
    constexpr double D_ALPHA    = 3.14159265358979;   // deg

    /** A polar definition with many-digit values in every field that the polar XML holds, for the given type */
    PlanePolar *makeDigitsPolar(xfl::enumPolarType type, std::string const &planeName, std::string const &name)
    {
        PlanePolar *pPolar = new PlanePolar;
        pPolar->setPlaneName(planeName);
        pPolar->setName(name);
        pPolar->setType(type);
        pPolar->setViscous(false);
        pPolar->setVelocity(D_VELOCITY);
        pPolar->setAlphaSpec(D_ALPHA);
        pPolar->setReferenceDim(xfl::CUSTOM);              // otherwise the reference values are recomputed from the plane on loading
        pPolar->setReferenceArea(0.123456789012345);       // m2
        pPolar->setReferenceSpanLength(1.23456789012345);  // m
        pPolar->setReferenceChordLength(0.234567890123456);// m
        pPolar->setGroundHeight(0.0987654321098765);       // m
        pPolar->setNCrit(8.7654321098765);
        pPolar->setXTrTop(0.123456789012345);
        pPolar->setXTrBot(0.987654321098765);
        pPolar->setAutoInertia(false);
        pPolar->setMass(1.23456789012345);                 // kg
        pPolar->setCoG({0.123456789012345, -0.0123456789012345, 0.0345678901234567}); // m
        pPolar->setInertiaTensor(0.0123456789012345, 0.0234567890123456, 0.0345678901234567, -0.00456789012345678); // kg.m2
        pPolar->appendExtraDrag("Digits", 0.0123456789012345, 0.0234567890123456);
        return pPolar;
    }

    /** Fields that exist only in the polar types that have them: flaps (T1-5, T7, T8), AVL controls (T7), ranges (T6) */
    void addTypeSpecificDigits(PlanePolar *pPolar, int nWings)
    {
        pPolar->clearFlapCtrls();
        if(pPolar->isType123458() || pPolar->isType7())
        {
            pPolar->addFlapCtrl(AngleControl("w1", {1.23456789012345, -2.34567890123456}));
            pPolar->addFlapCtrl(AngleControl("w2", {3.45678901234567}));
        }
        if(pPolar->isType7())
        {
            pPolar->clearAVLCtrls();
            pPolar->addAVLControl(AngleControl("Elevator", {0.123456789012345, 1.09876543210987}));
        }
        if(pPolar->isType6())
        {
            pPolar->m_OperatingRange[0].setRange(5.123456789012345, 25.987654321098765); // m/s
            pPolar->m_OperatingRange[1].setRange(-1.23456789012345, 11.2345678901234);   // deg
            pPolar->m_OperatingRange[2].setRange(-0.123456789012345, 0.234567890123456); // deg
            pPolar->m_InertiaRange[0].setRange(0.912345678901234, 1.31234567890123);     // kg
            pPolar->m_InertiaRange[1].setRange(-0.0123456789012345, 0.0345678901234567); // m
            pPolar->m_InertiaRange[2].setRange(0.00123456789012345, 0.0112345678901234); // m
            pPolar->clearAngleRangeList();
            for(int iw=0; iw<nWings; iw++)
                pPolar->m_AngleRange.push_back({CtrlRange("Tilt", -1.0123456789012345*(iw+1), 2.0234567890123456*(iw+1))}); // deg
        }
    }

    /** Name of the first definition field (the ones written to the XML) that differs between two polars, compared exactly; empty if none */
    QString firstDifference(PlanePolar const &a, PlanePolar const &b)
    {
        QString diff;
        auto check = [&diff](char const *field, double x, double y) {if(diff.isEmpty() && !(x==y)) diff = QString("%1: %2 vs %3").arg(field).arg(x, 0, 'g', 17).arg(y, 0, 'g', 17);};
        auto checkRange = [&check](char const *field, CtrlRange const &x, CtrlRange const &y)
        {
            check(field, x.ctrlMin(), y.ctrlMin());
            check(field, x.ctrlMax(), y.ctrlMax());
        };
        if(a.name()!=b.name()) return "name";
        if(a.planeName()!=b.planeName()) return "plane name";
        if(a.type()!=b.type()) return "type";
        if(a.isFixedSpeedPolar() || a.isBetaPolar()) check("velocity", a.velocity(), b.velocity()); // written for these types only
        if(a.isBetaPolar()) check("alpha", a.alphaSpec(), b.alphaSpec());
        check("reference area", a.referenceArea(), b.referenceArea());
        check("reference span", a.referenceSpanLength(), b.referenceSpanLength());
        check("reference chord", a.referenceChordLength(), b.referenceChordLength());
        check("ground height", a.groundHeight(), b.groundHeight());
        check("viscosity", a.viscosity(), b.viscosity());
        check("density", a.density(), b.density());
        check("NCrit", a.NCrit(), b.NCrit());
        check("XTrTop", a.XTrTop(), b.XTrTop());
        check("XTrBot", a.XTrBot(), b.XTrBot());
        check("mass", a.mass(), b.mass());
        check("CoG x", a.CoG().x, b.CoG().x);
        check("CoG y", a.CoG().y, b.CoG().y);
        check("CoG z", a.CoG().z, b.CoG().z);
        check("Ixx", a.Ixx(), b.Ixx());
        check("Iyy", a.Iyy(), b.Iyy());
        check("Izz", a.Izz(), b.Izz());
        check("Ixz", a.Ixz(), b.Ixz());
        check("wake progression", a.wakePanelFactor(), b.wakePanelFactor());
        check("wake length", a.totalWakeLengthFactor(), b.totalWakeLengthFactor());
        if(a.bAutoInertia()!=b.bAutoInertia()) return "auto inertia";
        if(a.isViscous()!=b.isViscous()) return "viscous";
        if(a.bThinSurfaces()!=b.bThinSurfaces()) return "thin surfaces";
        if(a.analysisMethod()!=b.analysisMethod()) return "method";
        if(a.extraDragCount()!=b.extraDragCount()) return "extra drag count";
        for(int i=0; i<a.extraDragCount() && i<b.extraDragCount(); i++)
        {
            check("extra drag area", a.extraDrag(i).area(), b.extraDrag(i).area());
            check("extra drag coef", a.extraDrag(i).coef(), b.extraDrag(i).coef());
        }
        if(a.isType123458() || a.isType7())
        {
            if(a.nFlapCtrls()!=b.nFlapCtrls()) return "flap controls count";
            for(int iw=0; iw<a.nFlapCtrls(); iw++)
            {
                if(a.flapCtrls(iw).nValues()!=b.flapCtrls(iw).nValues()) return "flap count";
                for(int k=0; k<a.flapCtrls(iw).nValues(); k++) check("flap angle", a.flapCtrls(iw).value(k), b.flapCtrls(iw).value(k));
            }
        }
        if(a.isType7())
        {
            if(a.nAVLCtrls()!=b.nAVLCtrls()) return "AVL controls count";
            for(int ie=0; ie<a.nAVLCtrls(); ie++)
            {
                if(a.AVLCtrl(ie).name()!=b.AVLCtrl(ie).name() || a.AVLCtrl(ie).nValues()!=b.AVLCtrl(ie).nValues()) return "AVL control";
                for(int k=0; k<a.AVLCtrl(ie).nValues(); k++) check("AVL gain", a.AVLCtrl(ie).value(k), b.AVLCtrl(ie).value(k));
            }
        }
        if(a.isType6())
        {
            for(int i=0; i<3; i++) checkRange("operating range", a.m_OperatingRange.at(i), b.m_OperatingRange.at(i));
            for(int i=0; i<3; i++) checkRange("inertia range",   a.m_InertiaRange.at(i),   b.m_InertiaRange.at(i));
            if(a.m_AngleRange.size()!=b.m_AngleRange.size()) return "angle range wings";
            for(size_t iw=0; iw<a.m_AngleRange.size(); iw++)
            {
                if(a.m_AngleRange.at(iw).size()!=b.m_AngleRange.at(iw).size()) return "angle range controls";
                for(size_t ic=0; ic<a.m_AngleRange.at(iw).size(); ic++) checkRange("angle range", a.m_AngleRange.at(iw).at(ic), b.m_AngleRange.at(iw).at(ic));
            }
        }
        return diff;
    }

    using Coords = std::vector<std::pair<double,double>>;

    constexpr double DAT_TOL = 1.e-7;          /**< Foil::exportFoilToDat writes 7 decimals: error <= 5e-8, doubled for a second rounding */
    constexpr double PROP_TOL = 1.e-4;         /**< thickness and camber requested through foil::scaleFoil: observed error < 1e-5 */
    constexpr double POS_TOL = 0.02;           /**< positions of the maxima are taken on camber line points, spacing up to ~0.03 chord */

    /** The coordinates of a .dat file (first line: name) */
    Coords readDat(QString const &path, QString *pName = nullptr)
    {
        Coords c;
        QStringList lines = QString::fromUtf8(fileBytes(path)).split('\n', Qt::SkipEmptyParts);
        if(!lines.isEmpty() && pName) *pName = lines.first().trimmed();
        for(int i=1; i<lines.size(); i++)
        {
            QStringList v = lines.at(i).simplified().split(' ');
            if(v.size()==2) c.push_back({v.at(0).toDouble(), v.at(1).toDouble()});
        }
        return c;
    }

    /** Largest coordinate difference of two foils with the same number of points; 1e9 if the sizes differ */
    double maxDiff(Coords const &a, Coords const &b)
    {
        if(a.size()!=b.size() || a.empty()) return 1.e9;
        double d = 0;
        for(size_t i=0; i<a.size(); i++) d = std::max(d, std::max(std::fabs(a[i].first-b[i].first), std::fabs(a[i].second-b[i].second)));
        return d;
    }

    Coords coordsOf(Foil const &foil)
    {
        Coords c;
        for(int i=0; i<foil.nNodes(); i++) c.push_back({foil.x(i), foil.y(i)});
        return c;
    }

    /** Loads a project into the object stores (the test's cleanup() empties them) */
    bool loadInMemory(QString const &project)
    {
        std::string log;
        return io::loadProject(project.toStdString(), log);
    }

    QJsonObject foilOf(CliRun const &r) {return r.json["foil"].toObject();}

    /** The foil of that name in the info of a project */
    QJsonObject infoFoil(QString const &project, QString const &name)
    {
        CliRun info = runCli({"info", project});
        for(QJsonValue const &v : info.json["foils"].toArray())
            if(v.toObject()["name"].toString()==name) return v.toObject();
        return QJsonObject();
    }
}

    // ------------------------------------------------------------------------------------ run-polar and modes
    constexpr double SAME_RESULT_TOL    = 0.0;      /**< same code, same inputs, one thread: the CLI and the in-process run give identical doubles; see runPolarT1MatchesInProcess */
    constexpr double MODE_RELATIVE_TOL  = 1.e-12;   /**< omega_n, zeta and period are computed from the stored eigenvalue with a few flops: rounding only */
    constexpr double TWO_PI = 6.283185307179586;

    /** A project with the fixture plane and empty T1, T5, T7 and T8 polars (no operating points) */
    void saveEmptyPolarsProject(QString const &path)
    {
        PlaneXfl *pPlane = fixture::makePlane("Test plane");
        fixture::makePolar(pPlane, xfl::T1POLAR, "T1 polar")->setVelocity(10.0); // m/s
        PlanePolar *pT5 = fixture::makePolar(pPlane, xfl::T5POLAR, "T5 polar");
        pT5->setVelocity(10.0); // m/s
        pT5->setAlphaSpec(2.0); // deg
        fixture::makePolar(pPlane, xfl::T7POLAR, "T7 polar");
        fixture::makePolar(pPlane, xfl::T8POLAR, "T8 polar");
        fixture::makePolar(pPlane, xfl::T1POLAR, "LLT polar")->setAnalysisMethod(xfl::LLT);
        std::string log;
        QVERIFY2(io::saveProject(path.toStdString(), log), log.c_str());
        globals::deleteObjects();
    }

    /** The operating points of a polar in the object stores, in store order (ascending key) */
    std::vector<PlaneOpp const*> poppsOf(std::string const &polarName)
    {
        std::vector<PlaneOpp const*> v;
        for(PlaneOpp const *p : Objects3d::planeOpps()) if(p->polarName()==polarName) v.push_back(p);
        return v;
    }


class TestCli : public QObject
{
    Q_OBJECT

    private:
        QTemporaryDir m_dir;
        QString m_project;   /**< a saved project: the fixture plane "Test plane" with a T1 polar of N_OPPS operating points */
        QString m_xml;       /**< the XML of that plane, made with "plane get" */

        QString path(QString const &name) const {return m_dir.filePath(name);}

    private slots:
        void init();
        void cleanup() {globals::deleteObjects();}  // the object stores are global

        void xmlRoundTripKeepsThePlane();
        void infoReportsTheProject();
        void infoFailsOnMissingFile();
        void usageErrors();
        void planeGetWritesXmlAndProtectsFiles();
        void planeGetReportsMissingPlane();
        void putRefusesTheInputFile();
        void putRefusesMissingFoils();
        void putRefusesExistingPlaneWithoutReplace();
        void putReplaceKeepsPolarsEmptied();
        void putAddsANewPlane();
        void putRefusesExistingOutputWithoutForce();

        void polarXmlKeepsEveryDigit_data();
        void polarXmlKeepsEveryDigit();
        void polarGetPutRoundTripT1T7();
        void polarGetPutKeepsViscousExtensions();
        void polarGetPutKeepsEveryDigitThroughTheProject();
        void polarGetWritesXmlAndRefuses();
        void polarPutRefusals();
        void polarPutReplaceDeletesOperatingPoints();
        void polarPutPlaneAndNameOptions();

        void runPolarT1MatchesInProcess();
        void runPolarT5AndCsv();
        void runPolarT7ThenModes();
        void runPolarValueRefusals();
        void runPolarRefusals();
        void runPolarExtAndStripCsv();
        void runPolarProps();
        void runPolarSweepViscous();
        void runPolarNcritBand();
        void runPolarBodyBL();
        void runPolarHysteresisShape();
        void runPolarDecamberViscous();
        void runPolarStoredExtOptions();
        void loadWarningsReachTheJson();
        void modesRefusals();

        void foilNacaMatchesKnownValues();
        void foilNacaTargets();
        void foilGetImportRoundTrip();
        void foilImportNamesAFoilWithoutNameLine();
        void foilImportTextLines();
        void foilRepanelGivesRequestedNodes();
        void foilSetGivesRequestedValues();
        void foilFlapAngleZeroKeepsGeometry();
        void foilFlapPositiveAngleIsDownAndMatchesTheGuiSequence();
        void foilFlapOffAndLE();
        void foilNormalizeScaledFoil();
        void foilTEGapAndLE();
        void foilInterpolate();
        void foilSurrogate();
        void foilReplaceReportsPlanes();
        void foilRefusals();
};


void TestCli::init()
{
    // fixed project for the tests of the commands; recreated for each test, the object stores are emptied afterwards
    QVERIFY(m_dir.isValid());
    for(QFileInfo const &fi : QDir(m_dir.path()).entryInfoList(QDir::Files)) QFile::remove(fi.absoluteFilePath()); // outputs of the previous test
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    fixture::runT1Polar(pPlane, ALPHAS_DEG);
    QCOMPARE(Objects3d::nPOpps(), N_OPPS);

    m_project = path("project.fl5");
    m_xml = path("plane.xml");
    std::string log;
    QVERIFY2(io::saveProject(m_project.toStdString(), log), log.c_str());
    globals::deleteObjects();

    QFile::remove(m_xml);
    CliRun r = runCli({"plane", "get", m_project, "Test plane", "-o", m_xml});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(QFileInfo(m_xml).isFile());
}


void TestCli::xmlRoundTripKeepsThePlane()
{
    // the fixture plane as in the editor: made, with derived data (inertia) computed
    PlaneXfl *pPlane = fixture::makePlane("Round trip plane");
    // values with more digits than a fixed format keeps: the XML writer rounded these to 3 decimals before
    WingSection &sec = pPlane->wing(0)->section(1);
    sec.setChord(0.2085294080285877);  // m
    sec.setXOffset(0.05882352941176471); // m
    sec.setTwist(0.7941176470588235);  // deg
    pPlane->makePlane(false, false, true);

    QString xmlPath = path("roundtrip.xml");
    {
        QFile f(xmlPath);
        QVERIFY(f.open(QIODevice::WriteOnly | QIODevice::Text));
        XmlPlaneWriter writer(f);
        writer.writeXMLPlane(*pPlane, false);
        QVERIFY(!writer.hasError());
    }

    std::string log;
    PlaneXfl *pNew = io::importPlaneFromXML(xmlPath.toStdString(), log);
    QVERIFY2(pNew, log.c_str());
    std::unique_ptr<PlaneXfl> guard(pNew);
    pNew->makePlane(false, false, true); // as "plane put" does

    // 1. exact comparison of the serialized planes (the format of the .fl5 file)
    bool bSameBytes = planeBytes(pPlane)==planeBytes(pNew);

    // 2. every field compared exactly, to name the fields if the bytes differ
    QStringList exact = planediff::differences(*pPlane, *pNew, 0.0);

    // the XML is written with full precision: the reimported plane is the same plane, field by field and byte for byte
    QVERIFY2(exact.isEmpty(), qPrintable(exact.join("\n")));
    QVERIFY2(bSameBytes, "the serialized planes differ");
}


void TestCli::infoReportsTheProject()
{
    CliRun r = runCli({"info", m_project});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.code, cli::EXIT_SUCCEEDED);
    QVERIFY(!r.json.contains("warnings")); // no non-finite value
    QVERIFY(!r.json["flow5_version"].toString().isEmpty());

    QJsonArray foils = r.json["foils"].toArray();
    QCOMPARE(foils.size(), 2);
    for(QJsonValue const &fv : foils)
    {
        QJsonObject f = fv.toObject();
        QVERIFY(f["nodes"].toInt()>10);
        double t = f["max_thickness_frac_chord"].toDouble();
        QVERIFY(t>0.05 && t<0.2);
        QVERIFY(std::isfinite(f["x_max_thickness_frac_chord"].toDouble()));
        QVERIFY(std::isfinite(f["max_camber_frac_chord"].toDouble()));
        QVERIFY(!f["te_flap"].toObject()["enabled"].toBool());
    }
    QCOMPARE(r.json["foil_polars"].toArray().size(), 0);

    QJsonArray planes = r.json["planes"].toArray();
    QCOMPARE(planes.size(), 1);
    QJsonObject p = planes.first().toObject();
    QCOMPARE(p["name"].toString(), QString("Test plane"));
    QCOMPARE(p["kind"].toString(), QString("xfl"));
    QVERIFY(std::fabs(p["mass_kg"].toDouble()-TEST_MASS_KG)<MASS_TOLERANCE_KG);
    QCOMPARE(p["cog_m"].toArray().size(), 3);
    QCOMPARE(p["fuses"].toArray().size(), 0);

    QJsonArray wings = p["wings"].toArray();
    QCOMPARE(wings.size(), 3);
    QStringList types;
    for(QJsonValue const &wv : wings)
    {
        QJsonObject w = wv.toObject();
        types.append(w["type"].toString());
        QVERIFY(w["span_m"].toDouble()>0.0);
        QVERIFY(w["planform_area_m2"].toDouble()>0.0);
        QVERIFY(w["mac_m"].toDouble()>0.0);
        QVERIFY(w["sections"].toInt()>=2);
    }
    QCOMPARE(types, QStringList({"main", "elevator", "fin"}));

    QJsonArray polars = r.json["plane_polars"].toArray();
    QCOMPARE(polars.size(), 1);
    QCOMPARE(polars.first().toObject()["plane"].toString(), QString("Test plane"));
    QCOMPARE(polars.first().toObject()["type"].toString(), QString("T1"));
    QCOMPARE(polars.first().toObject()["operating_points"].toInt(), N_OPPS);
}


void TestCli::infoFailsOnMissingFile()
{
    CliRun r = runCli({"info", path("nothere.fl5")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(!r.json["ok"].toBool());
    QVERIFY(r.json["error"].toString().contains("not found"));

    writeText(path("garbage.fl5"), "this is not a project");
    r = runCli({"info", path("garbage.fl5")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(!r.json["ok"].toBool());
}


void TestCli::usageErrors()
{
    QCOMPARE(runCli({}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"nonsense"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"info"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"info", "a.fl5", "b.fl5"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"info", "--bogus", "a.fl5"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"plane"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"plane", "nonsense"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"plane", "get", m_project, "Test plane"}).code, cli::EXIT_USAGE);          // -o missing
    QCOMPARE(runCli({"plane", "get", m_project, "Test plane", "-o"}).code, cli::EXIT_USAGE);    // value missing
    QCOMPARE(runCli({"plane", "put", m_project, m_xml}).code, cli::EXIT_USAGE);                 // --save missing
    QCOMPARE(runCli({"polar"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"polar", "nonsense"}).code, cli::EXIT_USAGE);

    CliRun r = runCli({"--help"});
    QCOMPARE(r.code, cli::EXIT_SUCCEEDED);
    QCOMPARE(r.json["commands"].toArray().size(), 7+11);   // info, plane get/put, polar get/put, run-polar, modes, and the 11 foil commands
    r = runCli({"foil", "flap", "--help"});
    QCOMPARE(r.code, cli::EXIT_SUCCEEDED);
    QCOMPARE(r.json["commands"].toArray().size(), 1);
}


void TestCli::planeGetWritesXmlAndProtectsFiles()
{
    // init() wrote m_xml
    QByteArray xml = fileBytes(m_xml);
    QVERIFY(xml.contains("<xflplane"));
    QVERIFY(xml.contains("<meter_to_length_unit>1</meter_to_length_unit>")); // SI is set explicitly
    QVERIFY(xml.contains("<kg_to_mass_unit>1</kg_to_mass_unit>"));
    QVERIFY(xml.contains("NACA 2412"));   // foils by name...
    QVERIFY(!xml.contains("<Foil>"));     // ...not their coordinates

    CliRun r = runCli({"plane", "get", m_project, "Test plane", "-o", m_xml});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));
    QCOMPARE(fileBytes(m_xml), xml);

    r = runCli({"plane", "get", m_project, "Test plane", "-o", m_xml, "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));

    QByteArray projectBytes = fileBytes(m_project);
    r = runCli({"plane", "get", m_project, "Test plane", "-o", m_project, "--force"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QCOMPARE(fileBytes(m_project), projectBytes);
}


void TestCli::planeGetReportsMissingPlane()
{
    CliRun r = runCli({"plane", "get", m_project, "No such plane", "-o", path("x.xml")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("Test plane")); // the available names are listed
    QVERIFY(!QFileInfo::exists(path("x.xml")));
}


void TestCli::putRefusesTheInputFile()
{
    QByteArray projectBytes = fileBytes(m_project);
    CliRun r = runCli({"plane", "put", m_project, m_xml, "--save", m_project, "--replace", "--force"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("input"));
    QCOMPARE(fileBytes(m_project), projectBytes);

    // the same file reached through another path
    r = runCli({"plane", "put", m_project, m_xml, "--save", path("./project.fl5"), "--replace", "--force"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QCOMPARE(fileBytes(m_project), projectBytes);
}


void TestCli::putRefusesMissingFoils()
{
    QString xml = QString::fromUtf8(fileBytes(m_xml));
    xml.replace("NACA 0009", "NACA 9999");
    QString badXml = path("bad.xml");
    writeText(badXml, xml);

    QString out = path("out.fl5");
    CliRun r = runCli({"plane", "put", m_project, badXml, "--save", out, "--replace"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("NACA 9999"));
    QVERIFY(!r.json["error"].toString().contains("NACA 2412")); // only the missing foils are listed
    QVERIFY(!QFileInfo::exists(out));
    QVERIFY(!QFileInfo::exists(out+".tmp"));
}


void TestCli::putRefusesExistingPlaneWithoutReplace()
{
    QString out = path("out.fl5");
    CliRun r = runCli({"plane", "put", m_project, m_xml, "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--replace"));
    QVERIFY(!QFileInfo::exists(out));
}


void TestCli::putReplaceKeepsPolarsEmptied()
{
    QByteArray projectBytes = fileBytes(m_project);
    QString out = path("out.fl5");
    CliRun r = runCli({"plane", "put", m_project, m_xml, "--save", out, "--replace"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["replaced"].toBool());
    QCOMPARE(r.json["polars_kept"].toInt(), 1);
    QCOMPARE(r.json["operating_points_deleted"].toInt(), N_OPPS);
    QCOMPARE(fileBytes(m_project), projectBytes); // the input is untouched
    QVERIFY(!QFileInfo::exists(out+".tmp"));

    CliRun info = runCli({"info", out});
    QVERIFY2(info.json["ok"].toBool(), qPrintable(info.err));
    QCOMPARE(info.json["planes"].toArray().size(), 1);
    QCOMPARE(info.json["foils"].toArray().size(), 2);
    QJsonArray polars = info.json["plane_polars"].toArray();
    QCOMPARE(polars.size(), 1);
    QCOMPARE(polars.first().toObject()["operating_points"].toInt(), 0);

    // the plane inertia is computed on import, not left at zero or at the value of an unmade plane
    QJsonObject plane = info.json["planes"].toArray().first().toObject();
    QVERIFY(std::fabs(plane["mass_kg"].toDouble()-TEST_MASS_KG)<MASS_TOLERANCE_KG);

    // --force allows overwriting the output
    r = runCli({"plane", "put", m_project, m_xml, "--save", out, "--replace"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    r = runCli({"plane", "put", m_project, m_xml, "--save", out, "--replace", "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
}


void TestCli::putAddsANewPlane()
{
    QString xml = QString::fromUtf8(fileBytes(m_xml));
    QRegularExpression re("<Name>Test plane</Name>");
    QVERIFY(xml.contains(re));
    xml.replace(re, "<Name>Other plane</Name>"); // the plane name is the first Name element
    QString otherXml = path("other.xml");
    writeText(otherXml, xml);

    QString out = path("two.fl5");
    CliRun r = runCli({"plane", "put", m_project, otherXml, "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(!r.json["replaced"].toBool());

    CliRun info = runCli({"info", out});
    QJsonArray planes = info.json["planes"].toArray();
    QCOMPARE(planes.size(), 2);
    QStringList names;
    for(QJsonValue const &pv : planes) names.append(pv.toObject()["name"].toString());
    QVERIFY(names.contains("Test plane") && names.contains("Other plane"));
    // the polar of the original plane keeps its results
    QCOMPARE(info.json["plane_polars"].toArray().first().toObject()["operating_points"].toInt(), N_OPPS);
}


void TestCli::putRefusesExistingOutputWithoutForce()
{
    QString out = path("exists.fl5");
    writeText(out, "precious");
    CliRun r = runCli({"plane", "put", m_project, m_xml, "--save", out, "--replace"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));
    QCOMPARE(fileBytes(out), QByteArray("precious"));
}


// ---------------------------------------------------------------------------------------------------- polar commands

void TestCli::polarXmlKeepsEveryDigit_data()
{
    QTest::addColumn<int>("type");
    QTest::newRow("T1") << int(xfl::T1POLAR);
    QTest::newRow("T5") << int(xfl::T5POLAR);
    QTest::newRow("T6") << int(xfl::T6POLAR);
    QTest::newRow("T7") << int(xfl::T7POLAR);
}


void TestCli::polarXmlKeepsEveryDigit()
{
    // the writer and the reader alone, without a plane: every double of the definition must survive exactly
    QFETCH(int, type);
    std::unique_ptr<PlanePolar> pPolar(makeDigitsPolar(xfl::enumPolarType(type), "Any plane", "Digits polar"));
    addTypeSpecificDigits(pPolar.get(), 3);

    QString xmlPath = path("digits.xml");
    {
        QFile f(xmlPath);
        QVERIFY(f.open(QIODevice::WriteOnly | QIODevice::Text));
        XmlPlanePolarWriter writer(f);
        writer.writeXMLWPolar(pPolar.get());
        QVERIFY(!writer.hasError());
    }
    QFile f(xmlPath);
    QVERIFY(f.open(QIODevice::ReadOnly));
    XmlPlanePolarReader reader(f);
    QVERIFY(reader.readXMLPolarFile());
    std::unique_ptr<PlanePolar> pRead(reader.wpolar());
    QVERIFY(pRead);

    QString diff = firstDifference(*pPolar, *pRead);
    QVERIFY2(diff.isEmpty(), qPrintable(diff));
}


void TestCli::polarGetPutRoundTripT1T7()
{
    // the fixture polars (T1 with results, T7): get, put over the original, get again: the two XML files are identical
    globals::deleteObjects();
    PlaneXfl *pFixture = fixture::makePlane("Test plane");
    fixture::runT1Polar(pFixture, ALPHAS_DEG);
    fixture::runT7Polar(pFixture, {0.0});
    QString project = path("t1t7.fl5");
    std::string log;
    QVERIFY2(io::saveProject(project.toStdString(), log), log.c_str());
    globals::deleteObjects();

    for(QString const &polarName : {QString("T1 polar"), QString("T7 polar")})
    {
        QString first = path("first_"+polarName+".xml");
        QString second = path("second_"+polarName+".xml");
        QString out = path("out_"+polarName+".fl5");

        CliRun r = runCli({"polar", "get", project, "--plane", "Test plane", "--polar", polarName, "-o", first});
        QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
        QCOMPARE(r.json["plane"].toString(), QString("Test plane"));
        QCOMPARE(r.json["polar"].toString(), polarName);
        QCOMPARE(r.json["type"].toString(), polarName.startsWith("T1") ? QString("T1") : QString("T7"));
        QVERIFY(r.json["units"].toString().startsWith("SI"));

        r = runCli({"polar", "put", project, first, "--save", out, "--replace"});
        QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
        QVERIFY(r.json["replaced"].toBool());
        QCOMPARE(r.json["type"].toString(), polarName.startsWith("T1") ? QString("T1") : QString("T7"));

        r = runCli({"polar", "get", out, "--plane", "Test plane", "--polar", polarName, "-o", second});
        QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
        QVERIFY(!fileBytes(first).isEmpty());
        QVERIFY2(fileBytes(first)==fileBytes(second), qPrintable(polarName+": the XML changed through put"));
    }
}


void TestCli::polarGetPutKeepsViscousExtensions()
{
    // the viscous extension options stored with a polar travel through polar get / put; an XML without them clears them
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);
    QString props = path("ext_props.json");
    {
        QFile f(props);
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write(R"({"propellers": [{"name": "nose", "hub_m": [-0.15, 0, 0], "axis": [-1, 0, 0], "diameter_m": 0.3, "thrust_N": 4, "torque_Nm": 0.1}]})");
    }
    auto polarInfo = [&](QString const &project) -> QJsonObject
    {
        CliRun ri = runCli({"info", project});
        for(QJsonValue const &v : ri.json["plane_polars"].toArray())
            if(v.toObject()["name"].toString()=="T1 polar") return v.toObject();
        return QJsonObject();
    };

    QString saved = path("ext_saved.fl5");
    CliRun r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--values", "4",
                       "--ext", "diag=1,lesp_crit=0.3", "--props", props, "--save", saved});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject src = polarInfo(saved);
    QString const extSrc = src["ext"].toString();
    QVERIFY2(extSrc.contains("diag=1") && extSrc.contains("lesp_crit=0.3"), qPrintable(extSrc));
    QCOMPARE(src["ext_propellers"].toInt(-1), 1);

    // get: the XML carries the element
    QString xmlExt = path("ext_polar.xml");
    r = runCli({"polar", "get", saved, "--plane", "Test plane", "--polar", "T1 polar", "-o", xmlExt});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(QString::fromUtf8(fileBytes(xmlExt)).contains("Viscous_Extensions"));

    // put into a project whose polar has no options: same ext string and propeller count afterwards
    QVERIFY(!polarInfo(in).contains("ext"));
    QString out = path("ext_put.fl5");
    r = runCli({"polar", "put", in, xmlExt, "--save", out, "--replace"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject dst = polarInfo(out);
    QCOMPARE(dst["ext"].toString(), extSrc);
    QCOMPARE(dst["ext_propellers"].toInt(-1), 1);

    // an XML without the element: put over the polar that has options gives a polar without "ext" keys
    QString xmlPlain = path("plain_polar.xml");
    r = runCli({"polar", "get", in, "--plane", "Test plane", "--polar", "T1 polar", "-o", xmlPlain});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(!QString::fromUtf8(fileBytes(xmlPlain)).contains("Viscous_Extensions"));
    QString out2 = path("plain_put.fl5");
    r = runCli({"polar", "put", saved, xmlPlain, "--save", out2, "--replace"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject plain = polarInfo(out2);
    QVERIFY(!plain.isEmpty());
    QVERIFY(!plain.contains("ext") && !plain.contains("ext_propellers"));
}


void TestCli::polarGetPutKeepsEveryDigitThroughTheProject()
{
    // many-digit definitions of T1, T6 and T7 polars: get, put (replace) into a copy, load the copy and compare exactly
    globals::deleteObjects();
    PlaneXfl *pPlane = fixture::makePlane("Digits plane");
    QVERIFY(pPlane);
    std::vector<xfl::enumPolarType> types = {xfl::T1POLAR, xfl::T6POLAR, xfl::T7POLAR};
    for(xfl::enumPolarType type : types)
    {
        PlanePolar *pPolar = makeDigitsPolar(type, "Digits plane", "Digits "+cli::polarTypeName(type).toStdString());
        addTypeSpecificDigits(pPolar, pPlane->nWings());
        pPolar->clearFlapCtrls();   // the fixture plane has no flaps: the flap settings of the plane's 3 wings are empty
        for(int iw=0; iw<pPlane->nWings(); iw++) pPolar->addFlapCtrl();
        pPolar->clearAVLCtrls();    // and no control surfaces: AVL gains are tested without a plane in polarXmlKeepsEveryDigit
        Objects3d::insertPlPolar(pPolar);
    }
    QString project = path("digits.fl5");
    std::string log;
    QVERIFY2(io::saveProject(project.toStdString(), log), log.c_str());
    globals::deleteObjects();

    QByteArray projectBytes = fileBytes(project);
    for(xfl::enumPolarType type : types)
    {
        QString typeName = cli::polarTypeName(type);
        QString polarName = "Digits "+typeName;
        QString xml = path(typeName+".xml");
        QString out = path(typeName+".fl5");

        CliRun r = runCli({"polar", "get", project, "--plane", "Digits plane", "--polar", polarName, "-o", xml});
        QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
        r = runCli({"polar", "put", project, xml, "--save", out, "--replace"});
        QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
        QVERIFY2(r.json["warnings"].toArray().isEmpty(), qPrintable(r.err));  // nothing had to be resized
        QCOMPARE(fileBytes(project), projectBytes);

        // the expected polar, rebuilt as above, against the one in the saved copy
        PlanePolar *pExpected = makeDigitsPolar(type, "Digits plane", polarName.toStdString());
        addTypeSpecificDigits(pExpected, 3);
        pExpected->clearFlapCtrls();
        for(int iw=0; iw<3; iw++) pExpected->addFlapCtrl();
        pExpected->clearAVLCtrls();
        std::unique_ptr<PlanePolar> guardExpected(pExpected);

        QStringList loadWarnings;
        QString err = cli::loadProjectFile(out, loadWarnings);
        QVERIFY2(err.isEmpty(), qPrintable(err));
        QVERIFY2(loadWarnings.isEmpty(), qPrintable(loadWarnings.join("; ")));
        PlanePolar *pSaved = Objects3d::wPolar(Objects3d::plane("Digits plane"), polarName.toStdString());
        QVERIFY(pSaved);
        QString diff = firstDifference(*pExpected, *pSaved);
        QVERIFY2(diff.isEmpty(), qPrintable(typeName+": "+diff));
        globals::deleteObjects();
    }
}


void TestCli::polarGetWritesXmlAndRefuses()
{
    QByteArray projectBytes = fileBytes(m_project);
    QString xml = path("polar.xml");
    CliRun r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "T1 polar", "-o", xml});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QString text = QString::fromUtf8(fileBytes(xml));
    QVERIFY(text.contains("<xflPlanePolar"));
    QVERIFY(text.contains("<Polar_Name>T1 polar</Polar_Name>"));
    QVERIFY(text.contains("<Fixed_Velocity>10</Fixed_Velocity>"));  // 10 m/s, no padding or fixed decimals

    r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "T1 polar", "-o", xml});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));
    r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "T1 polar", "-o", xml, "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));

    r = runCli({"polar", "get", m_project, "--plane", "No plane", "--polar", "T1 polar", "-o", path("a.xml")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("Test plane")); // lists the available planes
    r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "No polar", "-o", path("b.xml")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("T1 polar"));   // lists the available polars
    QVERIFY(!QFileInfo::exists(path("b.xml")));
    r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "T1 polar", "-o", m_project});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    r = runCli({"polar", "get", m_project, "--polar", "T1 polar", "-o", path("c.xml")});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QCOMPARE(fileBytes(m_project), projectBytes);
}


void TestCli::polarPutRefusals()
{
    QByteArray projectBytes = fileBytes(m_project);
    QString xml = path("polar.xml");
    CliRun r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "T1 polar", "-o", xml});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QString text = QString::fromUtf8(fileBytes(xml));
    QString out = path("out.fl5");

    // existing polar without --replace
    r = runCli({"polar", "put", m_project, xml, "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--replace"));
    QVERIFY(!QFileInfo::exists(out));

    // the plane of the XML is not in the project
    QString noPlane = text;
    noPlane.replace("<Plane_Name>Test plane</Plane_Name>", "<Plane_Name>Missing plane</Plane_Name>");
    QVERIFY(noPlane!=text);
    writeText(path("noplane.xml"), noPlane);
    r = runCli({"polar", "put", m_project, path("noplane.xml"), "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("Missing plane"));
    QVERIFY(r.json["error"].toString().contains("Test plane")); // lists the available planes
    QVERIFY(!QFileInfo::exists(out));

    // no plane name in the XML and no --plane
    QString blank = text;
    blank.replace("<Plane_Name>Test plane</Plane_Name>", "<Plane_Name></Plane_Name>");
    writeText(path("blank.xml"), blank);
    r = runCli({"polar", "put", m_project, path("blank.xml"), "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--plane"));

    // unreadable XML: not XML, wrong root element, truncated
    writeText(path("garbage.xml"), "this is not xml at all");
    writeText(path("wrongroot.xml"), "<?xml version=\"1.0\"?><something/>");
    writeText(path("truncated.xml"), text.left(text.size()/2));
    for(QString const &bad : {QString("garbage.xml"), QString("wrongroot.xml"), QString("truncated.xml")})
    {
        r = runCli({"polar", "put", m_project, path(bad), "--save", out});
        QCOMPARE(r.code, cli::EXIT_FAILED);
        QVERIFY2(r.json["error"].toString().contains(bad), qPrintable(bad+": "+r.json["error"].toString()));
        QVERIFY(!QFileInfo::exists(out));
    }
    r = runCli({"polar", "put", m_project, path("missing.xml"), "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);

    // NaN and infinity
    for(QString const &bad : {QString("nan"), QString("inf")})
    {
        QString nanXml = text;
        QRegularExpression re("<Fixed_Velocity>[^<]*</Fixed_Velocity>");
        QVERIFY(nanXml.contains(re));
        nanXml.replace(re, "<Fixed_Velocity>"+bad+"</Fixed_Velocity>");
        writeText(path("nan.xml"), nanXml);
        r = runCli({"polar", "put", m_project, path("nan.xml"), "--save", out, "--replace"});
        QCOMPARE(r.code, cli::EXIT_FAILED);
        QVERIFY2(r.json["error"].toString().contains("Fixed_Velocity"), qPrintable(r.json["error"].toString()));
        QVERIFY(!QFileInfo::exists(out));
    }

    // output rules
    r = runCli({"polar", "put", m_project, xml, "--save", m_project, "--replace"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    writeText(out, "precious");
    r = runCli({"polar", "put", m_project, xml, "--save", out, "--replace"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));
    QCOMPARE(fileBytes(out), QByteArray("precious"));
    r = runCli({"polar", "put", m_project, xml});
    QCOMPARE(r.code, cli::EXIT_USAGE);

    QCOMPARE(fileBytes(m_project), projectBytes); // the input is never touched
}


void TestCli::polarPutReplaceDeletesOperatingPoints()
{
    QByteArray projectBytes = fileBytes(m_project);
    QString xml = path("polar.xml");
    CliRun r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "T1 polar", "-o", xml});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QString out = path("out.fl5");
    r = runCli({"polar", "put", m_project, xml, "--save", out, "--replace"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["replaced"].toBool());
    QCOMPARE(r.json["operating_points_deleted"].toInt(), N_OPPS);
    QCOMPARE(r.json["polars_of_plane"].toInt(), 1);
    QCOMPARE(fileBytes(m_project), projectBytes);

    CliRun info = runCli({"info", out});
    QJsonArray polars = info.json["plane_polars"].toArray();
    QCOMPARE(polars.size(), 1);
    QCOMPARE(polars.first().toObject()["operating_points"].toInt(), 0);
    QCOMPARE(info.json["planes"].toArray().size(), 1);
}


void TestCli::polarPutPlaneAndNameOptions()
{
    // the XML names another plane and another polar; --plane and --name attach it to "Test plane" as a second polar
    QString xml = path("polar.xml");
    CliRun r = runCli({"polar", "get", m_project, "--plane", "Test plane", "--polar", "T1 polar", "-o", xml});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QString text = QString::fromUtf8(fileBytes(xml));
    text.replace("<Plane_Name>Test plane</Plane_Name>", "<Plane_Name>Elsewhere</Plane_Name>");
    writeText(xml, text);

    QString out = path("out.fl5");
    r = runCli({"polar", "put", m_project, xml, "--save", out, "--plane", "Test plane", "--name", "Copy of T1"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(!r.json["replaced"].toBool());
    QCOMPARE(r.json["plane"].toString(), QString("Test plane"));
    QCOMPARE(r.json["polar"].toString(), QString("Copy of T1"));
    QCOMPARE(r.json["polars_of_plane"].toInt(), 2);

    CliRun info = runCli({"info", out});
    QJsonArray polars = info.json["plane_polars"].toArray();
    QCOMPARE(polars.size(), 2);
    int nOpps = 0;
    for(QJsonValue const &pv : polars) nOpps += pv.toObject()["operating_points"].toInt();
    QCOMPARE(nOpps, N_OPPS); // the original polar keeps its results, the new one has none
}


// ---------------------------------------------------------------------------------------------------- run-polar and modes

void TestCli::runPolarT1MatchesInProcess()
{
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);
    QByteArray inBytes = fileBytes(in);

    // reference: the fixture's in-process run at the same angles
    std::vector<std::vector<double>> ref; // CL, CDi, Cm, Cl, Cn, CY_body, V
    {
        PlaneXfl *pPlane = fixture::makePlane("Test plane");
        fixture::runT1Polar(pPlane, ALPHAS_DEG);
        for(PlaneOpp const *p : poppsOf("T1 polar"))
        {
            AeroForces const &af = p->aeroForces();
            ref.push_back({af.CL(), af.CDi(), af.Cm(), af.Cli(), af.Cn(), af.Cy(), p->QInf()});
        }
        globals::deleteObjects();
    }
    QCOMPARE(int(ref.size()), N_OPPS);

    QString out = path("run.fl5");
    CliRun r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--range", "-2", "6", "4", "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["variable"].toObject()["key"].toString(), QString("alpha_deg"));
    QJsonObject pts = r.json["points"].toObject();
    QCOMPARE(pts["requested"].toInt(), N_OPPS);
    QCOMPARE(pts["stored"].toInt(), N_OPPS);
    QCOMPARE(pts["missing"].toInt(), 0);
    QCOMPARE(pts["operating_points_after"].toInt(), N_OPPS);
    QVERIFY(r.json["elapsed_s"].toDouble()>0.0);

    QJsonArray res = r.json["results"].toArray();
    QCOMPARE(res.size(), N_OPPS);
    for(int i=0; i<N_OPPS; i++)
    {
        QJsonObject o = res.at(i).toObject();
        QCOMPARE(o["alpha_deg"].toDouble(), ALPHAS_DEG.at(i));
        QVERIFY(std::abs(o["CL"].toDouble()-ref.at(i).at(0))<=SAME_RESULT_TOL);
        QVERIFY(std::abs(o["CDi"].toDouble()-ref.at(i).at(1))<=SAME_RESULT_TOL);
        QVERIFY(std::abs(o["Cm"].toDouble()-ref.at(i).at(2))<=SAME_RESULT_TOL);
        QVERIFY(std::abs(o["Cl"].toDouble()-ref.at(i).at(3))<=SAME_RESULT_TOL);
        QVERIFY(std::abs(o["Cn"].toDouble()-ref.at(i).at(4))<=SAME_RESULT_TOL);
        QVERIFY(std::abs(o["CY_body"].toDouble()-ref.at(i).at(5))<=SAME_RESULT_TOL);
        QVERIFY(std::abs(o["V_ms"].toDouble()-ref.at(i).at(6))<=SAME_RESULT_TOL);
        QVERIFY(!o["outside_foil_polar_range"].toBool());
    }

    // the input is untouched, the copy loads and shows the points
    QCOMPARE(fileBytes(in), inBytes);
    CliRun info = runCli({"info", out});
    int nOpps = 0;
    for(QJsonValue const &pv : info.json["plane_polars"].toArray()) nOpps += pv.toObject()["operating_points"].toInt();
    QCOMPARE(nOpps, N_OPPS);
    QCOMPARE(runCli({"info", in}).json["plane_polars"].toArray().at(0).toObject()["operating_points"].toInt(), 0);

    // a second run at one of the angles replaces that point, it does not add one
    QString out2 = path("run2.fl5");
    r = runCli({"run-polar", out, "--plane", "Test plane", "--polar", "T1 polar", "--values", "2", "--save", out2});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["points"].toObject()["operating_points_before"].toInt(), N_OPPS);
    QCOMPARE(r.json["points"].toObject()["operating_points_after"].toInt(), N_OPPS);
}


void TestCli::runPolarT5AndCsv()
{
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);

    QString out = path("t5.fl5"), csv = path("t5.csv");
    CliRun r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T5 polar", "--values", "0,3", "--range", "0", "0", "0", "--save", out, "--csv", csv});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["variable"].toObject()["key"].toString(), QString("beta_deg"));
    QCOMPARE(r.json["points"].toObject()["requested"].toInt(), 2); // 0 given twice, merged
    QVERIFY(r.json["warnings"].toArray().size()>0);
    QJsonArray res = r.json["results"].toArray();
    QCOMPARE(res.size(), 2);
    QCOMPARE(res.at(0).toObject()["beta_deg"].toDouble(), 0.0);
    QCOMPARE(res.at(1).toObject()["beta_deg"].toDouble(), 3.0);
    QCOMPARE(res.at(1).toObject()["alpha_deg"].toDouble(), 2.0);  // the polar's fixed angle of attack
    QVERIFY(std::abs(res.at(0).toObject()["CY_body"].toDouble())<std::abs(res.at(1).toObject()["CY_body"].toDouble())); // sideslip makes a side force

    QStringList lines = QString::fromUtf8(fileBytes(csv)).split('\n', Qt::SkipEmptyParts);
    QCOMPARE(lines.size(), 3); // header and one row per point
    QVERIFY(lines.at(0).startsWith("alpha_deg,beta_deg,"));
    QCOMPARE(lines.at(1).split(',').size(), lines.at(0).split(',').size());

    // existing CSV and log are protected
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T5 polar", "--values", "0", "--save", path("t5b.fl5"), "--csv", csv});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));
    QVERIFY(!QFileInfo::exists(path("t5b.fl5")));
}


void TestCli::runPolarT7ThenModes()
{
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);

    // reference: the fixture's in-process run
    std::complex<double> refEv[8];
    double refAlpha(0), refV(0);
    {
        PlaneXfl *pPlane = fixture::makePlane("Test plane");
        fixture::runT7Polar(pPlane, {0.0});
        std::vector<PlaneOpp const*> v = poppsOf("T7 polar");
        QCOMPARE(int(v.size()), 1);
        for(int i=0; i<8; i++) refEv[i] = v.front()->eigValue(i);
        refAlpha = v.front()->alpha();
        refV = v.front()->QInf();
        globals::deleteObjects();
    }

    // modes before any run: refused with the hint
    CliRun r = runCli({"modes", in, "--plane", "Test plane", "--polar", "T7 polar"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("run-polar"));

    QString out = path("t7.fl5"), csv = path("modes.csv");
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T7 polar", "--values", "0", "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["variable"].toObject()["key"].toString(), QString("ctrl"));
    QCOMPARE(r.json["points"].toObject()["stored"].toInt(), 1);
    QJsonObject o = r.json["results"].toArray().at(0).toObject();
    QVERIFY(std::abs(o["alpha_deg"].toDouble()-refAlpha)<=SAME_RESULT_TOL);
    QVERIFY(std::abs(o["V_ms"].toDouble()-refV)<=SAME_RESULT_TOL);
    QVERIFY(o.contains("x_np_m"));

    r = runCli({"modes", out, "--plane", "Test plane", "--polar", "T7 polar", "--csv", csv});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonArray points = r.json["points"].toArray();
    QCOMPARE(points.size(), 1);
    QJsonObject pt = points.at(0).toObject();
    QVERIFY(pt["eigenvalues_available"].toBool());
    QJsonArray modes = pt["modes"].toArray();
    QCOMPARE(modes.size(), 8);

    int nNamed = 0;
    for(int i=0; i<8; i++)
    {
        QJsonObject m = modes.at(i).toObject();
        double re = m["eigenvalue_real_1s"].toDouble(), im = m["eigenvalue_imag_rads"].toDouble();
        QVERIFY(std::isfinite(re) && std::isfinite(im));
        QVERIFY(std::abs(re-refEv[i].real())<=SAME_RESULT_TOL);
        QVERIFY(std::abs(im-refEv[i].imag())<=SAME_RESULT_TOL);
        QCOMPARE(m["set"].toString(), i<4 ? QString("longitudinal") : QString("lateral"));
        if(!m["name"].isNull()) nNamed++;
        QCOMPARE(m["eigenvector"].toArray().size(), 4);

        double mag = std::hypot(re, im);
        if(m["oscillatory"].toBool())
        {
            QVERIFY(std::abs(m["omega_n_rads"].toDouble()-mag)<=MODE_RELATIVE_TOL*mag);
            QVERIFY(std::abs(m["damping_ratio"].toDouble()+re/mag)<=MODE_RELATIVE_TOL);
            QVERIFY(std::abs(m["frequency_n_hz"].toDouble()-mag/TWO_PI)<=MODE_RELATIVE_TOL*mag);
            QVERIFY(std::abs(m["period_s"].toDouble()-TWO_PI/std::abs(im))<=MODE_RELATIVE_TOL*TWO_PI/std::abs(im));
        }
        else
        {
            QVERIFY(m["omega_n_rads"].isNull());
            QVERIFY(m["damping_ratio"].isNull());
            QVERIFY(m["period_s"].isNull());
        }
        if(re<0.0) QVERIFY(std::abs(m["time_to_half_s"].toDouble()-0.693147180559945/std::abs(re))<=MODE_RELATIVE_TOL/std::abs(re)+1.e-12);
    }
    QVERIFY(nNamed>=1);
    QVERIFY(pt["state_matrices"].toObject()["A_longitudinal"].toObject()["rows"].toArray().size()==4);
    QVERIFY(pt["stability_derivatives"].toObject()["non_dimensional"].toObject().contains("Cma"));

    QStringList lines = QString::fromUtf8(fileBytes(csv)).split('\n', Qt::SkipEmptyParts);
    QCOMPARE(lines.size(), 9);

    // --ctrl picks the point, a missing one is refused with the available values
    r = runCli({"modes", out, "--plane", "Test plane", "--polar", "T7 polar", "--ctrl", "0"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["points"].toArray().size(), 1);
    r = runCli({"modes", out, "--plane", "Test plane", "--polar", "T7 polar", "--ctrl", "-0.5"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("available control values: 0"));
}


void TestCli::runPolarValueRefusals()
{
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);
    QString out = path("never.fl5");
    QStringList base = {"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--save", out};

    auto usage = [&](QStringList const &extra, QString const &what)
    {
        CliRun r = runCli(base + extra);
        QVERIFY2(r.code==cli::EXIT_USAGE, qPrintable(what+": "+r.json["error"].toString()));
        QVERIFY2(!QFileInfo::exists(out), qPrintable(what));
    };
    usage({}, "no values");
    usage({"--values", "nan"}, "NaN");
    usage({"--values", "1,inf"}, "infinity");
    usage({"--values", "1,abc"}, "text");
    usage({"--range", "0", "5", "0"}, "step 0");
    usage({"--range", "0", "5", "-1"}, "negative step");
    usage({"--range", "5", "0", "1"}, "end below start");
    usage({"--range", "0", "5"}, "two range values");
    usage({"--range", "0", "nan", "1"}, "NaN end");
    usage({"--range", "0", "5000", "1"}, "too many points");
    usage({"--values", "1", "--threads", "0"}, "0 threads");
    usage({"--values", "1", "--threads", "x"}, "text threads");
    usage({"--values", "1", "--bogus", "x"}, "unknown option");
    QCOMPARE(runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--values", "1"}).code, cli::EXIT_USAGE); // no --save
}


void TestCli::runPolarRefusals()
{
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);
    QByteArray inBytes = fileBytes(in);
    QString out = path("never.fl5");

    CliRun r = runCli({"run-polar", in, "--plane", "Nope", "--polar", "T1 polar", "--values", "1", "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("available planes: Test plane"));
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "Nope", "--values", "1", "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("'T1 polar'"));
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T8 polar", "--values", "1", "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("T8"));
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "LLT polar", "--values", "1", "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("LLT"));
    r = runCli({"run-polar", path("missing.fl5"), "--plane", "Test plane", "--polar", "T1 polar", "--values", "1", "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(!QFileInfo::exists(out));

    // the input is never the output, an existing output needs --force
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--values", "1", "--save", in, "--force"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QCOMPARE(fileBytes(in), inBytes);
    writeText(out, "existing");
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--values", "1", "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));
    QCOMPARE(fileBytes(out), QByteArray("existing"));
    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--values", "1", "--save", out, "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(fileBytes(out)!=QByteArray("existing"));
    QCOMPARE(fileBytes(in), inBytes);

    // help
    QVERIFY(runCli({"run-polar", "--help"}).json["ok"].toBool());
    QVERIFY(runCli({"modes", "--help"}).json["ok"].toBool());
}


void TestCli::runPolarProps()
{
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);
    QString out = path("props.fl5");
    QStringList base = {"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--values", "4", "--save", out};
    auto writeText = [](QString const &file, QByteArray const &text)
    {
        QFile f(file);
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write(text);
    };

    // refusals: usage errors (exit 2) naming the file, the propeller and the key; nothing written
    QString bad = path("bad_props.json");
    writeText(bad, R"({"propellers": [{"name": "nose", "hub_m": [-0.15, 0, 0], "diameter_m": 0.3, "thrust_N": "eight"}]})");
    CliRun r = runCli(base + QStringList{"--props", bad});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QString err = r.json["error"].toString();
    QVERIFY2(err.contains("bad_props.json") && err.contains("propeller 1 'nose'") && err.contains("\"thrust_N\" must be a finite number"), qPrintable(err));
    QVERIFY(!QFileInfo::exists(out));
    writeText(bad, "{\"propellers\": [");
    r = runCli(base + QStringList{"--props", bad});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY2(r.json["error"].toString().contains("invalid JSON"), qPrintable(r.json["error"].toString()));
    r = runCli(base + QStringList{"--props", path("missing.json")});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY2(r.json["error"].toString().contains("could not open"), qPrintable(r.json["error"].toString()));
    r = runCli(base + QStringList{"--ext", "prop=1"});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY2(r.json["error"].toString().contains("--props"), qPrintable(r.json["error"].toString()));
    QVERIFY(!QFileInfo::exists(out));

    // a tractor in front of the wing root: more lift, the propeller reported per point, v_ratio > 1 in the strip CSV
    r = runCli(base);
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    double const CL0 = r.json["results"].toArray().first().toObject()["CL"].toDouble();
    QFile::remove(out);

    QString good = path("props.json");
    writeText(good, R"({"propellers": [{"name": "nose", "hub_m": [-0.15, 0, 0], "axis": [-1, 0, 0], "diameter_m": 0.3, "hub_diameter_m": 0.03,
                         "rotation": 1, "thrust_N": 4, "torque_Nm": 0.1}]})");
    // the decambering does not include the slipstream: refused
    r = runCli(base + QStringList{"--props", good, "--ext", "decamber=1"});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY2(r.json["error"].toString().contains("decamber=1 cannot be combined with --props"), qPrintable(r.json["error"].toString()));
    QVERIFY(!QFileInfo::exists(out));
    QString strips = path("prop_strips.csv");
    r = runCli(base + QStringList{"--props", good, "--strip-csv", strips});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["propellers"].toObject()["count"].toInt(), 1);
    QCOMPARE(r.json["propellers"].toObject()["forces_included"].toBool(), false);
    QJsonObject const point = r.json["results"].toArray().first().toObject();
    QVERIFY(point["CL"].toDouble()>CL0);
    QJsonObject const prop = point["propellers"].toArray().first().toObject();
    QCOMPARE(prop["thrust_N"].toDouble(), 4.0);
    QVERIFY(prop["induction_a"].toDouble()>0.0);
    // CDi is flagged, and the wings' shares add up to the inviscid CL
    QCOMPARE(r.json["propellers"].toObject()["cdi_valid"].toBool(true), false);
    QCOMPARE(point["cdi_valid"].toBool(true), false);
    double CLsum = 0.0;
    for(QJsonValue const &w : point["wings"].toArray()) CLsum += w.toObject()["CL"].toDouble();
    QVERIFY2(std::abs(CLsum-point["CL"].toDouble())<1.e-9, qPrintable(QString("sum of the wing CL %1, CL %2").arg(CLsum).arg(point["CL"].toDouble())));

    QStringList lines = QString::fromUtf8(fileBytes(strips)).split('\n', Qt::SkipEmptyParts);
    int const iCol = lines.at(0).split(',').indexOf("v_ratio");
    QVERIFY(iCol>0);
    double vmax = 0.0;
    for(int i=1; i<lines.size(); i++) vmax = std::max(vmax, lines.at(i).split(',').at(iCol).toDouble());
    QVERIFY2(vmax>1.0, "the strips behind the propeller see a faster flow");
}


void TestCli::runPolarExtAndStripCsv()
{
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);
    QString out = path("ext.fl5");
    QStringList base = {"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--range", "-2", "2", "4", "--save", out};

    // refusals: usage errors naming the key or value, nothing written
    CliRun r = runCli(base + QStringList{"--ext", "sweep=1,bogus=1"});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY2(r.json["error"].toString().contains("unknown key \"bogus\""), qPrintable(r.json["error"].toString()));
    QVERIFY(!QFileInfo::exists(out));
    r = runCli(base + QStringList{"--ext", "sweep=maybe"});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY2(r.json["error"].toString().contains("\"maybe\" for key \"sweep\""), qPrintable(r.json["error"].toString()));
    r = runCli(base + QStringList{"--ext", "lesp_crit=-1"});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY(!QFileInfo::exists(out));

    // expected rows: one per (point, wing, strip), with the fixture's strip counts
    int nStrips = 0;
    {
        PlaneXfl *pPlane = fixture::makePlane("Test plane");
        fixture::runT1Polar(pPlane, {2.0});
        std::vector<PlaneOpp const*> popps = poppsOf("T1 polar");
        QCOMPARE(int(popps.size()), 1);
        for(int iw=0; iw<popps.front()->nWOpps(); iw++) nStrips += popps.front()->WOpp(iw).m_SpanDistrib.nStations();
        globals::deleteObjects();
    }
    QVERIFY(nStrips>0);

    // without --ext: no "ext" key, as before
    QString strips = path("strips.csv");
    r = runCli(base + QStringList{"--strip-csv", strips});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(!r.json.contains("ext"));
    QCOMPARE(r.json["strip_csv"].toString(), QFileInfo(strips).absoluteFilePath());

    QStringList lines = QString::fromUtf8(fileBytes(strips)).split('\n', Qt::SkipEmptyParts);
    QStringList const header = cli::stripCsvHeader("alpha_deg");
    QCOMPARE(lines.at(0), header.join(','));
    QCOMPARE(lines.at(0), QString("alpha_deg,wing,strip,y_m,chord_m,Re,Cl,ICd,PCd,XTrTop,XTrBot,VTwist_deg,converged,"
                                  "sweep_deg,re_normal,dclda2d,lesp,cl_margin,eta_t,v_ratio,flags,elastic_twist_deg,bend_defl_m,surrogate_conf,"
                                  "xtr_top,xsep_top,xreat_top,bubble_len_top,xtr_bot,xsep_bot,xreat_bot,bubble_len_bot,theta_te,h_te,"
                                  "decamber1_deg,decamber2_deg"));
    QCOMPARE(lines.size(), 1 + 2*nStrips);
    QStringList row = lines.at(1).split(',');
    QCOMPARE(row.size(), header.size());
    QCOMPARE(row.at(0).toDouble(), -2.0);
    QCOMPARE(row.at(2), QString("0"));
    for(int c=header.indexOf("sweep_deg"); c<header.size(); c++)
        QVERIFY2(row.at(c).isEmpty(), qPrintable(header.at(c)+" is not empty with the extensions off"));
    QCOMPARE(lines.last().split(',').at(0).toDouble(), 2.0);

    // with --ext the active options are echoed; the strip CSV is protected like the other outputs
    r = runCli(base + QStringList{"--ext", "diag=1,lesp_crit=0.3", "--strip-csv", strips, "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY2(r.json["ext"].toString().contains("diag=1") && r.json["ext"].toString().contains("lesp_crit=0.3"), qPrintable(r.json["ext"].toString()));

    // info: the saved polar reports its extension options, a polar without them has no "ext" keys
    r = runCli({"info", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject polExt, polPlain;
    for(QJsonValue const &v : r.json["plane_polars"].toArray())
    {
        if(v.toObject()["name"].toString()=="T1 polar")  polExt = v.toObject();
        if(v.toObject()["name"].toString()=="LLT polar") polPlain = v.toObject();
    }
    QVERIFY2(polExt["ext"].toString().contains("diag=1") && polExt["ext"].toString().contains("lesp_crit=0.3"), qPrintable(polExt["ext"].toString()));
    QCOMPARE(polExt["ext_propellers"].toInt(-1), 0);
    QCOMPARE(polExt["ext_elastic_wings"].toInt(-1), 0);
    QVERIFY(!polPlain.isEmpty());
    QVERIFY(!polPlain.contains("ext") && !polPlain.contains("ext_propellers") && !polPlain.contains("ext_elastic_wings"));

    r = runCli({"run-polar", in, "--plane", "Test plane", "--polar", "T1 polar", "--values", "2", "--save", path("ext2.fl5"), "--strip-csv", strips});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));

    // --bl-csv: with an inviscid polar no BL is captured: header only, and a warning that says why
    QString blcsv = path("bl.csv");
    r = runCli(base + QStringList{"--ext", "bl=1", "--bl-csv", blcsv, "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["bl_csv"].toString(), QFileInfo(blcsv).absoluteFilePath());
    lines = QString::fromUtf8(fileBytes(blcsv)).split('\n', Qt::SkipEmptyParts);
    QCOMPARE(lines.size(), 1);
    QCOMPARE(lines.at(0), QString("alpha_deg,wing,strip,side,x,cf,h,dstar,theta,ue"));
    QVERIFY2(QJsonDocument(r.json["warnings"].toArray()).toJson().contains("no boundary layer was captured"), qPrintable(r.err));
}


void TestCli::runPolarSweepViscous()
{
    // needs a viscous project with foil polars: a copy of EvisMk2_v0.43.fl5, given by FLOW5_TEST_EVIS (not part of the repository)
    QString evis = qEnvironmentVariable("FLOW5_TEST_EVIS");
    if(evis.isEmpty() || !QFileInfo(evis).isFile()) QSKIP("set FLOW5_TEST_EVIS to a copy of EvisMk2_v0.43.fl5");
    QStringList base = {"run-polar", evis, "--plane", "Evis_Mk2_0.41", "--polar", "T2-TriUniform-ThinSurf", "--values", "0,4"};

    QString csvOff = path("sweep_off.csv"), csvOn = path("sweep_on.csv");
    QString stripsOn = path("sweep_strips_on.csv"), stripsOff = path("sweep_strips_off.csv");
    CliRun rOff = runCli(base + QStringList{"--save", path("sweep_off.fl5"), "--csv", csvOff, "--strip-csv", stripsOff});
    QVERIFY2(rOff.json["ok"].toBool(), qPrintable(rOff.err));
    CliRun rOn = runCli(base + QStringList{"--save", path("sweep_on.fl5"), "--csv", csvOn, "--strip-csv", stripsOn, "--ext", "sweep=1"});
    QVERIFY2(rOn.json["ok"].toBool(), qPrintable(rOn.err));
    QVERIFY(rOn.json["ext"].toString().contains("sweep=1"));

    // sweep off: extension columns empty
    QStringList header = cli::stripCsvHeader("alpha_deg");
    int const iSweep = header.indexOf("sweep_deg"), iReN = header.indexOf("re_normal"), iFlags = header.indexOf("flags"), iRe = header.indexOf("Re");
    for(QString const &line : QString::fromUtf8(fileBytes(stripsOff)).split('\n', Qt::SkipEmptyParts).mid(1))
        QVERIFY(line.split(',').at(iSweep).isEmpty());

    // sweep on: finite values everywhere, Re_n = Re cos(L), flag 8 on the strips with sweep
    int nSwept = 0, nRows = 0;
    for(QString const &line : QString::fromUtf8(fileBytes(stripsOn)).split('\n', Qt::SkipEmptyParts).mid(1))
    {
        QStringList f = line.split(',');
        bool bOk1(false), bOk2(false), bOk3(false);
        double sweep = f.at(iSweep).toDouble(&bOk1), reN = f.at(iReN).toDouble(&bOk2), re = f.at(iRe).toDouble(&bOk3);
        QVERIFY2(bOk1 && bOk2 && bOk3 && std::isfinite(sweep) && std::isfinite(reN), qPrintable(line));
        QVERIFY2(std::fabs(reN - re*std::cos(sweep*3.14159265358979323846/180.0)) < 1.0e-6*re, qPrintable(line));
        if(std::fabs(sweep)>1.0e-4) {nSwept++; QVERIFY(f.at(iFlags).toInt() & StripExt::SweepCorrected);}
        else                        QVERIFY(!(f.at(iFlags).toInt() & StripExt::SweepCorrected));
        nRows++;
    }
    QVERIFY(nRows>0);
    QVERIFY(nSwept>0);
    QVERIFY(QFileInfo(csvOn).size()>0);
}


void TestCli::runPolarNcritBand()
{
    // the fixture plane with a viscous T1 polar computed with on-the-fly XFoil, one interpolated, one inviscid
    QString in = path("band.fl5");
    {
        PlaneXfl *pPlane = fixture::makePlane("Test plane");
        PlanePolar *pOTF = fixture::makePolar(pPlane, xfl::T1POLAR, "OTF polar");
        pOTF->setVelocity(10.0); // m/s
        pOTF->setViscous(true);
        pOTF->setViscOnTheFly(true);
        pOTF->setNCrit(9.0);
        PlanePolar *pInterp = fixture::makePolar(pPlane, xfl::T1POLAR, "Interpolated polar");
        pInterp->setVelocity(10.0); // m/s
        pInterp->setViscous(true);
        pInterp->setViscInterpolated(true);
        fixture::makePolar(pPlane, xfl::T1POLAR, "T1 polar")->setVelocity(10.0); // m/s, inviscid
        std::string log;
        QVERIFY2(io::saveProject(in.toStdString(), log), log.c_str());
        globals::deleteObjects();
    }
    QString out = path("band_out.fl5");
    auto runOf = [&](QString const &polar, QStringList const &more)
    {
        return runCli(QStringList{"run-polar", in, "--plane", "Test plane", "--polar", polar, "--values", "2", "--save", out, "--force"} + more);
    };

    // refusals: bad values are usage errors; interpolated and inviscid polars are refused before anything runs
    CliRun r = runOf("OTF polar", {"--ext", "ncrit_band=mack"});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    r = runOf("OTF polar", {"--ext", "ncrit_band=dlr,tu=storm"});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY2(r.json["error"].toString().contains("propwash"), qPrintable(r.json["error"].toString()));
    r = runOf("Interpolated polar", {"--ext", "ncrit_band=dlr,tu=calm"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY2(r.json["error"].toString().contains("on-the-fly"), qPrintable(r.json["error"].toString()));
    r = runOf("T1 polar", {"--ext", "ncrit_band=dlr"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY2(r.json["error"].toString().contains("inviscid"), qPrintable(r.json["error"].toString()));
    QVERIFY(!QFileInfo::exists(out));

    // ncrit_band=off: the CSV of the inviscid polar is byte for byte that of a run without --ext
    QString csv0 = path("off0.csv"), csv1 = path("off1.csv");
    r = runOf("T1 polar", {"--csv", csv0});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    r = runOf("T1 polar", {"--csv", csv1, "--ext", "ncrit_band=off,tu=thermal"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(!r.json.contains("ncrit_band"));
    QVERIFY(!fileBytes(csv0).isEmpty());
    QCOMPARE(fileBytes(csv1), fileBytes(csv0));

    // the band in calm air: Ncrit 8.31 / 9 / 11.18
    QString csv = path("band.csv");
    r = runOf("OTF polar", {"--csv", csv, "--ext", "ncrit_band=dlr,tu=calm"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err + QJsonDocument(r.json).toJson()));
    QJsonObject nb = r.json["ncrit_band"].toObject();
    QCOMPARE(nb["tu_pct"].toDouble(), 0.1);
    QCOMPARE(nb["tu_preset"].toString(), QString("calm"));
    QCOMPARE(nb["polars"].toArray().size(), 2);
    QJsonArray results = r.json["results"].toArray();
    QCOMPARE(results.size(), 1);
    QJsonObject b = results.at(0).toObject()["band"].toObject();
    QJsonArray ncrit = b["ncrit"].toArray();
    QVERIFY(std::abs(ncrit.at(0).toDouble()-8.31)<1.e-9);
    QCOMPARE(ncrit.at(1).toDouble(), 9.0);
    QVERIFY(std::abs(ncrit.at(2).toDouble()-11.18)<1.e-9);
    for(QString const c : {"CL", "CD", "Cm"})
    {
        QJsonArray a = b[c].toArray();
        QCOMPARE(a.size(), 3);
        for(QJsonValue const &v : a) QVERIFY2(v.isDouble() && std::isfinite(v.toDouble()), qPrintable(c+" band value is not a finite number"));
        QCOMPARE(a.at(1).toDouble(), results.at(0).toObject()[c].toDouble());   // nominal = the polar's own run
    }
    // the viscous drag depends on Ncrit: the three values differ. Higher Ncrit usually lowers CD at this Re (~1e5),
    // but that is not guaranteed (laminar bubbles), so only the difference is asserted.
    constexpr double CD_DISTINCT_TOL = 1.e-9;  // far below the effect of 1 Ncrit unit on CD (~1e-4), far above rounding
    QJsonArray cd = b["CD"].toArray();
    auto distinct = [](double x, double y) {return std::abs(x-y)>CD_DISTINCT_TOL;};
    QVERIFY2(distinct(cd.at(0).toDouble(), cd.at(1).toDouble()) && distinct(cd.at(1).toDouble(), cd.at(2).toDouble())
             && distinct(cd.at(0).toDouble(), cd.at(2).toDouble()), qPrintable(QJsonDocument(b).toJson()));
    qInfo("Ncrit band at alpha 2 deg, CD low/nominal/high: %.6g %.6g %.6g", cd.at(0).toDouble(), cd.at(1).toDouble(), cd.at(2).toDouble());

    // the CSV has the band columns after the usual ones
    QStringList lines = QString::fromUtf8(fileBytes(csv)).split('\n', Qt::SkipEmptyParts);
    QCOMPARE(lines.size(), 2);
    QVERIFY2(lines.at(0).endsWith(",outside_foil_polar_range,CL_lo,CL_hi,CD_lo,CD_hi,Cm_lo,Cm_hi"), qPrintable(lines.at(0)));
    QStringList header = lines.at(0).split(','), row = lines.at(1).split(',');
    QCOMPARE(row.at(header.indexOf("CD_lo")).toDouble(), cd.at(0).toDouble());
    QCOMPARE(row.at(header.indexOf("CD_hi")).toDouble(), cd.at(2).toDouble());

    // the saved copy holds the band polars, one point each, at their Ncrit; the source polar keeps its Ncrit
    QVERIFY(loadInMemory(out));
    Plane const *pPlane = Objects3d::plane("Test plane");
    QVERIFY(pPlane);
    PlanePolar const *pLow  = Objects3d::wPolar(pPlane, "OTF polar Ncrit=8.31");
    PlanePolar const *pHigh = Objects3d::wPolar(pPlane, "OTF polar Ncrit=11.18");
    QVERIFY(pLow && pHigh);
    QVERIFY(std::abs(pLow->NCrit()-8.31)<1.e-9);
    QVERIFY(std::abs(pHigh->NCrit()-11.18)<1.e-9);
    QCOMPARE(pLow->dataSize(), 1);
    QCOMPARE(pHigh->dataSize(), 1);
    QCOMPARE(Objects3d::wPolar(pPlane, "OTF polar")->NCrit(), 9.0);
}


void TestCli::runPolarBodyBL()
{
    // a plane with a fuselage and a viscous (XFoil on the fly) T1 polar with fuselage drag
    QString in = path("fuse.fl5");
    {
        PlaneXfl *pPlane = fixture::makePlane("Test plane");
        Fuse *pFuse = pPlane->setFuse(true, Fuse::FlatFace);
        QVERIFY(pFuse!=nullptr);
        static_cast<FuseXfl*>(pFuse)->makeDefaultFuse();
        pFuse->makeFuseGeometry();
        pPlane->setFusePos(0, -0.8, 0.0, 0.0);   // m
        pPlane->makePlane(false, false, true);
        PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, "T1 viscous");
        pPolar->setVelocity(15.0);   // m/s
        pPolar->setViscous(true);
        pPolar->setViscOnTheFly(true);
        pPolar->setIncludeFuseDrag(true);
        pPolar->setFuseDragMethod(PlanePolar::KARMANSCHOENHERR);
        std::string log;
        QVERIFY2(io::saveProject(in.toStdString(), log), log.c_str());
        globals::deleteObjects();
    }
    QStringList base = {"run-polar", in, "--plane", "Test plane", "--polar", "T1 viscous", "--values", "0", "--force"};

    CliRun off = runCli(base + QStringList{"--save", path("bl_off.fl5")});
    QVERIFY2(off.json["ok"].toBool(), qPrintable(off.err));
    QVERIFY(!off.json["results"].toArray().at(0).toObject().contains("body_bl"));

    CliRun on = runCli(base + QStringList{"--ext", "bodybl=1,bodybl_xtr=0.3", "--save", path("bl_on.fl5")});
    QVERIFY2(on.json["ok"].toBool(), qPrintable(on.err));
    QVERIFY(on.json["ext"].toString().contains("bodybl=1") && on.json["ext"].toString().contains("bodybl_xtr=0.3"));
    QJsonObject o = on.json["results"].toArray().at(0).toObject();
    QVERIFY2(o.contains("body_bl"), "no body_bl in the JSON of the point");
    QJsonObject b = o["body_bl"].toObject();
    for(QString const key : {"x_tr_over_L", "CD_body", "CD_flatplate", "x_sep_over_L", "Ue_from_cp", "ue_source"})
        QVERIFY2(b.contains(key), qPrintable(key));
    QVERIFY(b["ue_source"].toString()=="panel_cp" || b["ue_source"].toString()=="freestream_fallback" || b["ue_source"].toString()=="freestream");
    QVERIFY(b["CD_body"].toDouble()>0.0 && b["CD_flatplate"].toDouble()>0.0);
    QVERIFY2(std::fabs(b["x_tr_over_L"].toDouble()-0.3)<0.02, "forced transition x/L");
    // the body BL drag replaced the flat-plate drag in the total viscous drag
    double const dCDv = o["CDv"].toDouble() - off.json["results"].toArray().at(0).toObject()["CDv"].toDouble();
    QVERIFY2(std::fabs(dCDv - (b["CD_body"].toDouble()-b["CD_flatplate"].toDouble()))<1.e-6, qPrintable(QString::number(dCDv)));
}


void TestCli::runPolarHysteresisShape()
{
    // hysteresis=1 on the inviscid T1 polar of the fixture: the range is run up, then down on the copy "T1 polar down"
    QString const csv = path("hyst.csv"), strips = path("hyst_strips.csv"), saved = path("hyst.fl5");
    CliRun r = runCli({"run-polar", m_project, "--plane", "Test plane", "--polar", "T1 polar", "--values", "1,2",
                       "--ext", "hysteresis=1", "--save", saved, "--csv", csv, "--strip-csv", strips});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(r.json["down_polar"].toString(), QString("T1 polar down"));
    QJsonArray up = r.json["up"].toArray(), down = r.json["down"].toArray();
    QCOMPARE(up.size(), 2);
    QCOMPARE(down.size(), 2);
    QCOMPARE(r.json["results"].toArray(), up);
    QCOMPARE(up.at(0).toObject()["alpha_deg"].toDouble(), 1.0);
    QCOMPARE(up.at(1).toObject()["alpha_deg"].toDouble(), 2.0);
    QCOMPARE(down.at(0).toObject()["alpha_deg"].toDouble(), 2.0);   // decreasing
    QCOMPARE(down.at(1).toObject()["alpha_deg"].toDouble(), 1.0);
    QCOMPARE(up.at(0).toObject()["branch"].toString(), QString("up"));
    QCOMPARE(down.at(0).toObject()["branch"].toString(), QString("down"));
    // without decambering the two branches are the same solution
    QCOMPARE(down.at(1).toObject()["CL"].toDouble(), up.at(0).toObject()["CL"].toDouble());
    QCOMPARE(r.json["points"].toObject()["requested"].toInt(), 4);
    QCOMPARE(r.json["points"].toObject()["stored"].toInt(), 4);

    QStringList lines = QString::fromUtf8(fileBytes(csv)).split('\n', Qt::SkipEmptyParts);
    QCOMPARE(lines.size(), 5);
    QVERIFY(lines.at(0).endsWith(",branch"));
    QVERIFY(lines.at(1).endsWith(",up"));
    QVERIFY(lines.at(4).endsWith(",down"));
    QStringList stripLines = QString::fromUtf8(fileBytes(strips)).split('\n', Qt::SkipEmptyParts);
    QVERIFY(stripLines.at(0).endsWith(",branch"));
    QVERIFY(stripLines.last().endsWith(",down"));

    // the saved project has the down polar, the input is unchanged
    CliRun info = runCli({"info", saved});
    QVERIFY(info.json["ok"].toBool());
    QVERIFY(QJsonDocument(info.json).toJson().contains("T1 polar down"));
    // a second run refuses to overwrite an existing down polar
    CliRun again = runCli({"run-polar", saved, "--plane", "Test plane", "--polar", "T1 polar", "--values", "1",
                           "--ext", "hysteresis=1", "--save", path("hyst2.fl5")});
    QCOMPARE(again.code, cli::EXIT_FAILED);
    QVERIFY(again.json["error"].toString().contains("T1 polar down"));
}


void TestCli::runPolarDecamberViscous()
{
    // needs a viscous project with foil polars: a copy of EvisMk2_v0.43.fl5, given by FLOW5_TEST_EVIS (not part of the repository)
    QString evis = qEnvironmentVariable("FLOW5_TEST_EVIS");
    if(evis.isEmpty() || !QFileInfo(evis).isFile()) QSKIP("set FLOW5_TEST_EVIS to a copy of EvisMk2_v0.43.fl5");
    QString const strips = path("dec_strips.csv");
    CliRun r = runCli({"run-polar", evis, "--plane", "Evis_Mk2_0.41", "--polar", "T2-TriUniform-ThinSurf", "--values", "4",
                       "--ext", "decamber=1", "--save", path("dec.fl5"), "--strip-csv", strips});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject res = r.json["results"].toArray().at(0).toObject();
    QJsonObject dec = res["decamber"].toObject();
    QVERIFY(dec["branches"].toArray().size()>=3);  // attached, 2D, stalled
    QVERIFY(!dec["stored_start"].toString().isEmpty());
    QVERIFY(dec["residual_history"].toArray().last().toDouble()<1.0);
    QVERIFY(std::isfinite(res["CL"].toDouble()) && res["CL"].toDouble()>0.0);

    QStringList header = cli::stripCsvHeader("alpha_deg");
    int const iD1 = header.indexOf("decamber1_deg"), iFlags = header.indexOf("flags");
    int nDec = 0;
    for(QString const &line : QString::fromUtf8(fileBytes(strips)).split('\n', Qt::SkipEmptyParts).mid(1))
    {
        QStringList f = line.split(',');
        bool bOk = false;
        double d1 = f.at(iD1).toDouble(&bOk);
        QVERIFY2(bOk && std::isfinite(d1), qPrintable(line));
        if(f.at(iFlags).toInt() & StripExt::Decambered) nDec++;
    }
    QVERIFY(nDec>0);
}


void TestCli::runPolarStoredExtOptions()
{
    // the options of a run are stored with the polar by --save and used by the next run of the saved project
    QString in = path("empty.fl5");
    saveEmptyPolarsProject(in);
    QString props = path("stored_props.json");
    {
        QFile f(props);
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write(R"({"propellers": [{"name": "nose", "hub_m": [-0.15, 0, 0], "axis": [-1, 0, 0], "diameter_m": 0.3, "thrust_N": 4, "torque_Nm": 0.1}]})");
    }
    auto run = [&](QString const &project, QString const &out, QStringList const &extra)
    {
        return runCli(QStringList{"run-polar", project, "--plane", "Test plane", "--polar", "T1 polar", "--values", "4", "--save", out} + extra);
    };
    auto first = [](CliRun const &r, QString const &key) {return r.json["results"].toArray().first().toObject()[key].toDouble();};

    // reference without options: no "ext" entry
    CliRun plain = run(in, path("stored_plain.fl5"), {});
    QVERIFY2(plain.json["ok"].toBool(), qPrintable(plain.err));
    QVERIFY(!plain.json.contains("ext"));

    // (a) a run with options, saved; the saved project's polar runs with the same options and results without --ext
    QString const saved = path("stored_a.fl5");
    CliRun ra = run(in, saved, {"--ext", "diag=1,lesp_crit=0.3", "--props", props});
    QVERIFY2(ra.json["ok"].toBool(), qPrintable(ra.err));
    QString const extA = ra.json["ext"].toString();
    QVERIFY2(extA.contains("diag=1") && extA.contains("lesp_crit=0.3") && extA.contains("prop=1"), qPrintable(extA));
    QCOMPARE(ra.json["ext_source"].toString(), QString("command line"));
    QVERIFY(first(ra, "CL")!=first(plain, "CL"));   // the slipstream changes the lift
    CliRun rb = run(saved, path("stored_b.fl5"), {});
    QVERIFY2(rb.json["ok"].toBool(), qPrintable(rb.err));
    QCOMPARE(rb.json["ext"].toString(), extA);
    QCOMPARE(rb.json["ext_source"].toString(), QString("polar"));
    QCOMPARE(rb.json["propellers"].toObject()["file"].toString(), QString("stored with the polar"));
    QCOMPARE(first(rb, "CL"), first(ra, "CL"));
    QCOMPARE(first(rb, "CD"), first(ra, "CD"));

    // (b) --ext changes the keys it lists only
    CliRun rc = run(saved, path("stored_c.fl5"), {"--ext", "lesp_crit=0.5"});
    QVERIFY2(rc.json["ok"].toBool(), qPrintable(rc.err));
    QString extC = extA;
    extC.replace("lesp_crit=0.3", "lesp_crit=0.5");
    QCOMPARE(rc.json["ext"].toString(), extC);
    QCOMPARE(rc.json["ext_source"].toString(), QString("polar+command line"));
    // and stores them: a run of that project has them
    CliRun rc2 = run(path("stored_c.fl5"), path("stored_c2.fl5"), {});
    QCOMPARE(rc2.json["ext"].toString(), extC);

    // (c) --ext-clear: upstream results, the stored options are reported as ignored
    CliRun rd = run(saved, path("stored_d.fl5"), {"--ext-clear"});
    QVERIFY2(rd.json["ok"].toBool(), qPrintable(rd.err));
    QVERIFY(!rd.json.contains("ext"));
    QCOMPARE(first(rd, "CL"), first(plain, "CL"));
    QCOMPARE(first(rd, "CD"), first(plain, "CD"));
    QVERIFY2(QJsonDocument(rd.json["warnings"].toArray()).toJson().contains("--ext-clear"), qPrintable(rd.err));
    CliRun rd2 = run(path("stored_d.fl5"), path("stored_d2.fl5"), {});
    QVERIFY(!rd2.json.contains("ext"));

    // (f) a command line option that conflicts with a stored one: usage error naming the stored option, nothing saved
    QString const outF = path("stored_f.fl5");
    CliRun rf = run(saved, outF, {"--ext", "decamber=1"});
    QCOMPARE(rf.code, cli::EXIT_USAGE);
    QString errF = rf.json["error"].toString();
    QVERIFY2(errF.contains("decamber=1 cannot be combined with prop=1") && errF.contains("prop=1 from the options stored with the polar"), qPrintable(errF));
    QVERIFY(!QFileInfo::exists(outF));
    rf = run(saved, outF, {"--elastic", path("missing_structure.json")});
    QCOMPARE(rf.code, cli::EXIT_USAGE);
    QString structure = path("stored_structure.json");
    {
        QFile f(structure);
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write(R"({"wings": [{"name": "Main wing", "y_m": [0, 1], "GJ_Nm2": 20, "EI_Nm2": 50}]})");
    }
    rf = run(saved, outF, {"--elastic", structure});
    QCOMPARE(rf.code, cli::EXIT_USAGE);
    errF = rf.json["error"].toString();
    QVERIFY2(errF.contains("--elastic cannot be combined") && errF.contains("prop=1 from the options stored with the polar"), qPrintable(errF));
    QVERIFY(!QFileInfo::exists(outF));
    // the same with the stored option overridden: no conflict
    rf = run(saved, outF, {"--ext", "decamber=1,prop=0"});
    QVERIFY2(rf.json["ok"].toBool(), qPrintable(rf.err));
    QVERIFY(rf.json["ext"].toString().contains("decamber=1"));
}


void TestCli::loadWarningsReachTheJson()
{
    // a loader warning (here: unknown trailing data after the project) is reported in the "warnings" of the JSON
    QString in = path("trailing.fl5");
    saveEmptyPolarsProject(in);
    CliRun r = runCli({"info", in});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["warnings"].toArray().isEmpty());
    {
        QFile f(in);
        QVERIFY(f.open(QIODevice::Append));
        f.write("not a fork block");
    }
    r = runCli({"info", in});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QByteArray const warnings = QJsonDocument(r.json["warnings"].toArray()).toJson();
    QVERIFY2(warnings.contains("trailing.fl5") && warnings.contains("unknown trailing data"), warnings.constData());
}


void TestCli::modesRefusals()
{
    // the T1 polar of the fixture project has points, but is not a stability polar
    CliRun r = runCli({"modes", m_project, "--plane", "Test plane", "--polar", "T1 polar"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("T7"));
    r = runCli({"modes", m_project, "--plane", "Nope", "--polar", "T1 polar"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    r = runCli({"modes", m_project, "--plane", "Test plane", "--polar", "Nope"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QCOMPARE(runCli({"modes", m_project, "--plane", "Test plane"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"modes", m_project, "--plane", "Test plane", "--polar", "T7", "--ctrl", "nan"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"modes", m_project, "--plane", "Test plane", "--polar", "T7", "--ctrl", "0", "--all"}).code, cli::EXIT_USAGE);
}


// ---------------------------------------------------------------------------------------------------- foil commands
// The project of init() holds the foils "NACA 2412" (main wing) and "NACA 0009" (elevator, fin) and the plane
// "Test plane", whose T1 polar has N_OPPS operating points; there are no foil polars.


void TestCli::foilNacaMatchesKnownValues()
{
    QString dat = path("naca2412.dat");
    CliRun r = runCli({"foil", "naca", "2412", "-o", dat});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject f = foilOf(r);
    QCOMPARE(f["name"].toString(), QString("NACA 2412"));
    QVERIFY(std::abs(f["nodes"].toInt()-100)<=1);   // 100 panels: the library builds 2*(100/2)-1 nodes
    // NACA 2412: 2 % camber at 40 % chord, 12 % thickness at 30 % chord (analytic)
    QVERIFY(std::fabs(f["max_camber_frac_chord"].toDouble()-0.02)<PROP_TOL);
    QVERIFY(std::fabs(f["x_max_camber_frac_chord"].toDouble()-0.4)<POS_TOL);
    QVERIFY(std::fabs(f["max_thickness_frac_chord"].toDouble()-0.12)<PROP_TOL);
    QVERIFY(std::fabs(f["x_max_thickness_frac_chord"].toDouble()-0.3)<POS_TOL);
    QVERIFY(!f["te_flap"].toObject()["enabled"].toBool());

    QString name;
    Coords c = readDat(dat, &name);
    QCOMPARE(name, QString("NACA 2412"));
    QCOMPARE(int(c.size()), f["nodes"].toInt());

    // the same call as the NACA dialog
    Foil ref;
    QVERIFY(Objects2d::makeNacaFoil(&ref, 2412, 100));
    QVERIFY(maxDiff(c, coordsOf(ref))<DAT_TOL);

    // 5 digits, panels, and bad input
    r = runCli({"foil", "naca", "23012", "--panels", "60", "-o", path("n5.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(foilOf(r)["name"].toString(), QString("NACA 23012"));
    QVERIFY(std::abs(foilOf(r)["nodes"].toInt()-60)<=1);
    QCOMPARE(runCli({"foil", "naca", "24", "-o", path("x.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "naca", "24a2", "-o", path("x.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "naca", "2412", "--panels", "5", "-o", path("x.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "naca", "2412"}).code, cli::EXIT_USAGE); // no target
    QVERIFY(!QFileInfo::exists(path("x.dat")));
}


void TestCli::foilNacaTargets()
{
    // no project: a new project that contains just the foil
    QString out = path("new.fl5");
    CliRun r = runCli({"foil", "naca", "4412", "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["new_project"].toBool());
    CliRun info = runCli({"info", out});
    QCOMPARE(info.json["foils"].toArray().size(), 1);
    QCOMPARE(info.json["planes"].toArray().size(), 0);

    // added to a copy of a project, with a name; the input is untouched
    QByteArray projectBytes = fileBytes(m_project);
    out = path("added.fl5");
    r = runCli({"foil", "naca", "4412", "--project", m_project, "--name", "My 4412", "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(!r.json["new_project"].toBool());
    QVERIFY(!infoFoil(out, "My 4412").isEmpty());
    QCOMPARE(runCli({"info", out}).json["foils"].toArray().size(), 3);
    QCOMPARE(runCli({"info", out}).json["planes"].toArray().size(), 1);
    QCOMPARE(fileBytes(m_project), projectBytes);

    // the name of an existing foil needs --replace
    r = runCli({"foil", "naca", "2412", "--project", m_project, "--save", path("dup.fl5")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--replace"));
    QVERIFY(!QFileInfo::exists(path("dup.fl5")));
}


void TestCli::foilGetImportRoundTrip()
{
    QString dat = path("get.dat");
    CliRun r = runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", dat});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QString name;
    Coords original = readDat(dat, &name);
    QCOMPARE(name, QString("NACA 2412"));

    // against the foil in memory: only the 7 decimals of the writer differ
    QVERIFY(loadInMemory(m_project));
    Foil const *pFoil = Objects2d::foil("NACA 2412");
    QVERIFY(pFoil);
    QVERIFY(maxDiff(original, coordsOf(*pFoil))<DAT_TOL/2.0+1.e-9);
    globals::deleteObjects();

    // import under another name, export again: the coordinates are unchanged
    QString out = path("imported.fl5");
    r = runCli({"foil", "import", m_project, dat, "--name", "Imported", "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(foilOf(r)["name"].toString(), QString("Imported"));
    QString dat2 = path("get2.dat");
    r = runCli({"foil", "get", out, "--foil", "Imported", "-o", dat2});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(maxDiff(original, readDat(dat2))<DAT_TOL);

    // the .dat name is used by default, and an existing foil is only replaced on request
    r = runCli({"foil", "import", m_project, dat, "--save", path("same.fl5")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    r = runCli({"foil", "import", m_project, dat, "--save", path("same.fl5"), "--replace"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["replaced"].toBool());
}


void TestCli::foilImportNamesAFoilWithoutNameLine()
{
    QString src = path("get.dat");
    QVERIFY(runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", src}).json["ok"].toBool());
    QStringList lines = QString::fromUtf8(fileBytes(src)).split('\n');
    lines.removeFirst();
    QString noName = path("My foil.dat");
    writeText(noName, lines.join('\n'));

    CliRun r = runCli({"foil", "import", m_project, noName, "--save", path("o.fl5")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(foilOf(r)["name"].toString(), QString("My foil")); // the file's base name, not the full path
    QVERIFY(!r.json["warnings"].toArray().isEmpty());
}


/** A comment after the last coordinate is allowed (Drela's files); a text line between coordinates is refused */
void TestCli::foilImportTextLines()
{
    QString src = path("get.dat");
    QVERIFY(runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", src}).json["ok"].toBool());
    QStringList lines = QString::fromUtf8(fileBytes(src)).split('\n');
    int nNodes = foilOf(runCli({"foil", "import", m_project, src, "--name", "Ref", "--save", path("ref.fl5")}))["nodes"].toInt();
    QVERIFY(nNodes>10);

    QString trailing = path("trailing.dat");
    writeText(trailing, lines.join('\n') + "\nend of file comment\n");
    CliRun r = runCli({"foil", "import", m_project, trailing, "--name", "T", "--save", path("t.fl5")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(foilOf(r)["nodes"].toInt(), nNodes);

    QStringList bad = lines;
    bad.insert(5, "not a point");
    QString middle = path("middle.dat");
    writeText(middle, bad.join('\n'));
    r = runCli({"foil", "import", m_project, middle, "--name", "M", "--save", path("m.fl5")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY2(r.json["error"].toString().contains("line 6"), qPrintable(r.json["error"].toString()));
    QVERIFY(!QFileInfo::exists(path("m.fl5")));
}


void TestCli::foilRepanelGivesRequestedNodes()
{
    QString dat = path("rp.dat");
    CliRun r = runCli({"foil", "repanel", m_project, "--foil", "NACA 2412", "--panels", "60", "-o", dat});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(foilOf(r)["nodes"].toInt(), 60);
    QCOMPARE(int(readDat(dat).size()), 60);
    QVERIFY(std::fabs(foilOf(r)["max_thickness_frac_chord"].toDouble()-0.12)<2.e-3); // geometry kept, spline resampled
    QVERIFY(std::fabs(foilOf(r)["max_camber_frac_chord"].toDouble()-0.02)<2.e-3);

    // XFoil paneling
    r = runCli({"foil", "repanel", m_project, "--foil", "NACA 2412", "--panels", "80", "--xfoil", "-o", dat, "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QCOMPARE(foilOf(r)["nodes"].toInt(), 80);
    QVERIFY(std::fabs(foilOf(r)["max_thickness_frac_chord"].toDouble()-0.12)<2.e-3);

    QCOMPARE(runCli({"foil", "repanel", m_project, "--foil", "NACA 2412", "--panels", "2", "-o", dat, "--force"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "repanel", m_project, "--foil", "NACA 2412", "--panels", "400", "--xfoil", "-o", dat, "--force"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "repanel", m_project, "--foil", "NACA 2412", "--panels", "60", "--amplitude", "1.5", "-o", dat, "--force"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "repanel", m_project, "--foil", "NACA 2412", "--panels", "60", "--cv-par", "2", "-o", dat, "--force"}).code, cli::EXIT_USAGE); // --xfoil only
}


void TestCli::foilSetGivesRequestedValues()
{
    CliRun r = runCli({"foil", "set", m_project, "--foil", "NACA 2412", "--thickness", "0.09", "--camber", "0.03", "-o", path("s.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject f = foilOf(r);
    QVERIFY(std::fabs(f["max_thickness_frac_chord"].toDouble()-0.09)<PROP_TOL);
    QVERIFY(std::fabs(f["max_camber_frac_chord"].toDouble()-0.03)<PROP_TOL);

    // the same call as the scale dialog
    QVERIFY(loadInMemory(m_project));
    Foil ref;
    ref.copy(Objects2d::foil("NACA 2412"));
    foil::scaleFoil(&ref, 0.03, ref.xCamber(), 0.09, ref.xThickness());
    ref.initGeometry();
    globals::deleteObjects();
    QVERIFY(maxDiff(readDat(path("s.dat")), coordsOf(ref))<DAT_TOL);

    QCOMPARE(runCli({"foil", "set", m_project, "--foil", "NACA 2412", "-o", path("s2.dat")}).code, cli::EXIT_USAGE);                  // nothing to set
    QCOMPARE(runCli({"foil", "set", m_project, "--foil", "NACA 2412", "--thickness", "nan", "-o", path("s2.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "set", m_project, "--foil", "NACA 2412", "--thickness", "0.9", "-o", path("s2.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "set", m_project, "--foil", "NACA 2412", "--thickness", "abc", "-o", path("s2.dat")}).code, cli::EXIT_USAGE);
    QVERIFY(!QFileInfo::exists(path("s2.dat")));
}


void TestCli::foilFlapAngleZeroKeepsGeometry()
{
    QString src = path("src.dat");
    QVERIFY(runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", src}).json["ok"].toBool());

    QString out = path("flap.fl5");
    CliRun r = runCli({"foil", "flap", m_project, "--foil", "NACA 2412", "--te", "--hinge-x", "0.75", "--hinge-y", "0.5", "--angle-deg", "0",
                       "--name", "NACA 2412 flap", "--save", out, "-o", path("flap.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject te = foilOf(r)["te_flap"].toObject();
    QVERIFY(te["enabled"].toBool());
    QCOMPARE(te["hinge_x_frac_chord"].toDouble(), 0.75);
    QCOMPARE(te["hinge_y_frac_height"].toDouble(), 0.5);
    QCOMPARE(te["angle_deg"].toDouble(), 0.0);
    QVERIFY(maxDiff(readDat(src), readDat(path("flap.dat")))<DAT_TOL); // geometry unchanged

    // the saved project holds both foils, the new one with the flap
    QJsonObject saved = infoFoil(out, "NACA 2412 flap");
    QVERIFY(saved["te_flap"].toObject()["enabled"].toBool());
    QCOMPARE(saved["te_flap"].toObject()["hinge_x_frac_chord"].toDouble(), 0.75);
    QVERIFY(!infoFoil(out, "NACA 2412")["te_flap"].toObject()["enabled"].toBool());

    // chained from the .dat: the hinge is a property of the project foil, the .dat has no flap data
    r = runCli({"foil", "flap", src, "--te", "--hinge-x", "0.75", "-o", path("flap2.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(foilOf(r)["te_flap"].toObject()["enabled"].toBool());

    // a deflection that the GUI would not keep is refused, not dropped
    r = runCli({"foil", "flap", m_project, "--foil", "NACA 2412", "--te", "--hinge-x", "0.75", "--angle-deg", "5", "-o", path("f3.dat")});
    QCOMPARE(r.code, cli::EXIT_USAGE);
    QVERIFY(r.json["error"].toString().contains("--permanent"));
    QCOMPARE(runCli({"foil", "flap", m_project, "--foil", "NACA 2412", "--te", "--hinge-x", "1.5", "-o", path("f3.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "flap", m_project, "--foil", "NACA 2412", "--te", "--le", "--hinge-x", "0.5", "-o", path("f3.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "flap", m_project, "--foil", "NACA 2412", "--hinge-x", "0.5", "-o", path("f3.dat")}).code, cli::EXIT_USAGE);
    // LE hinge must be upstream of the TE hinge (foilflapdlg.cpp:185)
    r = runCli({"foil", "flap", out, "--foil", "NACA 2412 flap", "--le", "--hinge-x", "0.8", "-o", path("f3.dat")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
}


void TestCli::foilFlapPositiveAngleIsDownAndMatchesTheGuiSequence()
{
    // FoilFlapDlg: angle "+ is down" (foilflapdlg.cpp:92); the TE moves down for a positive angle.
    // The GUI keeps a TE deflection only through "Make deflection permanent": onApply, onOK, then XDirect::onSetFlap.
    constexpr double ANGLE_DEG = 10.0;
    constexpr double HINGE_X = 0.75;
    QString dat = path("deflected.dat");
    CliRun r = runCli({"foil", "flap", m_project, "--foil", "NACA 2412", "--te", "--hinge-x", "0.75", "--hinge-y", "0.5",
                       "--angle-deg", "10", "--permanent", "-o", dat});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["deflection_baked_into_geometry"].toBool());
    QVERIFY(!foilOf(r)["te_flap"].toObject()["enabled"].toBool()); // makeModPermanent removes the flap

    QString src = path("src.dat");
    QVERIFY(runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", src}).json["ok"].toBool());
    Coords before = readDat(src), after = readDat(dat);
    QCOMPARE(after.size(), before.size());
    // the last node is the TE (x=1): a rigid rotation about the hinge moves it by -(1-hingeX)*sin(angle) in y
    double dy = after.back().second - before.back().second;
    double expected = -(1.0-HINGE_X)*std::sin(ANGLE_DEG*M_PI/180.0);
    QVERIFY2(dy<0.0, "a positive flap angle must move the trailing edge down");
    QVERIFY2(std::fabs(dy-expected)<2.e-3, qPrintable(QString("dy=%1 expected %2").arg(dy).arg(expected)));
    // the nodes ahead of the hinge do not move
    QVERIFY(std::fabs(after.at(after.size()/2).second-before.at(before.size()/2).second)<DAT_TOL);

    // the same call sequence as the dialog and XDirect::onSetFlap
    Foil ref;
    QVERIFY(loadInMemory(m_project));
    ref.copy(Objects2d::foil("NACA 2412"));
    globals::deleteObjects();
    ref.setTEFlapData(true, HINGE_X, 0.5, ANGLE_DEG);
    ref.setLEFlapData(false, ref.LEXHinge(), ref.LEYHinge(), 0.0);
    ref.initGeometry();
    ref.makeModPermanent();
    ref.initGeometry();
    ref.applyBase();
    QVERIFY(maxDiff(after, coordsOf(ref))<DAT_TOL);
}


void TestCli::foilFlapOffAndLE()
{
    QString out = path("le.fl5");
    CliRun r = runCli({"foil", "flap", m_project, "--foil", "NACA 2412", "--le", "--hinge-x", "0.2", "--hinge-y", "0.5", "--name", "LE flap", "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(infoFoil(out, "LE flap")["le_flap"].toObject()["enabled"].toBool());

    // --off removes the flap
    r = runCli({"foil", "flap", out, "--foil", "LE flap", "--le", "--off", "--name", "No flap", "--save", path("off.fl5")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(!infoFoil(path("off.fl5"), "No flap")["le_flap"].toObject()["enabled"].toBool());
    QVERIFY(infoFoil(path("off.fl5"), "LE flap")["le_flap"].toObject()["enabled"].toBool()); // the source foil is kept
}


void TestCli::foilNormalizeScaledFoil()
{
    // a foil of chord 2, shifted by (3, 1)
    QString src = path("get.dat");
    QVERIFY(runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", src}).json["ok"].toBool());
    Coords c = readDat(src);
    QString text = "Big foil\n";
    for(auto const &p : c) text += QString::asprintf(" %.7f %.7f\n", 2.0*p.first+3.0, 2.0*p.second+1.0);
    QString big = path("big.dat");
    writeText(big, text);

    CliRun r = runCli({"foil", "normalize", big, "-o", path("norm.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    Coords n = readDat(path("norm.dat"));
    double xmin = 1e9, xmax = -1e9;
    for(auto const &p : n) {xmin = std::min(xmin, p.first); xmax = std::max(xmax, p.first);}
    QVERIFY(std::fabs(xmin)<1.e-6 && std::fabs(xmax-1.0)<1.e-6);
    QVERIFY(std::fabs(foilOf(r)["max_thickness_frac_chord"].toDouble()-0.12)<PROP_TOL);
    // foil::normalize translates y so that the first node (upper TE) is at y=0, and the camber (absolute mid-line height)
    // then drops by half the TE gap: 0.02 - gap/2 (library behaviour, identical in the GUI)
    double halfGap = foilOf(r)["te_gap_frac_chord"].toDouble()/2.0;
    QVERIFY(halfGap>1.e-3);
    QVERIFY(std::fabs(foilOf(r)["max_camber_frac_chord"].toDouble()-(0.02-halfGap))<PROP_TOL);
}


void TestCli::foilTEGapAndLE()
{
    CliRun r = runCli({"foil", "tegap", m_project, "--foil", "NACA 2412", "--gap", "0.01", "-o", path("g.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(std::fabs(foilOf(r)["te_gap_frac_chord"].toDouble()-0.01)<1.e-5);
    QCOMPARE(foilOf(r)["name"].toString(), QString("NACA 2412_TEgap 1.00%"));   // foiltegapdlg.cpp:166
    QCOMPARE(runCli({"foil", "tegap", m_project, "--foil", "NACA 2412", "--gap", "0.01", "--blend", "1", "-o", path("g2.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "tegap", m_project, "--foil", "NACA 2412", "--gap", "-0.01", "-o", path("g2.dat")}).code, cli::EXIT_USAGE);

    // LE radius factor 1: unchanged; 2: a blunter nose, thicker near the LE
    r = runCli({"foil", "le", m_project, "--foil", "NACA 2412", "--radius-factor", "1", "-o", path("l1.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    double t1 = foilOf(r)["max_thickness_frac_chord"].toDouble();
    QVERIFY(std::fabs(t1-0.12)<PROP_TOL);
    r = runCli({"foil", "le", m_project, "--foil", "NACA 2412", "--radius-factor", "2", "-o", path("l2.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(foilOf(r)["max_thickness_frac_chord"].toDouble() > t1+1.e-3);
    QCOMPARE(runCli({"foil", "le", m_project, "--foil", "NACA 2412", "--radius-factor", "-1", "-o", path("l3.dat")}).code, cli::EXIT_USAGE);
}


void TestCli::foilInterpolate()
{
    // NACA 2412 (12 %, camber 2 %) and NACA 0009 (9 %, no camber)
    QString out = path("ip.fl5");
    CliRun r = runCli({"foil", "interpolate", m_project, "--foil-a", "NACA 2412", "--foil-b", "NACA 0009", "--frac", "0.5", "--name", "Half", "--save", out});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonObject f = foilOf(r);
    QVERIFY(std::fabs(f["max_thickness_frac_chord"].toDouble()-0.105)<1.e-3);
    QVERIFY(std::fabs(f["max_camber_frac_chord"].toDouble()-0.01)<1.e-3);

    r = runCli({"foil", "interpolate", m_project, "--foil-a", "NACA 2412", "--foil-b", "NACA 0009", "--frac", "0", "-o", path("i0.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(std::fabs(foilOf(r)["max_thickness_frac_chord"].toDouble()-0.12)<PROP_TOL);
    QCOMPARE(foilOf(r)["name"].toString(), QString("Interpolated foil")); // interpolatefoilsdlg.cpp:179

    QCOMPARE(runCli({"foil", "interpolate", m_project, "--foil-a", "NACA 2412", "--foil-b", "NACA 0009", "--frac", "1.5", "-o", path("i1.dat")}).code, cli::EXIT_USAGE);

    // foils of different node counts: the camber lines are resampled to the same size, so this works (and is not refused)
    QString coarse = path("coarse.dat");
    QVERIFY(runCli({"foil", "naca", "0012", "--panels", "40", "-o", coarse}).json["ok"].toBool());
    QString fine = path("fine.dat");
    QVERIFY(runCli({"foil", "naca", "2412", "--panels", "100", "-o", fine}).json["ok"].toBool());
    r = runCli({"foil", "interpolate", coarse, fine, "--frac", "0.5", "-o", path("i2.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(std::fabs(foilOf(r)["max_camber_frac_chord"].toDouble()-0.01)<1.e-3);
}


void TestCli::foilSurrogate()
{
    // NeuralFoil surrogate polar of NACA 2412 at Re 2e5, with flow5's XFoil at the same angles
    QString const csv = path("sur.csv");
    CliRun r = runCli({"foil", "surrogate", m_project, "--foil", "NACA 2412", "--re", "2e5", "--alpha", "-2", "6", "2", "--xfoil", "--csv", csv});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QJsonArray const res = r.json["results"].toArray();
    QCOMPARE(res.size(), 5);
    double clPrev = -1.0;
    for(QJsonValue const &v : res)
    {
        QJsonObject const o = v.toObject();
        QVERIFY(o["Cl"].toDouble()>clPrev);   // attached flow: Cl rises with alpha
        clPrev = o["Cl"].toDouble();
        QVERIFY(o["Cd"].toDouble()>0.003 && o["Cd"].toDouble()<0.05);
        QVERIFY(o["confidence"].toDouble()>=0.0 && o["confidence"].toDouble()<=1.0);
        // the surrogate is a fit of XFoil: a few percent of XFoil where it converges (NeuralFoil README: Cl MAE 0.02)
        if(!o["Cl_xfoil"].isNull()) QVERIFY2(std::fabs(o["Cl"].toDouble()-o["Cl_xfoil"].toDouble())<0.1, qPrintable(QString::number(o["alpha_deg"].toDouble())));
    }
    QVERIFY(r.json["cst_fit"].toObject()["rms_residual"].toDouble()<1.0e-3);
    QStringList const lines = QString::fromUtf8(fileBytes(csv)).split('\n', Qt::SkipEmptyParts);
    QCOMPARE(lines.size(), 6);
    QCOMPARE(lines.at(0), QString("alpha_deg,Cl,Cd,Cm,XTrTop,XTrBot,confidence,Cl_xfoil,Cd_xfoil,Cm_xfoil,XTrTop_xfoil,XTrBot_xfoil"));

    QCOMPARE(runCli({"foil", "surrogate", m_project, "--foil", "NACA 2412", "--re", "2e5"}).code, cli::EXIT_USAGE);   // no --alpha
    QCOMPARE(runCli({"foil", "surrogate", m_project, "--foil", "NACA 2412", "--re", "0", "--alpha", "0", "0", "0"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "surrogate", m_project, "--foil", "NACA 2412", "--re", "2e5", "--alpha", "4", "0", "1"}).code, cli::EXIT_USAGE);
    r = runCli({"foil", "surrogate", m_project, "--foil", "none", "--re", "2e5", "--alpha", "0", "0", "0"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("not found"));
}


void TestCli::foilReplaceReportsPlanes()
{
    QByteArray projectBytes = fileBytes(m_project);
    QString out = path("replaced.fl5");

    // "NACA 2412" is the foil of the main wing of "Test plane"
    CliRun r = runCli({"foil", "set", m_project, "--foil", "NACA 2412", "--thickness", "0.10", "--save", out});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--replace"));
    QVERIFY(!QFileInfo::exists(out));

    r = runCli({"foil", "set", m_project, "--foil", "NACA 2412", "--thickness", "0.10", "--save", out, "--replace"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["replaced"].toBool());
    QCOMPARE(r.json["planes_using_foil"].toArray().size(), 1);
    QCOMPARE(r.json["planes_using_foil"].toArray().first().toString(), QString("Test plane"));
    QCOMPARE(r.json["foil_polars_deleted"].toInt(), 0);
    // results of planes using the foil were computed with the old geometry: deleted, polars kept and emptied
    QCOMPARE(r.json["plane_polars_kept_emptied"].toInt(), 1);
    QCOMPARE(r.json["plane_operating_points_deleted"].toInt(), N_OPPS);
    QCOMPARE(fileBytes(m_project), projectBytes);

    CliRun info = runCli({"info", out});
    QCOMPARE(info.json["foils"].toArray().size(), 2);
    QVERIFY(std::fabs(infoFoil(out, "NACA 2412")["max_thickness_frac_chord"].toDouble()-0.10)<PROP_TOL);
    QCOMPARE(info.json["plane_polars"].toArray().size(), 1);
    QCOMPARE(info.json["plane_polars"].toArray().first().toObject()["operating_points"].toInt(), 0);

    // a foil that no plane uses: no plane in the report
    r = runCli({"foil", "naca", "4412", "--project", m_project, "--name", "Unused", "--save", path("u.fl5")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    r = runCli({"foil", "set", path("u.fl5"), "--foil", "Unused", "--thickness", "0.10", "--save", path("u2.fl5"), "--replace"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    QVERIFY(r.json["planes_using_foil"].toArray().isEmpty());
}


void TestCli::foilRefusals()
{
    QByteArray projectBytes = fileBytes(m_project);
    QString dat = path("in.dat");
    QVERIFY(runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", dat}).json["ok"].toBool());
    QByteArray datBytes = fileBytes(dat);

    // missing foil, missing project, missing .dat
    CliRun r = runCli({"foil", "get", m_project, "--foil", "Nope", "-o", path("o.dat")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("NACA 2412")); // lists the available foils
    QCOMPARE(runCli({"foil", "set", path("nope.fl5"), "--foil", "x", "--thickness", "0.1", "-o", path("o.dat")}).code, cli::EXIT_FAILED);
    QCOMPARE(runCli({"foil", "set", path("nope.dat"), "--thickness", "0.1", "-o", path("o.dat")}).code, cli::EXIT_FAILED);
    QVERIFY(!QFileInfo::exists(path("o.dat")));

    // the inputs are never the output
    r = runCli({"foil", "set", dat, "--thickness", "0.1", "-o", dat, "--force"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QCOMPARE(fileBytes(dat), datBytes);
    r = runCli({"foil", "set", m_project, "--foil", "NACA 2412", "--thickness", "0.1", "--name", "x", "--save", m_project, "--force"});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    r = runCli({"foil", "get", m_project, "--foil", "NACA 2412", "-o", m_project, "--force"});
    QCOMPARE(r.code, cli::EXIT_USAGE);   // not a .dat name
    QCOMPARE(fileBytes(m_project), projectBytes);

    // an existing output needs --force
    r = runCli({"foil", "set", dat, "--thickness", "0.1", "-o", path("in2.dat")});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));
    r = runCli({"foil", "set", dat, "--thickness", "0.1", "-o", path("in2.dat")});
    QCOMPARE(r.code, cli::EXIT_FAILED);
    QVERIFY(r.json["error"].toString().contains("--force"));
    r = runCli({"foil", "set", dat, "--thickness", "0.1", "-o", path("in2.dat"), "--force"});
    QVERIFY2(r.json["ok"].toBool(), qPrintable(r.err));

    // usage: no target, a project without --foil, --foil with a .dat, unknown subcommand
    QCOMPARE(runCli({"foil", "set", dat, "--thickness", "0.1"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "set", m_project, "--thickness", "0.1", "-o", path("o.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "set", dat, "--foil", "x", "--thickness", "0.1", "-o", path("o.dat")}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil", "bogus"}).code, cli::EXIT_USAGE);
    QCOMPARE(runCli({"foil"}).code, cli::EXIT_USAGE);
    QVERIFY(!QFileInfo::exists(path("o.dat")));
    QVERIFY(!QFileInfo::exists(path("in2.dat.tmp")));
}


QTEST_GUILESS_MAIN(TestCli)
#include "tst_cli.moc"
