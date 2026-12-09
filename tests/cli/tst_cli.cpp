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
 * Headless tests of flow5-cli: the plane XML round trip and the commands info, plane get and plane put,
 * run in-process through cli::run(). Files are written in a temporary directory only.
 */

#include <cmath>

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QTemporaryDir>
#include <QTest>

#include <api/api.h>
#include <api/flow5-io.h>
#include <api/objects2d.h>
#include <api/objects3d.h>
#include <api/planexfl.h>
#include <api/serialization.h>
#include <api/xmlplanewriter.h>

#include "../common/fixture.h"
#include "cli.h"
#include "cli_common.h"
#include "planediff.h"


namespace
{
    std::vector<double> const ALPHAS_DEG = {-2.0, 2.0, 6.0};
    constexpr int N_OPPS = 3;                       /**< operating points of the fixture's T1 polar */
    constexpr double TEST_MASS_KG = 0.55+0.05+0.035 + 0.30+0.20+0.50;  /**< wing structural masses + point masses, see tests/common/fixture.cpp */
    constexpr double MASS_TOLERANCE_KG = 1.e-9;     /**< masses are stored as doubles */

    /**
     * Precision of the plane XML format: lengths, angles and masses are written with 3 decimals ("%7.3f"
     * in the units of the file, here m, deg and kg), or 5 significant digits for point mass coordinates, so
     * a value read back can differ by up to 0.5e-3. This is a property of the XML writer, not of the CLI.
     */
    constexpr double XML_PRECISION = 5.1e-4;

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
};


void TestCli::init()
{
    // fixed project for the tests of the commands; recreated for each test, the object stores are emptied afterwards
    QVERIFY(m_dir.isValid());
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

    // 2. if the bytes differ, find out which fields: every field is compared, exactly and within the XML precision
    QStringList exact = planediff::differences(*pPlane, *pNew, 0.0);
    QStringList beyondXml = planediff::differences(*pPlane, *pNew, XML_PRECISION);
    if(!bSameBytes)
        qInfo("serialized planes differ in %lld field(s) when compared exactly; %lld beyond the XML precision (%g)",
              static_cast<long long>(exact.size()), static_cast<long long>(beyondXml.size()), XML_PRECISION);
    for(QString const &line : exact) qInfo("   exact difference: %s", qPrintable(line));

    // nothing may be lost beyond the 3-decimal precision of the XML writer; nothing is excluded from the comparison
    QVERIFY2(beyondXml.isEmpty(), qPrintable(beyondXml.join("\n")));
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

    CliRun r = runCli({"--help"});
    QCOMPARE(r.code, cli::EXIT_SUCCEEDED);
    QCOMPARE(r.json["commands"].toArray().size(), 3);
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
    QVERIFY(std::fabs(plane["mass_kg"].toDouble()-TEST_MASS_KG)<XML_PRECISION);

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


QTEST_GUILESS_MAIN(TestCli)
#include "tst_cli.moc"
