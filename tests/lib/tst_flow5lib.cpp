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
 * Headless tests of flow5-lib and flow5-io-lib: the object stores, the consistency of polars and
 * operating points, and the .fl5 project round trip.
 */

#include <cmath>
#include <filesystem>

#include <QTest>
#include <QTemporaryDir>

#include <api/api.h>
#include <api/flow5-io.h>
#include <api/foil.h>
#include <api/objects2d.h>
#include <api/objects2d_globals.h>
#include <api/objects3d.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planetask.h>
#include <api/planexfl.h>

#include "../common/fixture.h"


namespace
{
    constexpr double ROUNDTRIPTOLERANCE = 1.e-9;  /**< values are stored as doubles in the .fl5 file, so the round trip is exact up to rounding */
    std::vector<double> const ALPHAS_DEG = {-2.0, 2.0, 6.0};

    int countPolarsOf(std::string const &planeName)
    {
        int n = 0;
        for(int i=0; i<Objects3d::nPolars(); i++)
            if(Objects3d::planePolarAt(i)->planeName()==planeName) n++;
        return n;
    }

    int countPOppsOf(PlanePolar const *pPolar)
    {
        int n = 0;
        for(int i=0; i<Objects3d::nPOpps(); i++)
            if(pPolar->hasPOpp(Objects3d::POppAt(i))) n++;
        return n;
    }

    constexpr int    DAT_PANELS = 60;     /**< nodes of the NACA foil written to the .dat files */
    constexpr double DAT_TOL    = 1.e-5;  /**< the .dat files hold 8 decimals (float parse); coordinates in chord units */

    /** Writes a Selig-format .dat file of the base nodes of the foil, optionally in reverse order, with an optional garbage line */
    std::string writeDat(QTemporaryDir const &dir, QString const &fileName, Foil const &foil, bool bReverse, bool bGarbageInside, bool bGarbageAtEnd=false)
    {
        QString path = dir.filePath(fileName);
        QFile file(path);
        if(!file.open(QIODevice::WriteOnly | QIODevice::Text)) return {};
        QTextStream out(&file);
        out << "Test foil\n";
        int n = foil.nBaseNodes();
        for(int i=0; i<n; i++)
        {
            int j = bReverse ? n-1-i : i;
            out << QString::asprintf("%.8f %.8f\n", foil.xb(j), foil.yb(j));
            if(bGarbageInside && i==n/2) out << "this is not a coordinate\n";
        }
        if(bGarbageAtEnd) out << "trailing comment\n";
        return path.toStdString();
    }

    void compareBaseNodes(Foil const &a, Foil const &b, double tol)
    {
        QCOMPARE(a.nBaseNodes(), b.nBaseNodes());
        for(int i=0; i<a.nBaseNodes(); i++)
        {
            QVERIFY(std::fabs(a.xb(i)-b.xb(i))<tol);
            QVERIFY(std::fabs(a.yb(i)-b.yb(i))<tol);
        }
    }
}


class TestFlow5Lib : public QObject
{
    Q_OBJECT

    private slots:
        void cleanup() {globals::deleteObjects();}  // the object stores are global

        void t1PolarHasOnePointPerOperatingPoint();
        void t7PolarComputesTheModes();
        void taskWithTheWrongListReportsAnError();
        void deletePlanePolarDeletesItsOperatingPoints();
        void deletePlaneResultsWithPolars();
        void deletePlaneLeavesNoOrphanPolars();
        void replacingAPlaneKeepsItsPolarsEmptied();
        void projectRoundTrip();
        void analysisIsDeterministic();
        void readFoilFileSelig();
        void readFoilFileReversedLoadsLikeNormal();
        void readFoilFileRejectsGarbageLine();
        void foilRePanelLeavesConsistentGeometry();
};


void TestFlow5Lib::t1PolarHasOnePointPerOperatingPoint()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);

    QCOMPARE(countPOppsOf(pPolar), int(ALPHAS_DEG.size()));
    QCOMPARE(pPolar->dataSize(), int(ALPHAS_DEG.size()));

    for(int i=0; i<pPolar->dataSize(); i++)
    {
        QVERIFY2(std::isfinite(pPolar->m_AF.at(i).CL()), "CL is not finite");
        QCOMPARE(pPolar->m_Alpha.at(i), ALPHAS_DEG.at(i));
        if(i>0) QVERIFY2(pPolar->m_AF.at(i).CL()>pPolar->m_AF.at(i-1).CL(), "CL does not increase with alpha below stall");
    }
}


void TestFlow5Lib::t7PolarComputesTheModes()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT7Polar(pPlane);

    QCOMPARE(countPOppsOf(pPolar), 1);
    PlaneOpp const *pPOpp = Objects3d::POppAt(0);
    QVERIFY(pPOpp->isType7());
    for(int i=0; i<8; i++)
    {
        QVERIFY2(std::isfinite(pPOpp->eigValue(i).real()) && std::isfinite(pPOpp->eigValue(i).imag()), "eigenvalue is not finite");
    }
}


void TestFlow5Lib::taskWithTheWrongListReportsAnError()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT7Polar(pPlane);
    Objects3d::deletePlanePolarResults(pPolar);

    // a T7 polar reads the list set with setStabOppList(); setOppList() leaves it empty
    PlaneTask task;
    task.setKeepOpps(true);
    task.setObjects(pPlane, pPolar);
    task.setOppList({0.0});
    task.run(); // must not throw
    QVERIFY(task.hasErrors());
    QCOMPARE(Objects3d::nPOpps(), 0);
}


void TestFlow5Lib::deletePlanePolarDeletesItsOperatingPoints()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);
    QCOMPARE(Objects3d::nPOpps(), int(ALPHAS_DEG.size()));

    Objects3d::deletePlanePolar(pPolar);
    QCOMPARE(Objects3d::nPolars(), 0);
    QCOMPARE(Objects3d::nPOpps(), 0);
    QCOMPARE(Objects3d::nPlanes(), 1);
}


void TestFlow5Lib::deletePlaneResultsWithPolars()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    fixture::runT1Polar(pPlane, ALPHAS_DEG);

    Objects3d::deletePlaneResults(pPlane, true);
    QCOMPARE(Objects3d::nPOpps(), 0);
    QCOMPARE(countPolarsOf("Test plane"), 0);
    QCOMPARE(Objects3d::nPlanes(), 1);
}


void TestFlow5Lib::deletePlaneLeavesNoOrphanPolars()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    fixture::runT1Polar(pPlane, ALPHAS_DEG);

    Objects3d::deletePlane(pPlane); // default: bDeleteResults=true
    QCOMPARE(Objects3d::nPlanes(), 0);
    QCOMPARE(Objects3d::nPOpps(), 0);
    QCOMPARE(countPolarsOf("Test plane"), 0);
}


void TestFlow5Lib::replacingAPlaneKeepsItsPolarsEmptied()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    fixture::runT1Polar(pPlane, ALPHAS_DEG);

    // a new plane with the same name replaces the old one and inherits its analysis definitions, not its results
    PlaneXfl *pNewPlane = new PlaneXfl;
    pNewPlane->setName("Test plane");
    Objects3d::addPlane(pNewPlane);

    QCOMPARE(Objects3d::nPlanes(), 1);
    QCOMPARE(Objects3d::nPOpps(), 0);
    QCOMPARE(countPolarsOf("Test plane"), 1);
    QCOMPARE(Objects3d::planePolarAt(0)->dataSize(), 0);
}


void TestFlow5Lib::projectRoundTrip()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);
    std::vector<double> CL, Cm;
    for(int i=0; i<pPolar->dataSize(); i++)
    {
        CL.push_back(pPolar->m_AF.at(i).CL());
        Cm.push_back(pPolar->m_AF.at(i).Cm());
    }
    int nPOpps = Objects3d::nPOpps();

    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    std::string path = dir.filePath("roundtrip.fl5").toStdString();
    std::string log;
    QVERIFY2(io::saveProject(path, log), log.c_str());

    globals::deleteObjects();
    QCOMPARE(Objects3d::nPlanes(), 0);

    QVERIFY2(io::loadProject(path, log), log.c_str());
    QCOMPARE(Objects3d::nPlanes(), 1);
    QCOMPARE(Objects3d::nPolars(), 1);
    QCOMPARE(Objects3d::nPOpps(), nPOpps);

    PlanePolar const *pLoaded = Objects3d::planePolarAt(0);
    QCOMPARE(pLoaded->name(), std::string("T1 polar"));
    QCOMPARE(pLoaded->dataSize(), int(CL.size()));
    for(int i=0; i<pLoaded->dataSize(); i++)
    {
        QVERIFY(std::fabs(pLoaded->m_AF.at(i).CL()-CL.at(i))<ROUNDTRIPTOLERANCE);
        QVERIFY(std::fabs(pLoaded->m_AF.at(i).Cm()-Cm.at(i))<ROUNDTRIPTOLERANCE);
    }
}


void TestFlow5Lib::analysisIsDeterministic()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);
    std::vector<double> CL;
    for(int i=0; i<pPolar->dataSize(); i++) CL.push_back(pPolar->m_AF.at(i).CL());
    globals::deleteObjects();

    pPlane = fixture::makePlane("Test plane");
    pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);
    QCOMPARE(pPolar->dataSize(), int(CL.size()));
    for(int i=0; i<pPolar->dataSize(); i++)
        QCOMPARE(pPolar->m_AF.at(i).CL(), CL.at(i)); // exactly: same inputs, same results
}


void TestFlow5Lib::readFoilFileSelig()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    Foil src;
    Objects2d::makeNacaFoil(&src, 2412, DAT_PANELS);

    std::string path = writeDat(dir, "naca2412.dat", src, false, false);
    Foil foil;
    int iLine(-1);
    QVERIFY(foil::readFoilFile(path, &foil, iLine));
    compareBaseNodes(foil, src, DAT_TOL);
    QVERIFY(foil.xb(0)>0.99);                    // starts at the trailing edge
    QVERIFY(foil.yb(1)>0.0 || foil.yb(2)>0.0);   // then runs along the upper surface
}


void TestFlow5Lib::readFoilFileReversedLoadsLikeNormal()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    Foil src;
    Objects2d::makeNacaFoil(&src, 2412, DAT_PANELS);

    Foil normal, reversed;
    int iLine(0);
    QVERIFY(foil::readFoilFile(writeDat(dir, "normal.dat", src, false, false), &normal, iLine));
    QVERIFY(foil::readFoilFile(writeDat(dir, "reversed.dat", src, true, false), &reversed, iLine));
    compareBaseNodes(reversed, normal, DAT_TOL);
    QVERIFY(std::fabs(reversed.LE().x-normal.LE().x)<DAT_TOL);
    QVERIFY(std::fabs(reversed.LE().y-normal.LE().y)<DAT_TOL);
}


void TestFlow5Lib::readFoilFileRejectsGarbageLine()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    Foil src;
    Objects2d::makeNacaFoil(&src, 2412, DAT_PANELS);

    Foil foil;
    int iLine(0);
    QVERIFY(!foil::readFoilFile(writeDat(dir, "garbage.dat", src, false, true), &foil, iLine));
    QCOMPARE(iLine, 1 + src.nBaseNodes()/2 + 1 + 1);  // 1-based: name line, nodes 0..n/2, then the garbage line

    // a comment after the last coordinate is allowed (Drela's files end with one): all points are read
    iLine = 0;
    QVERIFY(foil::readFoilFile(writeDat(dir, "comment_end.dat", src, false, false, true), &foil, iLine));
    QCOMPARE(foil.nBaseNodes(), src.nBaseNodes());

    // a missing file is reported as line 0
    QVERIFY(!foil::readFoilFile(dir.filePath("missing.dat").toStdString(), &foil, iLine));
    QCOMPARE(iLine, 0);
}


void TestFlow5Lib::foilRePanelLeavesConsistentGeometry()
{
    constexpr int NEWNODES = 61;
    constexpr double GEOM_TOL = 1.e-12;  /**< same nodes, same computation: equal to rounding */

    Foil foil;
    Objects2d::makeNacaFoil(&foil, 2412, DAT_PANELS);
    QVERIFY(foil.nBaseNodes()!=NEWNODES);
    QVERIFY(foil.rePanel(NEWNODES, foil.bunchAmp()));
    QCOMPARE(foil.nBaseNodes(), NEWNODES);

    Foil ref;
    ref.copy(&foil);
    QVERIFY(ref.initGeometry());

    QCOMPARE(foil.nNodes(), ref.nNodes());
    for(int i=0; i<ref.nNodes(); i++)
    {
        QVERIFY(std::fabs(foil.normal(i).x-ref.normal(i).x)<GEOM_TOL);
        QVERIFY(std::fabs(foil.normal(i).y-ref.normal(i).y)<GEOM_TOL);
    }
    QVERIFY(std::fabs(foil.LE().x-ref.LE().x)<GEOM_TOL);
    QVERIFY(std::fabs(foil.LE().y-ref.LE().y)<GEOM_TOL);
    QCOMPARE(foil.CbLine().size(), ref.CbLine().size());
    for(size_t i=0; i<ref.CbLine().size(); i++)
    {
        QVERIFY(std::fabs(foil.CbLine().at(i).x-ref.CbLine().at(i).x)<GEOM_TOL);
        QVERIFY(std::fabs(foil.CbLine().at(i).y-ref.CbLine().at(i).y)<GEOM_TOL);
    }
}


QTEST_GUILESS_MAIN(TestFlow5Lib)
#include "tst_flow5lib.moc"
