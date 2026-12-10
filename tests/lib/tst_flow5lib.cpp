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

#include <algorithm>
#include <clocale>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>

#include <QBuffer>
#include <QFile>
#include <QTest>
#include <QTemporaryDir>

#include <api/api.h>
#include <api/bodybl.h>
#include <api/elasticio.h>
#include <api/fileio.h>
#include <api/fl5forkblock.h>
#include <api/wingbeam.h>
#include <api/constants.h>
#include <api/flow5-io.h>
#include <api/foil.h>
#include <api/fuse.h>
#include <api/fusexfl.h>
#include <api/llttask.h>
#include <api/neuralfoil.h>
#include <api/ncritband.h>
#include <api/objects2d.h>
#include <api/objects2d_globals.h>
#include <api/objects3d.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planetask.h>
#include <api/planexfl.h>
#include <api/tailwake.h>
#include <api/wingxfl.h>
#include <api/constants.h>
#include <api/polar.h>
#include <api/stalldiag.h>
#include <api/stripbl.h>
#include <api/viscext.h>
#include <api/propslipstream.h>
#include <api/propjson.h>
#include <api/sweepcorrection.h>
#include <api/decambering.h>
#include <api/surface.h>
#include <api/xmlplanepolarreader.h>
#include <api/xmlplanepolarwriter.h>
#include <api/xmlpolarreader.h>
#include <api/xmlpolarwriter.h>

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

    /** Distinct many-digit values, so that any rounding in the XML text shows up as a mismatch */
    class ValueSource
    {
        public:
            double next() {m_n++; return 0.1000000000007 + m_n*0.0123456789012345;}
            int nextInt()  {m_n++; return 3 + m_n%7;}
        private:
            int m_n = 0;
    };

    /** Sets every member that defines a plane analysis (as listed by PlanePolar::duplicateSpec) to a non-default, many-digit value */
    void fillPlanePolar(PlanePolar &p, xfl::enumPolarType type)
    {
        ValueSource v;
        p.setName("Polar \"A\" <&> \xc3\xa9");
        p.setPlaneName("Plane & <name>");
        LineStyle ls;
        ls.m_Stipple = Line::DASHDOT;
        ls.m_Symbol  = Line::BIGSQUARE_FILLED;
        ls.m_Width   = 5;
        ls.m_Color.setRgba(12, 34, 56, 78);
        p.setTheStyle(ls);
        p.setType(type);
        p.setAnalysisMethod(xfl::TRILINEAR);
        p.setThinSurfaces(false);
        p.setReferenceDim(xfl::CUSTOM);
        p.setReferenceArea(v.next());
        p.setReferenceSpanLength(v.next());
        p.setReferenceChordLength(v.next());
        p.setIncludeOtherWingAreas(true);
        p.setViscosity(v.next());
        p.setDensity(v.next());
        p.setGroundEffect(true);
        p.setFreeSurfaceEffect(true);
        p.setGroundHeight(v.next());
        p.setTrefftz(false);
        p.setIgnoreBodyPanels(true);
        p.setBoundaryCondition(xfl::NEUMANN);
        p.setIncludeFuseMi(true);
        p.setIncludeWingTipMi(true);
        // wake: the parameters of both wake models
        p.setVortonWake(true);
        p.setNXWakePanel4(v.nextInt());
        p.setWakePanelFactor(v.next());
        p.setTotalWakeLengthFactor(v.next());
        p.setBufferWakeFactor(v.next());
        p.setVortonL0(v.next());
        p.setVPWMaxLength(v.next());
        p.setVortonCoreSize(v.next());
        p.setVPWIterations(v.nextInt());
        // viscous analysis
        p.setViscous(false);
        p.setViscOnTheFly(true);
        p.setViscFromCl(false);
        p.setViscousLoop(true);
        p.setNCrit(v.next());
        p.setXTrTop(v.next());
        p.setXTrBot(v.next());
        p.setTransAtHinge(true);
        // fuselage drag
        p.setIncludeFuseDrag(true);
        p.setFuseDragMethod(PlanePolar::MANUALFUSECF);
        p.setCustomFuseCf(v.next());
        // extra drag
        p.clearExtraDrag();
        p.appendExtraDrag("gear, left", v.next(), v.next());
        p.appendExtraDrag("antenna", v.next(), v.next());
        p.appendExtraDrag("unused", 0.0, 0.0);
        BSpline spline;
        spline.appendControlPoint(v.next(), -0.45);
        spline.appendControlPoint(v.next(), 0.05);
        spline.appendControlPoint(v.next(), 0.55);
        p.setAVLDrag(true, spline);
        // inertia
        p.setAutoInertia(false);
        p.setMass(v.next());
        p.setCoG(Vector3d(v.next(), v.next(), v.next()));
        p.setInertiaTensor(v.next(), v.next(), v.next(), v.next());
        // specified operating point
        p.setVelocity(v.next());
        p.setAlphaSpec(v.next());
        p.setBetaSpec(v.next());
        p.setPhiSpec(v.next());
        // T7 options
        p.setAlphaDotDerivatives(true);
        p.setDownwashMethod(PlanePolar::DATCOMDOWNWASH);
        p.setRegularizedWake(false);

        p.clearFlapCtrls();
        p.clearAVLCtrls();
        if(type!=xfl::T6POLAR)
        {
            for(int iw=0; iw<2; iw++)
            {
                AngleControl &ac = p.addFlapCtrl();
                ac.setName(iw==0 ? "Flap set 1" : "Wing 2 flaps");
                for(int k=0; k<iw+2; k++) ac.addValue(v.next());
            }
        }
        if(type==xfl::T7POLAR)
        {
            for(int ic=0; ic<2; ic++)
            {
                AngleControl avlc;
                avlc.setName(ic==0 ? "Elevator" : "Aileron");
                for(int k=0; k<3; k++) avlc.addValue(v.next());
                avlc.setEffectiveness(v.next());
                p.addAVLControl(avlc);
            }
        }
        if(type==xfl::T6POLAR)
        {
            p.setAdjustedVelocity(true);
            p.m_OperatingRange.resize(4);
            for(int i=0; i<4; i++) p.m_OperatingRange[i].setRange(v.next(), v.next());
            p.m_InertiaRange.resize(3);
            for(int i=0; i<3; i++) p.m_InertiaRange[i].setRange(v.next(), v.next());
            p.m_AngleRange.clear();
            for(int iw=0; iw<2; iw++)
            {
                p.m_AngleRange.push_back({});
                for(int ic=0; ic<iw+2; ic++)
                    p.m_AngleRange.back().push_back(CtrlRange(QString("Wing %1 ctrl %2").arg(iw).arg(ic).toStdString(), v.next(), v.next()));
            }
        }
    }

    /** Compares the definition of two plane polars with zero tolerance; returns the list of the members that differ */
    QStringList diffPlanePolars(PlanePolar const &a, PlanePolar const &b)
    {
        QStringList diff;
        #define CMP(expr) if(!(a.expr == b.expr)) diff.push_back(#expr)
        CMP(name());
        CMP(planeName());
        CMP(theStyle().m_Stipple);
        CMP(theStyle().m_Symbol);
        CMP(theStyle().m_Width);
        CMP(theStyle().m_Color.red());
        CMP(theStyle().m_Color.green());
        CMP(theStyle().m_Color.blue());
        CMP(theStyle().m_Color.alpha());
        CMP(type());
        CMP(analysisMethod());
        CMP(bThinSurfaces());
        CMP(referenceDim());
        CMP(referenceArea());
        CMP(referenceSpanLength());
        CMP(referenceChordLength());
        CMP(bIncludeOtherWingAreas());
        CMP(viscosity());
        CMP(density());
        CMP(bGroundEffect());
        CMP(bFreeSurfaceEffect());
        CMP(groundHeight());
        CMP(bTrefftz());
        CMP(bIgnoreBodyPanels());
        CMP(boundaryCondition());
        CMP(bFuseMi());
        CMP(bWingTipMi());
        CMP(bVortonWake());
        CMP(NXWakePanel4());
        CMP(wakePanelFactor());
        CMP(totalWakeLengthFactor());
        CMP(bufferWakeFactor());
        CMP(vortonL0());
        CMP(VPWMaxLength());
        CMP(vortonCoreSize());
        CMP(VPWIterations());
        CMP(isViscous());
        CMP(isViscOnTheFly());
        CMP(isViscFromCl());
        CMP(bViscousLoop());
        CMP(NCrit());
        CMP(XTrTop());
        CMP(XTrBot());
        CMP(bTransAtHinge());
        CMP(hasFuseDrag());
        CMP(fuseDragMethod());
        CMP(customFuseCf());
        CMP(bAutoInertia());
        CMP(mass());
        CMP(CoG().x);
        CMP(CoG().y);
        CMP(CoG().z);
        CMP(Ixx());
        CMP(Iyy());
        CMP(Izz());
        CMP(Ixz());
        CMP(velocity());
        CMP(alphaSpec());
        CMP(betaSpec());
        CMP(phi());
        CMP(bAlphaDotDerivatives());
        CMP(downwashMethod());
        CMP(bRegularizedWake());
        CMP(isAdjustedVelocity());
        CMP(extraDragCount());
        CMP(bAVLDrag());
        CMP(AVLSpline().ctrlPointCount());
        #undef CMP

        for(int i=0; i<std::min(a.extraDragCount(), b.extraDragCount()); i++)
        {
            if(a.extraDrag(i).tag()!=b.extraDrag(i).tag() || a.extraDrag(i).area()!=b.extraDrag(i).area()
               || a.extraDrag(i).coef()!=b.extraDrag(i).coef())
                diff.push_back(QString("extraDrag(%1)").arg(i));
        }
        for(int i=0; i<std::min(a.AVLSpline().ctrlPointCount(), b.AVLSpline().ctrlPointCount()); i++)
        {
            if(a.AVLSpline().controlPoint(i).x!=b.AVLSpline().controlPoint(i).x || a.AVLSpline().controlPoint(i).y!=b.AVLSpline().controlPoint(i).y)
                diff.push_back(QString("AVLSpline().controlPoint(%1)").arg(i));
        }

        auto diffAngleControls = [&diff](std::vector<AngleControl> const &ca, std::vector<AngleControl> const &cb, QString const &label)
        {
            if(ca.size()!=cb.size()) {diff.push_back(label+" count"); return;}
            for(uint i=0; i<ca.size(); i++)
            {
                bool bSame = ca[i].name()==cb[i].name() && ca[i].nValues()==cb[i].nValues() && ca[i].effectiveness()==cb[i].effectiveness();
                for(int k=0; bSame && k<ca[i].nValues(); k++) bSame = ca[i].value(k)==cb[i].value(k);
                if(!bSame) diff.push_back(QString("%1[%2]").arg(label).arg(i));
            }
        };
        diffAngleControls(a.m_FlapControls, b.m_FlapControls, "flap controls");
        diffAngleControls(a.m_AVLControls,  b.m_AVLControls,  "AVL controls");

        if(a.isControlPolar())
        {
            // the names of the fixed-slot ranges are implied by the slot
            auto diffRanges = [&diff](std::vector<CtrlRange> const &ra, std::vector<CtrlRange> const &rb, QString const &label)
            {
                if(ra.size()!=rb.size()) {diff.push_back(label+" count"); return;}
                for(uint i=0; i<ra.size(); i++)
                    if(ra[i].ctrlMin()!=rb[i].ctrlMin() || ra[i].ctrlMax()!=rb[i].ctrlMax()) diff.push_back(QString("%1[%2]").arg(label).arg(i));
            };
            diffRanges(a.m_OperatingRange, b.m_OperatingRange, "operating range");
            diffRanges(a.m_InertiaRange,   b.m_InertiaRange,   "inertia range");
            if(a.m_AngleRange.size()!=b.m_AngleRange.size()) diff.push_back("angle range wing count");
            else
            {
                for(uint iw=0; iw<a.m_AngleRange.size(); iw++)
                {
                    if(a.m_AngleRange[iw].size()!=b.m_AngleRange[iw].size()) {diff.push_back(QString("angle range %1 count").arg(iw)); continue;}
                    for(uint ic=0; ic<a.m_AngleRange[iw].size(); ic++)
                    {
                        CtrlRange const &ra = a.m_AngleRange[iw][ic];
                        CtrlRange const &rb = b.m_AngleRange[iw][ic];
                        if(ra.name()!=rb.name() || ra.ctrlMin()!=rb.ctrlMin() || ra.ctrlMax()!=rb.ctrlMax())
                            diff.push_back(QString("angle range [%1][%2]").arg(iw).arg(ic));
                    }
                }
            }
        }
        return diff;
    }

    bool writePlanePolarXml(PlanePolar const &polar, QString const &path)
    {
        QFile file(path);
        if(!file.open(QIODevice::WriteOnly)) return false;
        XmlPlanePolarWriter writer(file);
        writer.writeXMLWPolar(&polar);
        return true;
    }

    /** Reads a plane polar xml file; returns nullptr and fills the error text if the reader reports an error */
    PlanePolar *readPlanePolarXml(QString const &path, QString &error)
    {
        QFile file(path);
        if(!file.open(QIODevice::ReadOnly)) {error = "cannot open "+path; return nullptr;}
        XmlPlanePolarReader reader(file);
        reader.readXMLPolarFile();
        if(reader.hasError()) {error = reader.errorString(); return nullptr;}
        return reader.wpolar();
    }

    QString writeTextFile(QTemporaryDir const &dir, QString const &name, QString const &text)
    {
        QString path = dir.filePath(name);
        QFile file(path);
        if(file.open(QIODevice::WriteOnly)) file.write(text.toUtf8());
        return path;
    }

    /** A plane polar xml file written by hand, as an older version would have produced it: none of the elements added later */
    QString oldPlanePolarXml(QString const &type, QString const &extra)
    {
        return QString(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!DOCTYPE flow5>\n<xflPlanePolar version=\"1.0\">\n"
            "<Units><meter_to_length_unit>1</meter_to_length_unit><m2_to_area_unit>1</m2_to_area_unit><kg_to_mass_unit>1</kg_to_mass_unit>"
            "<ms_to_speed_unit>1</ms_to_speed_unit><kgm2_to_inertia_unit>1</kgm2_to_inertia_unit></Units>\n"
            "<Polar>\n<Polar_Name>old</Polar_Name>\n<Plane_Name>p</Plane_Name>\n<Type>%1</Type>\n<Method>VLM2</Method>\n"
            "%2\n"
            "<AVL_controls><Control><Name>Elevator</Name><gains>1.5 -2.5</gains></Control></AVL_controls>\n"
            "<Operating_range><Adjusted_velocity>false</Adjusted_velocity><Velocity>10 20</Velocity><Alpha>1 2</Alpha><Beta>3 4</Beta></Operating_range>\n"
            "<Inertia_range><Mass>1 2</Mass><CoG_x>3 4</CoG_x><CoG_z>5 6</CoG_z></Inertia_range>\n"
            "</Polar>\n</xflPlanePolar>\n").arg(type, extra);
    }

    QString oldFoilPolarXml(QString const &type, QString const &extra)
    {
        return QString(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!DOCTYPE flow5>\n<Foil_Polar version=\"1.0\">\n"
            "<Polar>\n<Foil_Name>f</Foil_Name>\n<Polar_Name>old</Polar_Name>\n<Type>%1</Type>\n<Method>XFoil</Method>\n"
            "<Fixed_Reynolds>200000</Fixed_Reynolds>\n%2\n</Polar>\n</Foil_Polar>\n").arg(type, extra);
    }

    /** Fills a foil polar with non-default, many-digit values; the type is set first because it resets the Re and Mach input types */
    void fillFoilPolar(Polar &p, xfl::enumPolarType type)
    {
        ValueSource v;
        p.setType(type);
        p.setName("Foil polar \"A\" <&>");
        p.setFoilName("NACA 2412 & co");
        p.setReynolds(1234567.8901234567);
        p.setAoaSpec(v.next());
        p.setMach(v.next());
        p.setReType(type==xfl::T1POLAR ? 2 : 1);  // differs from the one implied by the type
        p.setMaType(type==xfl::T1POLAR ? 3 : 2);
        p.setNCrit(v.next());
        p.setXTripTop(v.next());
        p.setXTripBot(v.next());
        p.setTEFlapAngle(v.next());
    }

    QStringList diffFoilPolars(Polar const &a, Polar const &b)
    {
        QStringList diff;
        #define CMP(expr) if(!(a.expr == b.expr)) diff.push_back(#expr)
        CMP(name());
        CMP(foilName());
        CMP(type());
        CMP(BLMethod());
        CMP(Reynolds());
        CMP(aoaSpec());
        CMP(Mach());
        CMP(ReType());
        CMP(MaType());
        CMP(NCrit());
        CMP(XTripTop());
        CMP(XTripBot());
        CMP(TEFlapAngle());
        #undef CMP
        return diff;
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
        void zeroLiftAngleIgnoresSpuriousStallBranch();
        void viscousLoopSecondWingUsesItsOwnTwist();
        void t7PolarComputesTheModes();
        void taskWithTheWrongListReportsAnError();
        void deletePlanePolarDeletesItsOperatingPoints();
        void deletePlaneResultsWithPolars();
        void deletePlaneLeavesNoOrphanPolars();
        void replacingAPlaneKeepsItsPolarsEmptied();
        void projectRoundTrip();
        void sweepSectionIdentityAndKnownValues();
        void sweepClampIsFlagged();
        void sweepAngleOfSurfaceStrips();
        void sweepAngleOfLLTStations();
        void analysisIsDeterministic();
        void readFoilFileSelig();
        void readFoilFileReversedLoadsLikeNormal();
        void readFoilFileRejectsGarbageLine();
        void foilRePanelLeavesConsistentGeometry();
        void planePolarXmlRoundTrip_data();
        void planePolarXmlRoundTrip();
        void planePolarXmlKeepsAvlEffectiveness();
        void planePolarXmlKeepsT7Flags();
        void planePolarXmlKeepsPhiRange();
        void planePolarXmlRefusesUnknownType();
        void planePolarXmlRefusesMalformedNumbers_data();
        void planePolarXmlRefusesMalformedNumbers();
        void planePolarXmlEmptyOptionalElementKeepsDefault();
        void planePolarXmlOldFileLoadsWithDefaults();
        void planePolarXmlViscousExtensions();
        void foilPolarXmlRoundTrip_data();
        void foilPolarXmlRoundTrip();
        void foilPolarXmlRefusals();
        void viscExtDefaultsAreOff();
        void stallDiagCamberIntegral();
        void stallDiagLespAndSlopes();
        void stallDiagDoesNotChangeTheForces();
        void viscExtKeyValuesRoundTrip();
        void viscExtKeyValuesCommaLocale();
        void viscExtParsesEachKey_data();
        void viscExtParsesEachKey();
        void viscExtRefusals_data();
        void viscExtRefusals();
        void viscExtTaskCopiesThePolarOptions();
        void viscExtOffLeavesStripResultsEmpty();
        void ncritBandCorrelations();
        void ncritBandPresetsAndParsing();
        void ncritBandClampingAndPolarCopy();
        void stripExtResizeAndFlags();
        void tailWakeModel();
        void tailWakeOffAndOutputOnlyLeaveResultsUnchanged();
        void tailWakeApplyChangesTheTailMoment();
        void stripBLFindBubble();
        void stripBLBlend();
        void blCaptureOnTheFly();
        void neuralFoilMatchesReference();
        void neuralFoilFitResidual();
        void neuralFoilSymmetry();
        void neuralFoilSolveCl();
        void surrogateFallbackOnTheFly();
        void bodyBLSliceEllipsoid();
        void bodyBLFlatPlateLaminar();
        void bodyBLFlatPlateTurbulent();
        void bodyBLSpheroidDragIsPlausible();
        void bodyBLRefusesBadInput();
        void bodyBLOffByDefault();
        void bodyBLInTask();
        void bodyBLUeFallback();
        void propMomentumTheory();
        void propSlipstreamField();
        void propJsonParsing();
        void propOffAndZeroThrustLeaveResultsUnchanged();
        void propThrustIncreasesLift();
        void propTwinCounterRotatingHaveNoRoll();
        void propFixedLiftPolarConverges();
        void decamberThinAirfoilSensitivities();
        void decamberSolverLinearPolarIsTheLinearSolution();
        void decamberSolverPostStallAndBranches();
        void decamberOffIsUpstream();
        void decamberLinearPolarKeepsTheLift();
        void decamberPostStallLowersTheLift();
        void elasticBeamAnalytic();
        void elasticJsonReader();
        void elasticJsonWriter();
        void elasticCoupledWing();
        void forkBlockRoundTrip();
        void forkBlockAbsentWithoutExtensionData();
        void forkBlockOldFileLoadsWithDefaults();
        void forkBlockTrailingJunkAndTruncation();
        void forkBlockOppMismatchIsSkipped();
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


/** Writes the polar with every definition field set, reads it back, and requires an exact match */
void TestFlow5Lib::planePolarXmlRoundTrip_data()
{
    QTest::addColumn<int>("type");
    QTest::newRow("T1") << int(xfl::T1POLAR);
    QTest::newRow("T2") << int(xfl::T2POLAR);
    QTest::newRow("T3") << int(xfl::T3POLAR);
    QTest::newRow("T4") << int(xfl::T4POLAR);
    QTest::newRow("T5") << int(xfl::T5POLAR);
    QTest::newRow("T6") << int(xfl::T6POLAR);
    QTest::newRow("T7") << int(xfl::T7POLAR);
    QTest::newRow("T8") << int(xfl::T8POLAR);
}


void TestFlow5Lib::planePolarXmlRoundTrip()
{
    QFETCH(int, type);
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    PlanePolar polar;
    fillPlanePolar(polar, xfl::enumPolarType(type));
    QString path = dir.filePath("polar.xml");
    QVERIFY(writePlanePolarXml(polar, path));

    QString error;
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(path, error));
    QVERIFY2(pRead, qPrintable(error));
    QStringList diff = diffPlanePolars(polar, *pRead);
    QVERIFY2(diff.isEmpty(), qPrintable("not round-tripped: " + diff.join(", ")));
}


void TestFlow5Lib::planePolarXmlKeepsAvlEffectiveness()
{
    QTemporaryDir dir;
    PlanePolar polar;
    polar.setType(xfl::T7POLAR);
    AngleControl avlc("Rudder", {1.0, -2.0});
    avlc.setEffectiveness(0.8123456789012345);
    polar.addAVLControl(avlc);
    QVERIFY(writePlanePolarXml(polar, dir.filePath("p.xml")));

    QString error;
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(dir.filePath("p.xml"), error));
    QVERIFY2(pRead, qPrintable(error));
    QCOMPARE(pRead->nAVLCtrls(), 1);
    QVERIFY(pRead->AVLCtrl(0).effectiveness()==0.8123456789012345);  // exact, not QCOMPARE's fuzzy compare
}


void TestFlow5Lib::planePolarXmlKeepsT7Flags()
{
    QTemporaryDir dir;
    PlanePolar polar;
    polar.setType(xfl::T7POLAR);
    polar.setAlphaDotDerivatives(true);
    polar.setDownwashMethod(PlanePolar::DATCOMDOWNWASH);
    polar.setRegularizedWake(false);
    QVERIFY(writePlanePolarXml(polar, dir.filePath("p.xml")));

    QString error;
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(dir.filePath("p.xml"), error));
    QVERIFY2(pRead, qPrintable(error));
    QVERIFY(pRead->bAlphaDotDerivatives());
    QCOMPARE(int(pRead->downwashMethod()), int(PlanePolar::DATCOMDOWNWASH));
    QVERIFY(!pRead->bRegularizedWake());
}


void TestFlow5Lib::planePolarXmlKeepsPhiRange()
{
    QTemporaryDir dir;
    PlanePolar polar;
    polar.setType(xfl::T6POLAR);
    polar.m_OperatingRange[3].setRange(-12.3456789012345, 23.4567890123456);
    QVERIFY(writePlanePolarXml(polar, dir.filePath("p.xml")));

    QString error;
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(dir.filePath("p.xml"), error));
    QVERIFY2(pRead, qPrintable(error));
    QVERIFY(pRead->m_OperatingRange.at(3).ctrlMin()==-12.3456789012345);
    QVERIFY(pRead->m_OperatingRange.at(3).ctrlMax()==23.4567890123456);
}


void TestFlow5Lib::planePolarXmlRefusesUnknownType()
{
    QTemporaryDir dir;
    QString error;
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(writeTextFile(dir, "p.xml", oldPlanePolarXml("FIXEDSPEEDPOLAR2", "")), error));
    QVERIFY(!pRead);
    QVERIFY2(error.contains("FIXEDSPEEDPOLAR2"), qPrintable(error));   // the value found
    QVERIFY2(error.contains("STABILITYPOLAR"), qPrintable(error));     // the accepted values
}


void TestFlow5Lib::planePolarXmlRefusesMalformedNumbers_data()
{
    QTest::addColumn<QString>("element");
    QTest::addColumn<QString>("text");
    QTest::addColumn<QString>("tag");   // element named in the error
    QTest::newRow("required viscous NCrit")  << "<Viscous_Analysis><NCrit>9,x</NCrit></Viscous_Analysis>" << "9,x" << "NCrit";
    QTest::newRow("required fixed velocity") << "<Fixed_Velocity>fast</Fixed_Velocity>" << "fast" << "Fixed_Velocity";
    QTest::newRow("optional fixed beta")     << "<Fixed_Beta>1.2.3</Fixed_Beta>" << "1.2.3" << "Fixed_Beta";
    QTest::newRow("fluid density")           << "<Fluid><Density>abc</Density></Fluid>" << "abc" << "Density";
    QTest::newRow("wake NX")                 << "<Wake><NX>5.5</NX></Wake>" << "5.5" << "NX";
    QTest::newRow("inertia mass")            << "<Inertia><Mass>1kg</Mass></Inertia>" << "1kg" << "Mass";
    QTest::newRow("range")                   << "<Operating_range><Velocity>10 zz</Velocity></Operating_range>" << "zz" << "Velocity";
    QTest::newRow("cog component")           << "<Inertia><CoG>1, 2, q</CoG></Inertia>" << "q" << "CoG";
    QTest::newRow("extra drag")              << "<ExtraDrag><Drag>gear, 0.1, oops</Drag></ExtraDrag>" << "oops" << "Drag";
    QTest::newRow("flap angle")              << "<Flap_settings><Wing_1><flap_1>x1</flap_1></Wing_1></Flap_settings>" << "x1" << "flap_1";
    QTest::newRow("avl gain")                << "<AVL_controls><Control><Name>c</Name><gains>1 bad</gains></Control></AVL_controls>" << "bad" << "gains";
    QTest::newRow("units")                   << "UNITS" << "m" << "meter_to_length_unit";  // replaces the value in the file's own Units element
}


void TestFlow5Lib::planePolarXmlRefusesMalformedNumbers()
{
    QFETCH(QString, element);
    QFETCH(QString, text);
    QFETCH(QString, tag);
    QTemporaryDir dir;
    QString error;
    QString xml = oldPlanePolarXml("FIXEDSPEEDPOLAR", element=="UNITS" ? QString() : element);
    if(element=="UNITS") xml.replace("<meter_to_length_unit>1<", "<meter_to_length_unit>m<");
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(writeTextFile(dir, "p.xml", xml), error));
    QVERIFY(!pRead);
    QVERIFY2(error.contains(tag) && error.contains(text), qPrintable(error));
}


void TestFlow5Lib::planePolarXmlEmptyOptionalElementKeepsDefault()
{
    QTemporaryDir dir;
    QString error;
    QString extra = "<Fixed_Beta></Fixed_Beta><Alpha_Dot_Derivatives> </Alpha_Dot_Derivatives><Fixed_Phi/>";
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(writeTextFile(dir, "p.xml", oldPlanePolarXml("FIXEDSPEEDPOLAR", extra)), error));
    QVERIFY2(pRead, qPrintable(error));
    PlanePolar defaults;
    QCOMPARE(pRead->betaSpec(), defaults.betaSpec());
    QCOMPARE(pRead->phi(), defaults.phi());
}


void TestFlow5Lib::planePolarXmlOldFileLoadsWithDefaults()
{
    QTemporaryDir dir;
    QString error;
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(writeTextFile(dir, "p.xml", oldPlanePolarXml("STABILITYPOLAR", "")), error));
    QVERIFY2(pRead, qPrintable(error));
    PlanePolar defaults;
    QCOMPARE(pRead->nAVLCtrls(), 1);
    QCOMPARE(pRead->AVLCtrl(0).effectiveness(), 1.0);
    QCOMPARE(pRead->AVLCtrl(0).value(1), -2.5);
    QCOMPARE(pRead->bAlphaDotDerivatives(), defaults.bAlphaDotDerivatives());
    QCOMPARE(int(pRead->downwashMethod()), int(defaults.downwashMethod()));
    QCOMPARE(pRead->bRegularizedWake(), defaults.bRegularizedWake());
    QCOMPARE(pRead->bViscousLoop(), defaults.bViscousLoop());
    QCOMPARE(pRead->bTrefftz(), defaults.bTrefftz());
    QCOMPARE(pRead->bWingTipMi(), defaults.bWingTipMi());
    QCOMPARE(pRead->bIgnoreBodyPanels(), defaults.bIgnoreBodyPanels());
    QCOMPARE(int(pRead->boundaryCondition()), int(defaults.boundaryCondition()));
    QCOMPARE(pRead->betaSpec(), defaults.betaSpec());
    QCOMPARE(pRead->phi(), defaults.phi());
    QCOMPARE(pRead->customFuseCf(), defaults.customFuseCf());
    QCOMPARE(pRead->bAVLDrag(), defaults.bAVLDrag());
    QCOMPARE(pRead->AVLSpline().ctrlPointCount(), defaults.AVLSpline().ctrlPointCount());
    QCOMPARE(pRead->m_OperatingRange.at(2).ctrlMax(), 4.0);
    QCOMPARE(pRead->m_OperatingRange.at(3).ctrlMin(), defaults.m_OperatingRange.at(3).ctrlMin());  // no Phi range in old files
}


void TestFlow5Lib::planePolarXmlViscousExtensions()
{
    QTemporaryDir dir;
    QString error;

    // default options: no element, so that plain polars' files are unchanged
    PlanePolar plain;
    QString const plainPath = dir.filePath("plain.xml");
    QVERIFY(writePlanePolarXml(plain, plainPath));
    QFile plainFile(plainPath);
    QVERIFY(plainFile.open(QIODevice::ReadOnly));
    QVERIFY(!plainFile.readAll().contains("Viscous_Extensions"));

    // several non-default keys, two propellers, one elastic wing
    PlanePolar polar;
    ViscExtOptions opts;
    opts.m_bSweepCorrection = true;
    opts.m_bTailWake        = true;
    opts.m_LESPCrit         = 0.1234567;
    opts.m_Tu_pct           = 0.0731;
    opts.m_bPropSlipstream  = true;
    opts.m_bAeroelastic     = true;
    for(int i=0; i<2; i++)
    {
        PropDef p;
        p.m_Name = i==0 ? "left" : "right";
        p.m_Hub.set(-0.15, i==0 ? -0.5 : 0.5, 0.0);
        p.m_Axis.set(-1.0, 0.0, 0.0);
        p.m_Diameter_m = 0.3;
        p.m_HubDiameter_m = 0.03;
        p.m_Rotation = i==0 ? 1 : -1;
        p.m_Thrust_N = 2.5 + i;
        p.m_Torque_Nm = 0.1;
        opts.m_Props.push_back(p);
    }
    QByteArray const json = R"({"wings": [{"name": "Main Wing", "x_ea_over_c": 0.4,
                             "y_m": [0.0, 1.0], "GJ_Nm2": [20.0, 10.0], "EI_Nm2": 50.0}]})";
    QVERIFY2(io::parseElasticModel(json, "test", opts.m_Elastic, error), qPrintable(error));
    // m_Elastic.m_FilePath is not stored in the xml (the JSON carries none): parseElasticModel leaves it empty, as built here
    QVERIFY(opts.m_Elastic.m_FilePath.empty());
    polar.setViscExt(opts);

    QString const path = dir.filePath("ext.xml");
    QVERIFY(writePlanePolarXml(polar, path));
    std::unique_ptr<PlanePolar> pRead(readPlanePolarXml(path, error));
    QVERIFY2(pRead, qPrintable(error));
    QVERIFY2(pRead->viscExt()==opts, pRead->viscExt().toString().c_str());
    QCOMPARE(int(pRead->viscExt().m_Props.size()), 2);

    // an old file without the element gives the defaults
    std::unique_ptr<PlanePolar> pOld(readPlanePolarXml(writeTextFile(dir, "old.xml", oldPlanePolarXml("STABILITYPOLAR", "")), error));
    QVERIFY2(pOld, qPrintable(error));
    QVERIFY(pOld->viscExt()==ViscExtOptions());

    // invalid content is reported, naming the element
    QString const bad = "<Viscous_Extensions><Options>nosuchkey=1</Options></Viscous_Extensions>";
    QVERIFY(!readPlanePolarXml(writeTextFile(dir, "bad.xml", oldPlanePolarXml("STABILITYPOLAR", bad)), error));
    QVERIFY2(error.contains("Viscous_Extensions"), qPrintable(error));
    QString const badProp = "<Viscous_Extensions><Propellers>{not json</Propellers></Viscous_Extensions>";
    QVERIFY(!readPlanePolarXml(writeTextFile(dir, "badp.xml", oldPlanePolarXml("STABILITYPOLAR", badProp)), error));
    QVERIFY2(error.contains("Propellers"), qPrintable(error));
}


void TestFlow5Lib::foilPolarXmlRoundTrip_data()
{
    QTest::addColumn<int>("type");
    QTest::newRow("T1") << int(xfl::T1POLAR);
    QTest::newRow("T2") << int(xfl::T2POLAR);
    QTest::newRow("T3") << int(xfl::T3POLAR);
    QTest::newRow("T4") << int(xfl::T4POLAR);
}


void TestFlow5Lib::foilPolarXmlRoundTrip()
{
    QFETCH(int, type);
    QTemporaryDir dir;
    Polar polar;
    fillFoilPolar(polar, xfl::enumPolarType(type));

    QString path = dir.filePath("foilpolar.xml");
    {
        QFile file(path);
        QVERIFY(file.open(QIODevice::WriteOnly));
        XmlPolarWriter writer(file);
        writer.writeXMLPolar(&polar);
    }

    Polar read;
    QFile file(path);
    QVERIFY(file.open(QIODevice::ReadOnly));
    XmlPolarReader reader(file, &read);
    reader.readXMLPolarFile();
    QVERIFY2(!reader.hasError(), qPrintable(reader.errorString()));
    QStringList diff = diffFoilPolars(polar, read);
    QVERIFY2(diff.isEmpty(), qPrintable("not round-tripped: " + diff.join(", ")));
}


void TestFlow5Lib::foilPolarXmlRefusals()
{
    QTemporaryDir dir;
    auto readError = [&dir](QString const &xml) -> QString
    {
        Polar read;
        QFile file(writeTextFile(dir, "fp.xml", xml));
        if(!file.open(QIODevice::ReadOnly)) return "cannot open";
        XmlPolarReader reader(file, &read);
        reader.readXMLPolarFile();
        return reader.hasError() ? reader.errorString() : QString();
    };

    QString error = readError(oldFoilPolarXml("FIXEDSPEED", ""));
    QVERIFY2(error.contains("FIXEDSPEED") && error.contains("FIXEDAOAPOLAR"), qPrintable(error));

    error = readError(oldFoilPolarXml("FIXEDSPEEDPOLAR", "<Mach>0.x</Mach>"));
    QVERIFY2(error.contains("Mach") && error.contains("0.x"), qPrintable(error));

    error = readError(oldFoilPolarXml("FIXEDSPEEDPOLAR", "<ReType>1.5</ReType>"));
    QVERIFY2(error.contains("ReType") && error.contains("1.5"), qPrintable(error));

    error = readError(oldFoilPolarXml("FIXEDSPEEDPOLAR", "<NCrit>abc</NCrit>"));
    QVERIFY2(error.contains("NCrit") && error.contains("abc"), qPrintable(error));

    // an old file without the optional elements loads with the defaults
    Polar read;
    QFile file(writeTextFile(dir, "old.xml", oldFoilPolarXml("FIXEDSPEEDPOLAR", "")));
    QVERIFY(file.open(QIODevice::ReadOnly));
    XmlPolarReader reader(file, &read);
    reader.readXMLPolarFile();
    QVERIFY2(!reader.hasError(), qPrintable(reader.errorString()));
    Polar defaults;
    QCOMPARE(read.Reynolds(), 200000.0);
    QCOMPARE(read.Mach(), defaults.Mach());
    QCOMPARE(read.NCrit(), defaults.NCrit());
    QCOMPARE(read.XTripTop(), defaults.XTripTop());
}


void TestFlow5Lib::viscExtDefaultsAreOff()
{
    ViscExtOptions opts;
    QVERIFY(!opts.anyActive());
    QCOMPARE(opts.m_LESPCrit, 0.2);
    QCOMPARE(opts.m_DecamberMode, 0);
    PlanePolar polar;
    QVERIFY(polar.viscExt()==ViscExtOptions());           // library default: upstream behaviour
    PlaneTask task;
    QVERIFY(!task.viscExt().anyActive());
    LLTTask llt;
    QVERIFY(!llt.viscExt().anyActive());
}


namespace
{
    double slopeZero(double) {return 0.0;}                       // flat plate
    double slopeLinear(double x) {return 2.0*0.04*x;}            // z = 0.04 x^2: dz/dx = 0.08 x
    double slopeParabola(double x) {return 4.0*0.05*(1.0-2.0*x);} // z = 4 h x (1-x), h = 0.05: symmetric camber line

    /** synthetic foil polars: Cl = 0.11 (alpha+2) up to 10 deg, then falls with -0.15/deg; alpha from -10 to 16 deg, 1 deg steps */
    constexpr double SYN_SLOPE_PER_DEG = 0.11;
    constexpr double SYN_ALPHA_STALL_DEG = 10.0;
    constexpr double SYN_POSTSTALL_SLOPE_PER_DEG = -0.15;

    void makeSyntheticPolars(std::string const &foilName)
    {
        for(double Re : {50000.0, 500000.0})
        {
            Polar *pPolar = new Polar;
            pPolar->setType(xfl::T1POLAR);
            pPolar->setFoilName(foilName);
            pPolar->setName("Synthetic " + std::to_string(int(Re)));
            pPolar->setReynolds(Re);
            for(double a=-10.0; a<=16.0; a+=1.0)
            {
                double cl = SYN_SLOPE_PER_DEG*(std::min(a, SYN_ALPHA_STALL_DEG)+2.0);
                if(a>SYN_ALPHA_STALL_DEG) cl += SYN_POSTSTALL_SLOPE_PER_DEG*(a-SYN_ALPHA_STALL_DEG);
                double cd = 0.01 + 0.0005*a*a;
                pPolar->addPoint(a, cd, cd, cl, -0.05, 0, 0, Re, 0.3, 0, 0.5, 0.7, 1, 1, 1, 1);
            }
            Objects2d::appendPolar(pPolar);
        }
    }

    struct Forces {double CL, CD, Cm;};

    std::vector<Forces> runViscous(bool bDiag, std::string &log)
    {
        PlaneXfl *pPlane = fixture::makePlane("Visc plane");
        makeSyntheticPolars("NACA 2412");
        makeSyntheticPolars("NACA 0009");
        PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, "Visc T1");
        pPolar->setVelocity(10.0); // m/s
        pPolar->setViscous(true);
        pPolar->setViscOnTheFly(false);

        ViscExtOptions opts;
        opts.m_bStallDiagnostics = bDiag;
        PlaneTask task;
        task.setKeepOpps(true);
        task.setObjects(pPlane, pPolar);
        task.setViscExt(opts);
        task.setOppList({2.0, 8.0, 14.0});
        task.run();
        while(!task.m_QueueVPW.empty()) {log += task.m_QueueVPW.front().message(); task.m_QueueVPW.pop();}

        std::vector<Forces> f;
        for(int i=0; i<pPolar->dataSize(); i++) f.push_back({pPolar->m_AF.at(i).CL(), pPolar->m_AF.at(i).CD(), pPolar->m_AF.at(i).Cm()});
        globals::deleteObjects();
        return f;
    }
}


void TestFlow5Lib::stallDiagCamberIntegral()
{
    // flat plate: A0 = alpha
    QCOMPARE(StallDiag::camberIntegral_rad(&slopeZero), 0.0);
    QVERIFY(fabs(StallDiag::lesp(nullptr, nullptr, 0.3, 0.7) - 0.7/(2.0*PI)) < 1.e-12);   // flat plate: A0 = Cl/(2 pi)
    QCOMPARE(StallDiag::camberA1(&slopeZero), 0.0);
    // z = 0.04 x^2: A1 = (2/pi) int h (1-cos) cos dtheta = -h = -0.04
    QVERIFY2(fabs(StallDiag::camberA1(&slopeLinear) + 0.04) < 1.e-6, "A1 of z = 0.04 x^2");
    // parabola z = 4 h x (1-x): dz/dx = 4 h cos(theta), A1 = (2/pi) 4h int cos^2 = 4h = 0.2
    QVERIFY2(fabs(StallDiag::camberA1(&slopeParabola) - 0.2) < 1.e-9, "A1 of the parabolic camber line");
    // consistency: Cl = 2 pi (A0 + A1/2) with A0 = alpha - (1/pi) int dz/dx dtheta (z = 0.04 x^2, alpha = 5 deg)
    {
        double alpha = 5.0*PI/180.0;
        double A0 = alpha - StallDiag::camberIntegral_rad(&slopeLinear);
        double Cl = 2.0*PI*(A0 + 0.5*StallDiag::camberA1(&slopeLinear));
        PlaneXfl *pTmp = nullptr; Q_UNUSED(pTmp);
        QVERIFY2(fabs(Cl/(2.0*PI) - 0.5*StallDiag::camberA1(&slopeLinear) - A0) < 1.e-12, "A0 from Cl");
    }

    // z = h x^2 on a unit chord: (1/pi) int h (1-cos theta) dtheta = h; the integrand of 0.04 x^2 is 0.08 x -> 0.04
    QVERIFY2(fabs(StallDiag::camberIntegral_rad(&slopeLinear) - 0.04) < 1.e-6, "z = 0.04 x^2");

    // symmetric parabolic camber line: dz/dx = 4h cos(theta) integrates to 0, so A0 = alpha
    QVERIFY2(fabs(StallDiag::camberIntegral_rad(&slopeParabola)) < 1.e-9, "parabolic camber line");

    // a Foil: NACA 0009 has no camber (A0 = alpha); NACA 2412 has a camber line
    PlaneXfl *pPlane = fixture::makePlane("Camber plane");
    Foil const *pSym = Objects2d::foil("NACA 0009");
    Foil const *pCamb = Objects2d::foil("NACA 2412");
    QVERIFY(pSym && pCamb);
    QVERIFY2(fabs(StallDiag::camberIntegral_rad(pSym)) < 1.e-3, "NACA 0009 camber integral");
    double I = StallDiag::camberIntegral_rad(pCamb);
    // analytic value of the NACA 4-digit mean line (m=0.02, p=0.4), integrated numerically: 0.004493 rad; the foil is a 100-panel approximation
    QVERIFY2(fabs(I-0.004493)<3.e-4, qPrintable(QString::number(I)));
    // NACA 2412 mean line, A1 analytic (numerical integral of the 4-digit mean line slope): 0.08150
    QVERIFY2(fabs(StallDiag::camberA1(pCamb)-0.08150)<1.e-3, qPrintable(QString::number(StallDiag::camberA1(pCamb))));
    // LESP of the foil from Cl: A0 = Cl/(2 pi) - A1/2
    QVERIFY(fabs(StallDiag::lesp(pCamb, pCamb, 0.5, 1.0) - (1.0/(2.0*PI) - 0.5*StallDiag::camberA1(pCamb)))<1.e-12);
    Q_UNUSED(pPlane);
}


void TestFlow5Lib::stallDiagLespAndSlopes()
{
    PlaneXfl *pPlane = fixture::makePlane("Slope plane");
    makeSyntheticPolars("NACA 2412");
    Foil const *pFoil = Objects2d::foil("NACA 2412");
    bool bClamped(false), bValid(false), bOutRe(false);

    // linear part, Re inside the mesh
    double s = StallDiag::clAlphaSlope2D(pFoil, pFoil, 200000.0, 4.0, 0.5, bClamped, bValid);
    QVERIFY(bValid && !bClamped);
    QVERIFY2(fabs(s-SYN_SLOPE_PER_DEG)<1.e-9, qPrintable(QString::number(s)));
    // post stall: negative slope
    s = StallDiag::clAlphaSlope2D(pFoil, pFoil, 200000.0, 13.0, 0.5, bClamped, bValid);
    QVERIFY(!bClamped);
    QVERIFY2(fabs(s-SYN_POSTSTALL_SLOPE_PER_DEG)<1.e-9, qPrintable(QString::number(s)));
    // at the upper edge of the alpha range: one-sided difference, flagged
    s = StallDiag::clAlphaSlope2D(pFoil, pFoil, 200000.0, 15.8, 0.5, bClamped, bValid);
    QVERIFY(bClamped);
    QVERIFY2(fabs(s-SYN_POSTSTALL_SLOPE_PER_DEG)<1.e-9, qPrintable(QString::number(s)));
    // Re outside the mesh
    StallDiag::clAlphaSlope2D(pFoil, pFoil, 1.0e7, 4.0, 0.5, bClamped, bValid);
    QVERIFY(bClamped);
    // Clmax of the synthetic polar: 0.11*12 = 1.32 at 10 deg
    double clmax = StallDiag::clMax2D(pFoil, pFoil, 200000.0, 0.5, bOutRe, bValid);
    QVERIFY(bValid && !bOutRe);
    QVERIFY2(fabs(clmax-SYN_SLOPE_PER_DEG*(SYN_ALPHA_STALL_DEG+2.0))<1.e-9, qPrintable(QString::number(clmax)));
    Q_UNUSED(pPlane);
}


void TestFlow5Lib::stallDiagDoesNotChangeTheForces()
{
    std::string logOff, logOn;
    std::vector<Forces> off = runViscous(false, logOff);
    std::vector<Forces> on  = runViscous(true,  logOn);
    QCOMPARE(int(off.size()), 3);
    QCOMPARE(on.size(), off.size());
    for(size_t i=0; i<off.size(); i++)
    {
        // bit-identical: the diagnostics are output only
        QVERIFY2(memcmp(&off[i], &on[i], sizeof(Forces))==0, qPrintable(QString("point %1").arg(i)));
    }
    QVERIFY(logOff.find("Stall diagnostics")==std::string::npos);
    QVERIFY2(logOn.find("Stall diagnostics")!=std::string::npos, "no stall diagnostics summary in the task log");
}


void TestFlow5Lib::viscExtKeyValuesRoundTrip()
{
    ViscExtOptions opts;
    opts.m_bSweepCorrection  = true;
    opts.m_bCaptureBL        = true;
    opts.m_bTailWake         = true;
    opts.m_bStallDiagnostics = true;
    opts.m_LESPCrit          = 0.1234567;
    opts.m_bBodyBL           = true;
    opts.m_NcritBand         = ViscExtOptions::NcritBandDLR;
    opts.m_Tu_pct            = 0.0731;
    QVERIFY(opts.anyActive());

    ViscExtOptions read;
    std::string err;
    QVERIFY2(read.fromKeyValues(opts.toString(), err), err.c_str());
    QVERIFY2(read==opts, read.toString().c_str());

    // the default string reads back as the defaults
    ViscExtOptions defaults;
    QVERIFY(read.fromKeyValues(ViscExtOptions().toString(), err));
    QVERIFY(read==defaults);

    // an empty string changes nothing
    QVERIFY(opts.fromKeyValues("", err));
    QVERIFY(opts.m_bSweepCorrection);
}


void TestFlow5Lib::viscExtKeyValuesCommaLocale()
{
    // strtod follows LC_NUMERIC (QCoreApplication sets it from the environment on Unix): the option text must
    // still parse with '.' under a comma decimal locale
    std::string const previous = std::setlocale(LC_NUMERIC, nullptr);
    bool bComma = false;
    for(char const *name : {"de_DE.UTF-8", "de_DE.utf8", "sl_SI.UTF-8", "sl_SI.utf8", "fr_FR.UTF-8", "fr_FR.utf8"})
    {
        if(std::setlocale(LC_NUMERIC, name) && std::string(localeconv()->decimal_point)==",") {bComma = true; break;}
    }
    if(!bComma)
    {
        std::setlocale(LC_NUMERIC, previous.c_str());
        QSKIP("no comma decimal locale installed");
    }

    ViscExtOptions opts;
    std::string err;
    bool const bParsed = opts.fromKeyValues("lesp_crit=0.3,tu=0.07,bodybl_xtr=0.25", err);
    double const lesp = opts.m_LESPCrit;
    double const xtr  = opts.m_BodyBLXtr;
    ViscExtOptions read;
    std::string err2;
    opts.m_LESPCrit = 0.1234567;
    bool const bRound = read.fromKeyValues(opts.toString(), err2);
    double Tu = 0.0;
    std::string err3;
    bool const bTu = ncritband::parseTu("0.07", Tu, err3);
    std::setlocale(LC_NUMERIC, previous.c_str());

    QVERIFY2(bParsed, err.c_str());
    QCOMPARE(lesp, 0.3);
    QCOMPARE(xtr, 0.25);
    QCOMPARE(opts.m_Tu_pct, 0.07);
    QVERIFY2(bRound, err2.c_str());
    QVERIFY2(read==opts, read.toString().c_str());
    QVERIFY(bTu);
    QCOMPARE(Tu, 0.07);
}


void TestFlow5Lib::viscExtParsesEachKey_data()
{
    QTest::addColumn<QString>("text");
    QTest::addColumn<QString>("expected");  // toString() of the result, starting from the defaults
    QString const off = QString::fromStdString(ViscExtOptions().toString());
    QTest::newRow("sweep")          << "sweep=1"           << QString(off).replace("sweep=0", "sweep=1");
    QTest::newRow("diag")           << "diag=true"         << QString(off).replace("diag=0", "diag=1");
    QTest::newRow("bl")             << "bl=on"             << QString(off).replace(",bl=0", ",bl=1");  // not bodybl
    QTest::newRow("tailwake")       << " tailwake = 1 "    << QString(off).replace("tailwake=0", "tailwake=1");
    QTest::newRow("tailwake_apply") << "tailwake_apply=1"  << QString(off).replace("tailwake_apply=0", "tailwake_apply=1");
    QTest::newRow("bodybl")         << "bodybl=1,"         << QString(off).replace("bodybl=0", "bodybl=1");
    QTest::newRow("lesp_crit")      << "lesp_crit=0.35"    << QString(off).replace("lesp_crit=0.2", "lesp_crit=0.35");
    QTest::newRow("decamber")       << "decamber=0"        << off;
    QTest::newRow("ncrit_band")     << "ncrit_band=dlr"    << QString(off).replace("ncrit_band=off", "ncrit_band=dlr");
    QTest::newRow("tu preset")      << "tu=thermal"        << QString(off).replace("tu=0.1", "tu=0.5");
    QTest::newRow("tu value")       << "tu=0.07"           << QString(off).replace("tu=0.1", "tu=0.07");
    QTest::newRow("prop")           << "prop=1"            << QString(off).replace("prop=0", "prop=1");
    QTest::newRow("prop_forces")    << "prop_forces=1"     << QString(off).replace("prop_forces=0", "prop_forces=1");
    QTest::newRow("decamber 1")     << "decamber=1"        << QString(off).replace("decamber=0", "decamber=1");
    QTest::newRow("hysteresis")     << "hysteresis=1"      << QString(off).replace("hysteresis=0", "hysteresis=1");
    QTest::newRow("elastic")        << "elastic=1"         << QString(off).replace("elastic=0", "elastic=1");
    QTest::newRow("surrogate")      << "surrogate=1"       << QString(off).replace("surrogate=0", "surrogate=1");
    QTest::newRow("off")            << "sweep=1,sweep=0"   << off;
}


void TestFlow5Lib::viscExtParsesEachKey()
{
    QFETCH(QString, text);
    QFETCH(QString, expected);
    ViscExtOptions opts;
    std::string err;
    QVERIFY2(opts.fromKeyValues(text.toStdString(), err), err.c_str());
    QCOMPARE(QString::fromStdString(opts.toString()), expected);
}


void TestFlow5Lib::viscExtRefusals_data()
{
    QTest::addColumn<QString>("text");
    QTest::addColumn<QString>("inMessage");  // the message names the faulty key or value
    QTest::newRow("unknown key")     << "sweep=1,foo=1"   << "unknown key \"foo\"";
    QTest::newRow("bad bool")        << "sweep=yes"       << "\"yes\" for key \"sweep\"";
    QTest::newRow("no value")        << "diag"            << "\"diag\" is not of the form key=value";
    QTest::newRow("empty item")      << "sweep=1,,diag=1" << "empty item";
    QTest::newRow("bodybl_xtr high") << "bodybl_xtr=1.5"  << "key \"bodybl_xtr\"";
    QTest::newRow("bodybl_xtr neg")  << "bodybl_xtr=-0.1" << "key \"bodybl_xtr\"";
    QTest::newRow("lesp zero")       << "lesp_crit=0"     << "key \"lesp_crit\"";
    QTest::newRow("lesp negative")   << "lesp_crit=-0.1"  << "key \"lesp_crit\"";
    QTest::newRow("lesp nan")        << "lesp_crit=nan"   << "key \"lesp_crit\"";
    QTest::newRow("lesp text")       << "lesp_crit=0.2x"  << "key \"lesp_crit\"";
    QTest::newRow("decamber range")  << "decamber=2"      << "key \"decamber\"";
    QTest::newRow("hysteresis bool") << "hysteresis=2"    << "key \"hysteresis\"";
    QTest::newRow("decamber prop")   << "decamber=1,prop=1" << "cannot be combined with prop=1";
    QTest::newRow("decamber text")   << "decamber=a"      << "key \"decamber\"";
    QTest::newRow("ncrit_band")      << "ncrit_band=mack" << "key \"ncrit_band\"";
    QTest::newRow("tu zero")         << "tu=0"            << "key \"tu\"";
    QTest::newRow("tu negative")     << "tu=-0.1"         << "key \"tu\"";
    QTest::newRow("tu name")         << "tu=storm"        << "key \"tu\"";
    QTest::newRow("surrogate bool")  << "surrogate=2"     << "key \"surrogate\"";
}


void TestFlow5Lib::viscExtRefusals()
{
    QFETCH(QString, text);
    QFETCH(QString, inMessage);
    ViscExtOptions opts;
    opts.m_bBodyBL = true;
    ViscExtOptions const before = opts;
    std::string err;
    QVERIFY(!opts.fromKeyValues(text.toStdString(), err));
    QVERIFY2(QString::fromStdString(err).contains(inMessage), err.c_str());
    QVERIFY2(opts==before, "the options changed on error");
}


void TestFlow5Lib::viscExtTaskCopiesThePolarOptions()
{
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, "T1 polar");
    ViscExtOptions on;
    on.m_bSweepCorrection = true;
    pPolar->setViscExt(on);

    PlaneTask task;
    QVERIFY(!task.viscExt().anyActive());             // nothing before setObjects
    task.setObjects(pPlane, pPolar);
    LLTTask llt;
    llt.setObjects(pPlane, pPolar);
    pPolar->setViscExt(ViscExtOptions());              // a later change of the polar does not affect the tasks already set
    QVERIFY(task.viscExt()==on);
    QVERIFY(llt.viscExt()==on);

    task.setViscExt(ViscExtOptions());                 // explicit override after setObjects
    QVERIFY(!task.viscExt().anyActive());

    // the options are part of the polar's definition: copied with it
    pPolar->setViscExt(on);
    PlanePolar copy;
    copy.duplicateSpec(pPolar);
    QVERIFY(copy.viscExt()==on);
}


void TestFlow5Lib::viscExtOffLeavesStripResultsEmpty()
{
    // with the extensions off nothing is computed: no per-strip extension results, and the operating points are
    // those of upstream (the CLI test and the evidence runs compare the numbers with the previous version)
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);
    int nWOpps = 0;
    for(int i=0; i<Objects3d::nPOpps(); i++)
    {
        PlaneOpp const *pPOpp = Objects3d::POppAt(i);
        if(!pPolar->hasPOpp(pPOpp)) continue;
        for(int iw=0; iw<pPOpp->nWOpps(); iw++)
        {
            SpanDistribs const &sd = pPOpp->WOpp(iw).m_SpanDistrib;
            QVERIFY(sd.nStations()>0);
            QVERIFY(sd.m_Ext.isEmpty());
            nWOpps++;
        }
    }
    QVERIFY(nWOpps>0);

    // copies carry the extension results
    SpanDistribs sd;
    sd.resizeResults(4);
    sd.m_Ext.resize(4);
    sd.m_Ext.m_LESP[2] = 0.3;
    SpanDistribs copy = sd;
    QCOMPARE(copy.m_Ext.size(), 4);
    QCOMPARE(copy.m_Ext.m_LESP.at(2), 0.3);
}


void TestFlow5Lib::tailWakeModel()
{
    constexpr double CD = 0.01;          // profile drag coefficient of the strip
    constexpr double CHORD_M = 0.2;      // m
    double const theta = tailwake::momentumThickness(CD, CHORD_M);
    QVERIFY(std::abs(theta-0.001)<1.e-15);   // Cd c / 2

    // the momentum integral of the deficit profile recovers theta_inf, at several distances
    for(double dx : {0.1, 0.4, 1.0, 3.0})
    {
        double sigma = tailwake::wakeSigma(theta, dx);
        double sum = 0.0;
        int const N = 20000;
        double const zmax = 12.0*sigma;
        double const dz = 2.0*zmax/N;
        for(int i=0; i<N; i++)
        {
            double z = -zmax + (i+0.5)*dz;
            double ud = tailwake::deficit(theta, dx, z);
            sum += ud*(1.0-ud)*dz;
        }
        QVERIFY2(std::abs(sum-theta)<1.e-4*theta, qPrintable(QString("dx=%1 integral=%2 theta=%3").arg(dx).arg(sum).arg(theta)));
    }

    // eta = 1 far outside the wake, < 1 on the centreline, recovering monotonically with the distance
    double const dx0 = 0.5;
    QVERIFY(std::abs(tailwake::etaFromDeficit(tailwake::deficit(theta, dx0, 20.0*tailwake::wakeSigma(theta, dx0)))-1.0)<1.e-12);
    double previous = 0.0;
    for(double dx : {0.1, 0.2, 0.4, 0.8, 1.6, 3.2})
    {
        double eta = tailwake::etaFromDeficit(tailwake::deficit(theta, dx, 0.0));
        QVERIFY(eta<1.0);
        QVERIFY(eta>previous);           // closer to 1 the farther downstream
        previous = eta;
    }
    // before the trailing edge or without drag: no deficit
    QVERIFY(tailwake::deficit(theta, -0.1, 0.0)==0.0);
    QVERIFY(tailwake::deficit(0.0, 1.0, 0.0)==0.0);
}


namespace
{
    struct TailWakeRun
    {
        std::vector<double> CL, Cm, CD;
        std::vector<Vector3d> tailMi;    // moment of the elevator's pressure forces, N.m/q
        std::vector<double> tailEta;
    };

    TailWakeRun runWithTailWake(ViscExtOptions const &opts, double forcedEta)
    {
        tailwake::setForcedEta(forcedEta);
        PlaneXfl *pPlane = fixture::makePlane("Wake plane");
        PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG, opts);
        tailwake::setForcedEta(-1.0);

        TailWakeRun r;
        for(int i=0; i<Objects3d::nPOpps(); i++)
        {
            PlaneOpp const *pPOpp = Objects3d::POppAt(i);
            if(!pPolar->hasPOpp(pPOpp)) continue;
            AeroForces const &af = pPOpp->aeroForces();
            r.CL.push_back(af.CL());
            r.Cm.push_back(af.Cm());
            r.CD.push_back(af.CD());
            for(int iw=0; iw<pPOpp->nWOpps(); iw++)
            {
                if(!pPlane->wingAt(iw)->isElevator()) continue;
                r.tailMi.push_back(pPOpp->WOpp(iw).aeroForces().Mi());
                r.tailEta.push_back(tailwake::meanTailEta(*pPlane->wingAt(iw), pPOpp->WOpp(iw).m_SpanDistrib));
            }
        }
        return r;
    }
}


void TestFlow5Lib::tailWakeOffAndOutputOnlyLeaveResultsUnchanged()
{
    ViscExtOptions off;
    TailWakeRun a = runWithTailWake(off, -1.0);
    globals::deleteObjects();

    // output only, with a forced eta: strip eta_t is stored, the forces are bit-identical
    ViscExtOptions outputOnly;
    outputOnly.m_bTailWake = true;
    TailWakeRun b = runWithTailWake(outputOnly, 0.8);
    QCOMPARE(int(a.CL.size()), int(ALPHAS_DEG.size()));
    QCOMPARE(int(b.CL.size()), int(ALPHAS_DEG.size()));
    for(int i=0; i<int(a.CL.size()); i++)
    {
        QVERIFY(b.CL.at(i)==a.CL.at(i));
        QVERIFY(b.Cm.at(i)==a.Cm.at(i));
        QVERIFY(b.CD.at(i)==a.CD.at(i));
        QVERIFY(std::isnan(a.tailEta.at(i)));
        QVERIFY(std::abs(b.tailEta.at(i)-0.8)<1.e-12);
    }
}


void TestFlow5Lib::tailWakeApplyChangesTheTailMoment()
{
    ViscExtOptions off;
    TailWakeRun base = runWithTailWake(off, -1.0);
    globals::deleteObjects();

    // eta_t = 0.8 and 0.6 on every elevator strip, applied
    ViscExtOptions apply;
    apply.m_bTailWake = true;
    apply.m_bTailWakeApply = true;
    TailWakeRun e80 = runWithTailWake(apply, 0.8);
    globals::deleteObjects();
    TailWakeRun e60 = runWithTailWake(apply, 0.6);

    for(int i=0; i<int(base.Cm.size()); i++)
    {
        // The elevator moment about the CoG: M_y = (r x F)_y = r_z F_x - r_x F_z (body axes, x aft, z up). With the tail behind
        // the CoG (r_x > 0) a tail with negative lift (F_z < 0) gives M_y > 0 (nose up, Cm > 0): scaling the tail forces by
        // eta < 1 reduces this, so Cm decreases (the moment of the rest of the plane is unchanged), and for a tail with positive
        // lift (nose down contribution) Cm increases. In both cases dCm = (eta - 1) * Cm_tail.
        double const tailMy = base.tailMi.at(i).y;                         // N.m/q, nose up positive
        QVERIFY(std::abs(tailMy)>1.e-9);
        double const dCm80 = e80.Cm.at(i) - base.Cm.at(i);
        double const dCm60 = e60.Cm.at(i) - base.Cm.at(i);
        QVERIFY2(dCm80*tailMy<0.0, "Cm must move opposite to the tail's own moment when eta < 1");
        QVERIFY(dCm60*tailMy<0.0);
        QVERIFY(std::abs(dCm60)>std::abs(dCm80));
        QVERIFY2(std::abs(dCm60/dCm80-2.0)<0.05, "the change is linear in (eta - 1)");   // 0.4/0.2
        // the lift of the plane changes by (eta - 1) times the tail lift: opposite in sign to the tail lift, which has the
        // sign opposite to the tail's moment (tail behind the CoG)
        double const dCL80 = e80.CL.at(i) - base.CL.at(i);
        QVERIFY(dCL80*tailMy>0.0);
    }
}


void TestFlow5Lib::stripExtResizeAndFlags()
{
    StripExt ext;
    QVERIFY(ext.isEmpty());
    ext.resize(3);
    QCOMPARE(ext.size(), 3);
    QCOMPARE(int(ext.m_Sweep_deg.size()), 3);
    QCOMPARE(int(ext.m_ReNormal.size()), 3);
    QCOMPARE(int(ext.m_dClda2D.size()), 3);
    QCOMPARE(int(ext.m_LESP.size()), 3);
    QCOMPARE(int(ext.m_EtaT.size()), 3);
    ext.setFlag(1, StripExt::Clamped);
    ext.setFlag(1, StripExt::LEStall);
    QVERIFY(ext.hasFlag(1, StripExt::Clamped));
    QVERIFY(ext.hasFlag(1, StripExt::LEStall));
    QVERIFY(!ext.hasFlag(1, StripExt::StallCell));
    QVERIFY(!ext.hasFlag(0, StripExt::Clamped));
    QCOMPARE(ext.m_Flags.at(1), 5);
    ext.clear();
    QVERIFY(ext.isEmpty());
}


void TestFlow5Lib::sweepSectionIdentityAndKnownValues()
{
    // zero (or below 1e-6 rad) sweep: inactive, exact identity
    for(double sweep_deg : {0.0, 5.0e-7*180.0/PI})
    {
        sweepcorrection::SweepSection sec = sweepcorrection::makeSection(sweep_deg);
        QVERIFY(!sec.m_bActive);
        QCOMPARE(sec.normalRe(123456.789), 123456.789);
        QCOMPARE(sec.normalCl(0.731), 0.731);
        QCOMPARE(sec.normalAlpha(3.3, -1.2, -1.5), 3.3);
        QCOMPARE(sec.liftFromNormal(0.731), 0.731);
    }
    QVERIFY(!sweepcorrection::makeSection(std::nan("")).m_bActive);

    // 30 degrees, either sign: cos = sqrt(3)/2
    double const c = std::sqrt(3.0)/2.0;
    for(double sweep_deg : {30.0, -30.0})
    {
        sweepcorrection::SweepSection sec = sweepcorrection::makeSection(sweep_deg);
        QVERIFY(sec.m_bActive && !sec.m_bClamped);
        QVERIFY(std::fabs(sec.normalRe(200000.0) - 200000.0*c) < 1.0e-6);
        QVERIFY(std::fabs(sec.normalCl(0.6) - 0.6/(c*c)) < 1.0e-12);   // 0.8
        QVERIFY(std::fabs(sec.liftFromNormal(sec.normalCl(0.6)) - 0.6) < 1.0e-12);
        QVERIFY(std::fabs(sec.normalAlpha(4.0, -2.0, -2.5) - (-2.5 + 6.0/c)) < 1.0e-12);
        // linear range: swept inviscid slope 2 pi cos(L), the correction is the identity on the lift coefficient
        double Cl = 0.5;
        double alphaN = sec.normalAlpha(-2.0 + sec.angleFromLift_deg(Cl), -2.0, -2.0);
        double ClN = 2.0*PI*(alphaN+2.0)*PI/180.0;
        QVERIFY(std::fabs(sec.liftFromNormal(ClN) - Cl) < 1.0e-12);
    }
}


void TestFlow5Lib::sweepClampIsFlagged()
{
    sweepcorrection::SweepSection sec = sweepcorrection::makeSection(75.0);
    QVERIFY(sec.m_bActive && sec.m_bClamped);
    QCOMPARE(sec.m_Sweep_deg, sweepcorrection::MAX_SWEEP_DEG);
    QVERIFY(std::fabs(sec.m_CosL - 0.5) < 1.0e-12);
    QVERIFY(!sec.clampMessage(75.0).empty());
    QCOMPARE(sweepcorrection::makeSection(-75.0).m_Sweep_deg, -sweepcorrection::MAX_SWEEP_DEG);
    QVERIFY(!sweepcorrection::makeSection(59.0).m_bClamped);

    StripExt ext;
    ext.resize(2);
    sweepcorrection::fillStripExt(ext, 1, sec, 100000.0);
    QVERIFY(ext.hasFlag(1, StripExt::SweepCorrected) && ext.hasFlag(1, StripExt::Clamped));
    QVERIFY(std::fabs(ext.m_ReNormal.at(1)-50000.0) < 1.0e-9);
    QVERIFY(ext.m_Flags.at(0)==0);
}


void TestFlow5Lib::sweepAngleOfSurfaceStrips()
{
    PlaneXfl *pPlane = fixture::makePlane("Sweep plane");
    WingXfl *pWing = pPlane->wing(0);
    QVERIFY(pWing->nSurfaces()>0);
    for(int js=0; js<pWing->nSurfaces(); js++)
    {
        Surface const &surf = pWing->surface(js);
        // the c/4 line of a surface is straight: all its strips have the sweep of the line between the c/4 points of its sides
        Vector3d c4A = surf.LA()*0.75 + surf.TA()*0.25;
        Vector3d c4B = surf.LB()*0.75 + surf.TB()*0.25;
        double expected = sweepcorrection::sweepBetween_deg(c4A, c4B);
        for(int k=0; k<surf.NYPanels(); k++)
        {
            double sweep = sweepcorrection::stripSweep_deg(surf, k);
            QVERIFY(std::isfinite(sweep));
            QVERIFY2(std::fabs(std::fabs(sweep)-std::fabs(expected))<1.0e-3, qPrintable(QString("surface %1 strip %2: %3 vs %4").arg(js).arg(k).arg(sweep).arg(expected)));
        }
    }

    // known geometry: dx = tan(30 deg) * span, span measured in the y-z plane (dihedral does not count)
    double span = std::hypot(1.0, 0.5);
    QVERIFY(std::fabs(sweepcorrection::sweepBetween_deg(Vector3d(0,0,0), Vector3d(std::tan(PI/6.0)*span, 1.0, 0.5)) - 30.0) < 1.0e-9);
    QVERIFY(std::fabs(sweepcorrection::sweepBetween_deg(Vector3d(0,0,0), Vector3d(-0.1, 1.0, 0.0)) + std::atan(0.1)*180.0/PI) < 1.0e-9); // forward sweep < 0
}


void TestFlow5Lib::sweepAngleOfLLTStations()
{
    // stations y = cos(k pi/N) b/2, c/4 line swept 30 deg aft on both sides: leading edge x = tan(30) |y| - c/4
    int const N = 10;
    double const b = 2.0, chord = 0.2;
    std::vector<double> y(N+1), c(N+1, chord), off(N+1);
    for(int k=0; k<=N; k++)
    {
        y[k] = b/2.0*std::cos(k*PI/N);
        off[k] = std::tan(PI/6.0)*std::fabs(y[k]) - 0.25*chord;
    }
    for(int k : {1, 2, 3, 7, 8, 9})
        QVERIFY2(std::fabs(sweepcorrection::lltSweep_deg(y, c, off, k)-30.0)<1.0e-9, qPrintable(QString::number(k)));
    std::vector<double> off0(N+1, 0.0);
    std::vector<double> c0(N+1, 0.0);
    QCOMPARE(sweepcorrection::lltSweep_deg(y, c0, off0, 2), 0.0);
}


void TestFlow5Lib::stripBLFindBubble()
{
    // synthetic Cf: laminar, separated from x=0.45 to 0.625 (linear crossings), transition at 0.55
    std::vector<double> const x  = {0.0, 0.1, 0.2, 0.4, 0.5, 0.6, 0.7, 0.9, 1.0};
    std::vector<double> const cf = {0.01, 0.004, 0.002, 0.001, -0.001, -0.001, 0.003, 0.002, 0.001};
    double xSep=0, xReat=0;
    stripbl::findBubble(x, cf, 0.55, xSep, xReat);
    QVERIFY(std::abs(xSep-0.45)<1.0e-12);
    QVERIFY(std::abs(xReat-0.625)<1.0e-12);

    // transition upstream of the reversed flow: a turbulent separation, not a laminar bubble
    stripbl::findBubble(x, cf, 0.3, xSep, xReat);
    QCOMPARE(xSep, -1.0);
    QCOMPARE(xReat, -1.0);

    // separated to the trailing edge: no reattachment
    std::vector<double> const cfOpen = {0.01, 0.004, 0.002, 0.001, -0.001, -0.001, -0.002, -0.001, -0.001};
    stripbl::findBubble(x, cfOpen, 1.0, xSep, xReat);
    QVERIFY(std::abs(xSep-0.45)<1.0e-12);
    QCOMPARE(xReat, -1.0);

    // attached
    std::vector<double> const cfAtt(x.size(), 0.002);
    stripbl::findBubble(x, cfAtt, 0.5, xSep, xReat);
    QCOMPARE(xSep, -1.0);
    QCOMPARE(xReat, -1.0);

    // empty arrays
    stripbl::findBubble({}, {}, 0.5, xSep, xReat);
    QCOMPARE(xSep, -1.0);
}


void TestFlow5Lib::stripBLBlend()
{
    StripBL a, b;
    a.bCaptured = b.bCaptured = true;
    a.xTop = {0.0, 0.5, 1.0};
    b.xTop = {0.0, 0.3, 0.6, 1.0};
    a.xTrTop = 0.6; b.xTrTop = 0.4;
    a.xSepTop = 0.5; a.xReatTop = 0.7;
    b.xSepTop = -1;  b.xReatTop = -1;
    a.thetaTE = 0.004; b.thetaTE = 0.006;

    StripBL bl = stripbl::blend(a, b, 0.25);
    QVERIFY(bl.bCaptured);
    QCOMPARE(bl.xTop.size(), a.xTop.size());   // nearer foil's arrays
    QVERIFY(std::abs(bl.xTrTop-0.55)<1.0e-12);
    QVERIFY(std::abs(bl.thetaTE-0.0045)<1.0e-12);
    QCOMPARE(bl.xSepTop, 0.5);                 // exists for A only: from the nearer foil
    QVERIFY(std::abs(bl.bubbleLengthTop()-0.2)<1.0e-12);

    bl = stripbl::blend(a, b, 0.75);
    QCOMPARE(bl.xTop.size(), b.xTop.size());
    QCOMPARE(bl.xSepTop, -1.0);
    QCOMPARE(bl.bubbleLengthTop(), -1.0);

    b.bCaptured = false;
    QVERIFY(!stripbl::blend(a, b, 0.1).bCaptured);
}


void TestFlow5Lib::blCaptureOnTheFly()
{
    // a T1 viscous polar with XFoil on the fly, run with the BL capture off and on: same results, and with the
    // capture on every captured strip has a plausible boundary layer
    PlaneXfl *pPlane = fixture::makePlane("BL plane");
    std::vector<double> const alphas = {4.0};   // deg

    auto runOTF = [pPlane, &alphas](std::string const &name, bool bCapture) -> PlaneOpp const*
    {
        PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, name);
        pPolar->setVelocity(10.0);              // m/s; Re about 1.5e5 on the main wing
        pPolar->setViscous(true);
        pPolar->setViscOnTheFly(true);
        ViscExtOptions opts;
        opts.m_bCaptureBL = bCapture;
        pPolar->setViscExt(opts);
        PlaneTask task;
        task.setKeepOpps(true);
        task.setObjects(pPlane, pPolar);
        task.setOppList(alphas);
        task.run();
        for(int i=0; i<Objects3d::nPOpps(); i++)
            if(pPolar->hasPOpp(Objects3d::POppAt(i))) return Objects3d::POppAt(i);
        return nullptr;
    };

    PlaneOpp const *pOff = runOTF("OTF off", false);
    PlaneOpp const *pOn  = runOTF("OTF on", true);
    QVERIFY2(pOff && pOn, "the OTF point did not converge");

    // option off identity: the capture only reads the BL
    QCOMPARE(pOn->aeroForces().CL(), pOff->aeroForces().CL());
    QCOMPARE(pOn->aeroForces().CD(), pOff->aeroForces().CD());
    QCOMPARE(pOn->nWOpps(), pOff->nWOpps());

    constexpr double H_MIN = 1.3;   // turbulent flat plate H about 1.4; separated laminar flow up to about 10
    constexpr double H_MAX = 10.0;
    constexpr double X_TOL = 1.0e-6;  // XFoil's x/c at the TE is 1 within round-off (seen: 1+1.5e-8)
    int nCaptured = 0, nStrips = 0;
    for(int iw=0; iw<pOn->nWOpps(); iw++)
    {
        SpanDistribs const &sdOff = pOff->WOpp(iw).m_SpanDistrib;
        SpanDistribs const &sd = pOn->WOpp(iw).m_SpanDistrib;
        QVERIFY(sdOff.m_Ext.isEmpty());
        QCOMPARE(sd.m_Ext.size(), sd.nStations());
        QVERIFY(sd.m_PCd==sdOff.m_PCd);
        QVERIFY(sd.m_XTrTop==sdOff.m_XTrTop);
        nStrips += sd.nStations();
        for(int m=0; m<sd.nStations(); m++)
        {
            if(!sd.m_Ext.hasFlag(m, StripExt::BLCaptured)) continue;
            nCaptured++;
            StripBL const &bl = sd.m_Ext.m_BL.at(m);
            QVERIFY(bl.bCaptured);
            QVERIFY(bl.xTop.size()>10 && bl.xBot.size()>10);
            QCOMPARE(bl.cfTop.size(), bl.xTop.size());
            QCOMPARE(bl.hBot.size(), bl.xBot.size());
            QVERIFY2(bl.xTrTop>=0.0 && bl.xTrTop<=1.0+X_TOL, qPrintable(QString("wing %1 strip %2 xTrTop=%3").arg(iw).arg(m).arg(bl.xTrTop, 0, 'g', 17)));
            QVERIFY2(bl.xTrBot>=0.0 && bl.xTrBot<=1.0+X_TOL, qPrintable(QString("wing %1 strip %2 xTrBot=%3 xBot.back=%4").arg(iw).arg(m).arg(bl.xTrBot, 0, 'g', 17).arg(bl.xBot.back(), 0, 'g', 17)));
            QVERIFY(std::abs(bl.xTrTop-sd.m_XTrTop.at(m))<1.0e-9);   // blended as the strip's transition
            QVERIFY(bl.thetaTE>0.0);
            QVERIFY2(bl.hTE>H_MIN && bl.hTE<H_MAX, qPrintable(QString::number(bl.hTE)));
            // downstream of the first stations near the stagnation point, H is within the physical range
            for(size_t k=bl.hTop.size()/4; k<bl.hTop.size(); k++)
                QVERIFY2(bl.hTop.at(k)>H_MIN*0.9 && bl.hTop.at(k)<H_MAX*1.5,
                         qPrintable(QString("H=%1 at x=%2").arg(bl.hTop.at(k)).arg(bl.xTop.at(k))));
            // the bubble is consistent with the sign of Cf: reversed flow at the station at the bubble's middle
            if(bl.xSepTop>=0.0)
            {
                QVERIFY(bl.xSepTop<=bl.xTrTop+0.05);
                if(bl.xReatTop>=0.0)
                {
                    QVERIFY(bl.xReatTop>bl.xSepTop);
                    double const xmid = 0.5*(bl.xSepTop+bl.xReatTop);
                    for(size_t k=1; k<bl.xTop.size(); k++)
                    {
                        if(bl.xTop.at(k-1)<=xmid && bl.xTop.at(k)>=xmid)
                            QVERIFY(bl.cfTop.at(k-1)<0.0 || bl.cfTop.at(k)<0.0);
                    }
                }
            }
            else
            {
                QCOMPARE(bl.xReatTop, -1.0);
            }
        }
    }
    qDebug("BL captured on %d of %d strips", nCaptured, nStrips);
    QVERIFY(nCaptured>0);
}


void TestFlow5Lib::ncritBandCorrelations()
{
    // known values, computed by hand: log10(0.07) = -1.15490, ln(0.0007) = -7.26443
    constexpr double TOL = 0.005;  // the values are checked to 2 decimals
    QVERIFY(std::abs(ncritband::ncritDLR1(0.07)-9.267)<TOL);    // 2.13 + 6.18*1.15490
    QVERIFY(std::abs(ncritband::ncritDLR2(0.07)-12.137)<TOL);   // 5    + 6.18*1.15490
    QVERIFY(std::abs(ncritband::ncritMack(0.0007)-9.005)<TOL);  // -8.43 + 2.4*7.26443
    // Tu of 1 %: log10 = 0, the leading constants
    QVERIFY(std::abs(ncritband::ncritDLR1(1.0)-2.13)<1.e-12);
    QVERIFY(std::abs(ncritband::ncritDLR2(1.0)-5.0)<1.e-12);

    // the band: DLR values, nominal unchanged, Mack with Tu converted from percent to a fraction
    ncritband::Band band;
    std::string err;
    QVERIFY2(ncritband::computeBand(0.07, 9.0, band, err), err.c_str());
    QVERIFY(std::abs(band.m_Low-9.267)<TOL);
    QVERIFY(std::abs(band.m_High-12.137)<TOL);
    QCOMPARE(band.m_Nominal, 9.0);
    QVERIFY(std::abs(band.m_Mack-9.005)<TOL);
    QVERIFY(!band.m_bClamped);
    QVERIFY(band.m_Message.empty());
}


void TestFlow5Lib::ncritBandPresetsAndParsing()
{
    std::vector<std::pair<std::string, double>> const expected = {{"tunnel", 0.05}, {"calm", 0.1}, {"thermal", 0.5}, {"propwash", 2.0}};
    QVERIFY(ncritband::tuPresets()==expected);

    double Tu_pct = 0.0;
    std::string err;
    for(auto const &[name, value] : expected)
    {
        QVERIFY2(ncritband::parseTu(name, Tu_pct, err), err.c_str());
        QCOMPARE(Tu_pct, value);
        QCOMPARE(ncritband::presetName(value), name);
    }
    QVERIFY(ncritband::parseTu("0.25", Tu_pct, err));
    QCOMPARE(Tu_pct, 0.25);
    QVERIFY(ncritband::presetName(0.25).empty());
    for(std::string const bad : {"", "0", "-1", "nan", "inf", "0.1%", "Calm"})
    {
        QVERIFY2(!ncritband::parseTu(bad, Tu_pct, err), bad.c_str());
        QVERIFY(!err.empty());
    }

    // calm air: Ncrit 8.31 to 11.18
    ncritband::Band band;
    QVERIFY(ncritband::computeBand(0.1, 9.0, band, err));
    QVERIFY(std::abs(band.m_Low-8.31)<1.e-9);
    QVERIFY(std::abs(band.m_High-11.18)<1.e-9);
}


void TestFlow5Lib::ncritBandClampingAndPolarCopy()
{
    std::string err;
    ncritband::Band band;

    // propeller wash, 2 %: Ncrit1 = 2.13 - 6.18*0.30103 = 0.27 < NCRIT_MIN, clamped; Ncrit2 = 3.14 is not
    QVERIFY(ncritband::computeBand(2.0, 9.0, band, err));
    QVERIFY(band.m_bClamped);
    QCOMPARE(band.m_Low, ncritband::NCRIT_MIN);
    QVERIFY(std::abs(band.m_High-3.1396)<1.e-3);
    QVERIFY(band.m_Message.find("clamped")!=std::string::npos);

    // very quiet, 0.005 %: both above NCRIT_MAX (16.35, 19.22), clamped
    QVERIFY(ncritband::computeBand(0.005, 9.0, band, err));
    QVERIFY(band.m_bClamped);
    QCOMPARE(band.m_Low, ncritband::NCRIT_MAX);
    QCOMPARE(band.m_High, ncritband::NCRIT_MAX);

    // invalid turbulence levels
    for(double bad : {0.0, -0.1, std::nan(""), std::numeric_limits<double>::infinity()})
    {
        QVERIFY(!ncritband::computeBand(bad, 9.0, band, err));
        QVERIFY(!err.empty());
    }

    // the band polar: a copy of the definition at another Ncrit; the source is unchanged
    PlaneXfl *pPlane = fixture::makePlane("Band plane");
    PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, "T1 polar");
    pPolar->setVelocity(12.5); // m/s
    pPolar->setNCrit(9.0);

    QVERIFY(!ncritband::isApplicable(*pPolar, err));   // inviscid
    QVERIFY(err.find("inviscid")!=std::string::npos);
    pPolar->setViscous(true);
    pPolar->setViscInterpolated(true);
    QVERIFY(!ncritband::isApplicable(*pPolar, err));   // the interpolated lookup ignores Ncrit
    QVERIFY(err.find("on-the-fly")!=std::string::npos);
    pPolar->setViscOnTheFly(true);
    QVERIFY2(ncritband::isApplicable(*pPolar, err), err.c_str());

    QCOMPARE(ncritband::bandPolarName("T1 polar", 8.3119), std::string("T1 polar Ncrit=8.31"));
    std::unique_ptr<PlanePolar> pBand = ncritband::makeBandPolar(*pPolar, 8.3119);
    QCOMPARE(pBand->name(), std::string("T1 polar Ncrit=8.31"));
    QCOMPARE(pBand->planeName(), pPolar->planeName());
    QCOMPARE(pBand->NCrit(), 8.3119);
    QCOMPARE(pBand->velocity(), 12.5);
    QCOMPARE(pBand->type(), pPolar->type());
    QVERIFY(pBand->isViscOnTheFly());
    QCOMPARE(pBand->dataSize(), 0);
    QCOMPARE(pPolar->NCrit(), 9.0);
    QCOMPARE(pPolar->name(), std::string("T1 polar"));
    globals::deleteObjects();
}


namespace
{
    /** UV-sphere-like mesh of a prolate spheroid of semi-axes a (along x) and b, in m; nTheta rings along x, nPhi around */
    std::vector<BodyTriangle> spheroidMesh(double a, double b, int nTheta, int nPhi)
    {
        std::vector<BodyTriangle> tris;
        auto pt = [&](int i, int j, double &x, double &y, double &z)
        {
            double const th = PI*double(i)/double(nTheta), ph = 2.0*PI*double(j)/double(nPhi);
            x = -a*std::cos(th);
            y = b*std::sin(th)*std::cos(ph);
            z = b*std::sin(th)*std::sin(ph);
        };
        for(int i=0; i<nTheta; i++)
            for(int j=0; j<nPhi; j++)
            {
                double p[4][3];
                pt(i, j, p[0][0], p[0][1], p[0][2]);
                pt(i+1, j, p[1][0], p[1][1], p[1][2]);
                pt(i+1, j+1, p[2][0], p[2][1], p[2][2]);
                pt(i, j+1, p[3][0], p[3][1], p[3][2]);
                int const idx[2][3] = {{0,1,2},{0,2,3}};
                for(auto const &q : idx)
                {
                    BodyTriangle bt;
                    for(int k=0; k<3; k++) {bt.x[k]=p[q[k]][0]; bt.y[k]=p[q[k]][1]; bt.z[k]=p[q[k]][2]; bt.cp[k]=0.0;}
                    tris.push_back(bt);
                }
            }
        return tris;
    }

    /** x, r, Ue/V of a constant-radius cylinder of length L (a flat plate for r >> delta), n stations from the leading edge */
    void plateInput(double L, double R, int n, std::vector<double> &x, std::vector<double> &r, std::vector<double> &ue)
    {
        x.resize(n); r.assign(n, R); ue.assign(n, 1.0);
        for(int i=0; i<n; i++) x[i] = L*double(i)/double(n-1);
    }
}


void TestFlow5Lib::bodyBLSliceEllipsoid()
{
    double const a=1.5, b=0.25;    // m
    BodySections secs;
    QVERIFY(BodyBL::sliceBody(spheroidMesh(a, b, 60, 48), 40, false, secs));
    QCOMPARE(secs.m_xMin_m, -a);
    QCOMPARE(secs.m_xMax_m, a);
    int const mid = int(secs.m_x_m.size())/2;
    QVERIFY(std::fabs(secs.m_x_m[mid])<1.e-9);
    // polygon with 48 sides inscribed in the circle: area and perimeter 0.7 % low at most
    QVERIFY(std::fabs(secs.m_Area_m2[mid]/(PI*b*b)-1.0) < 0.01);
    QVERIFY(std::fabs(secs.m_Perimeter_m[mid]/(2.0*PI*b)-1.0) < 0.01);
    // radius b sqrt(1-(x/a)^2); the two slices next to the tips are excluded: the mesh is coarse there
    for(size_t i=1; i+1<secs.m_x_m.size(); i++)
    {
        double const rr = b*std::sqrt(1.0-std::pow(secs.m_x_m[i]/a, 2));
        QVERIFY2(std::fabs(secs.m_Perimeter_m[i]/(2.0*PI*rr)-1.0) < 0.02, qPrintable(QString("slice %1").arg(i)));
    }
    QVERIFY(!BodyBL::sliceBody({}, 10, false, secs));
}


void TestFlow5Lib::bodyBLFlatPlateLaminar()
{
    // flat-plate limit: constant radius R >> boundary layer thickness, Ue = V; laminar Cf = 0.664/sqrt(Re_x) (Blasius)
    double const L=1.0, R=1.0, V=3.0, nu=1.e-5;    // m, m, m/s, m2/s -> Re_L = 3e5
    std::vector<double> x, r, ue;
    plateInput(L, R, 400, x, r, ue);
    BodyBLResult res;
    QVERIFY2(BodyBL::solve(x, r, ue, V, nu, 1.0, res), res.m_Log.c_str());   // transition forced at the end: laminar over the body
    for(double xl : {0.1, 0.3, 0.5, 0.8})
    {
        int const i = int(std::lround(xl*399));
        double const Rex = V*x[i]/nu;
        double const blasius = 0.664/std::sqrt(Rex);
        QVERIFY2(std::fabs(res.m_Cf[i]/blasius-1.0) < 0.02, qPrintable(QString("x/L=%1 Cf=%2 Blasius=%3").arg(xl).arg(res.m_Cf[i]).arg(blasius)));
    }
}


void TestFlow5Lib::bodyBLFlatPlateTurbulent()
{
    // turbulent flat plate, Re_L = 1e7: local cf = 0.0592 Re_x^-0.2 (White, Viscous Fluid Flow, sect. 6.4, valid 5e5 < Re_x < 1e7)
    double const L=1.0, R=1.0, V=100.0, nu=1.e-5;    // Re_L = 1e7
    std::vector<double> x, r, ue;
    plateInput(L, R, 400, x, r, ue);
    BodyBLResult res;
    QVERIFY2(BodyBL::solve(x, r, ue, V, nu, 0.01, res), res.m_Log.c_str());
    QVERIFY(res.m_bTransition);
    QVERIFY(res.m_bForcedTransition);
    for(double xl : {0.3, 0.5, 0.8})
    {
        int const i = int(std::lround(xl*399));
        double const Rex = V*x[i]/nu;
        double const ref = 0.0592*std::pow(Rex, -0.2);
        QVERIFY2(std::fabs(res.m_Cf[i]/ref-1.0) < 0.10, qPrintable(QString("x/L=%1 Cf=%2 ref=%3").arg(xl).arg(res.m_Cf[i]).arg(ref)));
        QVERIFY(res.m_H[i]>1.2 && res.m_H[i]<1.6);
    }
}


void TestFlow5Lib::bodyBLSpheroidDragIsPlausible()
{
    // prolate spheroid, fineness l/d = 5, Re_L = 1.5e7, Ue = V (no panel Cp); Michel and forced-turbulent
    // plausibility: Hoerner, Fluid-Dynamic Drag (1965), ch. 6: CD_frontal = Cf [1 + 1.5 (d/l)^1.5 + 7 (d/l)^3] Swet/Sfront,
    // with Cf the flat-plate turbulent value; the Michel run is partly laminar and below it; ASSUMPTION: chapter and coefficients quoted from memory
    double const a=2.5, b=0.5, V=30.0, nu=1.e-5;   // l = 5 m, d = 1 m; Re_L = V l/nu = 1.5e7
    double const L = 2.0*a;
    BodyBLResult res;
    QVERIFY2(BodyBL::solveFromMesh(spheroidMesh(a, b, 90, 36), false, V, nu, 0.0, res), res.m_Log.c_str());
    QVERIFY(res.m_bValid);
    double const Re = V*L/nu;
    double const Cf = 0.455/std::pow(std::log10(Re), 2.58);      // Prandtl-Schlichting, fully turbulent, White eq. 6-?
    double const dl = 2.0*b/L;
    double const Sfront = PI*b*b;
    double const Swet = res.m_WettedArea_m2;
    double const hoerner = Cf*(1.0+1.5*std::pow(dl,1.5)+7.0*std::pow(dl,3))*Swet/Sfront;   // CD on frontal area
    double const cdNatural = res.m_DragOverQ_m2/Sfront;
    QVERIFY(res.m_XTrOverL>0.0 && res.m_XTrOverL<1.0);
    QVERIFY(res.m_FrictionOverQ_m2>0.0);
    // Squire-Young drag and the integrated skin friction agree for Ue = V (no form drag from the pressure) within 5 %
    QVERIFY2(std::fabs(res.m_FrictionOverQ_m2/res.m_DragOverQ_m2-1.0)<0.05, qPrintable(res.m_Log.c_str()));

    // transition forced near the nose = fully turbulent body, the case Hoerner's estimate refers to
    BodyBLResult turb;
    QVERIFY2(BodyBL::solveFromMesh(spheroidMesh(a, b, 90, 36), false, V, nu, 0.02, turb), turb.m_Log.c_str());
    double const cd = turb.m_DragOverQ_m2/Sfront;
    QVERIFY2(cd>0.6*hoerner && cd<1.2*hoerner, qPrintable(QString("CD_frontal bodyBL=%1 Hoerner=%2 (Re=%3)").arg(cd).arg(hoerner).arg(Re)));
    QVERIFY2(cdNatural<cd, "laminar run must have less drag than the fully turbulent one");
    qInfo("spheroid l/d=5 Re=%.3g: CD_front turbulent=%.4f natural=%.4f Hoerner=%.4f x_tr/L=%.3f Swet=%.3f", Re, cd, cdNatural, hoerner, res.m_XTrOverL, Swet);
}


void TestFlow5Lib::bodyBLRefusesBadInput()
{
    std::vector<double> x, r, ue;
    plateInput(1.0, 1.0, 50, x, r, ue);
    BodyBLResult res;
    QVERIFY(!BodyBL::solve(x, r, ue, 0.0, 1.e-5, 0.0, res));
    QVERIFY(res.m_Log.find("invalid V")!=std::string::npos);
    QVERIFY(!BodyBL::solve(x, r, ue, 10.0, 1.e-5, 1.5, res));
    QVERIFY(res.m_Log.find("forced transition")!=std::string::npos);
    r[10] = std::nan("");
    QVERIFY(!BodyBL::solve(x, r, ue, 10.0, 1.e-5, 0.0, res));
    QVERIFY(res.m_Log.find("station 10")!=std::string::npos);
    QVERIFY(!res.m_bValid);
}


void TestFlow5Lib::bodyBLOffByDefault()
{
    // option off: no body BL result on the operating points and the fuselage drag is that of upstream (flat plate)
    PlaneXfl *pPlane = fixture::makePlane("Test plane");
    PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);
    QVERIFY(!pPolar->viscExt().m_bBodyBL);
    QCOMPARE(pPolar->viscExt().m_BodyBLXtr, 0.0);
    int n = 0;
    for(int i=0; i<Objects3d::nPOpps(); i++)
    {
        PlaneOpp const *pPOpp = Objects3d::POppAt(i);
        if(!pPolar->hasPOpp(pPOpp)) continue;
        QVERIFY(!pPOpp->m_BodyBL.m_bValid);
        n++;
    }
    QVERIFY(n>0);
}

void TestFlow5Lib::bodyBLUeFallback()
{
    // panel Cp used when plausible; Ue = V for the whole body when too many stations exceed the Ue/V ceiling
    double const a=2.5, b=0.5, V=30.0, nu=1.e-5;   // m, m, m/s, m2/s
    std::vector<BodyTriangle> tris = spheroidMesh(a, b, 60, 24);
    for(BodyTriangle &t : tris) for(int k=0; k<3; k++) t.cp[k] = -0.1;   // Ue/V = 1.05
    BodyBLResult ok;
    QVERIFY2(BodyBL::solveFromMesh(tris, true, V, nu, 0.0, ok), ok.m_Log.c_str());
    QVERIFY(ok.m_bEdgeVelocityFromCp);
    QVERIFY(!ok.m_bUeFallback);

    for(BodyTriangle &t : tris) for(int k=0; k<3; k++) t.cp[k] = -2.0;   // Ue/V = 1.73 > ceiling everywhere
    BodyBLResult bad;
    QVERIFY2(BodyBL::solveFromMesh(tris, true, V, nu, 0.0, bad), bad.m_Log.c_str());
    QVERIFY(!bad.m_bEdgeVelocityFromCp);
    QVERIFY(bad.m_bUeFallback);
    QVERIFY2(bad.m_Log.find("panel Cp unreliable at")!=std::string::npos && bad.m_Log.find("using Ue = V")!=std::string::npos, bad.m_Log.c_str());
    for(size_t i=4; i<bad.m_UeOverV.size(); i++) QVERIFY(std::fabs(bad.m_UeOverV[i]-1.0)<1.e-12);   // the nose stations are smoothed with the stagnation point

    // the fallback result equals the result without Cp
    BodyBLResult noCp;
    QVERIFY(BodyBL::solveFromMesh(tris, false, V, nu, 0.0, noCp));
    QVERIFY(std::fabs(bad.m_DragOverQ_m2/noCp.m_DragOverQ_m2-1.0)<1.e-12);
}


void TestFlow5Lib::bodyBLInTask()
{
    // a plane with a fuselage, viscous T1 polar (XFoil on the fly), fuselage drag on: flat plate vs body boundary layer
    struct Run {double fuseDrag_m2; BodyBLResult bl;};
    std::vector<Run> runs;
    for(int bodyBL=0; bodyBL<2; bodyBL++)
    {
        globals::deleteObjects();
        PlaneXfl *pPlane = fixture::makePlane("Fuse plane");
        Fuse *pFuse = pPlane->setFuse(true, Fuse::FlatFace);
        QVERIFY(pFuse!=nullptr);
        static_cast<FuseXfl*>(pFuse)->makeDefaultFuse();
        pFuse->makeFuseGeometry();   // wetted area and maximum section dimensions, for the flat-plate drag
        pPlane->setFusePos(0, -0.8, 0.0, 0.0);
        pPlane->makePlane(false, false, true);
        PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, "T1 viscous");
        pPolar->setVelocity(15.0);   // m/s
        pPolar->setViscous(true);
        pPolar->setViscOnTheFly(true);
        pPolar->setIncludeFuseDrag(true);
        pPolar->setFuseDragMethod(PlanePolar::KARMANSCHOENHERR);
        ViscExtOptions opts;
        opts.m_bBodyBL = (bodyBL==1);
        pPolar->setViscExt(opts);
        PlaneTask task;
        task.setKeepOpps(true);
        task.setObjects(pPlane, pPolar);
        task.setOppList({0.0, 4.0});
        task.run();
        QVERIFY2(pPolar->dataSize()==2, qPrintable(QString("points: %1").arg(pPolar->dataSize())));
        for(int i=0; i<Objects3d::nPOpps(); i++)
        {
            PlaneOpp const *pPOpp = Objects3d::POppAt(i);
            if(!pPolar->hasPOpp(pPOpp)) continue;
            Run r;
            r.fuseDrag_m2 = pPolar->aeroForce(pPOpp->alpha()>2.0 ? 1 : 0).fuseDrag();
            r.bl = pPOpp->m_BodyBL;
            runs.push_back(r);
            qInfo("bodybl=%d alpha=%.0f: fuse D/q=%.5f m2 valid=%d x_tr/L=%.3f flat plate=%.5f Ue from Cp=%d fallback=%d", bodyBL, pPOpp->alpha(), r.fuseDrag_m2,
                  int(r.bl.m_bValid), r.bl.m_XTrOverL, r.bl.m_FlatPlateOverQ_m2, int(r.bl.m_bEdgeVelocityFromCp), int(r.bl.m_bUeFallback));
            if(bodyBL==1) qInfo("%s", r.bl.m_Log.c_str());
        }
        globals::deleteObjects();
    }
    QCOMPARE(int(runs.size()), 4);
    QVERIFY(!runs[0].bl.m_bValid);
    QVERIFY(runs[2].bl.m_bValid);
    QVERIFY(runs[2].bl.m_bEdgeVelocityFromCp || runs[2].bl.m_bUeFallback);
    QVERIFY(runs[0].fuseDrag_m2>0.0);
    // the flat-plate value reported by the body BL run is the value of the run without it
    QVERIFY(std::fabs(runs[2].bl.m_FlatPlateOverQ_m2/runs[0].fuseDrag_m2-1.0)<1.e-9);
    QVERIFY(std::fabs(runs[2].fuseDrag_m2/runs[2].bl.m_DragOverQ_m2-1.0)<1.e-9);
}


namespace
{
    /** A uniform half wing of nStrips strips over [0, L], loaded uniformly */
    wingbeam::HalfSpanLoads uniformHalfSpan(double L_m, int nStrips, double torquePerSpan_Nm_m, double forcePerSpan_N_m)
    {
        wingbeam::HalfSpanLoads loads;
        double const dy = L_m/double(nStrips);
        for(int k=0; k<nStrips; k++)
        {
            loads.yc_m.push_back((double(k)+0.5)*dy);
            loads.dy_m.push_back(dy);
            loads.torque_Nm.push_back(torquePerSpan_Nm_m*dy);
            loads.force_N.push_back(forcePerSpan_N_m*dy);
        }
        return loads;
    }

    WingStiffness constantStiffness(std::string const &name, double GJ_Nm2, double EI_Nm2, double xEA_c)
    {
        WingStiffness w;
        w.m_WingName = name;
        w.m_xEA_c = xEA_c;
        w.m_y_m = {0.0};
        w.m_GJ_Nm2 = {GJ_Nm2};
        w.m_EI_Nm2 = {EI_Nm2};
        return w;
    }

    struct ElasticRun
    {
        std::vector<double> CL, Cm, tipTwist_deg, tipDefl_m;
        std::vector<int> nIter;
        std::vector<std::vector<double>> twist_deg;  /**< main wing strips */
        int nPoints = 0;
        std::string log;
    };

    /** The fixture plane, T1 at 10 m/s, inviscid, uniform triangles; elastic main wing if bElastic */
    ElasticRun runElastic(bool bElastic, ElasticModel const &model, std::vector<double> const &alphas_deg, int decamberMode=0)
    {
        ViscExtOptions opts;
        opts.m_DecamberMode = decamberMode;
        opts.m_bAeroelastic = bElastic;
        opts.m_Elastic = model;
        PlaneXfl *pPlane = fixture::makePlane("Elastic plane");
        PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, "T1 polar");
        pPolar->setVelocity(10.0); // m/s
        pPolar->setViscExt(opts);
        ElasticRun r;
        {
            PlaneTask task;
            task.setKeepOpps(true);
            task.setObjects(pPlane, pPolar);
            task.setOppList(alphas_deg);
            task.run();
            while(!task.m_QueueVPW.empty())
            {
                r.log += task.m_QueueVPW.front().message();
                task.m_QueueVPW.pop();
            }
        }

        for(int i=0; i<Objects3d::nPOpps(); i++)
        {
            PlaneOpp const *pPOpp = Objects3d::POppAt(i);
            if(!pPolar->hasPOpp(pPOpp)) continue;
            r.nPoints++;
            r.CL.push_back(pPOpp->aeroForces().CL());
            r.Cm.push_back(pPOpp->aeroForces().Cm());
            AeroelasticResult const &ae = pPOpp->m_Aeroelastic;
            r.tipTwist_deg.push_back(ae.m_TipTwist_deg.empty() ? 0.0 : ae.m_TipTwist_deg.front());
            r.tipDefl_m.push_back(ae.m_TipDefl_m.empty() ? 0.0 : ae.m_TipDefl_m.front());
            r.nIter.push_back(ae.m_nIter);
            r.twist_deg.push_back(pPOpp->WOpp(0).m_SpanDistrib.m_Ext.m_ElasticTwist_deg);
        }
        globals::deleteObjects();
        return r;
    }

    std::string fixtureMainWingName()
    {
        PlaneXfl *pPlane = fixture::makePlane("Name plane");
        std::string name = pPlane->wingAt(0)->name();
        globals::deleteObjects();
        return name;
    }
}


void TestFlow5Lib::elasticBeamAnalytic()
{
    // uniform cantilever, constant GJ and EI, uniform loads m (N.m/m) and f (N/m), root clamped at y=0, free tip at y=L:
    //   GJ theta'' = -m, theta(0)=0, GJ theta'(L)=0      =>  theta(y) = m/GJ (L y - y^2/2),  theta(L) = m L^2/(2 GJ)
    //   EI w''''  = f,   w(0)=w'(0)=0, M(L)=V(L)=0      =>  w(L) = f L^4/(8 EI)
    double const L = 1.2, m = 0.8, f = 15.0, GJ = 20.0, EI = 50.0;  // m, N.m/m, N/m, N.m^2, N.m^2
    WingStiffness const stiff = constantStiffness("w", GJ, EI, 0.35);
    std::string err;
    QVERIFY2(stiff.check(err), err.c_str());
    wingbeam::HalfSpanLoads const loads = uniformHalfSpan(L, 12, m, f);
    wingbeam::HalfSpanDeflection defl;
    QVERIFY2(wingbeam::solveHalfSpan(stiff, loads, defl, err), err.c_str());
    for(size_t k=0; k<loads.yc_m.size(); k++)
    {
        double const y = loads.yc_m.at(k);
        double const exact = m/GJ*(L*y - y*y/2.0);
        QVERIFY2(std::abs(defl.theta_rad.at(k)-exact)<1.e-12, qPrintable(QString("theta(%1)=%2, exact %3").arg(y).arg(defl.theta_rad.at(k)).arg(exact)));
        // w(y) = f y^2 (6L^2 - 4Ly + y^2)/(24 EI)
        double const wExact = f*y*y*(6.0*L*L - 4.0*L*y + y*y)/(24.0*EI);
        QVERIFY(std::abs(defl.w_m.at(k)-wExact)<1.e-3*std::abs(wExact)+1.e-12);
    }
    QVERIFY(std::abs(defl.tipTheta_rad - m*L*L/(2.0*GJ))<1.e-12);
    double const wTip = f*L*L*L*L/(8.0*EI);
    QVERIFY2(std::abs(defl.tipW_m/wTip-1.0)<1.e-3, qPrintable(QString("w tip %1, exact %2").arg(defl.tipW_m).arg(wTip)));

    // a stiffness table: GJ doubles over the span; theta = int T/GJ, compared with a fine trapezoidal reference
    WingStiffness tapered = stiff;
    tapered.m_y_m = {0.0, L};
    tapered.m_GJ_Nm2 = {GJ, 2.0*GJ};
    tapered.m_EI_Nm2 = {EI, EI};
    QVERIFY2(tapered.check(err), err.c_str());
    QVERIFY(wingbeam::solveHalfSpan(tapered, loads, defl, err));
    double ref = 0.0;
    int const nRef = 200000;
    for(int i=0; i<nRef; i++)
    {
        double const y0 = L*double(i)/nRef, y1 = L*double(i+1)/nRef;
        ref += (m*(L-y0)/tapered.GJ(y0) + m*(L-y1)/tapered.GJ(y1))/2.0*(y1-y0);
    }
    QVERIFY2(std::abs(defl.tipTheta_rad/ref-1.0)<1.e-5, qPrintable(QString("tip %1, ref %2").arg(defl.tipTheta_rad).arg(ref)));

    // sign of the strip torque: lift at c/4 ahead of an elastic axis at 35 % twists nose up; a nose-down Cm_c/4 reduces it
    QVERIFY(wingbeam::stripTorque_Nm(100.0, 0.02, 0.2, 0.5, 0.0, 0.35)>0.0);
    QVERIFY(std::abs(wingbeam::stripTorque_Nm(100.0, 0.02, 0.2, 0.5, 0.0, 0.35) - 100.0*0.02*0.2*0.5*0.10)<1.e-12);
    QVERIFY(wingbeam::stripTorque_Nm(100.0, 0.02, 0.2, 0.5, 0.0, 0.15)<0.0);
    QVERIFY(wingbeam::stripTorque_Nm(100.0, 0.02, 0.2, 0.0, -0.05, 0.35)<0.0);

    // refusals
    WingStiffness bad = stiff;
    bad.m_GJ_Nm2 = {-1.0};
    QVERIFY(!bad.check(err));
    bad = stiff;
    bad.m_y_m = {0.0, 0.0};
    bad.m_GJ_Nm2 = {1.0, 1.0};
    bad.m_EI_Nm2 = {1.0, 1.0};
    QVERIFY(!bad.check(err));
    bad = stiff;
    bad.m_EI_Nm2 = {1.0, 2.0};
    QVERIFY(!bad.check(err));
}


void TestFlow5Lib::elasticJsonReader()
{
    ElasticModel model;
    QString err;
    QByteArray const good = R"({"_comment": "illustrative", "wings": [{"name": "Main Wing", "x_ea_over_c": 0.4,
                               "y_m": [0.0, 1.0], "GJ_Nm2": [20.0, 10.0], "EI_Nm2": 50.0}]})";
    QVERIFY2(io::parseElasticModel(good, "test", model, err), qPrintable(err));
    QCOMPARE(int(model.m_Wings.size()), 1);
    WingStiffness const *pW = model.wing("Main Wing");
    QVERIFY(pW!=nullptr);
    QCOMPARE(pW->m_xEA_c, 0.4);
    QVERIFY(std::abs(pW->GJ(0.5)-15.0)<1.e-12);
    QVERIFY(std::abs(pW->EI(0.7)-50.0)<1.e-12);
    QVERIFY(model.wing("main wing")==nullptr);   // case sensitive

    // default elastic axis
    QVERIFY(io::parseElasticModel(R"({"wings": [{"name": "W", "y_m": 0, "GJ_Nm2": 1, "EI_Nm2": 1}]})", "test", model, err));
    QCOMPARE(model.m_Wings.front().m_xEA_c, WingStiffness::s_DefaultXEA);

    // refusals: the model is left unchanged
    ElasticModel const before = model;
    QStringList const bad = {
        "not json",
        R"({"wings": []})",
        R"({"wing": [{"name": "W", "y_m": 0, "GJ_Nm2": 1, "EI_Nm2": 1}]})",
        R"({"wings": [{"name": "W", "y_m": 0, "GJ_Nm2": 1}]})",
        R"({"wings": [{"name": "W", "y_m": 0, "GJ_Nm2": 1, "EI_Nm2": 1, "EA": 2}]})",
        R"({"wings": [{"name": "W", "y_m": [0, 1], "GJ_Nm2": [1, 2, 3], "EI_Nm2": [1, 1]}]})",
        R"({"wings": [{"name": "W", "y_m": 0, "GJ_Nm2": 0, "EI_Nm2": 1}]})",
        R"({"wings": [{"name": "W", "y_m": 0, "GJ_Nm2": 1, "EI_Nm2": 1, "x_ea_over_c": 1.5}]})",
        R"({"wings": [{"name": "W", "y_m": 0, "GJ_Nm2": 1, "EI_Nm2": 1}, {"name": "W", "y_m": 0, "GJ_Nm2": 1, "EI_Nm2": 1}]})",
    };
    for(QString const &text : bad)
    {
        QVERIFY2(!io::parseElasticModel(text.toUtf8(), "test", model, err), qPrintable(text));
        QVERIFY(!err.isEmpty());
        QVERIFY(model==before);
    }
    QVERIFY(!io::readElasticModel("/nonexistent/structure.json", model, err));
}


void TestFlow5Lib::elasticJsonWriter()
{
    ElasticModel model;
    WingStiffness w0;
    w0.m_WingName = "Main Wing";
    w0.m_xEA_c = 0.1;
    w0.m_y_m    = {0.0, 1.0/3.0, 1.2345678901234567};
    w0.m_GJ_Nm2 = {20.0, 1.0e-7, 3.0e5/7.0};
    w0.m_EI_Nm2 = {50.0, 49.999999999999993, 1.0e-7};
    WingStiffness w1;
    w1.m_WingName = "Elevator \"H\"";
    w1.m_xEA_c = 1.0/3.0;
    w1.m_y_m    = {0.0};
    w1.m_GJ_Nm2 = {0.1};
    w1.m_EI_Nm2 = {1.0e-7};
    model.m_Wings = {w0, w1};
    model.m_FilePath = "not/in/the/json.json";

    QByteArray const json = io::elasticModelToJson(model);
    QVERIFY(!json.contains("not/in/the"));
    ElasticModel back;
    QString err;
    QVERIFY2(io::parseElasticModel(json, "test", back, err), qPrintable(err));
    QVERIFY(back.m_FilePath.empty());
    model.m_FilePath.clear();
    QVERIFY(back==model);   // exact doubles
    QCOMPARE(io::elasticModelToJson(back), json);

    // an empty model writes no wing, which the reader refuses
    QByteArray const empty = io::elasticModelToJson(ElasticModel());
    QVERIFY(empty.contains("\"wings\": ["));
    QVERIFY(!io::parseElasticModel(empty, "test", back, err));
}


void TestFlow5Lib::elasticCoupledWing()
{
    std::string const wing = fixtureMainWingName();
    std::vector<double> const alphas = {6.0};

    ElasticRun const rigid = runElastic(false, ElasticModel(), alphas);
    QCOMPARE(rigid.nPoints, 1);

    // option off with a model: bit-identical to the default run, no strip results
    ElasticModel model;
    model.m_Wings.push_back(constantStiffness(wing, 5.0, 50.0, 0.5));
    ElasticRun const off = runElastic(false, model, alphas);
    QCOMPARE(off.nPoints, 1);
    QVERIFY(off.CL.front()==rigid.CL.front());
    QVERIFY(off.Cm.front()==rigid.Cm.front());
    QVERIFY(off.twist_deg.front().empty());

    // elastic axis at 50 % of the chord, behind the quarter-chord lift: nose-up twist, CL increases; stiffer -> rigid
    std::vector<double> const GJs = {5.0, 50.0, 500.0, 1.e9};   // N.m^2
    std::vector<ElasticRun> runs;
    for(double GJ : GJs)
    {
        model.m_Wings.front() = constantStiffness(wing, GJ, 50.0, 0.5);
        runs.push_back(runElastic(true, model, alphas));
        ElasticRun const &r = runs.back();
        if(r.nPoints!=1) qInfo("%s", r.log.c_str());
        QCOMPARE(r.nPoints, 1);
        qInfo("GJ=%g N.m2: CL=%.6f (rigid %.6f), Cm=%.6f (rigid %.6f), tip twist=%.5f deg, tip deflection=%.5f m, %d iterations",
              GJ, r.CL.front(), rigid.CL.front(), r.Cm.front(), rigid.Cm.front(), r.tipTwist_deg.front(), r.tipDefl_m.front(), r.nIter.front());
    }
    for(size_t i=0; i<runs.size(); i++)
    {
        if(i+1==runs.size()) continue; // the rigid limit, checked below
        QVERIFY2(runs.at(i).tipTwist_deg.front()>0.0, "x_ea > c/4 under positive lift: the tip twists nose up");
        QVERIFY(runs.at(i).CL.front()>rigid.CL.front());
        QVERIFY(runs.at(i).tipDefl_m.front()>0.0);
        if(i>0)
        {
            QVERIFY(runs.at(i).tipTwist_deg.front()<runs.at(i-1).tipTwist_deg.front());
            QVERIFY(runs.at(i).CL.front()-rigid.CL.front() < runs.at(i-1).CL.front()-rigid.CL.front());
        }
    }
    // twist ~ 1/GJ for small twists
    QVERIFY(std::abs(runs.at(2).tipTwist_deg.front()/runs.at(1).tipTwist_deg.front() - 0.1) < 0.02);
    // very stiff: the rigid result within the coupling tolerance
    QVERIFY(std::abs(runs.back().CL.front()-rigid.CL.front())<1.e-6);
    QVERIFY(std::abs(runs.back().tipTwist_deg.front())<1.e-6);
    QVERIFY(runs.back().tipDefl_m.front()>0.0);   // EI unchanged: the bending deflection remains
    // twist grows from the root to the tip on each half
    std::vector<double> const &tw = runs.at(1).twist_deg.front();
    QVERIFY(!tw.empty());
    QVERIFY(*std::max_element(tw.begin(), tw.end())>0.0);

    // elastic axis ahead of the quarter chord: nose-down twist (washout), CL decreases
    model.m_Wings.front() = constantStiffness(wing, 50.0, 50.0, 0.10);
    ElasticRun const fwd = runElastic(true, model, alphas);
    QCOMPARE(fwd.nPoints, 1);
    QVERIFY(fwd.tipTwist_deg.front()<0.0);
    QVERIFY(fwd.CL.front()<rigid.CL.front());

    // torsional divergence: a very soft wing with the elastic axis far behind; the point is not stored
    model.m_Wings.front() = constantStiffness(wing, 0.05, 50.0, 0.9);
    ElasticRun const div = runElastic(true, model, alphas);
    QCOMPARE(div.nPoints, 0);

    // unknown wing name: the task refuses to run
    model.m_Wings.front() = constantStiffness("no such wing", 50.0, 50.0, 0.5);
    ElasticRun const unknown = runElastic(true, model, alphas);
    QCOMPARE(unknown.nPoints, 0);

    // combined with the decambering: refused (the task does not run)
    model.m_Wings.front() = constantStiffness(wing, 50.0, 50.0, 0.5);
    ElasticRun const withDecamber = runElastic(true, model, alphas, 1);
    QCOMPARE(withDecamber.nPoints, 0);
    QVERIFY(withDecamber.log.find("cannot be combined")!=std::string::npos);
}


namespace
{
    /** a tractor in front of the root of the fixture's main wing, on the x axis (body axes: x aft, y right, z up) */
    PropDef nosePropeller(double thrust_N, double torque_Nm, double y_m=0.0, int rotation=1)
    {
        PropDef p;
        p.m_Name = "test";
        p.m_Hub.set(-0.15, y_m, 0.0);
        p.m_Axis.set(-1.0, 0.0, 0.0);
        p.m_Diameter_m = 0.3;
        p.m_HubDiameter_m = 0.03;
        p.m_Rotation = rotation;
        p.m_Thrust_N = thrust_N;
        p.m_Torque_Nm = torque_Nm;
        return p;
    }

    struct PropRun
    {
        std::vector<double> CL, CD, Cm, Cl, Cn;
        std::vector<double> maxVRatio;   // largest strip V/V_inf of the main wing, NaN if not computed
    };

    PropRun runWithProps(ViscExtOptions const &opts, xfl::enumPolarType type=xfl::T1POLAR)
    {
        PlaneXfl *pPlane = fixture::makePlane("Prop plane");
        PlanePolar *pPolar = nullptr;
        if(type==xfl::T1POLAR) pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG, opts);
        else
        {
            pPolar = fixture::makePolar(pPlane, type, "T2 polar");
            pPolar->setViscExt(opts);
            PlaneTask task;
            task.setKeepOpps(true);
            task.setObjects(pPlane, pPolar);
            task.setOppList(ALPHAS_DEG);
            task.run();
        }

        PropRun r;
        for(int i=0; i<Objects3d::nPOpps(); i++)
        {
            PlaneOpp const *pPOpp = Objects3d::POppAt(i);
            if(!pPolar->hasPOpp(pPOpp)) continue;
            AeroForces const &af = pPOpp->aeroForces();
            r.CL.push_back(af.CL());
            r.CD.push_back(af.CD());
            r.Cm.push_back(af.Cm());
            r.Cl.push_back(af.Cli());
            r.Cn.push_back(af.Cni());
            std::vector<double> const &vr = pPOpp->WOpp(0).m_SpanDistrib.m_Ext.m_VRatio;
            r.maxVRatio.push_back(vr.empty() ? std::nan("") : *std::max_element(vr.begin(), vr.end()));
        }
        return r;
    }
}


void TestFlow5Lib::propMomentumTheory()
{
    double const rho = 1.225, V = 15.0, D = 0.25, A = PI*D*D/4.0;
    for(double T : {0.0, 1.0, 8.0, 50.0, -2.0})
    {
        double const a = propslip::axialInduction(T, rho, A, V);
        QVERIFY(std::isfinite(a));
        QVERIFY(std::abs(propslip::thrustFromInduction(a, rho, A, V)-T)<1.e-10*std::max(1.0, std::abs(T)));
        QVERIFY(T>=0.0 ? a>=0.0 : a<0.0);
    }
    QCOMPARE(propslip::axialInduction(0.0, rho, A, V), 0.0);
    // the momentum theory limit and invalid inputs
    QVERIFY(std::isnan(propslip::axialInduction(-0.5*rho*A*V*V, rho, A, V)));
    QVERIFY(std::isnan(propslip::axialInduction(1.0, rho, A, 0.0)));

    // axial development: 0 far upstream, a V at the disk, 2 a V far downstream; the tube contracts to R sqrt((1+a)/(1+2a))
    double const a = propslip::axialInduction(8.0, rho, A, V), R = D/2.0;
    QVERIFY(std::abs(propslip::axialVelocity(a, V, R, 0.0)-a*V)<1.e-12);
    QVERIFY(std::abs(propslip::axialVelocity(a, V, R, 1.e4)-2.0*a*V)<1.e-6);
    QVERIFY(std::abs(propslip::axialVelocity(a, V, R, -1.e4))<1.e-6);
    QVERIFY(std::abs(propslip::tubeRadius(a, V, R, 0.0)-R)<1.e-12);
    QVERIFY(std::abs(propslip::tubeRadius(a, V, R, 1.e4)-R*std::sqrt((1.0+a)/(1.0+2.0*a)))<1.e-6);

    // coefficients: T = CT rho n^2 D^4, Q = CP rho n^2 D^5 / (2 pi)
    PropDef p = nosePropeller(0.0, 0.0);
    p.m_Mode = PropDef::Coefficients;
    p.m_CT = 0.1; p.m_CP = 0.05; p.m_rpm = 6000.0;
    double const n = 100.0;
    QVERIFY(std::abs(p.thrust_N(rho) - 0.1*rho*n*n*std::pow(0.3, 4))<1.e-12);
    QVERIFY(std::abs(p.torque_Nm(rho) - 0.05*rho*n*n*std::pow(0.3, 5)/(2.0*PI))<1.e-12);
}


void TestFlow5Lib::propSlipstreamField()
{
    double const rho = 1.225, V = 15.0;
    PropDef prop = nosePropeller(8.0, 0.4);
    propslip::DiskState disk;
    std::string err;
    QVERIFY2(propslip::makeDiskState(prop, Vector3d(V, 0.0, 0.0), rho, disk, err), err.c_str());
    QVERIFY(disk.m_a>0.0);
    QVERIFY(std::abs(disk.m_Vax-V)<1.e-12);

    // far downstream on the axis: V (1 + 2a); outside the tube: nothing
    Vector3d const far = prop.m_Hub + Vector3d(1000.0, 0.0, 0.0);
    propslip::FieldPoint fp = propslip::inducedFlow(disk, far);
    QVERIFY(fp.m_bInside);
    QVERIFY(std::abs((V+fp.m_V.x)/V - (1.0+2.0*disk.m_a))<1.e-6);
    QVERIFY(std::abs(fp.m_dH-disk.m_dH)<1.e-12);
    fp = propslip::inducedFlow(disk, prop.m_Hub + Vector3d(1.0, 0.0, 0.2));
    QVERIFY(!fp.m_bInside);
    QCOMPARE(fp.m_V.norm(), 0.0);
    QCOMPARE(fp.m_dH, 0.0);
    // far upstream inside the stream tube: no induced velocity
    fp = propslip::inducedFlow(disk, prop.m_Hub + Vector3d(-1000.0, 0.0, 0.0));
    QVERIFY(fp.m_V.norm()<1.e-6);

    // continuity of the axial velocity through the disk, total pressure jump behind it only
    propslip::FieldPoint const up = propslip::inducedFlow(disk, prop.m_Hub + Vector3d(-1.e-9, 0.0, 0.05));
    propslip::FieldPoint const dn = propslip::inducedFlow(disk, prop.m_Hub + Vector3d( 1.e-9, 0.0, 0.05));
    QVERIFY(std::abs(up.m_V.x-dn.m_V.x)<1.e-6);
    QVERIFY(std::abs(up.m_V.x-disk.m_a*V)<1.e-6);
    QCOMPARE(up.m_dH, 0.0);
    QVERIFY(dn.m_dH>0.0);

    // swirl behind the disk, in the sense of the rotation: right-handed about -x turns +z into +y;
    // just behind the disk r v_theta = K (1 - exp(-r^2/rc^2)), core radius rc = max(hub radius, 0.25 R)
    double const R = prop.m_Diameter_m/2.0, Rh = prop.m_HubDiameter_m/2.0;
    QVERIFY(std::abs(disk.m_RCore - std::max(Rh, 0.25*R))<1.e-15);
    double const r = 0.1;
    fp = propslip::inducedFlow(disk, prop.m_Hub + Vector3d(1.e-9, 0.0, r));
    QVERIFY(std::abs(fp.m_V.y*r - disk.m_K*(1.0-std::exp(-r*r/(disk.m_RCore*disk.m_RCore))))<1.e-6*disk.m_K);
    QVERIFY(fp.m_V.y>0.0);
    // bounded near the axis: the largest swirl speed is below K/rc (Lamb-Oseen peak 0.638 K/rc)
    double vMax = 0.0;
    for(int i=1; i<=200; i++)
    {
        double const ri = Rh + (R-Rh)*double(i)/200.0;
        vMax = std::max(vMax, propslip::inducedFlow(disk, prop.m_Hub + Vector3d(1.e-9, 0.0, ri)).m_V.y);
    }
    QVERIFY(vMax < disk.m_K/disk.m_RCore);

    // the angular momentum flux equals the torque at any station behind the disk:
    // integral over the tube of rho (V + u) v_theta r 2 pi r dr = Q, midpoint rule
    for(double s : {1.e-6, 0.3, 50.0})
    {
        constexpr int NSTEPS = 20000;
        double const Rs = propslip::tubeRadius(disk.m_a, disk.m_Vax, R, s);
        double const r0 = Rh*Rs/R;
        double flux = 0.0;
        for(int i=0; i<NSTEPS; i++)
        {
            double const ri = r0 + (Rs-r0)*(double(i)+0.5)/double(NSTEPS);
            propslip::FieldPoint const p = propslip::inducedFlow(disk, prop.m_Hub + Vector3d(s, 0.0, ri));
            flux += rho*(V + p.m_V.x)*p.m_V.y*ri*2.0*PI*ri*(Rs-r0)/double(NSTEPS);
        }
        QVERIFY2(std::abs(flux-0.4)<1.e-4, qPrintable(QString("angular momentum flux %1 N.m at s = %2 m, torque 0.4 N.m").arg(flux).arg(s)));
    }

    prop.m_Rotation = -1;
    QVERIFY(propslip::makeDiskState(prop, Vector3d(V, 0.0, 0.0), rho, disk, err));
    fp = propslip::inducedFlow(disk, prop.m_Hub + Vector3d(0.5, 0.0, r));
    QVERIFY(fp.m_V.y<0.0);

    // refusals: no forward flow (static thrust or wrong axis)
    QVERIFY(!propslip::makeDiskState(prop, Vector3d(0.0, 0.0, 0.0), rho, disk, err));
    QVERIFY(QString::fromStdString(err).contains("forward flow"));
    prop.m_Axis.set(1.0, 0.0, 0.0);
    QVERIFY(!propslip::makeDiskState(prop, Vector3d(V, 0.0, 0.0), rho, disk, err));
    prop = nosePropeller(8.0, 0.4);
    prop.m_HubDiameter_m = 0.3;
    QVERIFY(!prop.check(err));
    QVERIFY(QString::fromStdString(err).contains("hub diameter"));
}


void TestFlow5Lib::propJsonParsing()
{
    std::vector<PropDef> props;
    QString err;
    QByteArray const good = R"({"propellers": [{"name": "nose", "hub_m": [-0.1, 0, 0.02], "diameter_m": 0.25, "hub_diameter_m": 0.03,
                                "rotation": -1, "thrust_N": 8, "torque_Nm": 0.4},
                               {"hub_m": [0, 0.5, 0], "axis": [-1, 0, 0.1], "diameter_m": 0.2, "CT": 0.1, "CP": 0.05, "rpm": 8000}]})";
    QVERIFY2(propjson::fromJson(good, props, err), err.toStdString().c_str());
    QCOMPARE(int(props.size()), 2);
    QCOMPARE(props.at(0).m_Rotation, -1);
    QCOMPARE(props.at(0).m_Thrust_N, 8.0);
    QCOMPARE(props.at(1).m_Mode, PropDef::Coefficients);
    QCOMPARE(props.at(1).m_Axis.z, 0.1);

    // round trip
    std::vector<PropDef> again;
    QVERIFY(propjson::fromJson(propjson::toJson(props), again, err));
    QVERIFY(again==props);

    // clear refusals
    struct Bad {QByteArray json; QString inMessage;};
    std::vector<Bad> const bads = {
        {"{", "invalid JSON"},
        {R"({"props": []})", "expected {\"propellers\""},
        {R"([{"hub_m": [0,0,0], "diameter_m": 0.2}])", "either \"thrust_N\""},
        {R"([{"hub_m": [0,0], "diameter_m": 0.2, "thrust_N": 1}])", "\"hub_m\" must be an array of 3 numbers"},
        {R"([{"hub_m": [0,0,0], "diameter_m": -0.2, "thrust_N": 1}])", "diameter"},
        {R"([{"hub_m": [0,0,0], "diameter_m": 0.2, "thrust_N": 1, "colour": 2}])", "unknown key \"colour\""},
        {R"([{"name": "p2", "hub_m": [0,0,0], "diameter_m": 0.2, "thrust_N": 1, "rotation": 2}])", "propeller 1 'p2': \"rotation\""},
        {R"([{"hub_m": [0,0,0], "diameter_m": 0.2, "CT": 0.1, "rpm": 100}])", "missing \"CP\""},
    };
    for(Bad const &bad : bads)
    {
        props.clear();
        QVERIFY(!propjson::fromJson(bad.json, props, err));
        QVERIFY2(err.contains(bad.inMessage), (err + " / expected: " + bad.inMessage).toStdString().c_str());
    }
}


void TestFlow5Lib::propOffAndZeroThrustLeaveResultsUnchanged()
{
    PropRun const off = runWithProps(ViscExtOptions());
    globals::deleteObjects();

    // option on without a propeller: not active
    ViscExtOptions noProp;
    noProp.m_bPropSlipstream = true;
    QVERIFY(!noProp.anyActive());
    PropRun const none = runWithProps(noProp);
    globals::deleteObjects();

    // a propeller without thrust nor torque: the solution is that without propeller
    ViscExtOptions zero;
    zero.m_bPropSlipstream = true;
    zero.m_Props = {nosePropeller(0.0, 0.0)};
    PropRun const z = runWithProps(zero);

    QCOMPARE(int(off.CL.size()), int(ALPHAS_DEG.size()));
    QCOMPARE(int(z.CL.size()), int(ALPHAS_DEG.size()));
    for(int i=0; i<int(off.CL.size()); i++)
    {
        QVERIFY(none.CL.at(i)==off.CL.at(i) && none.CD.at(i)==off.CD.at(i) && none.Cm.at(i)==off.Cm.at(i));
        QVERIFY(std::isnan(off.maxVRatio.at(i)));
        QVERIFY(std::abs(z.CL.at(i)-off.CL.at(i))<1.e-12);
        QVERIFY(std::abs(z.CD.at(i)-off.CD.at(i))<1.e-12);
        QVERIFY(std::abs(z.Cm.at(i)-off.Cm.at(i))<1.e-12);
        QVERIFY(std::abs(z.Cl.at(i)-off.Cl.at(i))<1.e-12);
        QCOMPARE(z.maxVRatio.at(i), 1.0);
    }
}


void TestFlow5Lib::propThrustIncreasesLift()
{
    PropRun const off = runWithProps(ViscExtOptions());
    globals::deleteObjects();
    ViscExtOptions on;
    on.m_bPropSlipstream = true;
    on.m_Props = {nosePropeller(2.0, 0.0)};
    PropRun const t2 = runWithProps(on);
    globals::deleteObjects();
    on.m_Props = {nosePropeller(6.0, 0.0)};
    PropRun const t6 = runWithProps(on);

    for(int i=0; i<int(off.CL.size()); i++)
    {
        if(ALPHAS_DEG.at(i)<=0.0) continue; // near zero lift the sign of the change depends on the twist and the camber
        QVERIFY2(t2.CL.at(i)>off.CL.at(i), "the slipstream must increase the lift of a lifting wing");
        QVERIFY2(t6.CL.at(i)>t2.CL.at(i),  "more thrust, more lift");
        QVERIFY(t6.maxVRatio.at(i)>t2.maxVRatio.at(i));
        QVERIFY(t2.maxVRatio.at(i)>1.0);
        // without swirl and with a propeller on the plane of symmetry, no rolling moment
        QVERIFY2(std::abs(t6.Cl.at(i)-off.Cl.at(i))<1.e-6, qPrintable(QString("Cl roll %1 with, %2 without the propeller").arg(t6.Cl.at(i)).arg(off.Cl.at(i))));
    }
}


void TestFlow5Lib::propTwinCounterRotatingHaveNoRoll()
{
    // mirror images: the left propeller turns the other way; the flow is symmetric
    ViscExtOptions twin;
    twin.m_bPropSlipstream = true;
    twin.m_Props = {nosePropeller(4.0, 0.2, 0.35, 1), nosePropeller(4.0, 0.2, -0.35, -1)};
    PropRun const counter = runWithProps(twin);
    globals::deleteObjects();
    twin.m_Props = {nosePropeller(4.0, 0.2, 0.35, 1), nosePropeller(4.0, 0.2, -0.35, 1)};
    PropRun const same = runWithProps(twin);

    for(int i=0; i<int(counter.Cl.size()); i++)
    {
        double const scale = std::abs(same.Cl.at(i));
        QVERIFY2(scale>1.e-5, "co-rotating propellers must roll the plane");
        QVERIFY2(std::abs(counter.Cl.at(i))<1.e-6*std::max(1.0, scale*1.e3), "counter-rotating mirror propellers: no rolling moment");
        QVERIFY(std::abs(counter.Cn.at(i))<1.e-6);
    }
}


void TestFlow5Lib::propFixedLiftPolarConverges()
{
    // T2: the balance speed depends on the slipstream, which depends on the speed
    ViscExtOptions on;
    on.m_bPropSlipstream = true;
    on.m_Props = {nosePropeller(3.0, 0.1)};
    PropRun const r = runWithProps(on, xfl::T2POLAR);
    globals::deleteObjects();
    PropRun const off = runWithProps(ViscExtOptions(), xfl::T2POLAR);
    QCOMPARE(int(r.CL.size()), int(off.CL.size()));
    for(int i=0; i<int(r.CL.size()); i++)
    {
        QVERIFY(std::isfinite(r.CL.at(i)));
        if(ALPHAS_DEG.at(i)>0.0) QVERIFY(r.CL.at(i)>off.CL.at(i));
    }
}




// ---------------------------------------------------------------------------------------------------- decambering (item 2)

namespace
{
    constexpr double DEC_PI = 3.14159265358979323846;
    constexpr double DEC_A_PERDEG = 2.0*DEC_PI*DEC_PI/180.0;  // 2 pi per radian, in 1/deg

    /**
     * A synthetic "3D" model of n identical strips with lifting-line coupling: Cl_i = a (u_i - w mean(Cl)),
     * u_i = alpha - alpha0 + delta1_i + k2 delta2_i; Cm_i = cm0 + kCm delta2_i (thin-airfoil flap sensitivities).
     * The 2D polar is a function of alpha. With a linear polar of slope a and Cm = cm0 the exact solution is delta = 0.
     */
    struct SyntheticWing
    {
        int n = 3;
        double alpha_deg = 4.0, alpha0_deg = -2.0, w_perCl_deg = 3.0, cm0 = -0.05;
        std::function<double(double)> cl2D, cm2D;
        int nEval = 0;

        decambering::Problem problem()
        {
            decambering::Problem pb;
            pb.nStrips = n;
            pb.alpha0_deg.assign(n, alpha0_deg);
            pb.liftSlope_perDeg.assign(n, DEC_A_PERDEG);
            pb.alphaStall_deg.assign(n, 8.0);
            pb.clWeight.assign(n, 1.0/n);
            pb.cmWeightCl.assign(n, 0.0);
            pb.cmWeightCm.assign(n, 1.0/n);
            pb.eval3D = [this](std::vector<double> const &d1, std::vector<double> const &d2, std::vector<double> &Cl, std::vector<double> &Cm)
            {
                nEval++;
                double const k2 = decambering::dCl_dDelta2()/(2.0*DEC_PI);
                double const kCm = decambering::dCm_dDelta2()*DEC_PI/180.0; // per degree
                std::vector<double> u(n);
                double umean = 0.0;
                for(int i=0; i<n; i++) {u[i] = alpha_deg-alpha0_deg+d1[i]+k2*d2[i]; umean += u[i]/n;}
                double const a = DEC_A_PERDEG;
                double const clmean = a*umean/(1.0+a*w_perCl_deg);
                Cl.resize(n);
                Cm.resize(n);
                for(int i=0; i<n; i++)
                {
                    Cl[i] = a*(u[i]-w_perCl_deg*clmean);
                    Cm[i] = cm0 + kCm*d2[i];
                }
                return true;
            };
            pb.lookup2D = [this](int, double a)
            {
                decambering::Sample2D s;
                s.Cl = cl2D(a);
                s.Cm = cm2D(a);
                return s;
            };
            return pb;
        }
    };

    /** piecewise linear polar: 2 pi slope up to alphaStall, then a drop of dropPerDeg (Cl per deg) down to a floor */
    double stallPolarCl(double a, double alpha0, double alphaStall, double dropPerDeg, double floor)
    {
        if(a<=alphaStall) return DEC_A_PERDEG*(a-alpha0);
        double const clmax = DEC_A_PERDEG*(alphaStall-alpha0);
        return std::max(floor, clmax - dropPerDeg*(a-alphaStall));
    }

    /** adds synthetic T1 foil polars at two Reynolds numbers to a foil: Cl from clOf(alpha), Cm from cmOf(alpha) */
    void addSyntheticPolars(std::string const &foilName, std::function<double(double)> const &clOf, std::function<double(double)> const &cmOf)
    {
        for(double Re : {1.0e4, 1.0e7})
        {
            Polar *pPolar = new Polar;
            pPolar->setFoilName(foilName);
            pPolar->setType(xfl::T1POLAR);
            pPolar->setReynolds(Re);
            pPolar->setName(foilName + (Re<1.0e5 ? " low" : " high"));
            for(double a=-15.0; a<=25.0+1.0e-9; a+=0.5)
                pPolar->addPoint(a, 0.01, 0.005, clOf(a), cmOf(a), 0.0, -1.0, Re, 0.25, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0);
            Objects2d::insertPolar(pPolar);
        }
    }

    struct DecamberRun
    {
        std::vector<double> CL, Cm;
        std::vector<double> mainD1, mainD2;     // area-weighted mean over the main wing, deg
        std::vector<decambering::PointReport> reports;
        std::vector<bool> extFilled;
    };

    /** the fixture plane, viscous T1 at 10 m/s, with the given polars of the main foil; the tail foil polar is linear */
    DecamberRun runDecamberT1(int mode, std::function<double(double)> const &mainCl, std::vector<double> const &alphas)
    {
        PlaneXfl *pPlane = fixture::makePlane("Decamber plane");
        addSyntheticPolars("NACA 2412", mainCl, [](double){return -0.05;});
        addSyntheticPolars("NACA 0009", [](double a){return DEC_A_PERDEG*a;}, [](double){return 0.0;});
        PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, "T1 viscous");
        pPolar->setVelocity(10.0);
        pPolar->setViscous(true);
        pPolar->setViscOnTheFly(false);

        ViscExtOptions opts;
        opts.m_DecamberMode = mode;
        PlaneTask task;
        task.setKeepOpps(true);
        task.setObjects(pPlane, pPolar);
        task.setViscExt(opts);
        task.setOppList(alphas);
        task.run();

        DecamberRun r;
        r.reports = task.decamberReports();
        for(PlaneOpp const *pPOpp : task.planeOppList())
        {
            r.CL.push_back(pPOpp->aeroForces().CL());
            r.Cm.push_back(pPOpp->aeroForces().Cm());
            SpanDistribs const &sd = pPOpp->WOpp(0).m_SpanDistrib;
            r.extFilled.push_back(!sd.m_Ext.isEmpty());
            double s=0.0, d1=0.0, d2=0.0;
            if(!sd.m_Ext.isEmpty())
            {
                for(int m=0; m<sd.nStations(); m++)
                {
                    s  += sd.m_StripArea.at(m);
                    d1 += sd.m_StripArea.at(m)*sd.m_Ext.m_Decamber1_deg.at(m);
                    d2 += sd.m_StripArea.at(m)*sd.m_Ext.m_Decamber2_deg.at(m);
                }
            }
            r.mainD1.push_back(s>0.0 ? d1/s : 0.0);
            r.mainD2.push_back(s>0.0 ? d2/s : 0.0);
        }
        return r;
    }
}


void TestFlow5Lib::decamberThinAirfoilSensitivities()
{
    // x_h = 0.8: theta_h = acos(-0.6), sin = 0.8, cos = -0.6 (Katz & Plotkin sec. 5.4)
    double const th = std::acos(-0.6);
    QVERIFY(std::abs(decambering::hingeTheta()-th)<1.0e-15);
    QVERIFY(std::abs(decambering::dCl_dDelta2()-2.0*(DEC_PI-th+0.8))<1.0e-14);   // 3.4546 per rad
    QVERIFY(std::abs(decambering::dCm_dDelta2()-(-0.5*0.8*1.6))<1.0e-14);       // -0.64 per rad
    // the effective angle removes the lift of both modes
    double const k2 = decambering::dCl_dDelta2()/(2.0*DEC_PI);
    QVERIFY(std::abs(decambering::effectiveAlpha_deg(-2.0, DEC_A_PERDEG, 0.5, 1.0, 2.0) - (-2.0 + 0.5/DEC_A_PERDEG - 1.0 - 2.0*k2))<1.0e-12);

    std::vector<double> A = {2.0, 1.0, 1.0, 3.0}, b = {3.0, 5.0};
    QVERIFY(decambering::solveDense(A, b, 2));
    QVERIFY(std::abs(b[0]-0.8)<1.0e-14 && std::abs(b[1]-1.4)<1.0e-14);
    std::vector<double> S = {1.0, 2.0, 2.0, 4.0}, c = {1.0, 1.0};
    QVERIFY(!decambering::solveDense(S, c, 2));
}


void TestFlow5Lib::decamberSolverLinearPolarIsTheLinearSolution()
{
    SyntheticWing wing;
    wing.cl2D = [&](double a){return DEC_A_PERDEG*(a-wing.alpha0_deg);};
    wing.cm2D = [&](double){return wing.cm0;};
    decambering::Problem pb = wing.problem();
    QVERIFY2(pb.check().empty(), pb.check().c_str());

    std::vector<double> zero(wing.n, 0.0), Cl0, Cm0;
    pb.eval3D(zero, zero, Cl0, Cm0);
    decambering::Jacobian3D J;
    std::string err;
    QVERIFY2(decambering::computeJacobian3D(pb, zero, zero, J, err), err.c_str());

    // from a wrong start guess, back to delta = 0 and the linear lift
    std::vector<double> d1(wing.n, 3.0), d2(wing.n, -2.0);
    decambering::Solution sol = decambering::solve(pb, J, d1, d2, "test");
    QVERIFY2(sol.converged, sol.message.c_str());
    QVERIFY(sol.iterations<=5); // a linear problem: Newton converges in one or two steps
    for(int i=0; i<wing.n; i++)
    {
        QVERIFY(std::abs(sol.d1_deg[i])<1.0e-3);
        QVERIFY(std::abs(sol.d2_deg[i])<1.0e-3);
        QVERIFY(std::abs(sol.Cl[i]-Cl0[i])<1.0e-4);
    }
    QVERIFY(sol.residualHistory.front()>sol.residualHistory.back());
}


void TestFlow5Lib::decamberSolverPostStallAndBranches()
{
    SyntheticWing wing;
    wing.alpha_deg = 11.0; // both branches exist for alpha in about [10.6, 11.3] deg
    // stall at 8 deg, then a strong drop (0.5 per deg) to a floor of 0.4: with the coupling w = 3 deg per unit Cl the line
    // Cl = (alpha - alpha_eff)/w cuts the polar three times: attached, unstable, stalled
    wing.cl2D = [&](double a){return stallPolarCl(a, wing.alpha0_deg, 8.0, 0.5, 0.4);};
    wing.cm2D = [&](double a){return a<=8.0 ? wing.cm0 : wing.cm0-0.01*(a-8.0);};
    decambering::Problem pb = wing.problem();
    std::vector<double> zero(wing.n, 0.0), Cl0, Cm0, s1, s2;
    pb.eval3D(zero, zero, Cl0, Cm0);
    double const CLlinear = Cl0[0];
    decambering::Jacobian3D J;
    std::string err;
    QVERIFY(decambering::computeJacobian3D(pb, zero, zero, J, err));

    std::vector<decambering::Solution> sols;
    sols.push_back(decambering::solve(pb, J, zero, zero, "attached"));
    decambering::startFrom2D(pb, Cl0, true, s1, s2);
    sols.push_back(decambering::solve(pb, J, s1, s2, "stalled"));
    for(decambering::Solution const &s : sols) QVERIFY2(s.converged, s.message.c_str());

    // the stalled branch: lift below the linear value, delta1 < 0, matched to the 2D polar
    decambering::Solution const &st = sols[1];
    QVERIFY(st.CLest<CLlinear-0.1);
    for(int i=0; i<wing.n; i++)
    {
        QVERIFY(st.d1_deg[i]<0.0);
        QVERIFY(std::abs(st.Cl[i]-wing.cl2D(st.alphaEff_deg[i]))<2.0*decambering::TOL_CL);
        QVERIFY(std::abs(st.Cm[i]-wing.cm2D(st.alphaEff_deg[i]))<2.0*decambering::TOL_CM);
    }

    // two distinct branches
    std::vector<int> const distinct = decambering::distinctBranches(sols);
    QCOMPARE(int(distinct.size()), 2);
    QVERIFY(std::abs(sols[0].CLest-sols[1].CLest)>decambering::BRANCH_CL_TOL);
}


void TestFlow5Lib::decamberOffIsUpstream()
{
    // decamber=0 on a viscous T1 polar: no decambering report, no strip results, the same numbers as without options
    std::vector<double> const alphas = {2.0, 6.0};
    auto linear = [](double a){return DEC_A_PERDEG*(a+2.0);};
    DecamberRun a = runDecamberT1(0, linear, alphas);
    globals::deleteObjects();
    DecamberRun b = runDecamberT1(0, linear, alphas);
    QCOMPARE(int(a.CL.size()), 2);
    QVERIFY(a.reports.empty());
    for(int i=0; i<2; i++)
    {
        QVERIFY(a.CL[i]==b.CL[i]);
        QVERIFY(a.Cm[i]==b.Cm[i]);
        QVERIFY(!a.extFilled[i]);
    }
}


void TestFlow5Lib::decamberLinearPolarKeepsTheLift()
{
    // 2 pi polar, alpha_0 = -2 deg: in the linear range the decambering only moves Cm, the lift stays that of decamber=0
    std::vector<double> const alphas = {2.0};
    auto linear = [](double a){return DEC_A_PERDEG*(a+2.0);};
    DecamberRun off = runDecamberT1(0, linear, alphas);
    globals::deleteObjects();
    DecamberRun on = runDecamberT1(1, linear, alphas);
    QCOMPARE(int(on.CL.size()), 1);
    QCOMPARE(int(on.reports.size()), 1);
    QVERIFY(on.reports[0].stored>=0);
    QVERIFY(on.extFilled[0]);
    qInfo("decamber linear: CL off %.6f on %.6f, Cm off %.6f on %.6f, mean delta1 %.4f deg, delta2 %.4f deg",
          off.CL[0], on.CL[0], off.Cm[0], on.Cm[0], on.mainD1[0], on.mainD2[0]);
    QVERIFY(std::abs(on.CL[0]-off.CL[0])<1.0e-3);
}


void TestFlow5Lib::decamberPostStallLowersTheLift()
{
    // stall at 8 deg then Cl falls by 0.1 per deg: at alpha 16 the decambered lift is below the linear (decamber=0) value
    std::vector<double> const alphas = {16.0};
    auto stall = [](double a){return stallPolarCl(a, -2.0, 8.0, 0.1, 0.5);};
    DecamberRun off = runDecamberT1(0, stall, alphas);
    globals::deleteObjects();
    DecamberRun on = runDecamberT1(1, stall, alphas);
    QCOMPARE(int(on.CL.size()), 1);
    qInfo("decamber post-stall: CL off %.6f on %.6f, mean delta1 %.4f deg, delta2 %.4f deg", off.CL[0], on.CL[0], on.mainD1[0], on.mainD2[0]);
    QVERIFY(on.CL[0]<off.CL[0]-0.05);
    QVERIFY(on.mainD1[0]<0.0);
}


namespace
{
    // surrogate fallback test case: low speed, high angles, where XFoil on the fly fails on some strips of the fixture plane
    std::vector<double> const SURROGATE_TEST_ALPHAS = {2.0, 6.0, 10.0, 14.0};   // deg
    constexpr double SURROGATE_TEST_SPEED = 2.0;    // m/s
    constexpr double SURROGATE_TEST_NCRIT = 9.0;

    /** a Selig .dat file: a name line, then x y pairs */
    bool readDat(QString const &path, std::vector<double> &x, std::vector<double> &y)
    {
        QFile file(path);
        if(!file.open(QIODevice::ReadOnly | QIODevice::Text)) return false;
        QStringList const lines = QString::fromUtf8(file.readAll()).split('\n', Qt::SkipEmptyParts);
        for(int i=1; i<lines.size(); i++)
        {
            QStringList const t = lines.at(i).simplified().split(' ');
            if(t.size()<2) continue;
            x.push_back(t.at(0).toDouble());
            y.push_back(t.at(1).toDouble());
        }
        return x.size()>10;
    }

    /** the data rows of a CSV with '#' comments and a header line */
    QList<QStringList> readCsvRows(QString const &path)
    {
        QList<QStringList> rows;
        QFile file(path);
        if(!file.open(QIODevice::ReadOnly | QIODevice::Text)) return rows;
        QStringList const lines = QString::fromUtf8(file.readAll()).split('\n', Qt::SkipEmptyParts);
        bool bHeader = true;
        for(QString const &line : lines)
        {
            if(line.startsWith('#')) continue;
            if(bHeader) {bHeader = false; continue;}
            rows.append(line.trimmed().split(','));
        }
        return rows;
    }

    /** the coordinates of the reference foils of tests/data/neuralfoil (scripts/neuralfoil_reference.py) */
    QString neuralFoilCoordPath(QString const &name)
    {
        QString const dir(FL5_TEST_DATA_DIR);
        if(name.startsWith("naca")) return dir + "/neuralfoil/" + name + ".dat";
        return dir + "/validation/coords/" + name + ".dat";
    }

    neuralfoil::FoilFit fitReferenceFoil(QString const &name)
    {
        std::vector<double> x, y;
        if(!readDat(neuralFoilCoordPath(name), x, y)) return neuralfoil::FoilFit();
        return neuralfoil::fitCoordinates(x, y);
    }
}


void TestFlow5Lib::neuralFoilMatchesReference()
{
    // outputs of the original NeuralFoil 0.3.3 (Python, model "medium") in tests/data/neuralfoil, written by
    // scripts/neuralfoil_reference.py; the port must reproduce them to round-off
    constexpr double KULFAN_TOL = 1.0e-9;   // absolute, on weights of order 0.1-1: lstsq (SVD) vs Householder QR
    constexpr double AERO_RTOL  = 1.0e-6;   // relative
    constexpr double AERO_FLOOR = 1.0e-3;   // relative to max(|ref|, floor), for values crossing zero (Cl, Cm)

    QString const dir = QString(FL5_TEST_DATA_DIR) + "/neuralfoil/";
    QList<QStringList> const kulfanRows = readCsvRows(dir + "kulfan_reference.csv");
    QCOMPARE(kulfanRows.size(), 4);
    std::map<QString, neuralfoil::FoilFit> fits;
    for(QStringList const &row : kulfanRows)
    {
        QCOMPARE(row.size(), 19);
        neuralfoil::FoilFit const fit = fitReferenceFoil(row.at(0));
        QVERIFY2(fit.bValid, qPrintable(row.at(0) + ": " + QString::fromStdString(fit.error)));
        for(int i=0; i<neuralfoil::s_NWeights; i++)
        {
            QVERIFY2(std::abs(fit.kulfan.upper.at(i)-row.at(1+i).toDouble())<KULFAN_TOL, qPrintable(row.at(0)+QString(" upper %1").arg(i)));
            QVERIFY2(std::abs(fit.kulfan.lower.at(i)-row.at(9+i).toDouble())<KULFAN_TOL, qPrintable(row.at(0)+QString(" lower %1").arg(i)));
        }
        QVERIFY(std::abs(fit.kulfan.leWeight-row.at(17).toDouble())<KULFAN_TOL);
        QVERIFY(std::abs(fit.kulfan.teThickness-row.at(18).toDouble())<KULFAN_TOL);
        fits[row.at(0)] = fit;
    }

    QList<QStringList> const aeroRows = readCsvRows(dir + "aero_reference.csv");
    QCOMPARE(aeroRows.size(), 4*17);
    QStringList const names = {"confidence", "CL", "CD", "CM", "Top_Xtr", "Bot_Xtr"};
    for(QStringList const &row : aeroRows)
    {
        QCOMPARE(row.size(), 12);
        neuralfoil::Aero const a = neuralfoil::evaluate(fits.at(row.at(0)), row.at(1).toDouble(), row.at(2).toDouble(),
                                                        row.at(3).toDouble(), row.at(4).toDouble(), row.at(5).toDouble());
        double const v[6] = {a.confidence, a.Cl, a.Cd, a.Cm, a.xTrTop, a.xTrBot};
        for(int i=0; i<6; i++)
        {
            double const ref = row.at(6+i).toDouble();
            QVERIFY2(std::abs(v[i]-ref)<=AERO_RTOL*std::max(std::abs(ref), AERO_FLOOR),
                     qPrintable(QString("%1 alpha=%2 Re=%3: %4 = %5, reference %6").arg(row.at(0), row.at(1), row.at(2), names.at(i))
                                .arg(v[i], 0, 'g', 17).arg(ref, 0, 'g', 17)));
        }
    }
}


void TestFlow5Lib::neuralFoilFitResidual()
{
    // CST fit residuals, fraction of the chord. Bounds from the fits of this port (NACA 2412 399 points rms 3.9e-5,
    // max 1.9e-4; SD7003 61 points rms 1.3e-4, max 5.5e-4), with margin; a CST fit of 8+8 weights is not exact
    neuralfoil::FoilFit const naca = fitReferenceFoil("naca2412");
    QVERIFY(naca.bValid);
    QVERIFY2(naca.rmsResidual<1.0e-4 && naca.maxResidual<5.0e-4, qPrintable(QString("%1 %2").arg(naca.rmsResidual).arg(naca.maxResidual)));
    QCOMPARE(naca.nClampedX, 0);

    neuralfoil::FoilFit const sd = fitReferenceFoil("sd7003");
    QVERIFY(sd.bValid);
    QVERIFY2(sd.rmsResidual<3.0e-4 && sd.maxResidual<1.0e-3, qPrintable(QString("%1 %2").arg(sd.rmsResidual).arg(sd.maxResidual)));

    // the flow5 foil: NACA 2412 from Objects2d::makeNacaFoil, fitted from its nodes
    fixture::makePlane("NF plane");
    Foil const *pFoil = Objects2d::foil("NACA 2412");
    QVERIFY(pFoil);
    neuralfoil::FoilFit const f5 = neuralfoil::fitFoil(*pFoil);
    QVERIFY2(f5.bValid, f5.error.c_str());
    QVERIFY2(f5.rmsResidual<2.0e-4 && f5.maxResidual<1.0e-3, qPrintable(QString("%1 %2").arg(f5.rmsResidual).arg(f5.maxResidual)));
    // same geometry as the AeroSandbox NACA 2412: the weights agree within the fit's sensitivity to the point distribution
    for(int i=0; i<neuralfoil::s_NWeights; i++) QVERIFY(std::abs(f5.kulfan.upper.at(i)-naca.kulfan.upper.at(i))<0.05);

    // refusals: too few points, wrong order (LE first), NaN
    std::vector<double> x = {1.0, 0.5, 0.0, 0.5, 1.0}, y = {0.0, 0.05, 0.0, -0.05, 0.0};
    QVERIFY(!neuralfoil::fitCoordinates(x, y).bValid);
    std::vector<double> xs, ys;
    QVERIFY(readDat(neuralFoilCoordPath("sd7003"), xs, ys));
    std::vector<double> xr(xs.begin()+30, xs.end()), yr(ys.begin()+30, ys.end());  // from the LE to the lower TE only
    xr.insert(xr.end(), xs.begin(), xs.begin()+30);
    yr.insert(yr.end(), ys.begin(), ys.begin()+30);
    neuralfoil::FoilFit const bad = neuralfoil::fitCoordinates(xr, yr);
    QVERIFY(!bad.bValid || bad.rmsResidual>1.0e-3);
    ys[10] = std::nan("");
    neuralfoil::FoilFit const nanFit = neuralfoil::fitCoordinates(xs, ys);
    QVERIFY(!nanFit.bValid);
    QVERIFY(nanFit.error.find("NaN")!=std::string::npos);
}


void TestFlow5Lib::neuralFoilSymmetry()
{
    // a symmetric foil: Cl(0) = 0 and Cl(-a) = -Cl(a), Cd(-a) = Cd(a), top and bottom transitions swapped; exact by the
    // symmetry embedding of the network evaluation, up to round-off and the fit's asymmetry (1e-15)
    constexpr double TOL = 1.0e-12;
    neuralfoil::FoilFit const fit = fitReferenceFoil("naca0012");
    QVERIFY(fit.bValid);
    for(double Re : {6.0e4, 2.0e5, 1.0e6})
    {
        QVERIFY(std::abs(neuralfoil::evaluate(fit, 0.0, Re, 9.0, 1.0, 1.0).Cl)<TOL);
        for(double alpha : {2.0, 5.0, 10.0})
        {
            neuralfoil::Aero const p = neuralfoil::evaluate(fit,  alpha, Re, 9.0, 1.0, 1.0);
            neuralfoil::Aero const m = neuralfoil::evaluate(fit, -alpha, Re, 9.0, 1.0, 1.0);
            QVERIFY(p.Cl>0.0);
            QVERIFY(std::abs(p.Cl+m.Cl)<TOL);
            QVERIFY(std::abs(p.Cm+m.Cm)<TOL);
            QVERIFY(std::abs(p.Cd-m.Cd)<TOL*p.Cd);
            QVERIFY(std::abs(p.xTrTop-m.xTrBot)<TOL);
        }
    }
}


void TestFlow5Lib::neuralFoilSolveCl()
{
    neuralfoil::FoilFit const fit = fitReferenceFoil("sd7003");
    QVERIFY(fit.bValid);
    for(double cl : {-0.3, 0.0, 0.5, 0.9})
    {
        neuralfoil::ClSolution const sol = neuralfoil::solveCl(fit, cl, 1.0e5, 9.0, 1.0, 1.0);
        QVERIFY2(sol.bFound, sol.message.c_str());
        QVERIFY(std::abs(sol.aero.Cl-cl)<neuralfoil::s_ClTolerance);
        QVERIFY(sol.alpha_deg>-10.0 && sol.alpha_deg<12.0);   // attached branch of SD7003 at Re 1e5
        QVERIFY(sol.aero.Cd>0.0 && sol.aero.Cd<0.1);
        neuralfoil::Aero const a = neuralfoil::evaluate(fit, sol.alpha_deg, 1.0e5, 9.0, 1.0, 1.0);
        QCOMPARE(a.Cd, sol.aero.Cd);
    }
    // beyond the surrogate's Clmax: refused with a message
    neuralfoil::ClSolution const high = neuralfoil::solveCl(fit, 2.5, 1.0e5, 9.0, 1.0, 1.0);
    QVERIFY(!high.bFound);
    QVERIFY2(high.message.find("not reached")!=std::string::npos, high.message.c_str());
    QVERIFY(!neuralfoil::solveCl(neuralfoil::FoilFit(), 0.5, 1.0e5, 9.0, 1.0, 1.0).bFound);
}


void TestFlow5Lib::surrogateFallbackOnTheFly()
{
    // T1 viscous polars with XFoil on the fly at a low speed and high angles, where XFoil fails on some strips:
    // - surrogate off: points with an unconverged strip are discarded (upstream), the others have no StripExt;
    // - surrogate on: the points converged without it are bit-identical; discarded points are recovered with
    //   flagged strips and a confidence >= s_ConfidenceMin, or still discarded
    PlaneXfl *pPlane = fixture::makePlane("Surrogate plane");
    std::vector<double> const alphas = SURROGATE_TEST_ALPHAS;   // deg

    auto runOTF = [pPlane, &alphas](std::string const &name, bool bSurrogate) -> std::map<double, PlaneOpp const*>
    {
        PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T1POLAR, name);
        pPolar->setVelocity(SURROGATE_TEST_SPEED);
        pPolar->setViscous(true);
        pPolar->setViscOnTheFly(true);
        pPolar->setNCrit(SURROGATE_TEST_NCRIT);
        ViscExtOptions opts;
        opts.m_bSurrogateFallback = bSurrogate;
        pPolar->setViscExt(opts);
        PlaneTask task;
        task.setKeepOpps(true);
        task.setObjects(pPlane, pPolar);
        task.setOppList(alphas);
        task.run();
        std::map<double, PlaneOpp const*> opps;
        for(int i=0; i<Objects3d::nPOpps(); i++)
            if(pPolar->hasPOpp(Objects3d::POppAt(i))) opps[Objects3d::POppAt(i)->alpha()] = Objects3d::POppAt(i);
        return opps;
    };

    std::map<double, PlaneOpp const*> const off = runOTF("OTF surrogate off", false);
    std::map<double, PlaneOpp const*> const on  = runOTF("OTF surrogate on", true);

    int nRecovered = 0, nIdentical = 0;
    for(auto const &[alpha, pOff] : off)
    {
        QVERIFY2(on.count(alpha), qPrintable(QString("alpha=%1 converged without the surrogate, not with it").arg(alpha)));
        PlaneOpp const *pOn = on.at(alpha);
        for(int iw=0; iw<pOff->nWOpps(); iw++) QVERIFY(pOff->WOpp(iw).m_SpanDistrib.m_Ext.isEmpty());
        QCOMPARE(pOn->aeroForces().CL(), pOff->aeroForces().CL());
        QCOMPARE(pOn->aeroForces().CD(), pOff->aeroForces().CD());
        for(int iw=0; iw<pOn->nWOpps(); iw++)
        {
            SpanDistribs const &sd = pOn->WOpp(iw).m_SpanDistrib;
            QVERIFY(sd.m_PCd==pOff->WOpp(iw).m_SpanDistrib.m_PCd);
            for(int m=0; m<sd.m_Ext.size(); m++) QVERIFY(!sd.m_Ext.hasFlag(m, StripExt::Surrogate));
        }
        nIdentical++;
    }
    for(auto const &[alpha, pOn] : on)
    {
        if(off.count(alpha)) continue;
        int nFlagged = 0;
        for(int iw=0; iw<pOn->nWOpps(); iw++)
        {
            SpanDistribs const &sd = pOn->WOpp(iw).m_SpanDistrib;
            QCOMPARE(sd.m_Ext.size(), sd.nStations());
            for(int m=0; m<sd.nStations(); m++)
            {
                QVERIFY(sd.m_bConverged.at(m));
                if(!sd.m_Ext.hasFlag(m, StripExt::Surrogate))
                {
                    QCOMPARE(sd.m_Ext.m_SurrogateConfidence.at(m), 0.0);
                    continue;
                }
                nFlagged++;
                QVERIFY(sd.m_Ext.m_SurrogateConfidence.at(m)>=neuralfoil::s_ConfidenceMin);
                QVERIFY(sd.m_Ext.m_SurrogateConfidence.at(m)<=1.0);
                QVERIFY(std::isfinite(sd.m_PCd.at(m)) && sd.m_PCd.at(m)>0.0);
            }
        }
        QVERIFY2(nFlagged>0, qPrintable(QString("alpha=%1 recovered without a flagged strip").arg(alpha)));
        QVERIFY(std::isfinite(pOn->aeroForces().CD()));
        nRecovered++;
    }
    qDebug("surrogate fallback: %d points identical, %d recovered, %d discarded with and without",
           nIdentical, nRecovered, int(alphas.size()-on.size()));
    QVERIFY(nIdentical>0);
    QVERIFY2(nRecovered>0, "no point was discarded without the surrogate and recovered with it: the test case no longer makes XFoil fail");
}


void TestFlow5Lib::zeroLiftAngleIgnoresSpuriousStallBranch()
{
    auto zeroLiftAngle = [](std::vector<double> const &alpha, std::vector<double> const &cl)
    {
        Polar polar;
        polar.setType(xfl::T1POLAR);
        polar.setReynolds(100000.0);
        for(size_t i=0; i<alpha.size(); i++)
            polar.addPoint(alpha.at(i), 0.01, 0.01, cl.at(i), -0.05, 0, 0, 100000.0, 0.3, 0, 0.5, 0.7, 1, 1, 1, 1);
        return polar.getZeroLiftAngle();
    };

    // clean, slightly non-linear polar: the crossing is interpolated between (-2, -0.1) and (0, 0.1), at -1 deg.
    // Extrapolating from the two points above zero, (0, 0.1) and (2, 0.4), would give -2/3 deg.
    double const clean = zeroLiftAngle({-4.0, -2.0, 0.0, 2.0, 4.0}, {-0.4, -0.1, 0.1, 0.4, 0.7});
    QVERIFY2(std::abs(clean+1.0)<1.e-9, qPrintable(QString::number(clean, 'g', 12)));

    // spurious Cl>=0 branch in the negative stall region (EvisMk2 NACA 4412 XFoil polars): the real crossing, between
    // (-6, -0.10) and (-4, 0.02), is at -6 + 2*0.10/0.12 deg; the spurious upward crossing at -13.5..-16 deg is ignored
    double const spurious = zeroLiftAngle({-17.5, -16.0, -13.5, -9.5, -8.5, -6.0, -4.0, -2.0, 0.0, 4.0},
                                          {-0.48, -0.075, 0.001, 0.105, -0.27, -0.10, 0.02, 0.22, 0.43, 0.85});
    QVERIFY2(std::abs(spurious-(-6.0+2.0*0.10/0.12))<1.e-9, qPrintable(QString::number(spurious, 'g', 12)));

    // no upward crossing: all positive, all negative, empty
    QCOMPARE(zeroLiftAngle({0.0, 2.0, 4.0}, {0.1, 0.3, 0.5}), 0.0);
    QCOMPARE(zeroLiftAngle({0.0, 2.0, 4.0}, {-0.5, -0.3, -0.1}), 0.0);
    QCOMPARE(zeroLiftAngle({}, {}), 0.0);
}


void TestFlow5Lib::viscousLoopSecondWingUsesItsOwnTwist()
{
    // Regression, upstream_issues U1: in the viscous drag loop the station counter was not advanced from wing to wing, so the
    // elevator's Cd lookup read the virtual twist of the main wing's stations. The strip Cd of the elevator must be the Cd
    // of its own foil at alpha_0 + Cl/2pi - own virtual twist.
    PlaneXfl *pPlane = fixture::makePlane("Twist plane");
    // lift slopes below 2pi (0.1097 per deg) and different for the two foils, so that the virtual twist is non-zero and differs
    for(auto const &fp : {std::make_pair(std::string("NACA 2412"), 0.08), std::make_pair(std::string("NACA 0009"), 0.06)})
    {
        for(double Re : {50000.0, 500000.0})
        {
            Polar *pFoilPolar = new Polar;
            pFoilPolar->setType(xfl::T1POLAR);
            pFoilPolar->setFoilName(fp.first);
            pFoilPolar->setName("Synthetic " + std::to_string(int(Re)));
            pFoilPolar->setReynolds(Re);
            for(double a=-10.0; a<=16.0; a+=1.0)
            {
                double const cd = 0.01 + 0.0005*a*a;
                pFoilPolar->addPoint(a, cd, cd, fp.second*(a+2.0), -0.05, 0, 0, Re, 0.3, 0, 0.5, 0.7, 1, 1, 1, 1);
            }
            Objects2d::appendPolar(pFoilPolar);
        }
    }
    PlanePolar *pPolar = fixture::makePolar(pPlane, xfl::T6POLAR, "Visc loop T6");
    pPolar->setVelocity(10.0); // m/s
    pPolar->setViscous(true);
    pPolar->setViscOnTheFly(false);
    pPolar->setViscFromCl(false);
    pPolar->setViscousLoop(true);
    pPolar->setAnalysisMethod(xfl::VLM2); // fast; the viscous loop (virtual twist) runs in the T6 loop

    PlaneTask task;
    task.setKeepOpps(true);
    task.setObjects(pPlane, pPolar);
    task.setCtrlOppList({0.0});
    task.run();
    while(!task.m_QueueVPW.empty()) task.m_QueueVPW.pop();

    PlaneOpp const *pPOpp = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(pPolar->hasPOpp(Objects3d::POppAt(i))) pPOpp = Objects3d::POppAt(i);
    QVERIFY(pPOpp!=nullptr);

    int iElev = -1;
    for(int iw=0; iw<pPlane->nWings(); iw++) if(pPlane->wingAt(iw)->isElevator()) iElev = iw;
    QVERIFY(iElev>0);
    WingXfl *pElev = pPlane->wing(iElev);
    SpanDistribs const &sdE = pPOpp->WOpp(iElev).m_SpanDistrib;
    SpanDistribs const &sdW = pPOpp->WOpp(0).m_SpanDistrib;

    // the test has power only if the virtual twist differs between the wing and the elevator
    double maxDiff = 0.0;
    for(int m=0; m<sdE.nStations() && m<sdW.nStations(); m++) maxDiff = std::max(maxDiff, std::abs(sdE.m_VTwist.at(m)-sdW.m_VTwist.at(m)));
    QVERIFY2(maxDiff>0.05, qPrintable(QString("virtual twist of wing and elevator identical (max diff %1 deg)").arg(maxDiff)));

    double maxRel = 0.0;
    for(int m=0; m<sdE.nStations(); m++)
    {
        Foil *pFoil0(nullptr), *pFoil1(nullptr);
        double tau = 0.0;
        pElev->getFoils(&pFoil0, &pFoil1, sdE.m_StripPos.at(m), tau);
        double const aoa_deg = sdE.m_Alpha_0.at(m) + (sdE.m_Cl.at(m)/2.0/PI)*180.0/PI - sdE.m_VTwist.at(m);
        bool bOutRe(false), bOutCl(false);
        double const cd = Objects2d::getPlrPointFromAlpha(Polar::CD, pFoil0, pFoil1, sdE.m_Re.at(m), aoa_deg, tau, bOutRe, bOutCl);
        maxRel = std::max(maxRel, std::abs(sdE.m_PCd.at(m)-cd)/cd);
    }
    QVERIFY2(maxRel<1.e-2, qPrintable(QString("elevator strip Cd differs from the own-twist lookup by %1 (relative)").arg(maxRel)));
    globals::deleteObjects();
}


namespace
{
    /** non-default values of every option field, with two propellers and one elastic wing */
    ViscExtOptions forkTestOptions()
    {
        ViscExtOptions opts;
        opts.m_bSweepCorrection = true;
        opts.m_DecamberMode = 1;
        opts.m_bHysteresis = true;
        opts.m_NcritBand = ViscExtOptions::NcritBandDLR;
        opts.m_Tu_pct = 0.73;
        opts.m_bCaptureBL = true;
        opts.m_bTailWake = true;
        opts.m_bTailWakeApply = true;
        opts.m_bStallDiagnostics = true;
        opts.m_LESPCrit = 0.31;
        opts.m_bPropSlipstream = true;
        opts.m_bPropForces = true;
        PropDef nose;
        nose.m_Name = "nose";
        nose.m_Hub = Vector3d(-0.31, 0.0, 0.02);
        nose.m_Diameter_m = 0.25;
        nose.m_HubDiameter_m = 0.04;
        nose.m_Thrust_N = 7.5;
        nose.m_Torque_Nm = 0.3;
        PropDef wing;
        wing.m_Name = "wing é";               // non-ASCII: the names are stored as UTF-16
        wing.m_Hub = Vector3d(0.1, 0.5, -0.03);
        wing.m_Axis = Vector3d(-1.0, 0.02, 0.05);
        wing.m_Diameter_m = 0.2;
        wing.m_Rotation = -1;
        wing.m_Mode = PropDef::Coefficients;
        wing.m_CT = 0.11;
        wing.m_CP = 0.05;
        wing.m_rpm = 9000.0;
        opts.m_Props = {nose, wing};
        opts.m_bBodyBL = true;
        opts.m_BodyBLXtr = 0.4;
        opts.m_bAeroelastic = true;
        opts.m_Elastic.m_FilePath = "/some/dir/wing.json";
        WingStiffness stiff;
        stiff.m_WingName = "Main wing";
        stiff.m_xEA_c = 0.3;
        stiff.m_y_m = {0.0, 0.5, 1.0};
        stiff.m_GJ_Nm2 = {120.0, 80.0, 30.0};
        stiff.m_EI_Nm2 = {900.0, 500.0, 100.0};
        opts.m_Elastic.m_Wings = {stiff};
        opts.m_bSurrogateFallback = true;
        return opts;
    }

    /** distinctive values in every extension result of the point */
    void fillForkTestResults(PlaneOpp *pPOpp, double seed)
    {
        for(int iw=0; iw<pPOpp->nWOpps(); iw++)
        {
            SpanDistribs &sd = pPOpp->WOpp(iw).m_SpanDistrib;
            StripExt &ext = sd.m_Ext;
            ext.resize(sd.nStations());
            for(int m=0; m<ext.size(); m++)
            {
                double const v = seed + 100.0*iw + 0.25*m;
                ext.m_Sweep_deg[m] = v+0.01;     ext.m_ReNormal[m] = 1.0e5*v;    ext.m_dClda2D[m] = v+0.03;
                ext.m_LESP[m] = v+0.04;          ext.m_EtaT[m] = v+0.05;         ext.m_ClMargin[m] = v+0.06;
                ext.m_VRatio[m] = v+0.07;        ext.m_VSlip[m] = Vector3d(v, -v, 2.0*v);
                ext.m_SurrogateConfidence[m] = v+0.08;
                ext.m_Flags[m] = StripExt::Clamped | (m%2 ? StripExt::BLCaptured : StripExt::LEStall);
                ext.m_Decamber1_deg[m] = v+0.09; ext.m_Decamber2_deg[m] = -v;
                ext.m_PanelForce[m] = Vector3d(v, 1.0, 2.0);
                ext.m_PanelMoment[m] = Vector3d(3.0, v, 4.0);
                ext.m_PanelM0[m] = Vector3d(5.0, 6.0, v);
                ext.m_ElasticTwist_deg[m] = v+0.11; ext.m_BendDefl_m[m] = v+0.12;
            }
            StripBL &bl = ext.m_BL[0];
            bl.bCaptured = true;
            bl.xTop = {0.0, 0.5, 1.0}; bl.cfTop = {0.01, -0.001, 0.004}; bl.hTop = {2.5, 3.0, 1.6};
            bl.dstarTop = {1e-4, 2e-3, 4e-3}; bl.thetaTop = {5e-5, 6e-4, 2e-3}; bl.ueTop = {0.1, 1.2, 0.95};
            bl.xBot = {0.0, 1.0}; bl.cfBot = {0.02, 0.003}; bl.hBot = {2.6, 1.5};
            bl.dstarBot = {1e-4, 3e-3}; bl.thetaBot = {4e-5, 2e-3}; bl.ueBot = {0.2, 0.9};
            bl.xTrTop = 0.55; bl.xTrBot = 0.9; bl.xSepTop = 0.45; bl.xReatTop = 0.6; bl.xSepBot = -1.0; bl.xReatBot = -1.0;
            bl.thetaTE = 0.0041; bl.hTE = 1.55+seed;
        }
        AeroelasticResult &ae = pPOpp->m_Aeroelastic;
        ae.m_bValid = true; ae.m_bConverged = true; ae.m_nIter = 7; ae.m_MaxDelta_deg = 1.0e-4*seed;
        ae.m_WingNames = {"Main wing"}; ae.m_TipTwist_deg = {-1.5}; ae.m_TipDefl_m = {0.02};
        ae.m_Log = "iteration 1\niteration 2\n";
        BodyBLResult &bb = pPOpp->m_BodyBL;
        bb.m_bValid = true; bb.m_bEdgeVelocityFromCp = true; bb.m_bUeFallback = false; bb.m_bTransition = true;
        bb.m_bLaminarSep = true; bb.m_bForcedTransition = false; bb.m_bTurbulentSep = true; bb.m_bBluntBase = true;
        bb.m_Length_m = 1.2; bb.m_XTrOverL = 0.3; bb.m_XSepOverL = 0.95; bb.m_DragOverQ_m2 = 0.004+seed;
        bb.m_FrictionOverQ_m2 = 0.003; bb.m_BaseOverQ_m2 = 0.0005; bb.m_WettedArea_m2 = 0.6; bb.m_FlatPlateOverQ_m2 = 0.0035;
        bb.m_rTail_m = 0.01; bb.m_ThetaTail_m = 0.001; bb.m_HTail = 1.8; bb.m_UeTailOverV = 0.97;
        bb.m_x_m = {0.0, 0.6, 1.2}; bb.m_r_m = {0.0, 0.05, 0.01}; bb.m_UeOverV = {0.0, 1.05, 0.97};
        bb.m_Theta_m = {0.0, 2e-4, 1e-3}; bb.m_H = {2.2, 1.4, 1.8}; bb.m_Cf = {0.0, 0.004, 0.002};
        bb.m_Log = "body BL log";
    }

    bool sameVec(std::vector<Vector3d> const &a, std::vector<Vector3d> const &b)
    {
        if(a.size()!=b.size()) return false;
        for(size_t i=0; i<a.size(); i++)
            if(a[i].x!=b[i].x || a[i].y!=b[i].y || a[i].z!=b[i].z) return false;   // exactly: the doubles are stored as such
        return true;
    }

    bool sameBL(StripBL const &a, StripBL const &b)
    {
        return a.bCaptured==b.bCaptured
            && a.xTop==b.xTop && a.cfTop==b.cfTop && a.hTop==b.hTop && a.dstarTop==b.dstarTop && a.thetaTop==b.thetaTop && a.ueTop==b.ueTop
            && a.xBot==b.xBot && a.cfBot==b.cfBot && a.hBot==b.hBot && a.dstarBot==b.dstarBot && a.thetaBot==b.thetaBot && a.ueBot==b.ueBot
            && a.xTrTop==b.xTrTop && a.xTrBot==b.xTrBot && a.xSepTop==b.xSepTop && a.xReatTop==b.xReatTop
            && a.xSepBot==b.xSepBot && a.xReatBot==b.xReatBot && a.thetaTE==b.thetaTE && a.hTE==b.hTE;
    }

    bool sameExt(StripExt const &a, StripExt const &b)
    {
        if(a.m_BL.size()!=b.m_BL.size()) return false;
        for(size_t i=0; i<a.m_BL.size(); i++) if(!sameBL(a.m_BL[i], b.m_BL[i])) return false;
        return a.m_Sweep_deg==b.m_Sweep_deg && a.m_ReNormal==b.m_ReNormal && a.m_dClda2D==b.m_dClda2D && a.m_LESP==b.m_LESP
            && a.m_EtaT==b.m_EtaT && a.m_ClMargin==b.m_ClMargin && a.m_VRatio==b.m_VRatio && sameVec(a.m_VSlip, b.m_VSlip)
            && a.m_SurrogateConfidence==b.m_SurrogateConfidence && a.m_Flags==b.m_Flags
            && a.m_Decamber1_deg==b.m_Decamber1_deg && a.m_Decamber2_deg==b.m_Decamber2_deg
            && sameVec(a.m_PanelForce, b.m_PanelForce) && sameVec(a.m_PanelMoment, b.m_PanelMoment) && sameVec(a.m_PanelM0, b.m_PanelM0)
            && a.m_ElasticTwist_deg==b.m_ElasticTwist_deg && a.m_BendDefl_m==b.m_BendDefl_m;
    }

    bool sameAeroelastic(AeroelasticResult const &a, AeroelasticResult const &b)
    {
        return a.m_bValid==b.m_bValid && a.m_bConverged==b.m_bConverged && a.m_nIter==b.m_nIter && a.m_MaxDelta_deg==b.m_MaxDelta_deg
            && a.m_WingNames==b.m_WingNames && a.m_TipTwist_deg==b.m_TipTwist_deg && a.m_TipDefl_m==b.m_TipDefl_m && a.m_Log==b.m_Log;
    }

    bool sameBodyBL(BodyBLResult const &a, BodyBLResult const &b)
    {
        return a.m_bValid==b.m_bValid && a.m_bEdgeVelocityFromCp==b.m_bEdgeVelocityFromCp && a.m_bUeFallback==b.m_bUeFallback
            && a.m_bTransition==b.m_bTransition && a.m_bLaminarSep==b.m_bLaminarSep && a.m_bForcedTransition==b.m_bForcedTransition
            && a.m_bTurbulentSep==b.m_bTurbulentSep && a.m_bBluntBase==b.m_bBluntBase
            && a.m_Length_m==b.m_Length_m && a.m_XTrOverL==b.m_XTrOverL && a.m_XSepOverL==b.m_XSepOverL
            && a.m_DragOverQ_m2==b.m_DragOverQ_m2 && a.m_FrictionOverQ_m2==b.m_FrictionOverQ_m2 && a.m_BaseOverQ_m2==b.m_BaseOverQ_m2
            && a.m_WettedArea_m2==b.m_WettedArea_m2 && a.m_FlatPlateOverQ_m2==b.m_FlatPlateOverQ_m2
            && a.m_rTail_m==b.m_rTail_m && a.m_ThetaTail_m==b.m_ThetaTail_m && a.m_HTail==b.m_HTail && a.m_UeTailOverV==b.m_UeTailOverV
            && a.m_x_m==b.m_x_m && a.m_r_m==b.m_r_m && a.m_UeOverV==b.m_UeOverV && a.m_Theta_m==b.m_Theta_m
            && a.m_H==b.m_H && a.m_Cf==b.m_Cf && a.m_Log==b.m_Log;
    }

    bool hasNoExtensionData()
    {
        for(PlanePolar const *pPolar : Objects3d::planePolars())
            if(!(pPolar->viscExt()==ViscExtOptions())) return false;
        for(PlaneOpp const *pPOpp : Objects3d::planeOpps())
        {
            if(pPOpp->m_Aeroelastic.m_bValid || pPOpp->m_BodyBL.m_bValid) return false;
            for(WingOpp const &wopp : pPOpp->m_WingOpp) if(!wopp.m_SpanDistrib.m_Ext.isEmpty()) return false;
        }
        return true;
    }

    /** the fixture plane with a T1 polar run at ALPHAS_DEG and a second polar without results */
    PlanePolar *makeForkTestProject()
    {
        PlaneXfl *pPlane = fixture::makePlane("Fork plane");
        PlanePolar *pPolar = fixture::runT1Polar(pPlane, ALPHAS_DEG);
        fixture::makePolar(pPlane, xfl::T2POLAR, "T2 plain");
        return pPolar;
    }

    void addForkTestData(PlanePolar *pPolar)
    {
        pPolar->setViscExt(forkTestOptions());
        int k = 0;
        for(PlaneOpp *pPOpp : Objects3d::planeOpps())
            if(pPolar->hasPOpp(pPOpp)) fillForkTestResults(pPOpp, double(++k));
    }

    QByteArray fileBytes(QString const &path)
    {
        QFile f(path);
        return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
    }

    bool writeBytes(QString const &path, QByteArray const &bytes)
    {
        QFile f(path);
        return f.open(QIODevice::WriteOnly) && f.write(bytes)==bytes.size();
    }

    /** loads a project with FileIO, as the GUI does, and returns its messages */
    bool loadWithLog(QString const &path, QString &log)
    {
        QFile f(path);
        if(!f.open(QIODevice::ReadOnly)) return false;
        QDataStream ar(&f);
        FileIO loader;
        QObject::connect(&loader, &FileIO::displayMessage, [&log](QString const &msg) {log += msg;});
        return loader.serializeProjectFl5(ar, false);
    }

    /** the operating points of the polar in the order of the object store */
    std::vector<PlaneOpp*> opps(PlanePolar const *pPolar)
    {
        std::vector<PlaneOpp*> list;
        for(PlaneOpp *pPOpp : Objects3d::planeOpps()) if(pPolar->hasPOpp(pPOpp)) list.push_back(pPOpp);
        return list;
    }
}


void TestFlow5Lib::forkBlockRoundTrip()
{
    PlanePolar *pPolar = makeForkTestProject();
    addForkTestData(pPolar);
    std::vector<PlaneOpp*> const before = opps(pPolar);
    QCOMPARE(int(before.size()), int(ALPHAS_DEG.size()));
    // copies, since the objects are deleted
    std::vector<std::vector<StripExt>> exts;
    std::vector<AeroelasticResult> aes;
    std::vector<BodyBLResult> bbs;
    for(PlaneOpp const *pPOpp : before)
    {
        exts.emplace_back();
        for(WingOpp const &wopp : pPOpp->m_WingOpp) exts.back().push_back(wopp.m_SpanDistrib.m_Ext);
        aes.push_back(pPOpp->m_Aeroelastic);
        bbs.push_back(pPOpp->m_BodyBL);
    }

    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    std::string const path = dir.filePath("fork.fl5").toStdString();
    std::string log;
    QVERIFY2(io::saveProject(path, log), log.c_str());
    globals::deleteObjects();

    QString qlog;
    QVERIFY(loadWithLog(QString::fromStdString(path), qlog));
    QVERIFY2(!qlog.contains("Warning"), qPrintable(qlog));
    QCOMPARE(Objects3d::nPolars(), 2);
    PlanePolar const *pLoaded = nullptr, *pPlain = nullptr;
    for(PlanePolar const *p : Objects3d::planePolars())
    {
        if(p->name()=="T1 polar") pLoaded = p;
        if(p->name()=="T2 plain") pPlain  = p;
    }
    QVERIFY(pLoaded && pPlain);
    QVERIFY2(pLoaded->viscExt()==forkTestOptions(), pLoaded->viscExt().toString().c_str());
    QVERIFY(pPlain->viscExt()==ViscExtOptions());

    std::vector<PlaneOpp*> const after = opps(pLoaded);
    QCOMPARE(after.size(), before.size());
    for(size_t i=0; i<after.size(); i++)
    {
        QCOMPARE(after[i]->nWOpps(), int(exts[i].size()));
        for(int iw=0; iw<after[i]->nWOpps(); iw++)
        {
            QVERIFY(!after[i]->WOpp(iw).m_SpanDistrib.m_Ext.isEmpty());
            QVERIFY2(sameExt(after[i]->WOpp(iw).m_SpanDistrib.m_Ext, exts[i][iw]), qPrintable(QString("point %1 wing %2").arg(i).arg(iw)));
        }
        QVERIFY(sameAeroelastic(after[i]->m_Aeroelastic, aes[i]));
        QVERIFY(sameBodyBL(after[i]->m_BodyBL, bbs[i]));
    }

    // a task copies the loaded options
    PlaneTask task;
    task.setObjects(Objects3d::plane(pLoaded->planeName()), const_cast<PlanePolar*>(pLoaded));
    QVERIFY(task.viscExt()==forkTestOptions());
}


void TestFlow5Lib::forkBlockAbsentWithoutExtensionData()
{
    // without options and results the file is that of upstream: no block; with them, the upstream part is unchanged
    PlanePolar *pPolar = makeForkTestProject();
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    std::string log;
    QString const plain = dir.filePath("plain.fl5"), withExt = dir.filePath("ext.fl5");
    QVERIFY2(io::saveProject(plain.toStdString(), log), log.c_str());
    addForkTestData(pPolar);
    QVERIFY2(io::saveProject(withExt.toStdString(), log), log.c_str());

    QByteArray const a = fileBytes(plain), b = fileBytes(withExt);
    QVERIFY(!a.isEmpty());
    QVERIFY(!a.contains(fl5fork::magic()));
    QCOMPARE(b.indexOf(fl5fork::magic()), a.size());
    QVERIFY(b.left(a.size())==a);

    // options alone also write the block, without the results when the points are not saved
    FileIO::setSavePlaneOpps(false);
    QString const noOpps = dir.filePath("noopps.fl5");
    bool const bSaved = io::saveProject(noOpps.toStdString(), log);
    FileIO::setSavePlaneOpps(true);
    QVERIFY2(bSaved, log.c_str());
    globals::deleteObjects();
    QString qlog;
    QVERIFY(loadWithLog(noOpps, qlog));
    QVERIFY2(!qlog.contains("Warning"), qPrintable(qlog));
    QVERIFY(Objects3d::nPOpps()==0);
    PlanePolar const *pLoaded = Objects3d::planePolarAt(0)->name()=="T1 polar" ? Objects3d::planePolarAt(0) : Objects3d::planePolarAt(1);
    QVERIFY(pLoaded->viscExt()==forkTestOptions());
}


void TestFlow5Lib::forkBlockOldFileLoadsWithDefaults()
{
    makeForkTestProject();
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    std::string log;
    QString const path = dir.filePath("old.fl5");
    QVERIFY2(io::saveProject(path.toStdString(), log), log.c_str());
    globals::deleteObjects();
    QString qlog;
    QVERIFY(loadWithLog(path, qlog));
    QVERIFY(Objects3d::nPolars()==2 && Objects3d::nPOpps()>0);
    QVERIFY(hasNoExtensionData());
    QVERIFY2(!qlog.contains("iscous extension"), qPrintable(qlog));   // nothing said about a block that is not there

    // a project saved by a version without the block
    QString const evis = qEnvironmentVariable("FLOW5_TEST_EVIS");
    if(evis.isEmpty() || !QFileInfo(evis).isFile()) QSKIP("set FLOW5_TEST_EVIS to a copy of EvisMk2_v0.43.fl5");
    QVERIFY2(!fileBytes(evis).contains(fl5fork::magic()), "the Evis project already has a fork block");
    globals::deleteObjects();
    qlog.clear();
    QVERIFY(loadWithLog(evis, qlog));
    QVERIFY(Objects3d::nPolars()>0);
    QVERIFY(hasNoExtensionData());
}


void TestFlow5Lib::forkBlockTrailingJunkAndTruncation()
{
    PlanePolar *pPolar = makeForkTestProject();
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    std::string log;
    QString const plain = dir.filePath("plain.fl5"), withExt = dir.filePath("ext.fl5");
    QVERIFY2(io::saveProject(plain.toStdString(), log), log.c_str());
    addForkTestData(pPolar);
    QVERIFY2(io::saveProject(withExt.toStdString(), log), log.c_str());
    QByteArray const a = fileBytes(plain), b = fileBytes(withExt);
    int const nPOpps = Objects3d::nPOpps();

    // trailing data without the magic: ignored with a warning
    QString const junk = dir.filePath("junk.fl5");
    QVERIFY(writeBytes(junk, a + QByteArray("trailing junk, not a fork block")));
    globals::deleteObjects();
    QString qlog;
    QVERIFY(loadWithLog(junk, qlog));
    QVERIFY2(qlog.contains("unknown trailing data"), qPrintable(qlog));
    QCOMPARE(Objects3d::nPOpps(), nPOpps);
    QVERIFY(hasNoExtensionData());

    // truncated blocks: the project loads, a warning is logged, the options are either restored or the defaults
    int const magicSize = int(fl5fork::magic().size());
    for(int cut : {a.size()+magicSize/2, a.size()+magicSize+2, a.size()+magicSize+10, (a.size()+b.size())/2, b.size()-5, b.size()-1})
    {
        QString const trunc = dir.filePath(QString("trunc%1.fl5").arg(cut));
        QVERIFY(writeBytes(trunc, b.left(cut)));
        globals::deleteObjects();
        qlog.clear();
        QVERIFY2(loadWithLog(trunc, qlog), qPrintable(QString("cut at %1").arg(cut)));
        QVERIFY2(qlog.contains("Warning"), qPrintable(QString("cut at %1:\n").arg(cut) + qlog));
        QCOMPARE(Objects3d::nPOpps(), nPOpps);
        for(PlanePolar const *p : Objects3d::planePolars())
            QVERIFY(p->viscExt()==ViscExtOptions() || p->viscExt()==forkTestOptions());
    }
}


void TestFlow5Lib::forkBlockOppMismatchIsSkipped()
{
    PlanePolar *pPolar = makeForkTestProject();
    addForkTestData(pPolar);
    std::vector<PlaneOpp*> list = opps(pPolar);
    QCOMPARE(int(list.size()), 3);
    StripExt const ext1 = list[1]->WOpp(0).m_SpanDistrib.m_Ext;

    QBuffer buffer;
    QVERIFY(buffer.open(QIODevice::ReadWrite));
    QString log;
    {
        QDataStream ar(&buffer);
        QVERIFY(fl5fork::storeForkBlock(ar, true, log));
    }

    auto clearAll = [pPolar, &list]()
    {
        pPolar->setViscExt(ViscExtOptions());
        for(PlaneOpp *pPOpp : list)
        {
            for(WingOpp &wopp : pPOpp->m_WingOpp) wopp.m_SpanDistrib.m_Ext.clear();
            pPOpp->m_Aeroelastic = AeroelasticResult();
            pPOpp->m_BodyBL = BodyBLResult();
        }
    };
    auto reload = [&buffer, &log]() -> bool
    {
        log.clear();
        buffer.seek(0);
        QDataStream ar(&buffer);
        return fl5fork::loadForkBlock(ar, log);
    };

    // point 1 no longer has the stored alpha: skipped, the others are restored
    clearAll();
    double const alpha1 = list[1]->alpha();
    list[1]->setAlpha(alpha1+1.0);
    QVERIFY(!reload());
    QVERIFY2(log.contains("was not found"), qPrintable(log));
    QVERIFY(pPolar->viscExt()==forkTestOptions());
    QVERIFY(list[1]->WOpp(0).m_SpanDistrib.m_Ext.isEmpty() && !list[1]->m_BodyBL.m_bValid);
    QVERIFY(!list[0]->WOpp(0).m_SpanDistrib.m_Ext.isEmpty() && !list[2]->WOpp(0).m_SpanDistrib.m_Ext.isEmpty());
    list[1]->setAlpha(alpha1);

    // a different strip count: skipped
    clearAll();
    SpanDistribs &sd = list[1]->WOpp(0).m_SpanDistrib;
    std::vector<double> const cl = sd.m_Cl;
    sd.m_Cl.push_back(0.0);
    QVERIFY(!reload());
    QVERIFY2(log.contains("strips"), qPrintable(log));
    QVERIFY(list[1]->WOpp(0).m_SpanDistrib.m_Ext.isEmpty());
    sd.m_Cl = cl;

    // the first point is gone: the stored order no longer matches, the points are found by their keys
    clearAll();
    PlaneOpp *pFirst = list[0];
    for(int i=0; i<Objects3d::nPOpps(); i++) if(Objects3d::POppAt(i)==pFirst) {Objects3d::removePOppAt(i); break;}
    delete pFirst;
    list.erase(list.begin());
    QVERIFY(!reload());                                       // the record of the removed point is skipped
    QVERIFY2(log.contains("was not found"), qPrintable(log));
    QVERIFY(sameExt(list[0]->WOpp(0).m_SpanDistrib.m_Ext, ext1));
    QVERIFY(!list[1]->WOpp(0).m_SpanDistrib.m_Ext.isEmpty());
}


QTEST_GUILESS_MAIN(TestFlow5Lib)
#include "tst_flow5lib.moc"
