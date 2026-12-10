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



#include <algorithm>
#include <chrono>
#include <string>
#include <thread>
#include <format>



#if defined ACCELERATE_NEW_LAPACK
  #include <Accelerate/Accelerate.h>
  #define lapack_int int
#elif defined INTEL_MKL
    #include <mkl.h>
#elif defined OPENBLAS
    #include <openblas/lapack.h>
#endif


#include <planetask.h>
#include <bodybl.h>

#include <geom_params.h>
#include <mesh_globals.h>
#include <objects2d.h>
#include <objects3d.h>
#include <objects_global.h>
#include <p3linanalysis.h>
#include <p3unianalysis.h>
#include <p4analysis.h>
#include <panelanalysis.h>
#include <planeopp.h>
#include <planepolar.h>
#include <planexfl.h>
#include <fuse.h>
#include <pointmass.h>
#include <surface.h>
#include <polar.h>
#include <stabderivatives.h>
#include <tailwake.h>
#include <stalldiag.h>
#include <units.h>
#include <utils.h>
#include <wingxfl.h>
#include <vortex.h>
#include <xfoiltask.h>
#include <sweepcorrection.h>
#include <decambering.h>
#include <neuralfoil.h>


bool PlaneTask::s_bViscInitTwist = false;
double PlaneTask::s_ViscRelax = 0.5;
double PlaneTask::s_ViscAlphaPrecision = 0.01;
int PlaneTask::s_ViscMaxIter = 35;
ViscExtOptions PlaneTask::s_ViscExt;

PlaneTask::PlaneTask() : Task3d()
{
    m_ViscExt = s_ViscExt;

    m_pPlane  = nullptr;
    m_pPlPolar = nullptr;

    m_Ctrl = -LARGEVALUE;
    m_Alpha = 0.0;
    m_QInf = m_Beta = m_Phi = 0.0;

    m_bDerivatives = true;

    m_bViscClamped = false;
    m_ViscClampSummary.clear();

    m_AF.resetAll();
}


PlaneTask::~PlaneTask()
{
}


void PlaneTask::cancelTask()
{
    Task3d::cancelTask();
    XFoilTask::setCancelled(true);
}


void PlaneTask::setViscousLoopSettings(bool bInitVTwist, double relaxfactor, double alphaprec, int maxiters)
{
    s_bViscInitTwist     = bInitVTwist;
    s_ViscRelax          = relaxfactor;
    s_ViscAlphaPrecision = alphaprec;
    s_ViscMaxIter        = maxiters;
}


void PlaneTask::setOppList(std::vector<double> const &opplist)
{
    m_AngleList  = opplist;
    m_nRHS       = int(opplist.size());
}


void PlaneTask::setCtrlOppList(std::vector<double> const &opplist)
{
    m_T6CtrlList = opplist;
    m_nRHS       = int(opplist.size());
}


void PlaneTask::setStabOppList(std::vector<double> const &opplist)
{
    m_T7CtrlList = opplist;
    m_nRHS       = int(opplist.size());
}


void PlaneTask::setT8OppList(std::vector<T8Opp> const &ranges)
{
    m_T8Opps = ranges;
    m_nRHS = int(ranges.size());
}


bool PlaneTask::initializeTask()
{
    std::string strange, strong;
    std::string lenlab = Units::lengthUnitLabel();

    m_bWarning = m_bError = false;

    XFoilTask::setCancelled(false);

    traceStdLog("Initializing task\n\n");

    // allocate virtual twist angles
    m_gamma.resize(m_pPlane->nStations());
    std::fill(m_gamma.begin(), m_gamma.end(), 0);
    // decambering (decamber=1): aft decambering angles and reports
    m_Decamber2.assign(m_pPlane->nStations(), 0.0);
    m_DecClamped.assign(m_pPlane->nStations(), 0);
    m_DecAlpha0.assign(m_pPlane->nStations(), 0.0);
    m_DecAlphaEff.assign(m_pPlane->nStations(), std::nan(""));
    m_DecJ3D = decambering::Jacobian3D();
    m_DecReports.clear();
    if(m_ViscExt.m_DecamberMode==1 && m_ViscExt.propActive())
    {
        traceStdLog("Viscous extension decamber=1 not applied: it cannot be combined with the propeller slipstream (prop=1)\n\n");
        m_bWarning = true;
    }
    else if(m_ViscExt.m_DecamberMode==1 && !decamberT6Active() && !decamberT12Active())
    {
        traceStdLog("Viscous extension decamber=1 not applied: it needs a viscous T1/T2 polar or a viscous T6 polar with the viscous loop, "
                    "an xfl-type plane and no vorton wake for T1/T2\n\n");
        m_bWarning = true;
    }
    if(m_ViscExt.m_bBodyBL && (!m_pPlane->hasFuse() || !m_pPlPolar->hasFuseDrag()))
    {
        // never silent: the body BL replaces the fuselage drag, so without a fuselage or without fuselage drag it has no effect
        traceStdLog(std::string("Viscous extension bodybl=1 not applied: ")
                    + (m_pPlane->hasFuse() ? "the polar does not include the fuselage drag" : "the plane has no fuselage") + "\n\n");
        m_bWarning = true;
    }

    traceStdLog(m_pPlane->name() + EOLstr);
    traceStdLog(m_pPlPolar->name()+"\n\n");

    // check that reference dims are valid
    if(!checkWPolarData(m_pPlane, m_pPlPolar))
    {
        traceStdLog("Aborting analysis\n");
        return false;
    }

    // each polar type reads its own list of operating points; a list set with the wrong function is empty
    size_t nOpps = m_AngleList.size();                       // setOppList(), types 1 to 5
    if     (m_pPlPolar->isType6()) nOpps = m_T6CtrlList.size(); // setCtrlOppList()
    else if(m_pPlPolar->isType7()) nOpps = m_T7CtrlList.size(); // setStabOppList()
    else if(m_pPlPolar->isType8()) nOpps = m_T8Opps.size();     // setT8OppList()
    if(int(nOpps)!=m_nRHS)
    {
        traceStdLog(std::format("The list of operating points has {:d} values for this polar type, {:d} were expected: "
                                "use setCtrlOppList() for type 6, setStabOppList() for type 7, setT8OppList() for type 8 "
                                "and setOppList() for the other types.\nAborting analysis\n", nOpps, m_nRHS));
        return false;
    }

    // check flaps and ViscOTF
    if(m_pPlPolar->hasActiveFlap())
    {
        if(!m_pPlPolar->isViscOnTheFly())
        {
            traceStdLog("Warning: XFoil on the fly calculations should be selected when T.E. flaps are active\n\n");
        }
    }

    if(m_ViscExt.m_bCaptureBL && (!m_pPlPolar->isViscous() || m_pPlPolar->isViscInterpolated()))
    {
        // viscous extensions, item 4: the BL exists only in the XFoil on-the-fly calculations
        traceStdLog("Viscous extensions: the boundary layer capture (bl=1) needs a viscous polar with XFoil on-the-fly "
                    "calculations; this polar is " + std::string(m_pPlPolar->isViscous() ? "interpolated" : "inviscid") +
                    ": no boundary layer is captured\n\n");
    }

    if(!initializeAeroelastic()) return false; // viscous extensions, item 15

    traceStdLog(m_pPolar3d->name() + EOLstr);

    if     (m_pPolar3d->isFixedSpeedPolar())  strange = "Type 1 - Fixed speed polar";
    else if(m_pPolar3d->isFixedLiftPolar())   strange = "Type 2 - Fixed lift polar";
    else if(m_pPolar3d->isFixedaoaPolar())    strange = "Type 4 - Fixed "+ ALPHAstr + " polar";
    else if(m_pPolar3d->isBetaPolar())        strange = "Type 5 - " + BETAstr + " polar";
    else if(m_pPolar3d->isControlPolar())     strange = "Type 6 - Control polar";
    else if(m_pPolar3d->isStabilityPolar())   strange = "Type 7 - Stability polar";
    else if(m_pPolar3d->isBoatPolar())        strange = "Sail analysis";
    else                                      strange = "Unsupported polar type";
    traceStdLog(strange+"\n\n");

    strange = RHOstr + std::format(" = {:9.5g} ", m_pPolar3d->density()*Units::densitytoUnit());
    traceStdLog(strange+ Units::densityUnitLabel() + EOLstr);
    strange = NUstr  + std::format(" = {:9.5g} ", m_pPolar3d->viscosity()*Units::viscositytoUnit());
    traceStdLog(strange+ Units::viscosityUnitLabel()+"\n\n");

    strange = std::format("RFF         = {:g}\n", Panel::RFF());
    traceStdLog(strange);
    strange = std::format("Core radius = {:g} ", Vortex::coreRadius()*Units::mtoUnit());
    strange += Units::lengthUnitLabel()  + EOLstr;

    if(Vortex::coreRadius()<1.e-6)
    {
        strange += "Caution: too small core radiuses can lead to numerical instabilities.\n"
                   "Recommendation: Core radius > 1 µm\n\n";
    }


    traceStdLog(strange);
    traceStdLog("\n");

    traceStdLog(std::format("Using {:d} threads\n\n", PanelAnalysis::s_MaxThreads));


#ifdef INTEL_MKL

    MKL_Set_Num_Threads_Local(PanelAnalysis::s_MaxThreads);
    int nt = mkl_get_max_threads();

    if (1 == mkl_get_dynamic())
    {
        traceStdLog(std::format("MKL dynamic threading is enabled: MKL may use less than {:d} threads for a large problem\n", nt));
    }
    else
    {
        traceStdLog(std::format("MKL dynamic threading is disabled: MKL should use {:d} threads for a large problem\n", nt));
    }
#endif

    if(PanelAnalysis::s_bDoublePrecision) traceStdLog("Linear system calculations in floating point double precision\n\n");
    else                                  traceStdLog("Linear system calculations in floating point single precision\n\n");

    if(Panel3::usingNintcheuFataMethod())
        traceStdLog("Using S. Nintcheu-Fata's method for off-plane integrals\n\n");
    else
        traceStdLog("Using M. Carley's method for off-plane integrals\n\n");

    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl *>(m_pPlane);

    if(m_pPlPolar->isQuadMethod())
    {
        traceStdLog("Initializing the quad analysis\n");
        if(!pPlaneXfl)
        {
            traceStdLog("Quad analysis not available for STL-type planes\n");
            return false;
        }
        m_pP4A = new P4Analysis;
        m_pPA = m_pP4A;
    }
    else if(m_pPlPolar->isTriangleMethod())
    {
        traceStdLog("Initializing the triangle analysis\n");

        traceStdLog("Checking element sizes\n");
        std::vector<int> criticals;
        std::vector<double> sizes;
        m_pPlane->triMesh().checkElementSize(Vortex::coreRadius(), criticals, sizes);
        if(criticals.size()>0)
        {
            strange = "The element size is incompatible with the vortex core size.\n"
                      "Either increase the element size, or reduce the vortex core size to be at most 1/50 of the smallest element size.\n"
                      "The vortex core size is set in the global analysis settings (menu option analysis/3d analysis settings).\n";
            strange += std::format("   Core radius = {:g} ", Vortex::coreRadius()*Units::mtoUnit()) + lenlab + EOLstr;
            strange += "      Critical elements:\n";
            for(unsigned int i=0; i<criticals.size(); i++)
            {
                strange += std::format("      element {:5d}   width={:11.5g} ",
                                             criticals.at(i),
                                             sizes.at(i)*Units::mtoUnit()) + lenlab;
                strange += std::format("  ratio = 1/{:.1f}", sizes.at(i)/Vortex::coreRadius()) + EOLstr;
            }
            traceStdLog(strange+"\n\n");
            m_bError = true;
            return false;
        }
        traceStdLog("   ...done\n\n");

        if(m_pPlPolar->isTriUniformMethod())
        {
            m_pP3A = new P3UniAnalysis;
            m_pPA = m_pP3A;
        }
        if(m_pPlPolar->isTriLinearMethod())
        {
            // make the node normals on the fly
            // node normals are required to compute local Cp coefficients at nodes
            m_pP3A = new P3LinAnalysis;
            m_pPA = m_pP3A;
        }
    }

    switch(m_pPlPolar->type())
    {
        case xfl::BOATPOLAR:
        {
            return false;
        }
        case xfl::EXTERNALPOLAR:
        {
            traceStdLog("External polars are not available for calculation\n");
            return false;
        }
        case xfl::T1POLAR:
        case xfl::T2POLAR:
        case xfl::T3POLAR:
        case xfl::T4POLAR:
        case xfl::T5POLAR:
        case xfl::T7POLAR:
        case xfl::T8POLAR:
        {
            m_pPlane->restoreMesh();

            std::string outstring;
            // rotate the flaps in position before connecting to prevent connections at flap edges if deflection is non-zero
            if(pPlaneXfl) pPlaneXfl->setFlaps(m_pPlPolar, 0.0, outstring);
            traceStdLog(outstring);

            auto start = std::chrono::system_clock::now();

            if(m_pPlPolar->isTriangleMethod())
            {

                traceStdLog("Connecting triangular panels...");

                if(!m_pPlane->connectTriMesh(true, false, true))
                {
                    strange = "\n   Error making trailing edge connections -- aborting.\n\n";
                    traceStdLog(strange);
                    m_bError = true;
                    return false;
                }

                auto end = std::chrono::system_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
                strange = std::format("   done in {:.3f} s\n", double(duration)/1000.0);
                traceStdLog(strange);
            }

            if(fabs(m_pPlPolar->phi())>AOAPRECISION)
            {
                if(m_pPlPolar->isTriangleMethod())
                    pPlaneXfl->triMesh().rotate(0,0,m_pPlPolar->phi());
                else if(m_pPlPolar->isQuadMethod())
                    pPlaneXfl->quadMesh().rotate(0,0,m_pPlPolar->phi());
            }

            if(pPlaneXfl && m_pPlPolar->isQuadMethod())
            {
                m_pP4A->setQuadMesh(pPlaneXfl->quadMesh());
                m_pP4A->initializeAnalysis(m_pPlPolar, m_nRHS);
            }

            else if(m_pPlPolar->isTriangleMethod())
            {
                m_pP3A->setTriMesh(m_pPlane->triMesh());
                m_pP3A->initializeAnalysis(m_pPlPolar, m_nRHS);
            }

            break;
        }
        case xfl::T6POLAR:
        {
            auto start = std::chrono::system_clock::now();

            traceStdLog("Connecting triangular panels...");

            if(!m_pPlane->connectTriMesh(true, false, true))
            {
                strange = "\n   Error making trailing edge connections -- aborting.\n\n";
                traceStdLog(strange);
                m_bError = true;
                return false;
            }

            auto end = std::chrono::system_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
            strange = std::format("   done in {:.3f} s\n", double(duration)/1000.0);
            traceStdLog(strange);

            if(pPlaneXfl && m_pPlPolar->isQuadMethod())
            {
                m_pP4A->setQuadMesh(pPlaneXfl->refQuadMesh());
                m_pP4A->initializeAnalysis(m_pPlPolar, m_nRHS);
            }
            else if(m_pPlPolar->isTriangleMethod())
            {
                m_pP3A->setTriMesh(m_pPlane->triMesh());
                m_pP3A->initializeAnalysis(m_pPlPolar, m_nRHS);
            }

            if(m_pPlPolar->bViscousLoop())
            {
                strange = "The viscous loop is activated:\n";
                strong = std::format("   Max. iterations         = {:d}\n", s_ViscMaxIter);
                strange += strong;
                strong = std::format("   Virtual twist precision = {:g}", s_ViscAlphaPrecision);
                strong += DEGstr  + EOLstr;
                strange += strong;
                strong = std::format("   Relaxation factor       = {:g}\n\n", s_ViscRelax);
                strange += strong;
                traceStdLog(strange);
            }

            if(m_pPlPolar->bVortonWake())
            {
                strange = "Vortex particle wake:\n";
                strong = std::format("   Max. iterations  = {:d}\n", m_pPolar3d->VPWIterations());
                strange += strong;
                strong = std::format("   Discard distance = {:g} x MAC\n", m_pPolar3d->VPWMaxLength());
                strange += strong;
                strong = std::format("   Vorton core size = {:g} x MAC = {:g}",
                                           m_pPolar3d->vortonCoreSize(), m_pPolar3d->vortonCoreSize()*m_pPolar3d->referenceChordLength()*Units::mtoUnit());
                strong += lenlab  + EOLstr;
                strange += strong;
                traceStdLog(strange);
            }
            break;
        }
    }

    strange  = std::format("Counted {:d} elements\n", m_pPA->nPanels());
    strange += std::format("Matrix size = {:d}\n\n",  m_pPA->matSize());
    traceStdLog(strange);

    if(isCancelled()) return false;

    traceStdLog("Allocating result arrays\n");
    allocatePlaneResultArrays();

    return true;
}


void PlaneTask::allocatePlaneResultArrays()
{
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);

    if(pPlaneXfl)
    {
        m_WingForce.resize(pPlaneXfl->nWings());

        m_SpanDistFF.resize(pPlaneXfl->nWings());
        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl const *pWing = pPlaneXfl->wingAt(iw);
            m_SpanDistFF[iw].resizeResults(pWing->nStations());
            m_SpanDistFF[iw].setGeometry(pWing);
        }
    }
    else
    {
        m_WingForce.resize(1); // 1 thing

        m_SpanDistFF.resize(1);

        m_SpanDistFF[0].resizeGeometry(m_pPlane->nStations());
        m_SpanDistFF[0].resizeResults(m_pPlane->nStations());

    }
 }


 void PlaneTask::setObjects(Plane *pPlane, PlanePolar *pPlPolar)
{
    m_pPlane = pPlane;
    m_pPlPolar = pPlPolar;
    m_pPolar3d = m_pPlPolar;

    m_AF.resetAll();
    m_AF.setReferenceDims(pPlPolar->referenceArea(), pPlPolar->referenceChordLength(), pPlPolar->referenceSpanLength());

    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(m_pPlane);
    if(pPlaneXfl)
    {
        m_SpanDistFF.resize(pPlaneXfl->nWings());
        m_PartAF.resize(m_pPlane->nParts());

        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl *pWing = pPlaneXfl->wing(iw);
            if(m_pPlPolar->bProjectedDim())
                m_PartAF[iw].setReferenceDims(pWing->projectedArea(), pWing->MAC(), pWing->projectedSpan());
            else
                m_PartAF[iw].setReferenceDims(pWing->planformArea(),  pWing->MAC(), pWing->planformSpan());

            m_SpanDistFF[iw].resizeResults(pWing->nStations());
            pWing->resizeSpanDistribs();
        }
    }

    if(m_pPlPolar && m_pPlPolar->bAutoInertia())
    {
        if(pPlane)
        {
            double mass = pPlane->totalMass();
            Vector3d CoG = pPlane->inertia().CoG_t();
            m_pPlPolar->setMass(mass);
            m_pPlPolar->setCoG(CoG);
            m_pPlPolar->setIxx(pPlane->inertia().Ixx_t());
            m_pPlPolar->setIyy(pPlane->inertia().Iyy_t());
            m_pPlPolar->setIzz(pPlane->inertia().Izz_t());
            m_pPlPolar->setIxz(pPlane->inertia().Ixz_t());

            if(m_pPlPolar->isType6())
            {
                m_pPlPolar->retrieveInertia(pPlane);
            }
        }
    }
}


bool PlaneTask::checkWPolarData(Plane const *pPlane, PlanePolar *pWPolar)
{
    traceStdLog("Checking plane and polar data\n");
    if(!pPlane)
    {
        traceStdLog("Error: plane object not found... aborting\n");
        return false;
    }

    if(!pWPolar)
    {
        traceStdLog("Error: polar object not found... aborting\n");
        return false;
    }

    std::string strange, logmsg;
    std::string str;
    bool bCheck = true;

    if(m_pPlane->isXflType())
    {
        PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
        if(!pWPolar->checkFlaps(pPlaneXfl, str))
        {
            logmsg += str;
            pWPolar->resizeFlapCtrls(pPlaneXfl);
        }

        if(pPlaneXfl->nWings()>0)
        {
            if(fabs(pPlane->mac())<1.e-3)
            {
                // needed for wake construction
                strange = std::format("   error: Plane has MAC = {:g}", pPlane->mac()*Units::mtoUnit());
                strange += Units::lengthUnitLabel()  + EOLstr;
                logmsg += strange;
                bCheck = false;
            }

            if(fabs(pWPolar->referenceChordLength())<1.e-3)
            {
                // needed for coefficient calculations
                strange = std::format("   error: reference chord length is {:g}", pWPolar->referenceChordLength()*Units::mtoUnit());
                strange += Units::lengthUnitLabel()  + EOLstr;
                logmsg += strange;
                bCheck = false;
            }
            if(fabs(pWPolar->referenceSpanLength())<1.e-3)
            {
                // needed for coefficient calculations
                strange = std::format("   error: reference span length is {:g}", pWPolar->referenceSpanLength()*Units::mtoUnit());
                strange += Units::lengthUnitLabel()  + EOLstr;
                logmsg += strange;
                bCheck = false;
            }
            if(fabs(pWPolar->referenceArea())<1.e-6)
            {
                // needed for coefficient calculations
                strange = std::format("   error: reference area is {:g}", pWPolar->referenceArea()*Units::m2toUnit());
                strange += Units::areaUnitLabel()  + EOLstr;
                logmsg += strange;
                bCheck = false;
            }

            if(!bCheck)
            {
                if(!pPlane->hasMainWing())
                {
                    strange = "   warning: no main wing detected in plane:" + pPlane->name();
                    logmsg += strange + EOLstr;
                }
                m_bError = true;
            }
        }
    }

    if(bCheck) traceStdLog("   ...done\n\n");
    else       traceStdLog(logmsg);

    return bCheck;
}


void PlaneTask::loop()
{
    // viscous extensions, item 8: propeller slipstream
    m_bPropActive = false;
    if(m_ViscExt.propActive())
    {
        std::string why;
        m_bPropActive = propSlipstreamSupported(why);
        if(!m_bPropActive)
        {
            traceStdLog("\nPropeller slipstream NOT applied: " + why + "\n");
            m_bWarning = true;
        }
        else
        {
            traceStdLog(std::format("\nPropeller slipstream applied: {:d} propeller(s), actuator disk model\n", int(m_ViscExt.m_Props.size())));
            traceStdLog("   EXPERIMENTAL: propeller slipstream results are not validated (Cm with swirl unexplained, CDi invalid); "
                        "use for qualitative trends only, not for design or stability decisions\n");
            if(m_bDerivatives)          traceStdLog("   Note: the stability derivatives are computed without the slipstream\n");
            if(m_pPlPolar->isViscous() && !m_pPlPolar->isViscInterpolated())
                traceStdLog("   Note: the on-the-fly XFoil viscous drag does not use the slipstream's local speed\n");
        }
    }

    if(m_pPlPolar->isType123458())
    {
        if(m_pPlPolar->isType8())
        {
            // use specified T8 range
        }
        else
        {
            // make equivalent T8 range
            m_T8Opps.clear();

            double alpha(0), beta(0), qinf(0);
            for(unsigned int qrhs=0; qrhs<m_AngleList.size(); qrhs++)
            {
                if(m_pPlPolar->isType1())
                {
                    alpha = m_AngleList.at(qrhs);
                    beta  = m_pPlPolar->betaSpec();
                    qinf  = m_pPlPolar->velocity();
                }
                else if(m_pPlPolar->isFixedLiftPolar() || m_pPlPolar->isGlidePolar())
                {
                    alpha = m_AngleList.at(qrhs);
                    beta  = m_pPlPolar->betaSpec();
                    qinf =  1.0;
                }
                else if(m_pPlPolar->isType4())
                {
                    alpha = m_pPlPolar->alphaSpec();
                    beta  = m_pPlPolar->betaSpec();
                    qinf  = m_AngleList.at(qrhs);
                }
                else if(m_pPlPolar->isType5())
                {
                    alpha = m_pPlPolar->alphaSpec();
                    beta  = m_AngleList.at(qrhs);
                    qinf  = m_pPlPolar->velocity();
                }
                m_T8Opps.push_back({true, alpha, beta, qinf});
            }
        }
        T123458Loop();
    }
    else if(m_pPlPolar->isType6())
    {
        T6Loop();
    }
    else if(m_pPlPolar->isType7())
    {
        T7Loop();
    }

}


bool PlaneTask::T6Loop()
{
    std::string log, str, strange;

    double error(0), CL(0);

    Vector3d F;

    traceStdLog("\nSolving the problem... \n\n");

    std::vector<Vector3d> VField(m_pPA->nPanels()), VVPW(m_pPA->nPanels());

    if(m_pPlPolar->isVLM()) m_pPA->m_nStations = m_pPlane->nStations(); // for assertion checks only

    bool bConvergedLast = false;

    // initialize for the first operating point
    std::fill(m_gamma.begin(), m_gamma.end(), 0);
    if(decamberT6Active() && int(m_DecStart1.size())==m_pPlane->nStations() && int(m_DecStart2.size())==m_pPlane->nStations())
    {
        // decambering continued from another run (hysteresis sweep)
        m_gamma = m_DecStart1;
        m_Decamber2 = m_DecStart2;
        bConvergedLast = true;
    }

    double AlphaStab(0.0), BetaStab(0.0), QInfStab(1.0);

    for (m_qRHS=0; m_qRHS<m_nRHS; m_qRHS++)
    {
        if(s_bCancel)
        {
            m_AnalysisStatus = xfl::CANCELLED;
            return false;
        }


        log.clear();
        traceStdLog("\n");
        m_bStopVPWIterations = false;

        m_Ctrl = m_T6CtrlList.at(m_qRHS);
        strange = std::format("    Processing control value= {:.3f}\n", m_Ctrl);

        if(!m_pPlPolar->isAdjustedVelocity())
        {
            QInfStab = m_pPlPolar->QInfCtrl(m_Ctrl);
            str = "      V" + INFstr + std::format(" = {:.3f} ", QInfStab*Units::mstoUnit());
            strange += str + Units::speedUnitLabel()  + EOLstr;
            if(fabs(QInfStab)<1.e-6)
            {
                strange +="         null velocity... skipping operating point\n";
                traceStdLog(strange);
                continue;
            }
        }
        else
        {
            strange += "      V" + INFstr + " = adjusted\n";
        }

        m_Alpha = m_pPlPolar->aoaCtrl(m_Ctrl);
        str = "      " + ALPHAstr + std::format("  = {:.3f}", m_Alpha);
        strange += str + DEGstr  + EOLstr;

        m_Beta = m_pPlPolar->betaCtrl(m_Ctrl);
        str = "      " + BETAstr  + std::format("  = {:.3f}", m_Beta);
        strange += str + DEGstr  + EOLstr;
        BetaStab = -m_Beta;

        m_Phi = m_pPlPolar->phiCtrl(m_Ctrl);
        str = "      " + PHIstr   + std::format("  = {:.3f}", m_Phi);
        strange += str + DEGstr  + EOLstr;

        double mass = m_pPlPolar->massCtrl(m_Ctrl);
        str = std::format("      mass     = {:.3f} ", mass*Units::kgtoUnit());
        strange += str + Units::massUnitLabel()  + EOLstr;

        Vector3d CoG = m_pPlPolar->CoGCtrl(m_Ctrl);
        str = std::format("      CoG.x    = {:.3f} ", CoG.x*Units::mtoUnit());
        strange += str + Units::lengthUnitLabel()  + EOLstr;

        str = std::format("      CoG.z    = {:.3f} ", CoG.z*Units::mtoUnit());
        strange += str + Units::lengthUnitLabel()  + EOLstr;
        traceStdLog(strange);

        //reset the initial geometry before a new angle is processed
        traceStdLog("\n      Restoring the base mesh\n");
        m_pPlane->restoreMesh();
        m_pPA->restorePanels();

        traceStdLog("      Setting control positions\n");

        PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(m_pPlane);
        if(pPlaneXfl)
        {
            std::string str;
            if(m_pP4A && m_pPlane->isXflType())
            {
                pPlaneXfl->setRangePositions4(m_pPlPolar, m_Ctrl, str);
                m_pP4A->setQuadMesh(pPlaneXfl->quadMesh());
            }
            else if(m_pP3A)
            {
                pPlaneXfl->setRangePositions3(m_pPlPolar, m_Ctrl, str);
                m_pP3A->setTriMesh(m_pPlane->triMesh());
            }
            log += str;
        }

        if(m_pP4A && pPlaneXfl)
        {
            pPlaneXfl->quadMesh().rotate(m_Alpha, m_Beta, m_Phi);
            m_pP4A->setQuadMesh(pPlaneXfl->quadMesh());
        }
        else if(m_pP3A && m_pPlane)
        {
            m_pPlane->triMesh().rotate(m_Alpha, m_Beta, m_Phi);
            m_pP3A->setTriMesh(m_pPlane->triMesh());
        }

        if(decamberT6Active())
        {
            makeDecamberPanelMap(m_Alpha, m_Beta, m_Phi);
            m_DecJ3D = decambering::Jacobian3D(); // new geometry: the 3D Jacobian is rebuilt at the first decambering step
        }


        traceStdLog(log);

        traceStdLog("      Updating wake panels\n");
        // wake panels aligned with x-axis up to beta 11
        // wake panels aligned the with the freestream direction since beta 12
        // little or no difference to the results as long as the downwash is evaluated on the wake itself
        m_pPA->makeWakePanels(objects::windDirection(AlphaStab, 0.0), m_pPlPolar->bVortonWake());

        if(m_pPlPolar->bVortonWake())
        {
            m_pPA->clearVortons(); // from the previous operating point calculation
            m_pPA->m_VortexNeg.clear();
        }



        auto start = std::chrono::system_clock::now();

        traceStdLog("      Making the influence matrix...");
        m_pPA->makeInfluenceMatrix();

        auto end = std::chrono::system_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
        start = end;
        strange = std::format("     done in {:.3f} s\n", double(duration)/1000.0);

        traceStdLog(strange);

        if(m_pPA->m_bMatrixError) return false;
        if (isCancelled()) return true;

        if(!m_pPlPolar->isVLM())
        {
            m_pPA->addWakeContribution();
            if(m_pPA->m_bMatrixError) return false;
        }
        if (isCancelled()) return true;

        traceStdLog("      LAPACK - LU factorization...");

        if (!m_pPA->LUfactorize())
        {
            traceStdLog(" singular matrix, aborting\n");
            m_bError = true;
            return true;
        }

        end = std::chrono::system_clock::now();
        duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
        start = end;
        strange = std::format("       done in {:.3f} s\n", double(duration)/1000.0);

        traceStdLog(strange);

        traceStdLog("      Making source strengths...");
        m_pPA->makeSourceStrengths(objects::windDirection(m_Alpha, 0.0)); // unit source strengths
        traceStdLog("         done\n");

        // go through the loop at least once
        int nWakeIter = 1;
        if(m_pPolar3d->bVortonWake()) nWakeIter = std::max(nWakeIter, m_pPolar3d->VPWIterations());


        bool bViscLoopError = false;
        // initial velocity is 1 m/s, and is scaled at each iteration
        m_QInf = 1.0;
        if(m_pPlPolar->isAdjustedVelocity()) QInfStab = 1.0;

        // start the roll-up iterations
        if(s_bViscInitTwist || !bConvergedLast)     std::fill(m_gamma.begin(), m_gamma.end(), 0);
        if(s_bViscInitTwist || !bConvergedLast)     std::fill(m_Decamber2.begin(), m_Decamber2.end(), 0.0);


        traceStdLog("      Starting wake iterations\n");

        for(int ivw=0; ivw<nWakeIter; ivw++)
        {
            strange.clear();

            if(m_pPlPolar->bVortonWake())
                m_pPA->makeRHSVWVelocities(VVPW);

            bViscLoopError = false;
            int nViscIter = 1;
            if(m_pPlPolar->bViscousLoop()) nViscIter = std::max(nViscIter, s_ViscMaxIter);
            for(int inl=0; inl<nViscIter; inl++)
            {
                Vector3d VInf(objects::windDirection(AlphaStab, BetaStab)*m_QInf);
                std::fill(VField.begin(), VField.end(), VInf);
                if(decamberT6Active())          addDecamberVelField(VField);
                else if(m_pPlane->isXflType())  addTwistedVelField(m_QInf, AlphaStab, VField);

                // add the vorton induced velocities to the velocity field
                for(unsigned int iv=0; iv<VField.size(); iv++) VField[iv] += VVPW.at(iv);

//                m_pPA->makeSourceStrengths(VField);

                m_pPA->makeRHS(VField, m_pPA->m_uRHS, nullptr);

                m_pPA->backSubUnitRHS(m_pPA->m_uRHS.data(), nullptr, nullptr, nullptr, nullptr, nullptr);

/*                if(ivw==nWakeIter-1)
                {
                    for(int ip=0; ip<m_pPA->nPanels(); ip++)
                        qDebug(" {:17g}   {:17g}", m_pPA->m_Sigma.at(ip), m_pPA->m_uRHS.at(ip));
                }*/

                if(m_pPlPolar->isQuadMethod())
                    m_pP4A->m_Mu = m_pP4A->m_uRHS;
                else
                {
                    if(m_pPlPolar->isTriLinearMethod())
                        m_pP3A->m_Mu = m_pP3A->m_uRHS;
                    if(m_pPlPolar->isTriUniformMethod())
                        m_pPA->makeVertexDoubletDensities(m_pP3A->m_uRHS, m_pP3A->m_Mu);
                }

                computeInducedForces(0, 0, m_QInf); //  the mesh has been rotated, use the x-aligned wind direction

                if(m_pPlPolar->isAdjustedVelocity())
                {
                    std::string str;
                    double v = computeBalanceSpeeds(0, mass, m_bError, "      ", str);

                    if(v<=0.0)
                    {
                        traceStdLog("   " + str);
                        bViscLoopError = true;
                        break;
                    }
                    QInfStab *= v/m_QInf;
                }
                else
                {
                    strange = "\n";
                }

                scaleResultsToSpeed(m_QInf, QInfStab);

                // scale the calculated densities - required for Cp calc.
                for(unsigned int i=0; i<m_pPA->m_uRHS.size(); i++) m_pPA->m_uRHS[i] *= QInfStab/m_QInf;

                m_QInf = QInfStab; // set the velocity for the next iteration
                F.reset();
                if(m_pPlane->isXflType())
                {
                    for(int iw=0; iw<m_pPlane->nWings(); iw++)
                    {
                        F += m_WingForce.at(iw);
                    }
                }
                else
                {
                    F = m_WingForce.front();
                }
//                CL = F.dot(windNormal(AlphaStab, BetaStab))/m_pWPolar->referenceArea();
                CL = F.dot(objects::windNormal(0, 0))/m_pPlPolar->referenceArea();


                if(m_pPlPolar->isViscous() && m_pPlPolar->bViscousLoop())
                {
                    std::string strerr;
                    bool bVTwistOK = false;
                    if(decamberT6Active())
                    {
                        // two-mode decambering (decamber=1) instead of the virtual twist update, at the current speed
                        m_DecAlpha = 0.0; // the mesh has been rotated, x-aligned wind as computeInducedForces above
                        m_DecBeta  = 0.0;
                        m_DecQInf  = QInfStab;
                        m_DecVInf  = objects::windDirection(AlphaStab, BetaStab)*QInfStab;
                        m_pDecVVPW = &VVPW;
                        bVTwistOK = decamberStep(m_Ctrl, QInfStab, inl==0, error, strerr);
                        if(bVTwistOK) traceStdLog(strerr);
                    }
                    else bVTwistOK = updateVirtualTwist(QInfStab, error, strerr);
                    if(bVTwistOK)
                    {
                        str = std::format("         iter={:3d}   error={:9.5f}", inl+1, error);
                        str += DEGstr + "   ";
                        str += std::format(" CL={:9.5f}", CL);
                        traceStdLog(str + strange);
                    }
                    else
                    {
                        traceStdLog(strerr);
                        bViscLoopError = true;
                        break; // break viscous iterations
                    }
                }

                if(error<s_ViscAlphaPrecision) break;


                if (isCancelled()) return true;
            } // end viscous loop

            if(m_pPlPolar->isViscous() && m_pPlPolar->bViscousLoop())
            {
                if(!bViscLoopError)
                {
                    if(error<s_ViscAlphaPrecision)
                    {
                        str = "         --- Converged ---\n\n";
                        traceStdLog(str);
                        bConvergedLast = true;
                    }
                    else
                    {
                        str = "         Unconverged, max number of iterations exceeded, skipping operating point\n\n";
                        traceStdLog(str);
                        m_bError = true;
                        bConvergedLast = false;
                        bViscLoopError = true;
                    }
                }
                else
                {
                    str = "         Error in the viscous loop, skipping the operating point\n\n";
                    traceStdLog(str);
                    bConvergedLast = false;
                    m_bWarning = true;
                    continue;
                }
            }

            if(bViscLoopError) break; // break wake iterations
            if(m_bStopVPWIterations) break; // user requested interruption

            // advect the vortons
//            advectVortons(AlphaStab, 0, QInfStab, 0);
            if(m_pPolar3d->bVortonWake()) advectVortons(0, 0, QInfStab, 0); // v7.24 check

            // add a vorton row and clean inactive vortons
            if(m_pPolar3d->bVortonWake()) makeVortonRow(0);

            if(s_bLiveUpdate )
            {
                traceVPWLog(m_Ctrl);
            }

            if(m_pPlPolar->bVortonWake())
                traceStdLog(std::format("      VPW iteration {:3d}/{:3d}      CL={:9.5f}\n", ivw+1, nWakeIter, CL));

            if(isCancelled()) return true;
        } // end VPW loop

        traceStdLog(EOLstr);

        if(bViscLoopError) continue; // move on to the next operating point calculation

        computeInducedDrag(0, 0, QInfStab);


        m_pPA->makeLocalVelocities(m_pPA->m_uRHS, m_pPA->m_vRHS, m_pPA->m_wRHS,
                                   m_pPA->m_uVLocal, m_pPA->m_vVLocal, m_pPA->m_wVLocal, objects::windDirection(0, 0)*m_QInf); // only using first

        std::fill(VField.begin(), VField.end(), objects::windDirection(0, 0)*QInfStab);
        m_pPA->computeOnBodyCp(VField, m_pPA->m_uVLocal, m_pPA->m_Cp);

        strange = std::format("      Calculating plane for control parameter={:.3f}\n", m_Ctrl);
        traceStdLog(strange);

        PlaneOpp *pPOpp = computePlane(m_Ctrl, m_Alpha, BetaStab, m_Phi, QInfStab, mass, CoG, true);
        traceStdLog(EOLstr);

        storePOpp(pPOpp);

        if (isCancelled()) return true;
    }

    return true;
}


/**
 * Makes the field of freestream velocity vectors on panels, taking into account virtual twist.
 * Used to make the RHS in the control loop.
*/
void PlaneTask::addTwistedVelField(double QInf, double alpha, std::vector<Vector3d> &VField) const
{
    addTwistedVelField(QInf, alpha, m_gamma, VField);
}


/**
 * Makes the field of freestream velocity vectors on panels with the twist of each plane station given in twist_deg.
 * Used with m_gamma by the viscous loop, and with the elastic twist by the aeroelastic option (item 15).
*/
void PlaneTask::addTwistedVelField(double QInf, double alpha, std::vector<double> const &twist_deg, std::vector<Vector3d> &VField) const
{
    if(!m_pPlane->isXflType()) return;
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);

    int iStrip = 0;
    int iPanel = 0;

    int coef = m_pPlPolar->bThinSurfaces() ? 1 : 2; // top and bottom surfaces
    if(m_pPlPolar->isTriangleMethod()) coef *= 2; // 2 triangles/quad
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl const *pWing = pPlaneXfl->wingAt(iw);
        int nWingPanels = m_pPlPolar->isQuadMethod() ? pWing->nPanel4() : pWing->nPanel3();
        int iWingPanel0=iPanel;
        for(int is=0; is<pWing->nSurfaces(); is++)
        {
            Surface const &surf = pWing->surfaceAt(is);

            // left tip patch
            if(m_pPlPolar->bThickSurfaces() && surf.isClosedLeftSide())
            {
                do
                {
                    assert(m_pPA->panelAt(iPanel)->isSidePanel());
//                    VField[iPanel] = VInf; // no virtual twist corrections for tip patches
                    iPanel++;
                }
                while (m_pPA->panelAt(iPanel)->isSidePanel());
            }

            //strips
            for(int iy=0; iy<surf.NYPanels(); iy++)
            {
                double alfa = alpha + twist_deg.at(iStrip);
                Vector3d VStrip(QInf * cos(alfa*PI/180.0), 0.0, QInf * sin(alfa*PI/180.0));
                for(int ix=0; ix<surf.NXPanels()*coef; ix++)
                {
                    if(m_pPA->panelAt(iPanel)->isSidePanel()) continue; // case of a middle gap with thick surfaces
                    VField[iPanel] = VStrip;
                    iPanel++;
                }
                iStrip++;
            }

            // right tip patch
            if(m_pPlPolar->bThickSurfaces() && surf.isClosedRightSide())
            {
                // there is a right tip patch in two cases
                //  - the wing is one-sided and closed at its inner side
                //  - the wing is two-side and the surface is the right tip surface
                if ( (!pWing->isTwoSided() && pWing->isClosedInnerSide()) ||
                      (pWing->isTwoSided() && surf.isTipRight()))
                do
                {
                    assert(m_pPA->panelAt(iPanel)->isSidePanel());
//                    VField[iPanel] = VInf; // no virtual twist corrections for tip patches
                    iPanel++;
                }
                while ((iPanel-iWingPanel0)<nWingPanels && (iPanel<m_pPA->nPanels()) && (m_pPA->panelAt(iPanel)->isSidePanel()));
            }
        }
    }
//    assert(iPanel==nPanels); not true if there is a fuselage
    assert(iStrip==m_pPlane->nStations());
}


/**
 Computationally Efficient Transonic and Viscous Potential Flow Aero-Structural Method for Rapid Multidisciplinary Design Optimization of Aeroelastic Wing Shaping Control, by Eric Ting and Daniel Chaparro,
  Advanced Modeling and Simulation (AMS) Seminar Series, NASA Ames Research Center, June 28, 2017
 */
bool PlaneTask::updateVirtualTwist(double QInf, double &error, std::string &logmsg)
{
    if(!m_pPlane->isXflType()) return false;

    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(m_pPlane);

    std::string logg;
    std::string strange, strong;

    Vector3d CoG; // dummy argument, unused
    Foil *pFoil0=nullptr;
    Foil *pFoil1=nullptr;

    double *Cp3Vtx=nullptr;
    int qrhs = 0;
    if(m_pPlPolar->isTriangleMethod())
    {
        Cp3Vtx = m_pP3A->m_Cp.data() + qrhs*3*m_pP3A->nPanels();
    }
    double *mu4=nullptr,*cp4=nullptr;
    if(m_pPlPolar->isQuadMethod())
    {
        mu4    = m_pP4A->m_Mu.data()    + qrhs*m_pP4A->m_Panel4.size();
        cp4    = m_pP4A->m_Cp.data()    + qrhs*m_pP4A->m_Panel4.size();
    }

    error = 0.0;

    int iStation = 0;
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl *pWing = pPlaneXfl->wing(iw);

        // compute the lift coefficient on strips
        if(m_pPlPolar->isTriangleMethod())
        {
            pWing->panel3ComputeStrips(m_pP3A->m_Panel3, m_pPlPolar, CoG, m_Alpha, m_Beta, QInf, Cp3Vtx, m_SpanDistFF[iw]);
        }
        else if(m_pPlPolar->isQuadMethod())
        {
            // Compute aero data on strips
            pWing->panel4ComputeStrips(m_pP4A->m_Panel4, m_pPlPolar, CoG, m_Alpha, m_Beta, QInf, cp4, mu4, m_SpanDistFF[iw]);
        }

        SpanDistribs const&sd = m_SpanDistFF.at(iw);

        int m=0;
        for(int jSurf=0; jSurf<pWing->nSurfaces(); jSurf++)
        {
            Surface const &surf = pWing->surface(jSurf);
            for(int k=0; k<surf.NYPanels(); k++)
            {
                double Re = sd.m_Chord.at(m) * QInf / m_pPlPolar->viscosity();

                double Cl_vlm = sd.m_Cl.at(m);

                double tau=0;
                pWing->getFoils(&pFoil0, &pFoil1, sd.m_StripPos.at(m), tau);
                double alpha_0 = Objects2d::getZeroLiftAngle(pFoil0, pFoil1, Re, tau);

                double aoa_effective = alpha_0 + (Cl_vlm/2.0/PI) *180.0/PI - m_gamma[iStation];
                bool bOutRe=false, bOutAlpha = false;
                double Re_lookup = Re;
                double aoa_lookup = aoa_effective;
                sweepcorrection::SweepSection sweepSec;
                if(m_ViscExt.m_bSweepCorrection)
                {
                    sweepSec = sweepcorrection::makeSection(sweepcorrection::stripSweep_deg(surf, k));
                    if(sweepSec.m_bActive)
                    {
                        // effective angle from the swept inviscid slope, so that the correction is the identity in the linear range
                        double aoa_swept = alpha_0 + sweepSec.angleFromLift_deg(Cl_vlm) - m_gamma[iStation];
                        Re_lookup = sweepSec.normalRe(Re);
                        aoa_lookup = sweepSec.normalAlpha(aoa_swept, alpha_0, Objects2d::getZeroLiftAngle(pFoil0, pFoil1, Re_lookup, tau));
                    }
                }
                double Cl_visc = Objects2d::getPlrPointFromAlpha(Polar::CL, pFoil0, pFoil1, Re_lookup, aoa_lookup, tau, bOutRe, bOutAlpha);
                Cl_visc = sweepSec.liftFromNormal(Cl_visc);

                if(bOutRe || bOutAlpha)
                {
                    strange = "       " + pWing->name() + std::format("  Span pos[{:d}]={:11g} ", m, sd.m_StripPos.at(m)*Units::mtoUnit());
                    strange += Units::lengthUnitLabel();
                    strange += ",  Re = ";
                    strong = std::format("{:.0f}", Re);
                    strange += strong;
                    logg += strange;
                    // interpolation error, makes no sense to continue
                    if(bOutAlpha)
                    {
                        strong = std::format(", aoa_effective={:7.3g}", aoa_effective) + DEGstr;
                        logg +=strong;
                    }
                    else if(bOutRe)
                    {
                        strong = std::format(", aoa_effective={:7.3g}", aoa_effective) + DEGstr;
                        logg += strong;
                    }
                    return false;
                }
                double delta = (Cl_visc-Cl_vlm)/2.0/PI *180.0/PI;

                error = std::max(error, fabs(delta));

                m_gamma[iStation] += delta * s_ViscRelax;
                m++; // wing station counter
                iStation++; // plane station counter
            }
        }
    }

    logmsg = logg;
    return true;
}


void PlaneTask::outputStateMatrices(PlaneOpp const *pPOpp)
{
    std::string strange, log;

    //____________________Longitudinal stability_____________

    strange = "      _____State matrices__________\n";
    log += strange;
    strange = "       Longitudinal state matrix\n";
    log += strange;
    for (int i=0; i<4; i++)
    {
        strange = std::format("        {:13g}      {:13g}      {:13g}      {:13g}\n", pPOpp->m_ALong[i][0], pPOpp->m_ALong[i][1], pPOpp->m_ALong[i][2], pPOpp->m_ALong[i][3]);
        log += strange;
    }


    //____________________Lateral stability_____________

    strange = "       Lateral state matrix\n";
    log += strange;

    for (int i=0; i<4; i++)
    {
        strange = std::format("        {:13g}      {:13g}      {:13g}      {:13g}\n", pPOpp->m_ALat[i][0], pPOpp->m_ALat[i][1], pPOpp->m_ALat[i][2], pPOpp->m_ALat[i][3]);
        log += strange;
    }

    strange ="\n";
    log += strange;

    //output control derivatives

    //build the control matrix
    for(int ie=0; ie<m_pPlPolar->nAVLCtrls(); ie++)
    {
        strange = "      _____Control Matrices for set " + m_pPlPolar->AVLCtrl(ie).name()+" __________\n";
        log += strange;

        strange = "       Longitudinal control matrix\n";
        log += strange;

        strange = std::format("      {:13g}\n      {:13g}\n      {:13g}\n      {:13g}\n\n",  pPOpp->m_BLong[ie][0],  pPOpp->m_BLong[ie][1],  pPOpp->m_BLong[ie][2],  pPOpp->m_BLong[ie][3]);
        log += strange;

        strange = "       Lateral control matrix\n";
        log += strange;

        strange = std::format("      {:13g}\n      {:13g}\n      {:13g}\n      {:13g}\n\n", pPOpp->m_BLat[ie][0], pPOpp->m_BLat[ie][1], pPOpp->m_BLat[ie][2], pPOpp->m_BLat[ie][3]);
        log += strange;
    }

    traceStdLog(log);
}


PlaneOpp* PlaneTask::computePlane(double ctrl, double alpha, double beta, double phi, double QInf, double mass,
                                  Vector3d const &CoG, bool bInGeomAxes)
{
    m_bViscClamped = false;
    m_ViscClampSummary.clear();
    m_BodyBL = BodyBLResult();

    if(QInf<PRECISION)
    {
        return nullptr; // <=0.0
    }

    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl *>(m_pPlane);

    m_QInf = QInf;
    Vector3d windD,windN;
    if(bInGeomAxes)
    {
        windD.set(1.0,0.0,0.0);
        windN.set(0.0,0.0,1.0);
    }
    else
    {
        windD.set(objects::windDirection(alpha, beta));
        windN.set(objects::windNormal(alpha, beta));
    }

    double const *mu3=(nullptr), *sigma3(nullptr), *Cp3Vtx(nullptr);
    if(m_pP3A && m_pPlPolar->isTriangleMethod())
    {
        mu3    = m_pP3A->m_Mu.data();
        sigma3 = m_pP3A->m_Sigma.data();
        Cp3Vtx = m_pP3A->m_Cp.data();
    }
    double const *mu4(nullptr), *sigma4(nullptr);
    double *cp4(nullptr);

    if(m_pPlPolar->isQuadMethod())
    {
        mu4    = m_pP4A->m_Mu.data();
        sigma4 = m_pP4A->m_Sigma.data();
        cp4    = m_pP4A->m_Cp.data();
    }

    m_AF.resetResults();
//    m_PartAF.resize(m_pPlane->nParts());

    if(m_pPlPolar->isType6())
    {
        m_AF.setOpp(alpha, m_Beta, m_Phi, QInf);
        for(int i=0; i<int(m_PartAF.size()); i++)  m_PartAF[i].setOpp(alpha, beta, m_Phi, QInf);
    }
    else
    {
        m_AF.setOpp(alpha, beta, m_pPlPolar->phi(), QInf);
        for(int i=0; i<int(m_PartAF.size()); i++)  m_PartAF[i].setOpp(alpha, beta, m_pPlPolar->phi(), QInf);
    }

    Vector3d Force, PlaneCP, Mi;

    if(pPlaneXfl)
    {
        int nWings = m_pPlane->nWings();
        Vector3d partforce;
        for(int iw=0; iw<nWings; iw++)
        {

            if(bInGeomAxes) partforce = objects::windToGeomAxes(m_WingForce.at(iw), alpha, beta);
            else            partforce = m_WingForce[iw];

//            if(m_pWPolar->isT6Polar()) partforce.y *= -1.0; // removed in v7.24 to be consistent with AVL

            Force += partforce;                           // (N/q), body axes
            m_PartAF[iw].setFff(partforce);
        }
    }


    if(pPlaneXfl)
    {
        const int nWings = m_pPlane->nWings();
        int iStation = 0;
        Vector3d partforce, partmi;
        for(int iw=0; iw<nWings; iw++)
        {
            WingXfl *pWing = pPlaneXfl->wing(iw);

            // tail wake option: keep the strip forces of the elevator, to scale them by eta_t
            if(m_ViscExt.m_bTailWake && m_ViscExt.m_bTailWakeApply && pWing->isElevator() && m_SpanDistFF[iw].m_Ext.size()!=pWing->nStations())
                m_SpanDistFF[iw].m_Ext.resize(pWing->nStations());

            //Compute aero forces and span distributions
            if(m_pPlPolar->isQuadMethod())
            {
                pWing->panel4ComputeInviscidForces(m_pP4A->m_Panel4, m_pPlPolar, CoG, alpha, beta, QInf, cp4, mu4, m_PartAF[iw]);
                pWing->panel4ComputeStrips(m_pP4A->m_Panel4, m_pPlPolar, CoG, alpha, beta, QInf, cp4, mu4, m_SpanDistFF[iw]);
            }
            else if(m_pPlPolar->isTriangleMethod())
            {
                pWing->panel3ComputeInviscidForces(m_pP3A->m_Panel3, m_pPlPolar, CoG, alpha, beta, Cp3Vtx, m_PartAF[iw]);
                pWing->panel3ComputeStrips(m_pP3A->m_Panel3, m_pPlPolar, CoG, alpha, beta, QInf, Cp3Vtx, m_SpanDistFF[iw]);
            }

            if(bInGeomAxes)
            {
                partforce = objects::windToGeomAxes(m_PartAF.at(iw).Fsum(), alpha, beta);
                partmi    = objects::windToGeomAxes(m_PartAF.at(iw).Mi(), alpha, beta);
            }
            else
            {
                partforce = m_PartAF.at(iw).Fsum();
                partmi    = m_PartAF.at(iw).Mi();
            }

            if(m_pPlPolar->isType6()) partforce.y *= -1.0;

            m_AF.addFsum(partforce);
            Mi += partmi;           //N.m/q
            m_PartAF[iw].setFsum(partforce);
            m_PartAF[iw].setMi(partmi);           //N.m/q


            if     (m_pPlPolar->isQuadMethod())     pWing->panelComputeBending(m_pP4A->m_Panel4, m_pPlPolar->bThinSurfaces(), m_SpanDistFF[iw]);
            else if(m_pPlPolar->isTriangleMethod()) pWing->panelComputeBending(m_pP3A->m_Panel3, m_pPlPolar->bThinSurfaces(), m_SpanDistFF[iw]);

            iStation += pWing->nStations();
            if(s_bCancel) return nullptr;
        }

        if(s_bCancel) return nullptr;

        iStation = 0;

        if(m_pPlPolar->isViscous())
        {
            if(m_pPlPolar->isViscInterpolated())
                traceStdLog("          Adding interpolated viscous drag...\n");
            else
                traceStdLog("          Calculating XFoil viscous drag on the fly...\n");

            for(int iw=0; iw<nWings; iw++)
            {
                WingXfl *pWing = pPlaneXfl->wing(iw);
                std::string logmsg;

                bool bViscOK = true;
                if(m_ViscExt.m_bStallDiagnostics) StallDiag::prepare(m_SpanDistFF[iw]);

                if(m_pPlPolar->isViscInterpolated())
                {
                    traceStdLog("             Processing "+ pWing->name() + EOLstr);
                    bool bWingClamped = false;
                    std::string clampSummary;
                    bViscOK = computeViscousDrag(pWing, alpha, beta, QInf, m_pPlPolar, CoG, iStation, m_SpanDistFF[iw], logmsg, bWingClamped, clampSummary);
                    if(logmsg.length()!=0)
                    {
                        traceStdLog("                ...Viscous interpolation warnings (values clamped):\n");
                        traceStdLog(logmsg);
                    }
                    if(bWingClamped)
                    {
                        m_bWarning = true;
                        m_bViscClamped = true;
                        m_ViscClampSummary = clampSummary; // last wing with clamping wins; good enough for a bounded UI hint
                    }
                }
                else
                {
                    traceStdLog("             Processing "+ pWing->name() +": " +
                                std::format("{:d} surfaces", pWing->nSurfaces()) +
                                EOLstr);
                    bViscOK = computeViscousDragOTF(pWing, alpha, beta, QInf, m_pPlPolar, CoG, m_pPlPolar->flapCtrls(iw), m_SpanDistFF[iw], logmsg);
                    if(logmsg.length()!=0)
                    {
                        traceStdLog("                ...XFoil OTF failures:\n");
                        traceStdLog(logmsg);
                    }
                }

                if(!bViscOK)
                {
                    m_bError = true;
                    return nullptr; // no point in calculating the rest
                }
                if(m_ViscExt.m_bStallDiagnostics)
                {
                    // output only: the strip results are read, the forces below are computed as without the diagnostics
                    std::string diaglog;
                    computeStallDiagnostics(pWing, iStation, m_SpanDistFF[iw], diaglog);
                    if(!diaglog.empty()) traceStdLog(diaglog);
                }
                pWing->computeViscousForces(m_pPlPolar, alpha, beta, m_SpanDistFF[iw], m_PartAF[iw]);
                m_AF.addProfileDrag(m_PartAF.at(iw).profileDrag());           //N/q
                m_AF.addMv(m_PartAF.at(iw).Mv());                             //N.m/q

                // fork fix (docs/upstream_issues.md U1): upstream never advanced the plane station counter here, so the
                // alpha-driven lookups of wing 2+ read wing 1's virtual twist m_gamma
                iStation += pWing->nStations();
            }
        }
        if(m_pPlPolar->isViscous() && m_ViscExt.m_bStallDiagnostics)
        {
            std::vector<SpanDistribs const*> sds;
            for(int iw=0; iw<nWings; iw++) sds.push_back(&m_SpanDistFF[iw]);
            traceStdLog("             " + StallDiag::summaryText(StallDiag::summarize(sds)) + EOLstr);
        }
        traceStdLog("             ...done.\n");
        if(s_bCancel) return nullptr;

        if(m_ViscExt.m_bTailWake)
        {
            // viscous wake of the main wing at the tail: eta_t (output), and applied to the tail's forces if requested
            std::string wakelog;
            bool bWakeOK = tailwake::compute(*pPlaneXfl, alpha, beta, QInf, m_SpanDistFF, wakelog);
            if(bWakeOK && m_ViscExt.m_bTailWakeApply)
                bWakeOK = tailwake::apply(*pPlaneXfl, alpha, beta, bInGeomAxes, m_pPlPolar->isType6(), m_pPlPolar->CoG(),
                                          m_SpanDistFF, m_AF, m_PartAF, Force, Mi, wakelog);
            if(!bWakeOK) m_bWarning = true;
            traceStdLog("          " + wakelog);
        }

        // add fuse contribution to Centre of Pressure position, to pressure moments and to viscous properties
        if(m_pPlane->hasFuse())
        {
            Fuse *pFuse = pPlaneXfl->fuse(0);
            int ipart = m_pPlane->nWings();
            if(!m_pPlPolar->bIgnoreBodyPanels())
            {
                Vector3d Force, Moment;
                if(m_pPlPolar->isTriangleMethod())
                    pFuse->computeAero(m_pP3A->m_Panel3, Cp3Vtx, m_pPlPolar, alpha, PlaneCP, Force, Moment);
                else if(m_pPlPolar->isQuadMethod())
                    pFuse->computeAero(m_pP4A->m_Panel4, cp4,    m_pPlPolar, alpha, PlaneCP, Force, Moment);

                if(bInGeomAxes)
                {
                    partforce = objects::windToGeomAxes(Force,  alpha, beta);
                    partmi    = objects::windToGeomAxes(Moment, alpha, beta);
                }
                else
                {
                    partforce = Force;
                    partmi    = Moment;
                }

                m_AF.addFsum(partforce);           // N/q
                if(m_pPlPolar->bFuseMi())
                {
                    Mi += partmi;               // N.m/q
                    m_PartAF[ipart].setFsum(partforce);                             // N/q
                    m_PartAF[ipart].setMi(partmi);                                 // N.m/q
                }
            }

            if(m_pPlPolar->hasFuseDrag())
            {
                Vector3d ForceFuse, Moment;
                pFuse->computeViscousForces(m_pPlPolar, alpha, QInf, ForceFuse, Moment);
                if(m_ViscExt.m_bBodyBL) applyBodyBL(pFuse, alpha, QInf, Cp3Vtx, ForceFuse);
                m_AF.addFuseDrag(ForceFuse.dot(windD));
                m_PartAF[ipart].setFuseDrag(ForceFuse.dot(windD));

//                Vector3d drag(windD*pFuse->AF().viscousDrag());

                Vector3d leverarm = (pPlaneXfl->fusePos(0)+pFuse->inertia().CoG_t())-CoG;
                m_AF.addMv(leverarm * ForceFuse);
                m_PartAF[ipart].setMv(leverarm * ForceFuse);
            }
        }
    }
    if(s_bCancel) return nullptr;

    if(m_pPlane->isSTLType())
    {
        //PlaneSTL
        if(bInGeomAxes)
            Force += objects::windToGeomAxes(m_WingForce.at(0), alpha, beta);
        else
            Force += m_WingForce.at(0);                           // (N/q), body axes

        AeroForces AF;
        if(m_pPlPolar && Cp3Vtx)
            computeInviscidAero(m_pP3A->m_Panel3, Cp3Vtx, m_pPlPolar, alpha, AF);
        m_AF.addFsum(AF.Fsum());
        Mi = AF.Mi();
    }

    // item 8: the propellers' thrust and torque reaction, only if requested
    if(m_bPropActive && m_ViscExt.m_bPropForces && !bInGeomAxes) addPropForces(QInf, CoG, Force, Mi);

    m_AF.setFff(Force);          // N/q, body axes
    m_AF.setMi(Mi);

    // add all extra drag
    if(m_pPlPolar && m_pPlPolar->hasExtraDrag())
    {
        m_AF.setExtraDrag(m_pPlPolar->extraDragTotal(m_AF.CL()));
    }

    Vector3d M0;
    for(int iw=0; iw<int(m_PartAF.size()); iw++) // only one if STL
    {
        M0 += m_PartAF.at(iw).M0();
    }
    m_AF.setM0(M0);

    if(s_bCancel) return nullptr;

    PlaneOpp *pPOpp(nullptr);
    if(m_pPlPolar)
    {
        if(m_pPlPolar->isType6())     beta = -beta;

        if(m_pPlPolar->isTriangleMethod())
        {
            pPOpp = createPlaneOpp(ctrl, alpha, beta, phi, QInf, mass, CoG, Cp3Vtx, mu3, sigma3);
        }
        else if (m_pPlPolar->isQuadMethod())
        {
            pPOpp = createPlaneOpp(ctrl, alpha, beta, phi, QInf, mass, CoG, cp4, mu4, sigma4);
        }
    }
    return pPOpp;
}


/**
 * Replaces the flat-plate fuselage drag by the body boundary layer drag (viscous extension item 9).
 * The body is sliced normal to x from the panel mesh if panels are present, else from the display triangulation; Ue/V comes from
 * the panel Cp only in the former case (triangle methods). The flat-plate force is kept if the body BL cannot run.
 * @param ForceFuse in: the flat-plate drag force, N/q; out: the body BL drag force along the wind direction, N/q
 */
bool PlaneTask::applyBodyBL(Fuse const *pFuse, double alpha, double QInf, double const *Cp3Vtx, Vector3d &ForceFuse)
{
    Vector3d const windD = objects::windDirection(alpha, 0.0);
    double const flatPlate = ForceFuse.dot(windD);   // N/q

    std::vector<BodyTriangle> tris;
    bool bHasCp = false;
    if(m_pPlPolar->isTriangleMethod() && m_pP3A && Cp3Vtx && !m_pPlPolar->bIgnoreBodyPanels() && pFuse->nPanel3()>0)
    {
        bHasCp = true;
        tris.reserve(pFuse->nPanel3());
        for(int p=0; p<pFuse->nPanel3(); p++)
        {
            Panel3 const &p3 = m_pP3A->m_Panel3.at(pFuse->firstPanel3Index() + p);
            BodyTriangle bt;
            for(int k=0; k<3; k++)
            {
                Node const &v = p3.vertices()[k];
                bt.x[k] = v.x;  bt.y[k] = v.y;  bt.z[k] = v.z;
                bt.cp[k] = Cp3Vtx[3*p3.index()+k];   // ASSUMPTION: Cp3Vtx[3*i+k] is the Cp at vertex k of panel i
            }
            tris.push_back(bt);
        }
    }
    else
    {
        for(Triangle3d const &t3 : pFuse->triangles())
        {
            BodyTriangle bt;
            for(int k=0; k<3; k++)
            {
                bt.x[k] = t3.vertexAt(k).x;  bt.y[k] = t3.vertexAt(k).y;  bt.z[k] = t3.vertexAt(k).z;
                bt.cp[k] = 0.0;
            }
            tris.push_back(bt);
        }
    }

    BodyBLResult res;
    res.m_FlatPlateOverQ_m2 = flatPlate;
    bool const bOk = BodyBL::solveFromMesh(tris, bHasCp, QInf, m_pPlPolar->viscosity(), m_ViscExt.m_BodyBLXtr, res);
    traceStdLog("             Fuselage body boundary layer:\n" + res.m_Log);
    if(!bOk)
    {
        m_bWarning = true;
        traceStdLog("             ...body boundary layer failed; the flat-plate fuselage drag is kept.\n");
        return false;
    }
    m_BodyBL = res;
    ForceFuse = windD * res.m_DragOverQ_m2;
    return true;
}


void PlaneTask::computeInviscidAero(std::vector<Panel3> const &panel3, const double *Cp3Vtx,
                                    PlanePolar const *pWPolar, double Alpha,
                                    AeroForces &AF) const
{
    double panellift(0);
    Vector3d PanelForce, LeverArm;
    AF.resetResults();

    //   Define wind axes
    Vector3d WindNormal = objects::windNormal(Alpha, 0.0);

    // Inviscid pressure forces
    Vector3d FiBodyAxes(0,0,0);
    Vector3d MiBodyAxes(0,0,0);
    Vector3d M0;
    for (unsigned int p=0; p<panel3.size(); p++)
    {
        Panel3 const &p3 = panel3.at(p);
        int index = p3.index();
        PanelForce = p3.normal() * (-Cp3Vtx[3*index]) * p3.area();     // N/q
        FiBodyAxes += PanelForce;                            // N/q

        panellift = PanelForce.dot(WindNormal);              // N/q
        M0       += p3.CoG() * panellift;                    // N.m/q

        LeverArm = p3.CoG() - pWPolar->CoG();                // m
        MiBodyAxes += LeverArm * PanelForce;                 // N.m/q
    }

    AF.setM0(M0);                           // N.m/q

    // project inviscid force on wind axes
    AF.setFsum(FiBodyAxes);
    // project inviscid moment on wind axes
    AF.setMi(MiBodyAxes);
}


void PlaneTask::scaleResultsToSpeed(double vOld, double vNew)
{
    //scale the circulation, strip force and downwash fields
    double ratio = vNew/vOld;

    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    if(pPlaneXfl)
    {
        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl const*pWing = pPlaneXfl->wingAt(iw);

            for(int m=0; m<pWing->nStations(); m++)
            {
                m_SpanDistFF[iw].m_F[m]     *= ratio*ratio;
                m_SpanDistFF[iw].m_Vd[m]    *= ratio;
                m_SpanDistFF[iw].m_Gamma[m] *= ratio;
            }
        }
    }

    m_pPA->scaleResultsToSpeed(ratio);
}


double PlaneTask::computeBalanceSpeeds(double Alpha, double mass, bool &bWarning, std::string const &prefix, std::string &log)
{
    Vector3d Force, WindN;
    WindN = objects::windNormal(Alpha, m_Beta);
    Force.set(0.0,0.0,0.0);

    if(m_pPlane->isXflType())
    {
        for(int iw=0; iw<m_pPlane->nWings(); iw++)
        {
            Force += m_WingForce.at(iw);
        }
    }
    else
    {
        Force = m_WingForce.front();
    }

    if(mass<1.e-6) traceStdLog(prefix + "Warning: zero mass - not possible to set a balance speed\n");

    double Lift =  Force.dot(WindN) ;      //N/q, for 1/ms
    if(Lift<=0.0)
    {
        log = prefix + "negative lift .... skipping the angle\n";

        bWarning  = true;
        return -100.0;
    }
    double v = sqrt(2.0* 9.81 * mass/m_pPlPolar->density()/Lift);
    log = prefix + "V" + INFstr + std::format("={:7.3f} ", v*Units::mstoUnit());
    log += Units::speedUnitLabel();
    return v;
}


double PlaneTask::computeGlideSpeed(double Alpha, double mass, std::string &log)
{
    std::string strange;
    Vector3d Force, WindNormal;

    WindNormal = objects::windNormal(Alpha, m_Beta);
    Force.set(0.0,0.0,0.0);

    for(int iw=0; iw<m_pPlane->nWings(); iw++)
    {
        Force += m_WingForce.at(iw);
    }
    double Lift =  Force.dot(WindNormal) ;      //N/q, for 1/ms
    if(Lift<=0.0)
    {
        log = ": negative lift, skipping the angle\n";

        m_bError  = true;
        return -100.0;
    }

    double CL = Lift/m_pPlPolar->referenceArea();
    double CDi = Force.dot(objects::windDirection(Alpha, m_Beta))/m_pPlPolar->referenceArea();
    double v0=0.1;    // m/s
    double v1=1000.0; // m/s
    double CDv1=0.0;

    int iter = 0;
    do
    {
        v0 = v1;
        int iStation = 0;
        CDv1 = 0.0;
        for(int iw=0; iw<m_pPlane->nWings(); iw++)
        {
            WingXfl *pWing = m_pPlane->wing(iw);
            //restore the saved results
//            pWing->setSpanDistFF(m_SpanDistFF.at(iw));
/*            computeViscousDrag(pWing, Alpha, 0.0, v0, m_pWPolar, Vector3d(), iStation);
            pWing->computeViscousForces(m_pWPolar, Alpha, m_Beta);
            CDv0 += pWing->AF().profileDrag();*/

            if(m_pPlPolar->isViscOnTheFly())
                computeViscousDragOTF(pWing, Alpha, 0.0, v1, m_pPlPolar, Vector3d(), m_pPlPolar->flapCtrls(iw), m_SpanDistFF[iw], strange);
            else
            {
                bool bClampedGlide = false;
                std::string clampSummaryGlide;
                computeViscousDrag(pWing, Alpha, 0.0, v1, m_pPlPolar, Vector3d(), iStation, m_SpanDistFF[iw], strange, bClampedGlide, clampSummaryGlide);
            }
            pWing->computeViscousForces(m_pPlPolar, Alpha, m_Beta, m_SpanDistFF[iw], m_PartAF[iw]);
            CDv1 += m_PartAF.at(iw).profileDrag(); // N/q

            iStation += pWing->nStations();
        }
//        CDv0 /= m_pWPolar->referenceArea();
        CDv1 /= m_pPlPolar->referenceArea();

//        v0 = sqrt(2*mass*9.81/m_pWPolar->density()/m_pWPolar->referenceArea()/sqrt(CL*CL+(CDi+CDv0)*(CDi+CDv0)));
        v1 = sqrt(2*mass*9.81/m_pPlPolar->density()/m_pPlPolar->referenceArea()/sqrt(CL*CL+(CDi+CDv1)*(CDi+CDv1)));

        iter++;
    }
    while(fabs(v1-v0)>0.01 && iter<100);

    if(fabs(v1-v0)>0.01)
    {
        log = ": could not find a stabilized velocity, skipping the angle";

        m_bError  = true;
        return -100.0;
     }
    else
    {
        log = "V" + INFstr + std::format("= {:g} ", v1*Units::mstoUnit()) + Units::speedUnitLabel();
        log += std::format(" converged in {:d} iterations", iter);
    }

    return v1;
}


void PlaneTask::computeInducedForces(double alpha, double beta, double QInf)
{
    if(m_pPlane->isXflType())
    {
        int nWings = m_pPlane->nWings();
        int pos = 0;
        for(int iw=0; iw<nWings; iw++)
        {
            WingXfl *pWing = m_pPlane->wing(iw);
            Vector3d forcebodyaxes;
            if(m_pPlPolar->isQuadMethod())
                m_pP4A->inducedForce(pWing->nPanel4(), QInf, alpha, beta, pos, forcebodyaxes, m_SpanDistFF[iw]);
            else if(m_pP3A && m_pPlPolar->isTriangleMethod())
                m_pP3A->inducedForce(pWing->nPanel3(), QInf, alpha, beta, pos, forcebodyaxes, m_SpanDistFF[iw]);

            //save the results... will save another FF calculation when computing the operating points
            m_WingForce[iw] = forcebodyaxes;     // N/q, body axes
//            m_SpanDistFF[iw] = pWing->spanDistFF();

            if      (m_pPlPolar->isTriangleMethod()) pos += pWing->nPanel3();
            else if (m_pPlPolar->isQuadMethod())     pos += pWing->nPanel4();

            if(isCancelled())return;
        }
    }
    else
    {
        m_WingForce[0].reset();
        m_pP3A->inducedForce(m_pPlane->nPanel3(), QInf, alpha, beta, 0, m_WingForce[0], m_SpanDistFF[0]);
    }
}


void PlaneTask::computeInducedDrag(double alpha, double beta, double QInf)
{
    Vector3d FFForceBodyAxes;

    PanelAnalysis::clearDebugPts();

    if(m_pPlane->isXflType())
    {
        int nWings = m_pPlane->nWings();

        int m0 = 0;
        int pos = 0;
        for(int iw=0; iw<nWings; iw++)
        {
            WingXfl *pWing = m_pPlane->wing(iw);
            if(m_pPolar3d->bVortonWake())
            {
                m_pPA->vortonDrag(alpha, beta, QInf, m0, pWing->nStations(), FFForceBodyAxes, m_SpanDistFF[iw]);
                m0 += pWing->nStations();
            }
            else
            {
                if(m_pPlPolar->isQuadMethod())
                    m_pP4A->trefftzDrag(pWing->nPanel4(), QInf, alpha, beta, pos, FFForceBodyAxes, m_SpanDistFF[iw]);
                else if(m_pPlPolar->isTriangleMethod())
                    m_pP3A->trefftzDrag(pWing->nPanel3(), QInf, alpha, beta, pos, FFForceBodyAxes, m_SpanDistFF[iw]);
            }
            m_WingForce[iw] += FFForceBodyAxes;     // N/q, body axes

            if      (m_pPlPolar->isTriangleMethod()) pos += pWing->nPanel3();
            else if (m_pPlPolar->isQuadMethod())     pos += pWing->nPanel4();

            if(isCancelled())return;
        }
    }
    else
    {
        // STL case
        if(m_pPolar3d->bVortonWake())
            m_pPA->vortonDrag(alpha, beta, QInf, 0, m_pPlane->nStations(), FFForceBodyAxes, m_SpanDistFF[0]);
        else
            m_pP3A->trefftzDrag(m_pPlane->nPanel3(), QInf, alpha, beta, 0, FFForceBodyAxes, m_SpanDistFF[0]);
        m_WingForce[0] += FFForceBodyAxes;     // N/q, body axes
    }
}


PlaneOpp *PlaneTask::createPlaneOpp(double ctrl, double alpha, double beta, double phi, double QInf, double mass, Vector3d const &CoG,
                                    double const *Cp, double const *Gamma, double const *Sigma, bool bCpOnly) const
{
    PlaneXfl const *pPlaneXfl = nullptr;
    if(m_pPlane->isXflType()) pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);

    int nPanel3=0, nPanel4=0;
    if(m_pPlPolar->isTriangleMethod()) nPanel3=m_pP3A->nPanels();
    else                              nPanel4=m_pP4A->nPanels();

    PlaneOpp *pPOpp = new PlaneOpp(m_pPlane, m_pPlPolar, nPanel4, nPanel3);
    if(!pPOpp) return nullptr;

    pPOpp->setTheStyle(m_pPlPolar->theStyle());
    pPOpp->setVisible(true);

    PlaneOpp *pLastPOpp(nullptr);
    if(m_PlaneOppList.size()) pLastPOpp = m_PlaneOppList.back();
    if(pLastPOpp) pPOpp->setLineColor(pLastPOpp->lineColor().darker(100));

    int iStation = 0;
    if(pPlaneXfl)
    {
        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl const*pWing = pPlaneXfl->wingAt(iw);

            pPOpp->addWingOpp(pWing->nPanel4());
            pPOpp->m_WingOpp[iw].createWOpp(pWing, m_pPlPolar, m_SpanDistFF.at(iw), m_PartAF.at(iw));

            if(m_pPlPolar->isViscous() && m_pPlPolar->bViscousLoop())
            {
                //save the virtual twist for the operating point display
                SpanDistribs &sd = pPOpp->m_WingOpp[iw].m_SpanDistrib;
                for(int is=0; is<pWing->nStations(); is++)
                {
                    sd.m_VTwist[is] = m_gamma.at(iStation);
                    iStation++;
                }
            }
        }
        if(decamberT6Active() || decamberT12Active()) storeDecamberExt(pPOpp);
    }

    WingOpp *pWOpp(nullptr);
    if(pPOpp->hasWOpp())
        pWOpp = &pPOpp->m_WingOpp[0];

    if(m_pPlPolar->isTriangleMethod())
    {
        unsigned long N = m_pP3A->nPanels();
        unsigned long N3 = N*3;
        if(Cp)    memcpy(pPOpp->m_Cp.data(),    Cp,      N3*sizeof(double));
        if(Gamma) memcpy(pPOpp->m_gamma.data(), Gamma,   N3*sizeof(double));
        if(Sigma) memcpy(pPOpp->m_sigma.data(), Sigma,   N *sizeof(double));
    }
    else if (m_pPlPolar->isQuadMethod())
    {
        int N = m_pP4A->nPanels();
        if(Cp)    memcpy(pPOpp->m_Cp.data(),    Cp,    N*sizeof(double));
        if(Gamma) memcpy(pPOpp->m_gamma.data(), Gamma, N*sizeof(double));
        if(Sigma) memcpy(pPOpp->m_sigma.data(), Sigma, N*sizeof(double));
    }


    pPOpp->m_bOut   = m_bViscClamped;
    pPOpp->m_ViscClampSummary = m_ViscClampSummary;
    pPOpp->m_BodyBL = m_BodyBL;

    pPOpp->m_Mass   = mass;
    pPOpp->m_CoG    = CoG;
    pPOpp->m_Inertia[0] = m_pPlPolar->Ixx();
    pPOpp->m_Inertia[1] = m_pPlPolar->Iyy();
    pPOpp->m_Inertia[2] = m_pPlPolar->Izz();
    pPOpp->m_Inertia[3] = m_pPlPolar->Ixz();


    pPOpp->setAlpha(alpha);
    pPOpp->setBeta(beta);
    pPOpp->setPhi(phi);
    pPOpp->setQInf(QInf);
    pPOpp->setCtrl(ctrl);

    pPOpp->m_bGround      = m_pPolar3d->bGroundEffect();
    pPOpp->m_bFreeSurface = m_pPolar3d->bFreeSurfaceEffect();
    pPOpp->m_GroundHeight = m_pPolar3d->groundHeight();

    pPOpp->m_AF = m_AF;

    if(bCpOnly) return pPOpp;

    int pos = 0;

    if(pPlaneXfl)
    {
        for(int iw=0;iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl const*pWing = pPlaneXfl->wingAt(iw);
            if(pWing && pPOpp->nWOpps()>iw)
            {
                pPOpp->m_WingOpp[iw].m_AF = m_PartAF.at(iw);

                pPOpp->m_WingOpp[iw].m_FlapMoment.clear();
                for (int i=0; i<pWing->nFlaps(); i++)
                {
                    pPOpp->m_WingOpp[iw].m_FlapMoment.push_back(pWing->flapMomentAt(i));
                }

                pPOpp->m_WingOpp[iw].m_dCp    = pPOpp->m_Cp.data()    + pos;
                pPOpp->m_WingOpp[iw].m_dG     = pPOpp->m_gamma.data() + pos;
                pPOpp->m_WingOpp[iw].m_dSigma = pPOpp->m_sigma.data() + pos;
                pos += pWing->nPanel3();
            }
        }
    }

    if(pPlaneXfl)
    {
        if(pPlaneXfl->hasMainWing())
        {
            double Cb = 0.0;
            for (int l=0; l<pPlaneXfl->wingAt(0)->nStations(); l++)
            {
                if(fabs(m_SpanDistFF[0].m_BendingMoment[l])>fabs(Cb)) Cb = m_SpanDistFF[0].m_BendingMoment[l];
            }
            if(pWOpp) pWOpp->m_MaxBending = Cb;
        }
    }

    pPOpp->m_FuseAF.clear();
    if(pPlaneXfl)
    {
        for(int ifuse=0; ifuse<pPlaneXfl->nFuse(); ifuse++)
        {
    //        pPOpp->m_FuseAF.push_back(m_pPlane->fuse(ifuse)->AF());
            pPOpp->m_FuseAF.push_back(m_PartAF.at(m_pPlane->nWings()+ifuse));
        }
    }

    if(m_pPlPolar->bVortonWake())
    {
        pPOpp->m_Vorton = m_pPA->m_Vorton;
        pPOpp->m_VortexNeg = m_pPA->m_VortexNeg;
    }
    return pPOpp;
}


bool PlaneTask::T7Loop()
{
    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl *>(m_pPlane);
    if(!pPlaneXfl)
    {
        traceStdLog("Type 7 calculations are only available for xfl-type planes\nAborting\n\n");
        return false;
    }

    std::string str, outstring;
    std::string log, strange;

    traceStdLog("\nSolving the problem... \n\n");

    if(m_ViscExt.m_bTailWake && m_ViscExt.m_bTailWakeApply)
    {
        traceStdLog("Note: tailwake_apply scales the tail forces of the trimmed point only (eta_t); it is NOT included in the stability "
                    "derivatives, the neutral point or the modes\n\n");
        m_bWarning = true;
    }

    m_pPA->m_nStations = m_pPlane->nStations();// for assertion checks only?

    m_Ctrl = 0.0;
    m_Beta = 0.0;
    m_Phi  = m_pPlPolar->phi();

    outputInertiaSummary();
    resetDownwashSamples();

    for (m_qRHS=0; m_qRHS<m_nRHS; m_qRHS++)
    {
        if(s_bCancel)
        {
            m_AnalysisStatus = xfl::CANCELLED;
            return false;
        }

        log.clear();

        m_Ctrl = m_T7CtrlList.at(m_qRHS);
        strange = std::format("\n   Processing control value= {:.3f}\n", m_Ctrl);
        traceStdLog(strange);

        m_pPlane->restoreMesh();
        pPlaneXfl->setFlaps(m_pPlPolar, m_Ctrl, outstring);


        if(m_pPlPolar->isQuadMethod())
        {
            m_pP4A->setQuadMesh(pPlaneXfl->quadMesh());
        }

        else if(m_pPlPolar->isTriangleMethod())
        {
            m_pP3A->setTriMesh(m_pPlane->triMesh());
        }

        m_pPA->makeWakePanels(objects::windDirection(0,0), false);

        if(!setLinearSolution()) continue;     // the matrix could not be built or factorized: no solution for this control value

        traceStdLog("   Making unit panel velocities...");
        m_pPA->makeLocalVelocities(m_pPA->m_uRHS, m_pPA->m_vRHS, m_pPA->m_wRHS, m_pPA->m_uVLocal, m_pPA->m_vVLocal, m_pPA->m_wVLocal, objects::windDirection(0,0));
        traceStdLog("   done\n");

        Vector3d CoG = m_pPlPolar->CoGCtrl(m_Ctrl);
        double mass = m_pPlPolar->massCtrl(m_Ctrl);

        outstring.clear();

        traceStdLog(outstring);
        if(isCancelled()) return true;

        // next find the balanced and trimmed conditions
        double AlphaEq(0), u0(0);

        traceStdLog("      Calculating trimmed conditions\n");

        if(!m_pPA->computeTrimmedConditions(mass, CoG, AlphaEq, u0, m_pPlPolar->bFuseMi()))
        {
            if(isCancelled()) return true;
            //no zero moment alpha
            str = std::format("      Unsuccessful attempt to trim the model for control position = {:.2f} - skipping.\n\n\n", m_Ctrl);
            traceStdLog(str);
            m_bError = true;
        }
        else
        {
            m_QInf = u0;

            traceStdLog("      Calculating far field forces...\n");
            computeInducedForces(AlphaEq, m_Beta, 1.0);
            computeInducedDrag(AlphaEq, m_Beta, 1.0);
            scaleResultsToSpeed(1.0, u0);

            if (isCancelled()) return true;

            str = "      Calculating Plane for "+ALPHAstr + std::format("={:.2f}", AlphaEq) + DEGstr + EOLstr;
            traceStdLog(str);
            PlaneOpp *pPOpp = computePlane(m_Ctrl, AlphaEq, m_Beta, m_Phi, u0, mass, CoG, false);
            if(!pPOpp)
            {
                traceStdLog("           Error generating the operating point... discarding\n\n");
                return true;
            }

            if (isCancelled()) return true;

            if(computeStability(pPOpp, true))
            {
                storePOpp(pPOpp);
            }
            traceStdLog("       Done operating point\n\n");
        }
    }

    return true;
}


bool PlaneTask::computeStability(PlaneOpp *pPOpp, bool bOutput)
{
    std::string str;
    // Compute stability and control derivatives in stability axes
    traceStdLog("             Calculating stability derivatives\n");
    m_pPA->computeStabilityDerivatives(pPOpp->alpha(), pPOpp->QInf(), pPOpp->cog(), m_pPlPolar->bFuseMi(), pPOpp->m_SD, m_Force0, m_Moment0);
    if(isCancelled()) return true;

    pPOpp->m_SD.resizeControlDerivatives(m_pPlPolar->nAVLCtrls());

    if(m_pPlPolar->hasActiveAVLControl())
    {
        computeControlDerivatives(m_Ctrl, pPOpp->alpha(), pPOpp->QInf(), pPOpp->m_SD); //single derivative, w.r.t. the polar's control variable
    }
    if(isCancelled()) return true;


    if(!m_bWakeCheckDone) checkWakeProximity();
    addViscousXu(pPOpp, pPOpp->m_SD, bOutput);
    if(m_pPlPolar->bAlphaDotDerivatives()) addAlphaDotDerivatives(pPOpp, pPOpp->m_SD, bOutput);

    pPOpp->m_SD.setMetaData(m_pPlPolar->referenceSpanLength(), m_pPlPolar->referenceChordLength(), m_pPlPolar->referenceArea(),
                            pPOpp->QInf(), pPOpp->mass(), pPOpp->cog().x, m_pPlPolar->density());
    pPOpp->m_SD.computeNDStabDerivatives();
    if (bOutput) outputNDStabDerivatives(pPOpp->QInf(), pPOpp->m_SD);


    // build the state matrices
    if(pPOpp->mass()<PRECISION)
    {
        traceStdLog("          Null mass - skipping calculation of eigenthings\n");
    }
    else
    {
        traceStdLog("          Calculating eigenthings\n");
        // Compute inertia in stability axes
        m_pPlPolar->Ixx();

        pPOpp->computeStabilityInertia(m_pPlPolar->inertia());

        pPOpp->buildStateMatrices(m_pPlPolar->nAVLCtrls());
        if(bOutput) outputStateMatrices(pPOpp);

        // Solve for eigenvalues

        if(!pPOpp->solveEigenvalues(str))
        {
            traceStdLog("             Unsuccessful attempt to compute eigenvalues\n");
            if(m_pPlPolar->isType7()) m_bError = true;
            else m_bWarning = true;
        }
        else
        {
            // output the eigenvalues
            traceStdLog("          Eigenthings computed successfully\n");
            if (bOutput)
            {
                pPOpp->outputEigen(str);
                traceStdLog(str+EOLstr);
            }
        }
    }
    return true;
}


bool PlaneTask::T123458Loop()
{
    resetDownwashSamples();
    std::string strange, str, outstring;

    traceStdLog("\nSolving the problem... \n\n");

    m_pPA->m_nStations = m_pPlane->nStations();// for assertion checks only?

    m_pPA->makeWakePanels(objects::windDirection(0,0), false);
    m_pPA->savePanels();

    if(!setLinearSolution()) return false;     // the matrix could not be built or factorized: no operating point can be computed

    traceStdLog("   Making unit panel velocities... ");
    int N = int(m_pPA->m_uVLocal.size());
    std::vector<Vector3d> uVLocal(N), vVLocal(N), wVLocal(N); // keep a copy since these velocity arrays are modified during the calculation of derivatives
    m_pPA->makeLocalVelocities(m_pPA->m_uRHS, m_pPA->m_vRHS, m_pPA->m_wRHS, uVLocal, vVLocal, wVLocal, objects::windDirection(0,0));

    traceStdLog("     done\n");

    Vector3d CoG = m_pPlPolar->CoGCtrl(m_Ctrl);
    double mass = m_pPlPolar->massCtrl(m_Ctrl);

    if(isCancelled()) return true;

    if(decamberT12Active())
    {
        makeDecamberPanelMap(0.0, 0.0, 0.0);
        if(int(m_DecStart1.size())==m_pPlane->nStations() && int(m_DecStart2.size())==m_pPlane->nStations())
        {
            m_gamma = m_DecStart1; // decambering continued from another run (hysteresis sweep)
            m_Decamber2 = m_DecStart2;
        }
    }

    m_nRHS = int(m_T8Opps.size());
    strange = std::format("   Calculating {:d} operating point", m_nRHS);
    if(m_nRHS>1) strange +="s";
    traceStdLog(EOLstr+strange+EOLstr);

    for(unsigned int io=0; io<m_T8Opps.size(); io++)
    {
        if(s_bCancel)
        {
            m_AnalysisStatus = xfl::CANCELLED;
            return false;
        }

        T8Opp const &t8opp = m_T8Opps.at(io);

        if(!t8opp.isActive()) continue;
        m_qRHS = io;
        m_Alpha = t8opp.alpha();
        m_Beta  = t8opp.beta();
        m_Phi   = m_pPlPolar->phi();
        m_QInf  = t8opp.Vinf();
        m_Ctrl  = 0.0;

        outstring = "     ";
        outstring += ALPHAstr + std::format("={:g}", m_Alpha) + DEGstr + ", ";
        outstring += BETAstr  + std::format("={:g}", m_Beta)  + DEGstr + ", ";
        outstring += PHIstr   + std::format("={:g}", m_Phi)   + DEGstr + ", ";

        if(m_pPlPolar->isType1() || m_pPlPolar->isType4() || m_pPlPolar->isType5() || m_pPlPolar->isType8())
            outstring += "V" + INFstr + std::format("={:g} ", m_QInf*Units::mstoUnit()) + Units::speedUnitLabel() + EOLstr;
        else
            outstring += "V" + INFstr + ": adjusted" + EOLstr;

        traceStdLog(outstring);

        if(!m_pPlPolar->isVLM())
        {
            traceStdLog("       Creating source strengths...\n");
            m_pPA->makeSourceStrengths(objects::windDirection(m_Alpha, m_Beta));
        }

        if(m_pPlPolar->isVLM())
            traceStdLog("       Calculating vortex circulations...\n");
        else
            traceStdLog("       Calculating doublet strengths...\n");

        m_pPA->makeUnitDoubletStrengths(m_Alpha, m_Beta);

        if(m_bAeroelastic)
        {
            // viscous extensions, item 15: replaces the rigid doublet strengths with those of the elastically twisted wings
            m_pPA->m_uVLocal = uVLocal;
            m_pPA->m_vVLocal = vVLocal;
            m_pPA->m_wVLocal = wVLocal;
            std::string elasticlog;
            bool const bElasticOk = solveAeroelastic(elasticlog);
            traceStdLog(elasticlog);
            if(!bElasticOk)
            {
                m_bError = true;
                continue;
            }
        }

        traceStdLog("       Calculating far field forces...\n");

        computeInducedForces(m_Alpha, m_Beta, 1.0);

        computeInducedDrag(  m_Alpha, m_Beta, 1.0);


        if(m_pPlPolar->isType1() || m_pPlPolar->isType5())
        {
            m_QInf = m_pPlPolar->velocity();
        }
        else if(m_pPlPolar->isType2() || m_pPlPolar->isType3())
        {
            std::string str;
            traceStdLog("       Calculating balance speeds...\n");
            if (m_pPlPolar->isFixedLiftPolar())
                m_QInf = computeBalanceSpeeds(m_Alpha, m_pPlPolar->mass(), m_bError, "", str);
            else if(m_pPlPolar->isGlidePolar())
                m_QInf = computeGlideSpeed(m_Alpha, m_pPlPolar->mass(), str);
            strange = "             " + str + EOLstr;
            traceStdLog(strange);
        }
        else if(m_pPlPolar->isType4())
        {
            m_QInf = t8opp.m_Vinf;
        }
        else if(m_pPlPolar->isType8())
        {
            m_QInf = t8opp.m_Vinf;
        }
        else
        {
            assert(false);
        }

        if(m_QInf<0) continue;

        if(m_bPropActive && !solvePropSlipstream(m_Alpha, m_Beta, m_pPlPolar->mass())) continue; // item 8: re-solves with the slipstream, sets m_QInf for T2/T3
        bool bDecambered = false;
        if(decamberT12Active())
        {
            traceStdLog("       Solving the decambering...\n");
            std::string declog;
            bDecambered = decamberT12Point(mass, declog);
            traceStdLog(declog);
            if(!bDecambered)
            {
                traceStdLog("       Decambering failed, skipping the operating point\n\n");
                m_bError = true;
                continue;
            }
        }

        scaleResultsToSpeed(1.0, m_QInf);

        if (isCancelled()) return true;

        traceStdLog("       Calculating on-body pressure coefficients...\n");
        std::vector<Vector3d> VLocal;
        std::vector<Vector3d> VInf(m_pPA->nPanels());
        std::fill(VInf.begin(), VInf.end(), objects::windDirection(m_Alpha, m_Beta));

        // Save a little time by restoring the unit velocty fields instead of recalculating them
        m_pPA->m_uVLocal = uVLocal;
        m_pPA->m_vVLocal = vVLocal;
        m_pPA->m_wVLocal = wVLocal;

        m_pPA->combineLocalVelocities(m_Alpha, m_Beta, VLocal);
        if(m_bAeroelastic) addElasticLocalVelocities(VLocal);
        if(m_bPropActive) addPropToCpInputs(VInf, VLocal);
        if(bDecambered) VLocal = m_DecULocal; // the local velocities of the decambered solution
        m_pPA->computeOnBodyCp(VInf, VLocal, m_pPA->m_Cp);
        if(m_bPropActive) correctPropCp(m_Alpha, m_Beta, m_pPA->m_Cp);
        if (isCancelled()) return true;

        str = "       Calculating plane\n";
        traceStdLog(str);
        PlaneOpp *pPOpp = computePlane(m_Ctrl, m_Alpha, m_Beta, m_pPlPolar->phi(), m_QInf, mass, CoG, false);
        if(!pPOpp)
        {
            traceStdLog("\n          Error generating the operating point... discarding\n\n");
            continue;
        }
        if(m_bAeroelastic) storeAeroelasticResults(pPOpp);

        if (isCancelled()) return true;

        if(m_bDerivatives)
        {
            traceStdLog("          Calculating derivatives and eigenthings\n");
            computeStability(pPOpp, true);
        }
        else
        {
            traceStdLog("          Skipping derivatives and eigenthings\n");
        }

        storePOpp(pPOpp);

        traceEndOppLog(m_Alpha);
        traceStdLog("          Done operating point\n\n");
    }

    return true;
}


void PlaneTask::storePOpp(PlaneOpp *pPOpp)
{
    if(!pPOpp) return;

    m_pPlPolar->addPlaneOpPointData(pPOpp);

    if(m_bKeepOpps)
    {
        m_PlaneOppList.push_back(pPOpp);
        Objects3d::insertPlaneOpp(pPOpp);
    }
    else            delete pPOpp;

}


void PlaneTask::outputNDStabDerivatives(double u0, StabDerivatives const &SD)
{

    double q = 1./2. * m_pPlPolar->density() * u0 * u0;
    double b   = m_pPlPolar->referenceSpanLength();
    double S   = m_pPlPolar->referenceArea();
    double mac = m_pPlane->mac();

    std::string str;
    std::string prefix("                ");
    std::string logmsg;

    // no OpPoint, we output the data to the log file
    str = "             Longitudinal derivatives\n";
    logmsg += str;
    str = std::format("Xu  = {:11.5g}         Cxu  = {:11.5g}\n", SD.Xu,SD.CXu);
    logmsg += prefix + str;
    str = std::format("Xw  = {:11.5g}         Cxa  = {:11.5g}\n", SD.Xw,SD.CXa);
    logmsg += prefix + str;
    str = std::format("Xq  = {:11.5g}         Cxq  = {:11.5g}\n", SD.Xq, SD.CXq);
    logmsg += prefix + str;
    str = std::format("Zu  = {:11.5g}         Czu  = {:11.5g}\n", SD.Zu, SD.CZu);
    logmsg += prefix + str;
    str = std::format("Zw  = {:11.5g}         CZa  = {:11.5g}\n", SD.Zw, SD.CZa);
    logmsg += prefix + str;
    str = std::format("Zq  = {:11.5g}         CZq  = {:11.5g}\n", SD.Zq, SD.CZq);
    logmsg += prefix + str;
    str = std::format("Mu  = {:11.5g}         Cmu  = {:11.5g}\n", SD.Mu, SD.Cmu);
    logmsg += prefix + str;
    str = std::format("Mw  = {:11.5g}         Cma  = {:11.5g}\n", SD.Mw, SD.Cma);
    logmsg += prefix + str;
    str = std::format("Mq  = {:11.5g}         Cmq  = {:11.5g}\n", SD.Mq, SD.Cmq);
    logmsg += prefix + str;

    if(m_pPlPolar->bAlphaDotDerivatives() && (fabs(SD.Zwp)>0.0 || fabs(SD.Mwp)>0.0))
    {
        // downwash lag estimate; same scaling as the q-derivatives so that the damping terms can be added
        double rho = m_pPlPolar->density();
        double S   = m_pPlPolar->referenceArea();
        double c   = m_pPlPolar->referenceChordLength();
        if(rho*S*c>PRECISION)
        {
            double CZad = SD.Zwp/(0.25*rho*S*c);
            double Cmad = SD.Mwp/(0.25*rho*S*c*c);
            str = std::format("Zwp = {:11.5g}         CZad = {:11.5g}   (estimate)\n", SD.Zwp, CZad);
            logmsg += prefix + str;
            str = std::format("Mwp = {:11.5g}         Cmad = {:11.5g}   (estimate)\n", SD.Mwp, Cmad);
            logmsg += prefix + str;
            str = std::format("Total pitch damping       Cmq+Cmad = {:11.5g}\n", SD.Cmq+Cmad);
            logmsg += prefix + str;
        }
    }

    str = std::format("Neutral Point position = {:g} ", SD.XNP*Units::mtoUnit()) + Units::lengthUnitLabel();
    str +="\n\n";
    logmsg += prefix + str;

    str = "             Lateral derivatives\n";
    logmsg += str;
    str = std::format("Yv  = {:11.5g}         CYb  = {:11.5g}\n", SD.Yv, SD.CYb);
    logmsg += prefix + str;
    str = std::format("Yp  = {:11.5g}         CYp  = {:11.5g}\n", SD.Yp, SD.CYp);
    logmsg += prefix + str;
    str = std::format("Yr  = {:11.5g}         CYr  = {:11.5g}\n", SD.Yr, SD.CYr);
    logmsg += prefix + str;
    str = std::format("Lv  = {:11.5g}         Clb  = {:11.5g}\n", SD.Lv, SD.Clb);
    logmsg += prefix + str;
    str = std::format("Lp  = {:11.5g}         Clp  = {:11.5g}\n", SD.Lp, SD.Clp);
    logmsg += prefix + str;
    str = std::format("Lr  = {:11.5g}         Clr  = {:11.5g}\n", SD.Lr, SD.Clr);
    logmsg += prefix + str;
    str = std::format("Nv  = {:11.5g}         Cnb  = {:11.5g}\n", SD.Nv, SD.Cnb);
    logmsg += prefix + str;
    str = std::format("Np  = {:11.5g}         Cnp  = {:11.5g}\n", SD.Np, SD.Cnp);
    logmsg += prefix + str;
    str = std::format("Nr  = {:11.5g}         Cnr  = {:11.5g}\n", SD.Nr, SD.Cnr);
    logmsg += prefix + str + EOLstr;

    //output control derivatives
    if(!m_pPlPolar->hasActiveAVLControl())
    {
        traceStdLog(logmsg);
        return;
    }

    str = "             Control derivatives\n";
    logmsg += str;
    for(int ie=0; ie<m_pPlPolar->nAVLCtrls(); ie++)
    {
        if(int(SD.ControlNames.size())>ie)
        {
            logmsg += prefix + SD.ControlNames.at(ie)  + EOLstr;
            logmsg += prefix + std::format("Xde = {:11.5g}         CXde = {:11.5g}\n", SD.Xde.at(ie), SD.Xde.at(ie)/(q*S));
            logmsg += prefix + std::format("Yde = {:11.5g}         CYde = {:11.5g}\n", SD.Yde.at(ie), SD.Yde.at(ie)/(q*S));
            logmsg += prefix + std::format("Zde = {:11.5g}         CZde = {:11.5g}\n", SD.Zde.at(ie), SD.Zde.at(ie)/(q*S));
            logmsg += prefix + std::format("Lde = {:11.5g}         CLde = {:11.5g}\n", SD.Lde.at(ie), SD.Lde.at(ie)/(q*S*b));
            logmsg += prefix + std::format("Mde = {:11.5g}         CMde = {:11.5g}\n", SD.Mde.at(ie), SD.Mde.at(ie)/(q*S*mac));
            logmsg += prefix + std::format("Nde = {:11.5g}         CNde = {:11.5g}\n", SD.Nde.at(ie), SD.Nde.at(ie)/(q*S*b));
        }
    }
    str ="\n";
    logmsg += str;

    traceStdLog(logmsg);
}


void PlaneTask::computeControlDerivatives(double t7ctrl, double alphaeq, double u0, StabDerivatives &SD)
{
    Vector3d WindDirection, Force, Moment, V0, is, js, ks;

    int N = 0;
    if      (m_pPlPolar->isQuadMethod())     N = m_pP4A->nPanels();
    else if (m_pPlPolar->isTriangleMethod()) N = m_pP3A->nPanels();

    double const *sigma = nullptr;
    if      (m_pPlPolar->isQuadMethod())     sigma = m_pP4A->m_Sigma.data();
    else if (m_pPlPolar->isTriangleMethod()) sigma = m_pP3A->m_Sigma.data();

    // Define the stability axes and the freestream velocity field
    double cosa = cos(alphaeq*PI/180.0);
    double sina = sin(alphaeq*PI/180.0);
    V0.set(u0*cosa, 0.0, u0*sina);
    WindDirection.set(cosa, 0.0, sina);
    is.set(-cosa, 0.0, -sina);
    js.set(  0.0, 1.0,   0.0);
    ks.set( sina, 0.0, -cosa);

    double DeltaCtrl = 0.001;

    for(int ie=0; ie<m_pPlPolar->nAVLCtrls(); ie++)
    {
        traceStdLog("             Processing control set " + m_pPlPolar->AVLCtrl(ie).name() + EOLstr);
        SD.ControlNames[ie] = m_pPlPolar->AVLCtrl(ie).name();
        if(!m_pPlPolar->AVLCtrl(ie).hasActiveAngle())
        {
            SD.Xde[ie] = SD.Yde[ie] = SD.Zde[ie] = SD.Lde[ie] = SD.Mde[ie] = SD.Nde[ie] = 0.0;
            traceStdLog("        No active gain... skipping\n\n");
            continue;
        }

        std::string outstring;
        m_pPA->restorePanels();
        if(m_pPlane->isXflType())
        {
            PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(m_pPlane);
            if(m_pP4A)
            {
                setControlPositions(pPlaneXfl, m_pPlPolar, m_pP4A->m_Panel4, DeltaCtrl, ie, outstring);
            }
            else if(m_pP3A)
            {
                setControlPositions(pPlaneXfl, m_pPlPolar, m_pP3A->m_Panel3,
                                    m_pP3A->m_pRefTriMesh->nodes(), DeltaCtrl, ie, outstring);
            }
        }
        m_pPA->makeWakePanels(objects::windDirection(0,0), false);

        //create the RHS
//        traceStdLog("         Making the unit RHS vectors...\n");
        std::vector<Vector3d> VField(N, V0);
//        Vector3d Omega;
//        m_pPA->makeUnitRHSVectors(); // could also use one RHS
//        m_pPA->combineUnitRHS(m_pPA->m_cRHS, V0, Omega);

        m_pPA->makeRHS(VField, m_pPA->m_cRHS, nullptr);

/*        std::string strong = "         Calculating the control derivatives\n\n";
        traceStdLog(strong);*/

        //LU solve
        m_pPA->backSubRHS(m_pPA->m_cRHS);

        // make node vertex array
        // only needed for triuniform method to align with TriLinAnalysis
        std::vector<double> cRHSVertex;
        double *muc = nullptr;
        Vector3d CoG = m_pPlPolar->CoGCtrl(t7ctrl);
        Vector3d VInf = objects::windDirection(alphaeq, 0.0) * u0;

        if(m_pPlPolar->isQuadMethod())
        {
            muc = m_pPA->m_cRHS.data();
            m_pPA->forces(muc, sigma, alphaeq, 0.0, CoG, m_pPlPolar->bFuseMi(), VField, Force, Moment);
        }
        else if(m_pPlPolar->isTriangleMethod())
        {
            std::vector<double> notanrhs(m_pPA->m_cRHS.size());
            m_pPA->makeLocalVelocities(m_pPA->m_cRHS, notanrhs, notanrhs, m_pPA->m_uVLocal, m_pPA->m_vVLocal, m_pPA->m_wVLocal, objects::windDirection(alphaeq, 0.0));
            if(m_pPlPolar->isTriUniformMethod() && m_pP3A)
            {
                cRHSVertex.resize(3*N);
                m_pP3A->makeVertexDoubletDensities(m_pPA->m_cRHS, cRHSVertex);
                muc = cRHSVertex.data();
            }
            else if(m_pPlPolar->isTriLinearMethod())
            {
                muc = m_pPA->m_cRHS.data();
            }

            std::fill(VField.begin(), VField.end(), VInf);
            m_pPA->computeOnBodyCp(VField, m_pPA->m_uVLocal, m_pPA->m_Cp);
            m_pPA->forces(muc, sigma, alphaeq, 0.0, CoG, m_pPlPolar->bFuseMi(), VField, Force, Moment);
        }

        // make the forward difference with nominal results
        // which gives the stability derivative for a rotation equal to deltaCtrl x gain
        SD.Xde[ie] = (Force  - m_Force0 ).dot(is) / DeltaCtrl;
        SD.Yde[ie] = (Force  - m_Force0 ).dot(js) / DeltaCtrl;
        SD.Zde[ie] = (Force  - m_Force0 ).dot(ks) / DeltaCtrl;
        SD.Lde[ie] = (Moment - m_Moment0).dot(is) / DeltaCtrl;  // N.m/ctrl
        SD.Mde[ie] = (Moment - m_Moment0).dot(js) / DeltaCtrl;
        SD.Nde[ie] = (Moment - m_Moment0).dot(ks) / DeltaCtrl;

        // user-defined correction, e.g. for viscous losses not captured by the inviscid solution
        double eta = m_pPlPolar->AVLCtrl(ie).effectiveness();
        if(fabs(eta-1.0)>1.e-6)
        {
            SD.Xde[ie] *= eta;
            SD.Yde[ie] *= eta;
            SD.Zde[ie] *= eta;
            SD.Lde[ie] *= eta;
            SD.Mde[ie] *= eta;
            SD.Nde[ie] *= eta;
            traceStdLog(std::format("        Control derivatives multiplied by the effectiveness factor {:.3g}\n", eta));
        }
    }

    m_pPA->restorePanels();
}


/**
 * Adds the profile, fuselage and extra drag to X_u. The stability derivatives are otherwise built from the inviscid forces only.
 * At constant alpha, D_visc = q.S.CDv so that dX/du = -2.D_visc/u0, neglecting the dependence of CDv on the Reynolds number.
 * The viscous contribution to X_w would require the viscous drag at perturbed angles of attack, and is left out.
 */
void PlaneTask::addViscousXu(PlaneOpp const *pPOpp, StabDerivatives &SD, bool bOutput)
{
    if(!m_pPlPolar->isViscous())
    {
        if(bOutput) traceStdLog("          Inviscid polar: X_u includes only the inviscid forces\n");
        return;
    }
    double u0 = pPOpp->QInf();
    if(u0<PRECISION) return;
    double Dvisc = 0.5*m_pPlPolar->density()*u0*u0 * pPOpp->aeroForces().viscousDrag(); // N
    double dXu = -2.0*Dvisc/u0;
    SD.Xu += dXu;
    if(bOutput)
        traceStdLog(std::format("          Viscous drag {:.4g} N added to X_u: dX_u = {:.4g} N.s/m\n", Dvisc, dXu));
}


/**
 * Estimates the downwash lag derivatives from the geometry, since the quasi-steady panel solution does not provide them.
 * The tail sees the wing's downwash with a delay l_t/V0, so that an increase of alpha at the rate alpha_dot adds a tail lift
 *     dL_t = q.S_t.a_t.(deps/dalpha).alpha_dot.l_t/V0
 * with a_t from Helmbold's formula.
 * deps/dalpha is computed from the panel solution, i.e. from the flow induced at the tail by the wing, the fuselage
 * and the wing's wake at alpha0 +/- 1 degree; this accounts for the actual geometry including the tail's position.
 * If the tail lies too close to the wing's wake sheet for the induced velocity to be reliable, the DATCOM low speed
 * method is used instead:
 *     deps/dalpha = 4.44 [K_A.K_lambda.K_H.sqrt(cos(Lambda_c/4))]^1.19
 *     K_A = 1/AR - 1/(1+AR^1.7),  K_lambda = (10-3.lambda)/7,  K_H = (1-|h_H/b|) / (2.l_H/b)^(1/3)
 * Z_wdot = -dL_t/alpha_dot/V0 and M_wdot = Z_wdot.l_t, in stability axes.
 */
void PlaneTask::addAlphaDotDerivatives(PlaneOpp const *pPOpp, StabDerivatives &SD, bool bOutput)
{
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    WingXfl const *pWing = pPlaneXfl ? pPlaneXfl->mainWing() : nullptr;
    WingXfl const *pTail = pPlaneXfl ? pPlaneXfl->elevator() : nullptr;
    if(!pWing || !pTail)
    {
        if(bOutput) traceStdLog("          Downwash lag derivatives: no main wing or no elevator - skipping\n");
        return;
    }

    double u0 = pPOpp->QInf();
    if(u0<PRECISION) return;

    // aerodynamic centre: area-weighted quarter-chord point of a wing's surfaces, in plane coordinates
    auto acPoint = [](WingXfl const *pW, double &xac, double &zac)
    {
        double area(0);
        xac = zac = 0.0;
        for(int js=0; js<pW->nSurfaces(); js++)
        {
            Surface const &surf = pW->surfaceAt(js);
            double ca = (surf.TA()-surf.LA()).norm();
            double cb = (surf.TB()-surf.LB()).norm();
            double sa = surf.spanLength()*(ca+cb)/2.0;
            Vector3d qa = surf.LA() + (surf.TA()-surf.LA())*0.25;
            Vector3d qb = surf.LB() + (surf.TB()-surf.LB())*0.25;
            xac  += (qa.x+qb.x)/2.0*sa;
            zac  += (qa.z+qb.z)/2.0*sa;
            area += sa;
        }
        if(area<PRECISION) return false;
        xac /= area;
        zac /= area;
        return true;
    };

    double xact(0), zact(0), xacw(0), zacw(0);
    if(!acPoint(pTail, xact, zact) || !acPoint(pWing, xacw, zacw)) return;

    double lt  = xact - pPOpp->cog().x;      // moment arm about the CoG
    double lH  = xact - xacw;                // distance of the tail behind the wing, for the downwash
    double hH  = zact - pWing->position().z; // height of the tail above the wing's root chord plane
    double bw  = pWing->planformSpan();
    double St  = pTail->planformArea();
    double ARt = pTail->aspectRatio();
    double ARw = pWing->aspectRatio();
    double lambda = pWing->taperRatio();
    double sweep  = pWing->averageSweep()*PI/180.0;
    auto helmbold = [](double AR) {return 2.0*PI*AR/(2.0+sqrt(AR*AR+4.0));}; // per radian
    double at = helmbold(ARt);

    if(lH<PRECISION || bw<PRECISION)
    {
        if(bOutput) traceStdLog("          Downwash lag derivatives: the elevator is not behind the main wing - skipping\n");
        return;
    }
    double KA = 1.0/ARw - 1.0/(1.0+pow(ARw, 1.7));
    double Kl = (10.0-3.0*lambda)/7.0;
    double KH0 = 1.0/cbrt(2.0*lH/bw);                     // tail in the wing's plane
    double KH  = std::max(0.0, 1.0-fabs(hH/bw))/cbrt(2.0*lH/bw);
    auto datcom = [&](double kh) {return 4.44*pow(std::max(0.0, KA*Kl*kh*sqrt(fabs(cos(sweep)))), 1.19);};
    double depsda0 = std::clamp(datcom(KH0), 0.0, 0.8);
    double depsdaDatcom = std::clamp(datcom(KH), 0.0, 0.8);

    // the method is selected in the polar and kept for the whole run, so that the results are smooth along the control range
    bool bPanel = m_pPlPolar->downwashMethod()==PlanePolar::PANELDOWNWASH;
    double depsdaPanel(0), eps0(0), gap(1.e10);
    if(bPanel)
    {
        if(!m_bDownwashSamplesSet)
        {
            std::string samplelog;
            selectDownwashSamples(pWing, pTail, m_pPlPolar->bRegularizedWake(), samplelog);
            traceStdLog(samplelog);
            if(m_DownwashSamples.empty() || m_DownwashCoverage<0.5) m_bWarning = true;
        }
        if(m_DownwashSamples.empty()) return; // reported once at the start of the run
        gap = downwashSampleGap(pWing);
        if(!computePanelDownwashGradient(pTail, pPOpp->alpha(), depsdaPanel, eps0))
        {
            traceStdLog("          WARNING: the downwash gradient could not be computed for this point - downwash lag derivatives not included\n");
            m_bWarning = true;
            return;
        }
    }
    else if(!m_bDownwashSamplesSet)
    {
        m_bDownwashSamplesSet = true;
        traceStdLog("          Downwash gradient method for this run: DATCOM\n");
    }
    double depsda = bPanel ? depsdaPanel : depsdaDatcom;
    if(bPanel && !m_pPlPolar->bRegularizedWake() && gap<0.03*pWing->MAC()) m_bWarning = true;
    double q = 0.5*m_pPlPolar->density()*u0*u0;

    double Zad = -q*St*at*depsda*lt/u0;  // N/(rad/s)
    double Mad = Zad*lt;                 // N.m/(rad/s)
    SD.Zwp = Zad/u0;
    SD.Mwp = Mad/u0;

    if(bOutput)
    {
        std::string str;
        str  = "          Downwash lag derivatives (estimate):\n";
        str += std::format("             tail arm from CoG l_t = {:.4g} m, S_t = {:.4g} m2, AR_t = {:.3g}, a_t = {:.3g}/rad\n", lt, St, ARt, at);
        str += std::format("             tail behind wing a.c. l_H = {:.4g} m, tail height above wing root chord plane h_H = {:.4g} m (h_H/b = {:.3f})\n", lH, hH, hH/bw);
        str += std::format("             AR_w = {:.3g}, taper = {:.3g}, sweep c/4 = {:.3g} deg\n", ARw, lambda, sweep*180.0/PI);
        if(bPanel)
        {
            str += std::format("             deps/dalpha (panel solution) = {:.3g}  <- used;  downwash at the tail at trim = {:.3g} deg\n",
                               depsdaPanel, eps0*180.0/PI);
            if(depsdaPanel<0.0 || depsdaPanel>0.8)
                str += "             WARNING: the panel downwash gradient is outside the usual 0-0.8 range - check the tail position and the wake\n";
            if(!m_pPlPolar->bRegularizedWake() && gap<0.03*pWing->MAC())
                str += std::format("             WARNING: a sample point lies {:.3g} m from the wing's wake sheet - the downwash gradient is unreliable at this point\n", gap);
        }
        str += std::format("             deps/dalpha (DATCOM)         = {:.3g}{}  (would be {:.3g} with the tail in the wing plane)\n",
                           depsdaDatcom, bPanel ? "" : "  <- used", depsda0);
        str += std::format("             Z_wdot = {:.4g} N.s2/m,  M_wdot = {:.4g} N.s2\n", SD.Zwp, SD.Mwp);
        if(fabs(SD.Mq)>PRECISION)
            str += std::format("             M_alphadot/M_q = {:.2f}\n", Mad/SD.Mq);
        traceStdLog(str);
    }
}


/**
 * Selects the sample points on the tail's quarter-chord line used to compute the downwash gradient from the panel solution.
 * Called once per run, at the first operating point, so that the same points are used for all the points of the run
 * and the results remain smooth along the control range.
 * Samples closer to the wing's wake sheet than 0.1 MAC are discarded, since the induced velocity is singular on the sheet,
 * as are those within 15% of the tail's semi-span from the plane's symmetry plane, which may lie inside the fuselage.
 */
void PlaneTask::selectDownwashSamples(WingXfl const *pWing, WingXfl const *pTail, bool bRegularized, std::string &log)
{
    m_bDownwashSamplesSet = true;
    m_DownwashSamples.clear();
    m_DownwashWeights.clear();
    m_DownwashCoverage = 0.0;

    double halfspan = pTail->planformSpan()/2.0;
    double gapmin = 0.1*pWing->MAC();
    double wtotal(0), wused(0);
    int nCandidates(0), nFuse(0), nWake(0);
    int const NSTATIONS = 5;
    for(int js=0; js<pTail->nSurfaces(); js++)
    {
        Surface const &surf = pTail->surfaceAt(js);
        for(int k=0; k<NSTATIONS; k++)
        {
            double tau = (double(k)+0.5)/double(NSTATIONS);
            Vector3d le = surf.LA() + (surf.LB()-surf.LA())*tau;
            Vector3d te = surf.TA() + (surf.TB()-surf.TA())*tau;
            double w = (te-le).norm() * surf.spanLength()/double(NSTATIONS);
            Vector3d pt = le + (te-le)*0.25;
            wtotal += w;
            nCandidates++;
            if(fabs(pt.y)<0.15*halfspan) {nFuse++; continue;}

            m_DownwashSamples.push_back(pt);
            m_DownwashWeights.push_back(w);
            if(!bRegularized && wakeGaps(pWing, {pt}).front()<gapmin)
            {
                m_DownwashSamples.pop_back();
                m_DownwashWeights.pop_back();
                nWake++;
                continue;
            }
            wused += w;
        }
    }
    m_DownwashCoverage = wtotal>0.0 ? wused/wtotal : 0.0;

    log  = std::format("          Downwash gradient method for this run: panel solution{}, {:d} of {:d} tail stations sampled ({:.0f}% of the tail span)\n",
                       bRegularized ? std::format(", regularized wake (Lamb-Oseen core {:.3g} m at the trailing edge)", 0.025*pWing->MAC()) : std::string(),
                       int(m_DownwashSamples.size()), nCandidates, m_DownwashCoverage*100.0);
    if(nFuse) log += std::format("             {:d} stations near the symmetry plane skipped (may be inside the fuselage)\n", nFuse);
    if(nWake) log += std::format("             {:d} stations closer than 0.1 MAC to the wing's wake sheet skipped\n", nWake);
    if(m_DownwashSamples.empty())
        log += "          WARNING: no tail station is usable - the downwash lag derivatives are not included in this run\n";
    else if(m_DownwashCoverage<0.5)
        log += "          WARNING: less than half of the tail span is sampled - the downwash gradient is uncertain for this run\n";
}


/** Returns, for each point, the vertical distance to the wing's wake sheet; 1.e10 if the point is not above or below the sheet */
std::vector<double> PlaneTask::wakeGaps(WingXfl const *pWing, std::vector<Vector3d> const &pts) const
{
    std::vector<double> gaps(pts.size(), 1.e10);
    bool bTri = m_pPlPolar->isTriangleMethod();
    int N = m_pPA->nPanels();
    for(int i=0; i<N; i++)
    {
        bool bWing = bTri ? pWing->hasPanel3(i) : pWing->hasPanel4(i);
        if(!bWing) continue;
        Panel const *pPanel = m_pPA->panelAt(i);
        if(!pPanel->isTrailing()) continue;
        int iw = pPanel->iWake();
        while(iw>=0)
        {
            double xmin(1e10), xmax(-1e10), ymin(1e10), ymax(-1e10), z(0);
            int inext = -1;
            if(bTri)
            {
                if(iw>=int(m_pP3A->m_WakePanel3.size())) break;
                Panel3 const &pw = m_pP3A->m_WakePanel3.at(iw);
                for(int iv=0; iv<3; iv++)
                {
                    xmin = std::min(xmin, pw.vertexAt(iv).x); xmax = std::max(xmax, pw.vertexAt(iv).x);
                    ymin = std::min(ymin, pw.vertexAt(iv).y); ymax = std::max(ymax, pw.vertexAt(iv).y);
                }
                z = pw.CoG().z;
                inext = pw.iDownstream();
            }
            else
            {
                if(iw>=int(m_pP4A->m_WakePanel4.size())) break;
                Panel4 const &pw = m_pP4A->m_WakePanel4.at(iw);
                for(int iv=0; iv<4; iv++)
                {
                    xmin = std::min(xmin, pw.vertex(iv).x); xmax = std::max(xmax, pw.vertex(iv).x);
                    ymin = std::min(ymin, pw.vertex(iv).y); ymax = std::max(ymax, pw.vertex(iv).y);
                }
                z = pw.CoG().z;
                inext = pw.iPD();
            }
            for(unsigned int ip=0; ip<pts.size(); ip++)
            {
                Vector3d const &P = pts.at(ip);
                if(P.x>=xmin && P.x<=xmax && P.y>=ymin && P.y<=ymax) gaps[ip] = std::min(gaps[ip], fabs(P.z-z));
            }
            iw = inext;
        }
    }
    return gaps;
}


/** Returns the smallest vertical distance between the downwash sample points and the main wing's wake sheet */
double PlaneTask::downwashSampleGap(WingXfl const *pWing) const
{
    double gap = 1.e10;
    for(double g : wakeGaps(pWing, m_DownwashSamples)) gap = std::min(gap, g);
    return gap;
}


/**
 * Returns the velocity induced at C by all the wake panels, each evaluated as the vortex ring equivalent to a uniform doublet panel,
 * with a Lamb-Oseen core. The core radius models the thickness of the viscous wake:
 *     r_c = coreTE.sqrt(1 + x/refLength), x being the distance from the trailing edge.
 * Same normalization as the solver's doublet velocities.
 */
Vector3d PlaneTask::regularizedWakeVelocity(Vector3d const &C, double const *Mu, double coreTE, double refLength) const
{
    Vector3d VT;
    bool bTri = m_pPlPolar->isTriangleMethod();
    int N = m_pPA->nPanels();
    auto ringVelocity = [&](Vector3d const *nodes, int nNodes, double rc)
    {
        Vector3d V;
        for(int k=0; k<nNodes; k++)
            V += vortexInducedVelocity(nodes[k], nodes[(k+1)%nNodes], C, rc, Vortex::LAMB_OSEEN);
        return V*(4.0*PI);
    };

    for(int i=0; i<N; i++)
    {
        Panel const *pPanel = m_pPA->panelAt(i);
        if(!pPanel->isTrailing() || pPanel->iWake()<0) continue;
        double sign = pPanel->isBotPanel() ? -1.0 : 1.0;
        double mu = bTri ? (Mu[3*i+1]+Mu[3*i+2])/2.0 : Mu[i]; // uniform strength along the wake column
        if(fabs(mu)<1.e-30) continue;

        int iw = pPanel->iWake();
        double xTE = 0.0;
        bool bFirst = true;
        while(iw>=0)
        {
            Vector3d nodes[4];
            int nNodes(0), inext(-1);
            if(bTri)
            {
                if(iw>=int(m_pP3A->m_WakePanel3.size())) break;
                Panel3 const &pw = m_pP3A->m_WakePanel3.at(iw);
                for(int k=0; k<3; k++) nodes[k] = pw.vertexAt(k);
                nNodes = 3;
                inext = pw.iDownstream();
            }
            else
            {
                if(iw>=int(m_pP4A->m_WakePanel4.size())) break;
                Panel4 const &pw = m_pP4A->m_WakePanel4.at(iw);
                for(int k=0; k<4; k++) nodes[k] = pw.vertex(k);
                nNodes = 4;
                inext = pw.iPD();
            }
            double xc(0), xmin(1e10);
            for(int k=0; k<nNodes; k++) {xc += nodes[k].x/double(nNodes); xmin = std::min(xmin, nodes[k].x);}
            if(bFirst) {xTE = xmin; bFirst = false;}
            double rc = coreTE*sqrt(1.0 + std::max(0.0, xc-xTE)/refLength);
            VT += ringVelocity(nodes, nNodes, rc) * (mu*sign);
            iw = inext;
        }
    }
    return VT;
}


/**
 * Checks how close the main wing's wake sheet passes to the control points of the other surfaces.
 * A control point within about one panel size of the sheet feels a near-singular induced velocity in the main solution,
 * so that the tail's forces and the derived stability derivatives may be unreliable. Written once per run.
 */
void PlaneTask::checkWakeProximity()
{
    m_bWakeCheckDone = true;
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    WingXfl const *pMain = pPlaneXfl ? pPlaneXfl->mainWing() : nullptr;
    if(!pMain || !m_pPA || (!m_pP3A && !m_pP4A)) return;
    bool bTri = m_pPlPolar->isTriangleMethod();
    int N = m_pPA->nPanels();

    std::string str = "          Wake proximity check: main wing's wake sheet vs the control points of the other surfaces\n";
    bool bAny(false), bClose(false);
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl const *pW = pPlaneXfl->wingAt(iw);
        if(pW==pMain) continue;
        std::vector<Vector3d> pts;
        std::vector<double> sizes;
        for(int i=0; i<N; i++)
        {
            bool bIn = bTri ? pW->hasPanel3(i) : pW->hasPanel4(i);
            if(!bIn) continue;
            Panel const *pPanel = m_pPA->panelAt(i);
            pts.push_back(pPanel->CoG());
            sizes.push_back(sqrt(pPanel->area()));
        }
        if(pts.empty()) continue;
        std::vector<double> gaps = wakeGaps(pMain, pts);
        int nUnder(0), nClose(0);
        double gapmin(1.e10), ratiomin(1.e10);
        for(unsigned int ip=0; ip<pts.size(); ip++)
        {
            if(gaps[ip]>=1.e9) continue;
            nUnder++;
            gapmin = std::min(gapmin, gaps[ip]);
            ratiomin = std::min(ratiomin, gaps[ip]/std::max(sizes[ip], 1.e-12));
            if(gaps[ip]<sizes[ip]) nClose++;
        }
        bAny = true;
        if(nUnder==0)
            str += "             " + pW->name() + ": not above or below the wake sheet\n";
        else
            str += std::format("             {}: min gap = {:.4g} m ({:.2f} panel sizes); {:d} of {:d} control points within one panel size of the sheet\n",
                               pW->name(), gapmin, ratiomin, nClose, int(pts.size()));
        if(nClose>0) bClose = true;
    }
    if(!bAny) return;
    if(bClose)
    {
        str += "          WARNING: the wake sheet passes within one panel size of some control points; the forces on these surfaces and\n"
               "                   the stability derivatives which depend on them (Cma, Cmq, control derivatives) may be unreliable.\n";
        if(m_pPlPolar->bThinSurfaces())
            str += "                   Thin surfaces use velocity boundary conditions, which are the most sensitive to the wake's proximity.\n";
        str += "                   Consider offsetting the surface vertically, or comparing with a slightly different tail height.\n";
        m_bWarning = true;
    }
    traceStdLog(str);
}


/**
 * Computes the downwash gradient at the tail from the panel solution, using the sample points selected for the run.
 * The flow induced by all panels except the tail's own, i.e. wing, fuselage and wing wake, is evaluated at the samples
 * for unit-speed solutions at alpha0 +/- 1 degree, reconstructed from the unit RHS.
 * The solver's doublet and source arrays are restored on exit.
 */
bool PlaneTask::computePanelDownwashGradient(WingXfl const *pTail, double alpha0, double &depsda, double &eps0)
{
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    WingXfl const *pMain = pPlaneXfl ? pPlaneXfl->mainWing() : nullptr;
    bool bRegularized = m_pPlPolar->bRegularizedWake() && pMain;
    double coreTE = pMain ? 0.025*pMain->MAC() : 0.0;
    double refLength = pMain ? pMain->MAC() : 1.0;
    if(!m_pPA || (!m_pP3A && !m_pP4A) || m_DownwashSamples.empty()) return false;
    bool bTri = m_pPlPolar->isTriangleMethod();
    int N = m_pPA->nPanels();
    int nMu = bTri ? 3 : 1;
    if(int(m_pPA->m_Mu.size())<N*nMu || int(m_pPA->m_Sigma.size())<N) return false;

    std::vector<double> mu0    = m_pPA->m_Mu;
    std::vector<double> sigma0 = m_pPA->m_Sigma;
    auto meanDownwash = [&](double alpha)
    {
        m_pPA->makeSourceStrengths(objects::windDirection(alpha, 0.0));
        m_pPA->makeUnitDoubletStrengths(alpha, 0.0);
        std::vector<double> mu    = m_pPA->m_Mu;
        std::vector<double> sigma = m_pPA->m_Sigma;
        for(int i=0; i<N; i++)
        {
            bool bTail = bTri ? pTail->hasPanel3(i) : pTail->hasPanel4(i);
            if(!bTail) continue;
            sigma[i] = 0.0;
            for(int k=0; k<nMu; k++) mu[nMu*i+k] = 0.0; // also removes the tail's own wake
        }
        Vector3d VInf = objects::windDirection(alpha, 0.0);
        double eps(0), wsum(0);
        for(unsigned int is=0; is<m_DownwashSamples.size(); is++)
        {
            Vector3d V;
            m_pPA->getVelocityVector(m_DownwashSamples.at(is), mu.data(), sigma.data(), V, Vortex::coreRadius(), false, true);
            if(bRegularized)
            {
                // replace the singular wake contribution by the regularized one
                Vector3d Vwake;
                m_pPA->getVelocityVector(m_DownwashSamples.at(is), mu.data(), sigma.data(), Vwake, Vortex::coreRadius(), true, true);
                V += regularizedWakeVelocity(m_DownwashSamples.at(is), mu.data(), coreTE, refLength) - Vwake;
            }
            V += VInf;
            eps  += (alpha*PI/180.0 - atan2(V.z, V.x)) * m_DownwashWeights.at(is);
            wsum += m_DownwashWeights.at(is);
        }
        return eps/wsum;
    };

    double const dalpha = 1.0; // degrees
    double epsp = meanDownwash(alpha0+dalpha);
    double epsm = meanDownwash(alpha0-dalpha);
    eps0 = meanDownwash(alpha0);
    m_pPA->m_Mu    = mu0;
    m_pPA->m_Sigma = sigma0;

    depsda = (epsp-epsm)/(2.0*dalpha*PI/180.0);
    return std::isfinite(depsda);
}


/** Writes the inertia used by the stability analysis, its source and a breakdown by component, as a check of the input data */
void PlaneTask::outputInertiaSummary()
{
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    PlanePolar const *pPolar = m_pPlPolar;
    double mass = pPolar->mass();
    Vector3d CoG = pPolar->CoG();
    double Ixx = pPolar->Ixx(), Iyy = pPolar->Iyy(), Izz = pPolar->Izz(), Ixz = pPolar->Ixz();

    std::string str = "\n   Inertia used by the stability analysis\n";
    if(pPolar->bAutoInertia())
        str += std::string("      Source: plane inertia") + (m_pPlane->bAutoInertia() ? ", computed from the parts and point masses\n" : ", custom values defined in the plane\n");
    else
        str += "      Source: custom values defined in the polar\n";
    str += std::format("      mass = {:.4g} kg,  CoG = ({:.4g}, {:.4g}) m\n", mass, CoG.x, CoG.z);
    str += std::format("      Ixx = {:.4g}  Iyy = {:.4g}  Izz = {:.4g}  Ixz = {:.4g} kg.m2   (body axes, about the CoG; rotated to stability axes at each alpha)\n", Ixx, Iyy, Izz, Ixz);

    // breakdown by component about the polar's CoG
    if(pPlaneXfl && mass>PRECISION)
    {
        struct Item {std::string name; double m; Vector3d pos; double ixx, iyy, izz;};
        std::vector<Item> items;
        auto add = [&](std::string const &name, double m, Vector3d const &pos, double ixx, double iyy, double izz)
        {
            Vector3d d = pos-CoG;
            items.push_back({name, m, pos, ixx+m*(d.y*d.y+d.z*d.z), iyy+m*(d.x*d.x+d.z*d.z), izz+m*(d.x*d.x+d.y*d.y)});
        };
        int nPointMasses = int(pPlaneXfl->inertia().pointMasses().size());
        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl const *pW = pPlaneXfl->wingAt(iw);
            nPointMasses += int(pW->inertia().pointMasses().size());
            add(pW->name(), pW->totalMass(), pW->CoG_t()+pW->position(), pW->Ixx_t(), pW->Iyy_t(), pW->Izz_t());
        }
        for(int ifu=0; ifu<pPlaneXfl->nFuse(); ifu++)
        {
            Fuse const *pF = pPlaneXfl->fuseAt(ifu);
            nPointMasses += int(pF->inertia().pointMasses().size());
            add(pF->name(), pF->totalMass(), pF->CoG_t()+pF->position(), pF->Ixx_t(), pF->Iyy_t(), pF->Izz_t());
        }
        for(PointMass const &pm : pPlaneXfl->inertia().pointMasses())
            add(pm.tag().length() ? pm.tag() : std::string("point mass"), pm.mass(), pm.position(), 0.0, 0.0, 0.0);

        double sx(0), sy(0), sz(0), sm(0);
        for(Item const &it : items) {sx+=it.ixx; sy+=it.iyy; sz+=it.izz; sm+=it.m;}

        str += "      Breakdown about the CoG, including the parallel axis terms (wing and fuselage values include their own point masses):\n";
        str += "         component                 mass(kg)    x(m)     z(m)   Ixx(%)  Iyy(%)  Izz(%)\n";
        for(Item const &it : items)
        {
            std::string name = it.name;
            name.resize(24, ' ');
            str += std::format("         {} {:9.4g} {:8.4g} {:8.4g} {:7.1f} {:7.1f} {:7.1f}\n", name, it.m, it.pos.x, it.pos.z,
                               sx>0 ? 100.0*it.ixx/sx : 0.0, sy>0 ? 100.0*it.iyy/sy : 0.0, sz>0 ? 100.0*it.izz/sz : 0.0);
        }
        str += std::format("         sum of components: mass = {:.4g} kg, Ixx = {:.4g}, Iyy = {:.4g}, Izz = {:.4g} kg.m2\n", sm, sx, sy, sz);

        if(nPointMasses==0)
            str += "      WARNING: the plane has no point masses; structure-only inertia usually underestimates the real inertia\n";
        if(!pPolar->bAutoInertia() && (fabs(Ixx-sx)>0.05*fabs(sx) || fabs(Iyy-sy)>0.05*fabs(sy) || fabs(Izz-sz)>0.05*fabs(sz)))
            str += "      WARNING: the polar's inertia differs by more than 5% from the plane's current components\n";

        // nondimensional radii of gyration, Roskam's definitions
        double xmin(1.e10), xmax(-1.e10);
        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl const *pW = pPlaneXfl->wingAt(iw);
            for(int js=0; js<pW->nSurfaces(); js++)
            {
                Surface const &surf = pW->surfaceAt(js);
                xmin = std::min({xmin, surf.LA().x, surf.LB().x});
                xmax = std::max({xmax, surf.TA().x, surf.TB().x});
            }
        }
        if(m_pP3A) for(Panel3 const &p3 : m_pP3A->m_Panel3) for(int iv=0; iv<3; iv++) {xmin = std::min(xmin, p3.vertexAt(iv).x); xmax = std::max(xmax, p3.vertexAt(iv).x);}
        if(m_pP4A) for(Panel4 const &p4 : m_pP4A->m_Panel4) for(int iv=0; iv<4; iv++) {xmin = std::min(xmin, p4.vertex(iv).x);   xmax = std::max(xmax, p4.vertex(iv).x);}
        double b = pPlaneXfl->planformSpan();
        double L = xmax-xmin;
        double e = (b+L)/2.0;
        if(b>PRECISION && L>PRECISION)
        {
            double Rx = 2.0*sqrt(std::max(Ixx,0.0)/mass)/b;
            double Ry = 2.0*sqrt(std::max(Iyy,0.0)/mass)/L;
            double Rz = 2.0*sqrt(std::max(Izz,0.0)/mass)/e;
            str += std::format("      Nondimensional radii of gyration (Roskam): Rx = 2kx/b = {:.3f}, Ry = 2ky/L = {:.3f}, Rz = 2kz/e = {:.3f}  (b = {:.4g} m, L = {:.4g} m, e = (b+L)/2)\n",
                               Rx, Ry, Rz, b, L);
            str += "         typical values for conventional aircraft are in the range 0.2-0.4\n";
            if(Rx<0.15 || Rx>0.5 || Ry<0.15 || Ry>0.5 || Rz<0.15 || Rz>0.5)
                str += "      WARNING: at least one radius of gyration is outside 0.15-0.5; check the masses and their positions\n";
        }
    }

    // inertia is not interpolated with the control variable
    if(pPolar->m_InertiaRange.size()>=3)
    {
        bool bVaries = false;
        for(int i=0; i<3; i++)
            if(fabs(pPolar->m_InertiaRange.at(i).ctrlMax()-pPolar->m_InertiaRange.at(i).ctrlMin())>PRECISION) bVaries = true;
        if(bVaries)
            str += "      WARNING: the mass or the CoG vary with the control variable, but the inertia tensor is kept constant\n";
    }

    str += "      Note: the trim and the stability and control derivatives are computed from the inviscid solution.\n";
    str += std::string("            Viscous drag in X_u: ")    + (pPolar->isViscous() ? "included\n" : "not included (inviscid polar)\n");
    str += std::string("            Downwash lag derivatives: ") + (pPolar->bAlphaDotDerivatives() ? "estimated and included\n" : "not included\n");
    for(int ic=0; ic<pPolar->nAVLCtrls(); ic++)
        if(fabs(pPolar->AVLCtrl(ic).effectiveness()-1.0)>1.e-6)
            str += std::format("            Control set {}: effectiveness {:.3g}\n", pPolar->AVLCtrl(ic).name(), pPolar->AVLCtrl(ic).effectiveness());
    str += "\n";
    traceStdLog(str);
}


/** Sets the angle positions of wings and flap for a stability analysis */
void PlaneTask::setControlPositions(PlaneXfl const*pPlaneXfl, PlanePolar const*pWPolar,
                                    std::vector<Panel4> &panel4, double deltactrl,
                                    int iAVLCtrl,
                                    std::string &outstring)
{
    std::string outstr;
    std::string strange;
    double totalAngle=0.0, deltaangle = 0.0;
    double gain = 0.0;

    int nCtrl = 0;

    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl const *pWing = pPlaneXfl->wingAt(iw);
        int iCtrl=0;
        for (int jSurf=0; jSurf<pWing->nSurfaces(); jSurf++)
        {
            Surface const &surf = pWing->surfaceAt(jSurf);
            if(surf.hasTEFlap())
            {
                if(iAVLCtrl>=0 && iAVLCtrl<pWPolar->nAVLCtrls()) gain = pWPolar->AVLGain(iAVLCtrl, nCtrl);
                else                                             gain = 0.0;
                deltaangle = deltactrl * gain; // degrees

                if (fabs(deltaangle)>ANGLEPRECISION)
                {
                    //Add delta rotations to initial control setting and to wing or flap delta rotation
                    if(fabs(surf.foilA()->TEFlapAngle())>0.0 && fabs(surf.foilB()->TEFlapAngle())>0.0)
                        totalAngle = deltaangle + (surf.foilA()->TEFlapAngle() + surf.foilB()->TEFlapAngle())/2.0;
                    else
                        totalAngle = deltaangle;

                    strange = std::format("- rotating flap {:d} by {:g}°, total flap angle is {:g}°", iCtrl, deltaangle, totalAngle);

                    strange = "      " + pWing->name() + strange + EOLstr;
                    outstr +=strange;

                    for(unsigned int i4=0; i4<panel4.size(); i4++)
                    {
                        if(surf.hasFlapPanel4(i4))
                        {
                            panel4[i4].rotate(surf.hingePoint(), surf.hingeVector(), deltaangle);
                        }
                    }
                }
                iCtrl++;
                nCtrl++;
            }
        }
    }

    outstr  +="\n";
    outstring = outstr;
}


/** Sets the angle positions of wings and flap for a stability analysis */
void PlaneTask::setControlPositions(PlaneXfl const *pPlaneXfl, PlanePolar const *pWPolar,
                                    std::vector<Panel3> &panel3, std::vector<Node> const &refnodes, double deltactrl, int iAVLCtrl,
                                    std::string &outstring)
{
    std::string strange;
    std::string outstr;
    double totalAngle(0.0), deltaangle(0);
    double gain(0);
    std::vector<Node> node = refnodes;

    int nCtrl = 0;
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl const *pWing = pPlaneXfl->wingAt(iw);
        int iCtrl=0;

        for (int jSurf=0; jSurf<pWing->nSurfaces(); jSurf++)
        {
            Surface const &surf = pWing->surfaceAt(jSurf);
            if(surf.hasTEFlap())
            {
                if(iAVLCtrl>=0 && iAVLCtrl<pWPolar->nAVLCtrls()) gain = pWPolar->AVLGain(iAVLCtrl, nCtrl);
                else                                             gain = 0;
                deltaangle = gain * deltactrl; // degrees

                if(fabs(deltaangle)>ANGLEPRECISION)
                 {
                    //Add delta rotations to initial control setting and to wing or flap delta rotation
                    if(fabs(surf.foilA()->TEFlapAngle())>0.0 && fabs(surf.foilB()->TEFlapAngle())>0.0)
                        totalAngle = deltaangle + (surf.foilA()->TEFlapAngle() + surf.foilB()->TEFlapAngle())/2.0;
                    else
                        totalAngle = deltaangle;

                    strange = std::format("- rotating flap {:d} by {:g}°, total flap angle is {:g}°", iCtrl, deltaangle, totalAngle);
                    strange = "      " + pWing->name() + strange + EOLstr;
                    outstr +=strange;

                    pPlaneXfl->rotateFlapNodes(panel3, node, surf, surf.hingePoint(), surf.hingeVector(), deltaangle);
                }
                iCtrl++;
                nCtrl++;
            }
        }
    }


    TriMesh::rebuildPanelsFromNodes(panel3, node);

    outstr  +="\n";

    outstring = outstr;
}


/**
 * The method run() is redefined explicitely in the derived class,
 * because the script will not run asynchronously
 * on the abstract base class's method
 */
void PlaneTask::run()
{
    if(!initializeTask())
    {
        m_bWarning = m_bError = true;
        m_AnalysisStatus = xfl::FINISHED;

        return;
    }

    m_AnalysisStatus = xfl::RUNNING;

    if(s_bCancel || !m_pPlPolar)
    {
        m_AnalysisStatus = xfl::CANCELLED;
        return;
    }

    loop();

    m_bWarning = m_bWarning || m_pPA->m_bWarning;
    m_bError = m_bError || m_pPA->m_bWarning;

    if(m_AnalysisStatus!=xfl::CANCELLED) m_AnalysisStatus = xfl::FINISHED;  // finish the analysis before sending the final condition_variable
    traceStdLog("\nDone plane task.\n"); // final notification after flag is set to FINISHED so that sender thread may exit
}


bool PlaneTask::computeViscousDrag(WingXfl *pWing, double alpha, double beta, double QInf,
                                   PlanePolar const *pWPolar, Vector3d const &cog, int iStation0, SpanDistribs &SpanResFF,
                                   std::string &logmsg, bool &bClamped, std::string &clampSummary) const
{
    std::string strong;
    std::string logg;

    // Define the wind axes
    Vector3d winddirection = objects::windDirection(alpha, beta);
    Vector3d windside      = objects::windSide(alpha, beta);


    bool bViscOK = true;
    bClamped = false;
    clampSummary.clear();

    int nClampedStrips = 0;
    int nStrips = 0;
    double worstClMagnitude = -1.0;
    std::string worstClDetail;

    SpanDistribs &sd = SpanResFF;

    sd.m_Re.clear();
    for (int m=0; m<pWing->nStations(); m++)  sd.m_Re.push_back(SpanResFF.m_Chord.at(m) * QInf /pWPolar->viscosity());

    // item 8: in the slipstream, the 2D lookups use the local speed: Re_local = Re VRatio, Cl_local = Cl/VRatio^2
    bool const bProp = m_bPropActive && int(sd.m_Ext.m_VRatio.size())==pWing->nStations();
    if(bProp) for (int m=0; m<pWing->nStations(); m++)  sd.m_Re[m] *= sd.m_Ext.m_VRatio.at(m);

    bool const bSweep = m_ViscExt.m_bSweepCorrection;
    if(bSweep && sd.m_Ext.size()!=pWing->nStations()) sd.m_Ext.resize(pWing->nStations());

    int m=0;// wing station counter
    for (int j=0; j<pWing->nSurfaces(); j++)
    {
        Surface const &surf = pWing->surfaceAt(j);
        for(int k=0; k<surf.NYPanels(); k++)
        {
            bool bOutRe  = false;
            bool bNoData = false;
            std::string detail;
            double stripClMagnitude = -1.0;
            std::string stripClSummary;

            double tau = 0.0;
            Vector3d PtC4;
            surf.getC4(k, PtC4, tau);
            if (tau<0.0) tau = 0.0; // redundant
            if (tau>1.0) tau = 1.0; // redundant

            sd.m_Alpha_0[m] = Objects2d::getZeroLiftAngle(surf.foilA(), surf.foilB(), sd.m_Re[m], tau);

            // sweep correction: the 2D polars are looked up for the section normal to the quarter-chord line
            sweepcorrection::SweepSection sweepSec;
            if(bSweep)
            {
                double rawSweep_deg = sweepcorrection::stripSweep_deg(surf, k);
                sweepSec = sweepcorrection::makeSection(rawSweep_deg);
                sweepcorrection::fillStripExt(sd.m_Ext, m, sweepSec, sd.m_Re.at(m));
                if(sweepSec.m_bClamped)
                {
                    logg += "           " + std::format("     Span position {:9.2f} ", sd.m_StripPos.at(m)*Units::mtoUnit())
                            + Units::lengthUnitLabel() + ": " + sweepSec.clampMessage(rawSweep_deg) + "\n";
                }
            }
            double const qRatio = bProp ? sd.m_Ext.m_VRatio.at(m)*sd.m_Ext.m_VRatio.at(m) : 1.0; // item 8: q_local/q_inf
            double const ClLocal = bProp ? sd.m_Cl.at(m)/qRatio : sd.m_Cl.at(m);
            double const ReLookup = sweepSec.normalRe(sd.m_Re.at(m));
            double const ClLookup = sweepSec.normalCl(ClLocal);

            double CdA(0.0), CdB(0.0), XTrTopA(1.0), XTrTopB(1.0), XTrBotA(1.0), XTrBotB(1.0);

            if(pWPolar->isViscFromCl())
            {
                PlrInterpolation statusA, statusB;

                CdA = Objects2d::getPlrPointFromCl(surf.foilA(), ReLookup, ClLookup, Polar::CD, statusA);
                CdB = Objects2d::getPlrPointFromCl(surf.foilB(), ReLookup, ClLookup, Polar::CD, statusB);

                XTrTopA = Objects2d::getPlrPointFromCl(surf.foilA(), ReLookup, ClLookup, Polar::XTRTOP, statusA);
                XTrTopB = Objects2d::getPlrPointFromCl(surf.foilB(), ReLookup, ClLookup, Polar::XTRTOP, statusB);

                XTrBotA = Objects2d::getPlrPointFromCl(surf.foilA(), ReLookup, ClLookup, Polar::XTRBOT, statusA);
                XTrBotB = Objects2d::getPlrPointFromCl(surf.foilB(), ReLookup, ClLookup, Polar::XTRBOT, statusB);

                bNoData = statusA.bNoData || statusB.bNoData;
                bOutRe  = statusA.bOutRe  || statusB.bOutRe;

                if(!bNoData)
                {
                    if(statusA.bClamped)
                    {
                        std::string limit = statusA.ClRequested>statusA.ClAvailable ? "max" : "min";
                        detail += std::format(": Cl {:.3f} requested, {} available {:.3f} on foil '{}' (inboard) — clamped",
                                              statusA.ClRequested, limit, statusA.ClAvailable, surf.foilA()->name());
                        double magnitude = fabs(statusA.ClRequested-statusA.ClAvailable);
                        if(magnitude>stripClMagnitude)
                        {
                            stripClMagnitude = magnitude;
                            stripClSummary = std::format("Cl {:.3f} requested, {:.3f} available on foil '{}'.",
                                                          statusA.ClRequested, statusA.ClAvailable, surf.foilA()->name());
                        }
                    }
                    if(statusB.bClamped)
                    {
                        std::string limit = statusB.ClRequested>statusB.ClAvailable ? "max" : "min";
                        detail += std::format(": Cl {:.3f} requested, {} available {:.3f} on foil '{}' (outboard) — clamped",
                                              statusB.ClRequested, limit, statusB.ClAvailable, surf.foilB()->name());
                        double magnitude = fabs(statusB.ClRequested-statusB.ClAvailable);
                        if(magnitude>stripClMagnitude)
                        {
                            stripClMagnitude = magnitude;
                            stripClSummary = std::format("Cl {:.3f} requested, {:.3f} available on foil '{}'.",
                                                          statusB.ClRequested, statusB.ClAvailable, surf.foilB()->name());
                        }
                    }
                    if(bOutRe)
                    {
                        detail += std::format(": Re {:.0f} outside polar range — clamped", sd.m_Re.at(m));
                    }
                }
            }
            else
            {
                double aoa_effective = sd.m_Alpha_0.at(m) + (ClLocal/2.0/PI) *180.0/PI - m_gamma.at(iStation0+m);
                // decambering: the effective angle of the decambering solution, with its zero-lift angle (decambering.h)
                bool const bDecambered = m_ViscExt.m_DecamberMode==1 && iStation0+m<int(m_DecAlphaEff.size()) && std::isfinite(m_DecAlphaEff.at(iStation0+m));
                if(bDecambered) aoa_effective = m_DecAlphaEff.at(iStation0+m);

                if(sweepSec.m_bActive)
                {
                    // ASSUMPTION: Cd of the swept strip = Cd of the normal section (no cos factor), see viscous_extensions.md section 1
                    double aoa_swept = sd.m_Alpha_0.at(m) + sweepSec.angleFromLift_deg(ClLocal) - m_gamma.at(iStation0+m);
                    double alpha0Normal = Objects2d::getZeroLiftAngle(surf.foilA(), surf.foilB(), ReLookup, tau);
                    if(bDecambered) aoa_effective = sweepSec.normalAlpha(m_DecAlphaEff.at(iStation0+m), m_DecAlpha0.at(iStation0+m), alpha0Normal);
                    else            aoa_effective = sweepSec.normalAlpha(aoa_swept, sd.m_Alpha_0.at(m), alpha0Normal);
                }

                bool bOutVar = false;
                bool bNoDataAlpha = false;
                CdA = Objects2d::getPlrPointFromAlpha(surf.foilA(), ReLookup, aoa_effective, Polar::CD, bOutRe, bOutVar, bNoDataAlpha);
                CdB = Objects2d::getPlrPointFromAlpha(surf.foilB(), ReLookup, aoa_effective, Polar::CD, bOutRe, bOutVar, bNoDataAlpha);

                XTrTopA = Objects2d::getPlrPointFromAlpha(surf.foilA(), ReLookup, aoa_effective, Polar::XTRTOP, bOutRe, bOutVar, bNoDataAlpha);
                XTrTopB = Objects2d::getPlrPointFromAlpha(surf.foilB(), ReLookup, aoa_effective, Polar::XTRTOP, bOutRe, bOutVar, bNoDataAlpha);

                XTrBotA = Objects2d::getPlrPointFromAlpha(surf.foilA(), ReLookup, aoa_effective, Polar::XTRBOT, bOutRe, bOutVar, bNoDataAlpha);
                XTrBotB = Objects2d::getPlrPointFromAlpha(surf.foilB(), ReLookup, aoa_effective, Polar::XTRBOT, bOutRe, bOutVar, bNoDataAlpha);

                bNoData = bNoDataAlpha;

                if(!bNoData)
                {
                    if(bOutVar)
                    {
                        detail = std::format(": AoA_effective {:.2f}", aoa_effective) + DEGstr + " outside polar range — clamped";
                    }
                    else if(bOutRe)
                    {
                        detail = std::format(": Re {:.0f} outside polar range — clamped", sd.m_Re.at(m));
                    }
                }
            }

            if(bNoData)
            {
                strong = "           " + std::format("     Span position {:9.2f} ", sd.m_StripPos.at(m)*Units::mtoUnit());
                strong += Units::lengthUnitLabel();
                strong += std::format(",  Re = {:9.0f},  Cl = {:7.2f}: no polar data available\n", sd.m_Re.at(m), sd.m_Cl.at(m));
                logg += strong;
                bViscOK = false;
            }
            else if(!detail.empty())
            {
                strong = "           " + std::format("     Span position {:9.2f} ", sd.m_StripPos.at(m)*Units::mtoUnit());
                strong += Units::lengthUnitLabel();
                strong += std::format(",  Re = {:9.0f},  tau = {:5.2f}", sd.m_Re.at(m), tau);
                logg += strong + detail + "\n";
                bClamped = true;
                if(m_ViscExt.m_bStallDiagnostics && sd.m_Ext.size()==sd.nStations()) sd.m_Ext.setFlag(m, StripExt::Clamped); // per-strip flag, set after StallDiag::prepare
                sd.m_bConverged[m] = false;

                nClampedStrips++;
                if(stripClMagnitude>=worstClMagnitude)
                {
                    worstClMagnitude = stripClMagnitude;
                    worstClDetail = stripClSummary.empty() ? detail.substr(2) : stripClSummary; // drop leading ": "
                }
            }

            nStrips++;

            sd.m_PCd[m]    = CdA     * (1.0-tau) + CdB     * tau;
            if(bProp) sd.m_PCd[m] *= qRatio; // item 8: the local Cd referred to q_inf, like the strip Cl
            sd.m_XTrTop[m] = XTrTopA * (1.0-tau) + XTrTopB * tau;
            sd.m_XTrBot[m] = XTrBotA * (1.0-tau) + XTrBotB * tau;

            //add the moment of the strip's viscous drag
            Vector3d dragvector = winddirection * (sd.m_PCd.at(m) * sd.m_StripArea.at(m));          //N/q
            Vector3d leverarmcog = sd.m_PtC4.at(m) - cog;   // m
            sd.m_CmViscous[m] =  (leverarmcog * dragvector).dot(windside);   // N.m/q
            sd.m_CmViscous[m] *= 1.0/sd.m_Chord.at(m)/sd.m_StripArea.at(m);

            m++; // wing station counter
            if(s_bCancel) break;
        }
        if(s_bCancel) break;
    }

    logmsg = logg;

    if(nClampedStrips>0)
    {
        clampSummary = std::format("Viscous drag clamped at {:d} of {:d} stations. Largest exceedance: {}",
                                    nClampedStrips, nStrips, worstClDetail);
    }

    return bViscOK;
}


namespace
{
    /**
     * Viscous extensions, item 13: the points of a temporary on-the-fly polar where XFoil did not converge
     * (m_Control<0) get Cd, XTrTop and XTrBot from the NeuralFoil surrogate, at the point's Cl and Re, with the polar's
     * NCrit and forced transitions. A point is left unconverged, i.e. upstream behaviour, if the CST fit fails, if the
     * surrogate does not reach the Cl on its attached branch (Cl check, neuralfoil::s_ClTolerance) or if its
     * analysis confidence is below neuralfoil::s_ConfidenceMin. Each point is reported in the returned log lines.
     * @param conf the confidence of each recovered point, by point index
     */
    std::string surrogateFallback(Foil const &foil, char const *side, int iStation0, Polar &polar, std::vector<double> &conf)
    {
        std::string log;
        neuralfoil::FoilFit fit;
        bool bFitted = false;
        for(int k=0; k<polar.dataSize(); k++)
        {
            if(polar.m_Control.at(k)>=0.0) continue; // converged
            if(!bFitted)
            {
                fit = neuralfoil::fitFoil(foil);
                bFitted = true;
                if(fit.bValid)
                    log += std::format("                     surrogate: CST fit of foil {} '{}', {:d} points, residual rms {:.2e} c, max {:.2e} c",
                                       side, foil.name(), fit.nPoints, fit.rmsResidual, fit.maxResidual)
                            + (fit.nClampedX>0 ? std::format(", {:d} points with x<0 taken at x=0", fit.nClampedX) : std::string()) + EOLstr;
            }
            std::string const prefix = std::format("                     strip {:d} foil {}, Cl={:9.5f}, Re={:7.0f}: ",
                                                   iStation0+k, side, polar.m_Cl.at(k), polar.m_Re.at(k));
            if(!fit.bValid)
            {
                log += prefix + "surrogate refused, " + fit.error + EOLstr;
                continue;
            }
            neuralfoil::ClSolution const sol = neuralfoil::solveCl(fit, polar.m_Cl.at(k), polar.m_Re.at(k), polar.NCrit(),
                                                                   polar.XTripTop(), polar.XTripBot());
            if(!sol.bFound)
            {
                log += prefix + "surrogate refused, " + sol.message + EOLstr;
                continue;
            }
            if(sol.aero.confidence<neuralfoil::s_ConfidenceMin)
            {
                log += prefix + std::format("surrogate refused, confidence {:.3f} < {:.2f} (alpha={:.2f} deg, Cd={:.5f})",
                                            sol.aero.confidence, neuralfoil::s_ConfidenceMin, sol.alpha_deg, sol.aero.Cd) + EOLstr;
                continue;
            }
            polar.m_Cd[k]     = sol.aero.Cd;
            polar.m_XTrTop[k] = sol.aero.xTrTop;
            polar.m_XTrBot[k] = sol.aero.xTrBot;
            polar.m_Control[k] = 1.0; // converged, repurposed as by XFoilTask
            conf[k] = sol.aero.confidence;
            log += prefix + std::format("SURROGATE used: alpha={:.3f} deg, Cd={:.5f}, XTrTop={:.3f}, XTrBot={:.3f}, Cm={:.4f}, confidence={:.3f}",
                                        sol.alpha_deg, sol.aero.Cd, sol.aero.xTrTop, sol.aero.xTrBot, sol.aero.Cm, sol.aero.confidence) + EOLstr;
        }
        return log;
    }
}


bool PlaneTask::computeSurfaceDragOTF(Surface const &surf, int iStartStation, double theta, SpanDistribs &spandist)
{
    Foil foilA, foilB;
    foilA.copy(surf.foilA(), true);
    foilB.copy(surf.foilB(), true);

    if(isCancelled()) return false;

    const int m = iStartStation;

    if(surf.hasTEFlap() && fabs(theta)>FLAPANGLEPRECISION)
    {
        foilA.setTEFlapAngle(theta);
        foilA.setFlaps();
        foilB.setTEFlapAngle(theta);
        foilB.setFlaps();
    }
    else
    {
        foilA.applyBase();
        foilB.applyBase();
    }

    // Process left side foil
    Polar LeftSidePolar;
    LeftSidePolar.setType(xfl::T1POLAR);
    LeftSidePolar.setReType(1);
    LeftSidePolar.setMaType(1);
    LeftSidePolar.setMach(0.0);
    LeftSidePolar.setNCrit(m_pPolar3d->NCrit());
    LeftSidePolar.resizeData(surf.NYPanels());

    // sweep correction: XFoil is run on the section normal to the quarter-chord line; spandist.m_Ext is sized by the caller
    std::vector<sweepcorrection::SweepSection> sweepSecs(surf.NYPanels());
    if(m_ViscExt.m_bSweepCorrection)
    {
        std::string sweepLog;
        for(int k=0; k<surf.NYPanels(); k++)
        {
            double rawSweep_deg = sweepcorrection::stripSweep_deg(surf, k);
            sweepSecs[k] = sweepcorrection::makeSection(rawSweep_deg);
            sweepcorrection::fillStripExt(spandist.m_Ext, m+k, sweepSecs.at(k), spandist.m_Re.at(m+k));
            if(sweepSecs.at(k).m_bClamped) sweepLog += "                     strip " + std::to_string(m+k) + ": " + sweepSecs.at(k).clampMessage(rawSweep_deg) + EOLstr;
        }
        if(!sweepLog.empty()) traceStdLog(sweepLog);
    }

    for(int k=0; k<surf.NYPanels(); k++)
    {
        LeftSidePolar.m_Cl[k] = sweepSecs.at(k).normalCl(spandist.m_Cl.at(m+k));
        LeftSidePolar.m_Re[k] = sweepSecs.at(k).normalRe(spandist.m_Re.at(m+k));
    }

    double XTrTop = m_pPolar3d->XTrTop();
    double XTrBot = m_pPolar3d->XTrBot();
    if(surf.hasTEFlap() && m_pPlPolar->bTransAtHinge())
    {
        XTrTop = std::min(XTrTop, foilA.TEXHinge());
        XTrBot = std::min(XTrBot, foilA.TEXHinge());
    }
    LeftSidePolar.setXTripTop(XTrTop);
    LeftSidePolar.setXTripBot(XTrBot);

    XFoilTask *pLeftTask = new XFoilTask();
    pLeftTask->initialize(foilA, &LeftSidePolar, false);

    // Process right side foil
    Polar RightSidePolar;
    RightSidePolar.setType(xfl::T1POLAR);
    RightSidePolar.setReType(1);
    RightSidePolar.setMaType(1);
    RightSidePolar.setMach(0.0);
    RightSidePolar.setNCrit(m_pPolar3d->NCrit());
    RightSidePolar.resizeData(surf.NYPanels());
    for(int k=0; k<surf.NYPanels(); k++)
    {
        RightSidePolar.m_Cl[k] = sweepSecs.at(k).normalCl(spandist.m_Cl.at(m+k));
        RightSidePolar.m_Re[k] = sweepSecs.at(k).normalRe(spandist.m_Re.at(m+k));
    }


    XTrTop = m_pPolar3d->XTrTop();
    XTrBot = m_pPolar3d->XTrBot();
    if(surf.hasTEFlap() && m_pPlPolar->bTransAtHinge())
    {
        XTrTop = std::min(XTrTop, foilB.TEXHinge());
        XTrBot = std::min(XTrBot, foilB.TEXHinge());
    }
    RightSidePolar.setXTripTop(XTrTop);
    RightSidePolar.setXTripBot(XTrBot);


    XFoilTask *pRightTask = new XFoilTask();
    pRightTask->initialize(foilB, &RightSidePolar, false);

    // viscous extensions, item 4: the BL of each converged point, read before the XFoil instance is reused
    // for the next strip; each task writes only its own array, in its own thread
    std::vector<StripBL> leftBL, rightBL;
    if(m_ViscExt.m_bCaptureBL)
    {
        leftBL.resize(surf.NYPanels());
        rightBL.resize(surf.NYPanels());
        pLeftTask->setConvergedCallback( [&leftBL] (int k, XFoil const &xf) {if(k>=0 && k<int(leftBL.size()))  leftBL[k]  = stripbl::fromXFoil(xf);});
        pRightTask->setConvergedCallback([&rightBL](int k, XFoil const &xf) {if(k>=0 && k<int(rightBL.size())) rightBL[k] = stripbl::fromXFoil(xf);});
    }

//    computeSectionDragOTF(pLeftTask);
//    computeSectionDragOTF(pRightTask);

    std::thread leftthread  = std::thread(&PlaneTask::computeSectionDragOTF, this, pLeftTask);
    std::thread rightthread = std::thread(&PlaneTask::computeSectionDragOTF, this, pRightTask);
    leftthread.join();
    rightthread.join();

    delete pLeftTask;
    delete pRightTask;

    // viscous extensions, item 13: the unconverged strips from the surrogate; spandist.m_Ext is sized by the caller
    std::string surrogateLog;
    std::vector<double> leftConf(surf.NYPanels(), 0.0), rightConf(surf.NYPanels(), 0.0);
    if(m_ViscExt.m_bSurrogateFallback)
    {
        surrogateLog += surrogateFallback(foilA, "A", m, LeftSidePolar,  leftConf);
        surrogateLog += surrogateFallback(foilB, "B", m, RightSidePolar, rightConf);
    }

    bool bCv = true;
    bool bBLMissing = false;
    std::string logg;
    int iStation=iStartStation;
    for(int k=0; k<surf.NYPanels(); k++)
    {
        double tau = 0.0;
        Vector3d PtC4;
        surf.getC4(k, PtC4, tau);
        if (tau<0.0) tau = 0.0; // redundant
        if (tau>1.0) tau = 1.0; // redundant

        /** @todo what's the use + wrong if flap*/
        spandist.m_Alpha_0[iStation] = Objects2d::getZeroLiftAngle(surf.foilA(), surf.foilB(), spandist.m_Re.at(iStation), tau);

        // interpolate

        // repurposing control variable to contain convergence result
        spandist.m_bConverged[iStation] = LeftSidePolar.m_Control.at(k)>0.0 && RightSidePolar.m_Control.at(k)>0.0;
        spandist.m_PCd[iStation]    = LeftSidePolar.m_Cd.at(k)     * (1.0-tau) + RightSidePolar.m_Cd.at(k)     * tau;
        spandist.m_XTrTop[iStation] = LeftSidePolar.m_XTrTop.at(k) * (1.0-tau) + RightSidePolar.m_XTrTop.at(k) * tau;
        spandist.m_XTrBot[iStation] = LeftSidePolar.m_XTrBot.at(k) * (1.0-tau) + RightSidePolar.m_XTrBot.at(k) * tau;

        if(m_ViscExt.m_bSurrogateFallback && iStation<spandist.m_Ext.size() && (leftConf.at(k)>0.0 || rightConf.at(k)>0.0))
        {
            // the lowest confidence of the foils which used the surrogate
            double conf = 1.0;
            if(leftConf.at(k)>0.0)  conf = std::min(conf, leftConf.at(k));
            if(rightConf.at(k)>0.0) conf = std::min(conf, rightConf.at(k));
            spandist.m_Ext.m_SurrogateConfidence[iStation] = conf;
            spandist.m_Ext.setFlag(iStation, StripExt::Surrogate);
        }

        if(m_ViscExt.m_bCaptureBL && iStation<spandist.m_Ext.size())
        {
            StripBL bl = stripbl::blend(leftBL.at(k), rightBL.at(k), tau);
            if(bl.bCaptured)
            {
                spandist.m_Ext.m_BL[iStation] = std::move(bl);
                spandist.m_Ext.setFlag(iStation, StripExt::BLCaptured);
            }
            else if(spandist.m_bConverged.at(iStation))
            {
                // converged through the fallback polar interpolation of XFoilTask::processCl: no BL to read
                logg += std::format("                     span pos. {:9.3f} ", spandist.m_StripPos.at(iStation)*Units::mtoUnit())
                        + Units::lengthUnitLabel() + ": boundary layer not captured (XFoil point interpolated from a Cl sweep)" + EOLstr;
                bBLMissing = true;
            }
        }


        if(!spandist.m_bConverged.at(iStation))
        {
            std::string strong = "                     ";
            strong +=  std::format("span pos. {:9.3f} ", spandist.m_StripPos.at(iStation)*Units::mtoUnit());
            strong += Units::lengthUnitLabel();
            strong += std::format(", Cl={:9.5f}, Re={:7.0f}", spandist.m_Cl.at(iStation), spandist.m_Re.at(iStation));

            logg += strong + EOLstr;
            bCv = false;
        }


        iStation++; // wing station counter
        if(s_bCancel) break;
    }

    std::string report = std::format("                 ...done surface {:d}", surf.index());
    if(!surrogateLog.empty())
    {
        report += " - XFoil not converged, surrogate fallback (foil A = left, B = right side of the strips):" + EOLstr + surrogateLog;
        if(!bCv) report += "                 OTF failures:" + EOLstr + logg;
        else if(bBLMissing) report += "                 boundary layer capture:" + EOLstr + logg;
    }
    else if(bCv && !bBLMissing)
    {
        report += EOLstr;
    }
    else if(bCv)
    {
        report += " - boundary layer capture:" + EOLstr + logg;
    }
    else
    {
        report += " - OTF failures:" + EOLstr + logg;
    }

    traceStdLog(report);

    return bCv;
}


bool PlaneTask::computeSectionDragOTF(XFoilTask *pTask) const
{
    pTask->processClList();


    // fall back: re-try unconverged points with BL initialization
    Polar const *pPolar = pTask->polar();
    for(int k=0; k<pPolar->dataSize(); k++)
    {
        if(pPolar->m_Control.at(k)<0.0) // repurposed
        {
            pTask->processCl(k);
        }

        if(pPolar->m_Control.at(k)<0.0) // repurposed
        {
            // viscous extensions, item 13: all points are tried, the unconverged ones then go to the surrogate
            if(!m_ViscExt.m_bSurrogateFallback) return false; // XFoil OTF fail, operating point will be discarded
        }

        if(isCancelled())
        {
            return false;
        }
    }

    return true;
}


/**
 * Stall diagnostics of the strips of a wing, after the viscous lookup. Output only, writes SpanResFF.m_Ext.
 * Alpha_eff = alpha_0L + Cl/(2 pi) - virtual twist, the effective angle of the viscous alpha lookup of computeViscousDrag,
 * in degrees from the chord line. Prepared by StallDiag::prepare. The 2D quantities need the polar mesh: with
 * XFoil on the fly and no polars for the foils, dCl/dalpha and the Cl margin are not computed (reported in the log).
 */
void PlaneTask::computeStallDiagnostics(WingXfl const *pWing, int iStation0, SpanDistribs &SpanResFF, std::string &logmsg) const
{
    SpanDistribs &sd = SpanResFF;
    if(sd.m_Ext.size()!=sd.nStations()) return;

    int nNoMesh = 0;
    int nNonFinite = 0;
    int m = 0;
    for(int j=0; j<pWing->nSurfaces(); j++)
    {
        Surface const &surf = pWing->surfaceAt(j);
        for(int k=0; k<surf.NYPanels(); k++)
        {
            double tau = 0.0;
            Vector3d PtC4;
            surf.getC4(k, PtC4, tau);
            tau = std::clamp(tau, 0.0, 1.0);

            double Re = sd.m_Re.at(m);
            double alpha0_deg = Objects2d::getZeroLiftAngle(surf.foilA(), surf.foilB(), Re, tau);
            // same convention as computeViscousDrag (alpha branch)
            double aoaEff_deg = alpha0_deg + (sd.m_Cl.at(m)/2.0/PI)*180.0/PI - m_gamma.at(iStation0+m);

            // 1. leading edge suction parameter
            double lesp = StallDiag::lesp(surf.foilA(), surf.foilB(), tau, sd.m_Cl.at(m)); // from the strip Cl and the camber line only
            // 2. 2D lift slope and Clmax
            bool bClamped(false), bValid(false), bOutRe(false), bValidMax(false);
            double slope = StallDiag::clAlphaSlope2D(surf.foilA(), surf.foilB(), Re, aoaEff_deg, tau, bClamped, bValid);
            double clmax = StallDiag::clMax2D(surf.foilA(), surf.foilB(), Re, tau, bOutRe, bValidMax);
            double margin = clmax - sd.m_Cl.at(m);

            if(!std::isfinite(lesp) || !std::isfinite(slope) || !std::isfinite(margin))
            {
                nNonFinite++;
                m++;
                continue; // zero values, no flags
            }

            sd.m_Ext.m_LESP[m] = lesp;
            if(fabs(lesp)>m_ViscExt.m_LESPCrit) sd.m_Ext.setFlag(m, StripExt::LEStall);

            if(bValid)
            {
                sd.m_Ext.m_dClda2D[m] = slope;
                if(slope<0.0) sd.m_Ext.setFlag(m, StripExt::StallCell);   // Spalart 2014, AIAA J. 52(8)
                if(bClamped)  sd.m_Ext.setFlag(m, StripExt::Clamped);
            }
            else nNoMesh++;

            if(bValidMax)
            {
                sd.m_Ext.m_ClMargin[m] = margin;
                if(margin<StallDiag::s_ClMarginThreshold) sd.m_Ext.setFlag(m, StripExt::StallMargin);
            }
            m++;
        }
    }

    if(nNoMesh>0)
        logmsg += std::format("                Stall diagnostics: no 2D polar mesh for {:d} strips of '{}': dCl/dalpha and Cl margin not computed there\n", nNoMesh, pWing->name());
    if(nNonFinite>0)
        logmsg += std::format("                Stall diagnostics: {:d} strips of '{}' had NaN or infinite values: left at zero, not flagged\n", nNonFinite, pWing->name());
}


bool PlaneTask::computeViscousDragOTF(WingXfl *pWing, double alpha, double beta, double QInf,
                                      PlanePolar const *pWPolar, Vector3d const &cog, AngleControl const &TEFlapAngles, SpanDistribs &SpanResFF,
                                      std::string &logmsg)
{
    // on the fly viscous drag calculation
    // for each surface, calulate the drag at each end foil for each lift and reynolds at each span station
    // then interpolate

    std::string logg;

    assert(pWing->nFlaps()==TEFlapAngles.nValues());

    // Define the wind axes
    Vector3d winddirection = objects::windDirection(alpha, beta);
    Vector3d windside      = objects::windSide(alpha, beta);

    for (int m=0; m<pWing->nStations(); m++)
    {
        SpanResFF.m_Re[m] = SpanResFF.m_Chord.at(m) * QInf /pWPolar->viscosity();
    }
    if(m_ViscExt.m_bSweepCorrection && SpanResFF.m_Ext.size()!=pWing->nStations()) SpanResFF.m_Ext.resize(pWing->nStations()); // before the threads
    if(m_ViscExt.m_bSurrogateFallback)
    {
        // viscous extensions, item 13: sized before the surface threads, which write each their own strips
        if(SpanResFF.m_Ext.size()!=pWing->nStations()) SpanResFF.m_Ext.resize(pWing->nStations());
        for(int k=0; k<pWing->nStations(); k++)
        {
            SpanResFF.m_Ext.m_SurrogateConfidence[k] = 0.0;
            SpanResFF.m_Ext.clearFlag(k, StripExt::Surrogate);
        }
    }

    double theta(0);
    int iCtrl = 0;
    int m=0;// wing station counter

    std::vector<std::thread> threads;

    if(m_ViscExt.m_bCaptureBL)
    {
        // viscous extensions, item 4: sized before the surface threads, which write each their own strips
        if(SpanResFF.m_Ext.size()!=pWing->nStations()) SpanResFF.m_Ext.resize(pWing->nStations());
        for(int k=0; k<pWing->nStations(); k++)
        {
            SpanResFF.m_Ext.m_BL[k] = StripBL();
            SpanResFF.m_Ext.clearFlag(k, StripExt::BLCaptured);
        }
    }

    for (int jsurf=0; jsurf<pWing->nSurfaces(); jsurf++)
    {
        Surface const &surf = pWing->surface(jsurf);
        if(surf.hasTEFlap()) theta = TEFlapAngles.value(iCtrl++);
        else                 theta = 0.0;

        threads.push_back(std::thread(&PlaneTask::computeSurfaceDragOTF, this, surf, m, theta, std::ref(SpanResFF)));
        //computeSurfaceDragOTF(surf, m, theta, std::ref(SpanResFF));
        m += surf.NYPanels();
    }

    for(int isurf=0; isurf<pWing->nSurfaces(); isurf++)        threads[isurf].join();


    SpanDistribs &sd = SpanResFF;
    bool bCv = true;
    for(int k=0; k<sd.nStations(); k++)
    {
        if(!sd.m_bConverged.at(k))
        {
/*            std::string strong = "                  ";
            strong +=  std::format("span pos. {:9.3f} ", sd.m_StripPos.at(k)*Units::mtoUnit());
            strong += Units::lengthUnitLabel();
            strong += std::format(", Cl={:9.5f}, Re={:7.0f}", sd.m_Cl.at(k), sd.m_Re.at(k));

            logg += strong + EOLstr;*/
            bCv = false;
        }
    }

    if(bCv)
    {
        m = 0;
        for (int jsurf=0; jsurf<pWing->nSurfaces(); jsurf++)
        {
            Surface const &surf = pWing->surface(jsurf);
            for(int k=0; k<surf.NYPanels(); k++)
            {
                //add the moment of the strip's viscous drag
                Vector3d dragvector = winddirection * (sd.m_PCd.at(m) * sd.m_StripArea.at(m));          //N/q
                Vector3d leverarmcog = sd.m_PtC4.at(m) - cog;   // m
                sd.m_CmViscous[m] =  (leverarmcog * dragvector).dot(windside);   // N.m/q
                sd.m_CmViscous[m] *= 1.0/sd.m_Chord.at(m)/sd.m_StripArea.at(m);

                m++; // wing station counter
                if(s_bCancel) break;
            }
        }
    }

    if(!s_bCancel)
        assert(iCtrl == TEFlapAngles.nValues());

    logmsg = logg;

    return bCv;
}


void PlaneTask::makeVortonRow(int qrhs)
{
    if(!m_pPolar3d->bVortonWake()) return;

    double const *mu    = nullptr;
    if     (m_pP4A) mu = m_pP4A->m_Mu.data() + qrhs*m_pP4A->nPanels();
    else if(m_pP3A) mu = m_pP3A->m_Mu.data() + qrhs*3*m_pP3A->nPanels();
    else return;

    // update positions and vorticities
    // duplicate the existing vortons which will be replaced all at once at the end of the procedure
    std::vector<std::vector<Vorton>> newvortons = m_pPA->m_Vorton;

    // convert the doublet sheet into the first row of vortons
    // and prepend the row to the array
    std::vector<Vorton> vortonrow; // a row includes the vorton rows from all the wings
    std::vector<Vortex> wingvortexneg;
    m_pPA->m_VortexNeg.clear(); // update the trailing negating vortices

    // reset the first step
    double dl = m_pPolar3d->vortonL0() * m_pPolar3d->referenceChordLength(); //m

    if(m_pPlane->isXflType())
    {
        std::vector<Vorton> wingvortons;
        int pos = 0;
        for(int iw=0; iw<m_pPlane->nWings(); iw++)
        {
            WingXfl const *pWing = m_pPlane->wingAt(iw);
            if(m_pP4A)
            {
                m_pP4A->makeVortons(dl, mu, pos, pWing->nPanel4(), pWing->nStations(), int(vortonrow.size()), wingvortons, wingvortexneg);
                pos += pWing->nPanel4();
            }
            else if(m_pP3A)
            {
                m_pP3A->makeVortons(dl, mu, pos, pWing->nPanel3(), pWing->nStations(), int(vortonrow.size()), wingvortons, wingvortexneg);
                pos += pWing->nPanel3();
            }

            vortonrow.insert(vortonrow.end(), wingvortons.begin(), wingvortons.end());
            m_pPA->m_VortexNeg.insert(m_pPA->m_VortexNeg.end(), wingvortexneg.begin(), wingvortexneg.end());
        }
    }
    else
    {
        if(m_pP3A)
        {
            m_pP3A->makeVortons(dl, mu, 0, m_pPlane->nPanel3(), m_pPlane->nStations(), 0, vortonrow, wingvortexneg);
            m_pPA->m_VortexNeg.insert(m_pPA->m_VortexNeg.end(), wingvortexneg.begin(), wingvortexneg.end());
        }
    }


    // merge the vortons and update indexes
    int iv=0;
    while(iv<int(vortonrow.size()))
    {
        for(int jv=int(vortonrow.size())-1; jv>iv; jv--)
        {
            if(vortonrow.at(iv).position().isSame(vortonrow.at(jv).position(), 1.e-4))
            {
                vortonrow[iv].setVortex(vortonrow[iv].vortex()+vortonrow[jv].vortex());
                vortonrow.erase(vortonrow.begin()+jv);
                for(unsigned int i=0; i<m_pPA->m_VortexNeg.size(); i++)
                {
                    Vortex &vortex = m_pPA->m_VortexNeg[i];
                    if(vortex.nodeIndex(0)==jv)
                        vortex.setNodeIndex(0, iv);

                    if(vortex.nodeIndex(1)==jv)
                        vortex.setNodeIndex(1, iv);

                    // decrease indexes above jv by 1
                    if(vortex.nodeIndex(0)>jv) vortex.setNodeIndex(0, vortex.nodeIndex(0)-1);
                    if(vortex.nodeIndex(1)>jv) vortex.setNodeIndex(1, vortex.nodeIndex(1)-1);
                }
            }
        }
        iv++;
    }

//for(int i=0; i<vortonrow.size(); i++)    qDebug("{:17g}", vortonrow.at(i).circulation());
//qDebug(" ");

    newvortons.insert(newvortons.begin(), vortonrow);


    // check if the last row is still active
    bool bActiveLastRow = false;
    std::vector<Vorton> &lastrow = newvortons.back();
    for(unsigned int i=0; i<lastrow.size(); i++)
    {
        if(lastrow.at(i).isActive())
        {
            bActiveLastRow = true;
            break;
        }
    }
    if(!bActiveLastRow)
    {
        newvortons.pop_back();
//        qDebug(" popping back new size = {:d}", int(newvortons.size()));
    }
    else
    {
//        qDebug(" new size = {:d}", int(newvortons.size()));
    }

    // save the new vortons
    m_pPA->m_Vorton = newvortons;
}


void PlaneTask::getVelocityVector(Vector3d const &C, double coreradius, bool bMultiThread, Vector3d &velocity) const
{
    bool bWakeOnly=false;
    m_pPA->getVelocityVector(C, m_pPA->m_Mu.data(), m_pPA->m_Sigma.data(), velocity, coreradius, bWakeOnly, bMultiThread);
}


bool PlaneTask::setLinearSolution()
{
    std::string strange;

    auto start = std::chrono::system_clock::now();

    traceStdLog("   Making the unit RHS vectors...");
    m_pPA->makeUnitRHSVectors();

    auto end = std::chrono::system_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    start = end;
    strange = std::format("       done in {:.3f} s\n", double(duration)/1000.0);

    traceStdLog(strange);

    if (isCancelled()) return true;

    traceStdLog("   Making the influence matrix...");
    m_pPA->makeInfluenceMatrix();

    end = std::chrono::system_clock::now();
    duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    start = end;
    strange = std::format("       done in {:.3f} s\n", double(duration)/1000.0);

    traceStdLog(strange);

    if(m_pPA->m_bMatrixError)
    {
        m_bError = true;
        return false;
    }
    if (isCancelled()) return true;

    if(!m_pPlPolar->isVLM())
    {
        traceStdLog("   Adding the wake's contribution...");
        m_pPA->addWakeContribution();


        end = std::chrono::system_clock::now();
        duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
        start = end;
        strange = std::format("    done in {:.3f} s\n", double(duration)/1000.0);
        traceStdLog(strange);

        if(m_pPA->m_bMatrixError) return false;
    }
    if (isCancelled()) return true;

    traceStdLog("   LAPACK - LU factorization...");
    if (!m_pPA->LUfactorize())
    {
        traceStdLog(" singular matrix, aborting\n");

        m_bError = true;
        return false;
    }

    end = std::chrono::system_clock::now();
    duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    start = end;
    strange = std::format("         done in {:.3f} s\n", double(duration)/1000.0);
    traceStdLog(strange);
    if (isCancelled()) return true;

    traceStdLog("   Back-substituting RHS...");
    m_pPA->backSubUnitRHS(m_pPA->m_uRHS.data(), m_pPA->m_vRHS.data(), m_pPA->m_wRHS.data(), m_pPA->m_pRHS.data(), m_pPA->m_qRHS.data(), m_pPA->m_rRHS.data());


    end = std::chrono::system_clock::now();
    duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    start = end;
    strange = std::format("             done in {:.3f} s\n", double(duration)/1000.0);

    traceStdLog(strange);

//    listArrays(m_pPA->m_uRHS, m_pPA->m_wRHS);

    return true;
}





/* ------------------------------------------------------------------------------------------------------------------
 * Viscous extensions, item 15: static aeroelastic twist (meta/doc/viscous_extensions.md, section 15).
 * The elastic twist theta(y) of each strip is added to the strip's incidence through the virtual twist velocity field
 * (addTwistedVelField, the mechanism of the viscous loop's m_gamma), as an increment of the right hand side on top of the
 * rigid solution: the rigid result is unchanged when theta = 0. Loads -> beam -> theta -> re-solve, under-relaxed.
 * ------------------------------------------------------------------------------------------------------------------ */

/**
 * Checks the aeroelastic input at the start of the task and sets m_bAeroelastic.
 * @returns false, with the reason in the log, if the option is on and the structural input is unusable; the option is ignored
 * with a warning in the log for the polar types and methods it does not support.
 */
bool PlaneTask::initializeAeroelastic()
{
    m_bAeroelastic = false;
    if(!m_ViscExt.m_bAeroelastic) return true;

    std::string const prefix = "Aeroelastic (elastic=1): ";
    std::string err;
    if(m_ViscExt.m_DecamberMode!=0 || m_ViscExt.propActive())
    {
        // the decambering and propeller loops re-solve the panel system after the aeroelastic loop and would discard its twist
        traceStdLog(prefix + "error: the aeroelastic option cannot be combined with the decambering (decamber=1) or the propeller "
                    "slipstream (prop=1); turn one of them off\nAborting analysis\n");
        return false;
    }
    if(m_ViscExt.m_Elastic.isEmpty())
    {
        traceStdLog(prefix + "error: no wing stiffness data; give a structure JSON file (CLI --elastic <file>, or the Viscous "
                    "extensions dialog)\nAborting analysis\n");
        return false;
    }
    if(!m_ViscExt.m_Elastic.check(err))
    {
        traceStdLog(prefix + "error: " + err + "\nAborting analysis\n");
        return false;
    }
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    if(!pPlaneXfl || !m_pPlPolar->isType123() || m_pPlPolar->isTriLinearMethod())
    {
        traceStdLog(prefix + "warning: implemented for T1, T2 and T3 polars of xfl-type planes with the VLM, quad panel or "
                    "uniform triangle methods only; this analysis runs with RIGID wings\n\n");
        return true;
    }
    for(WingStiffness const &stiff : m_ViscExt.m_Elastic.m_Wings)
    {
        WingXfl const *pWing = nullptr;
        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
            if(pPlaneXfl->wingAt(iw)->name()==stiff.m_WingName) pWing = pPlaneXfl->wingAt(iw);
        if(!pWing)
        {
            std::string names;
            for(int iw=0; iw<pPlaneXfl->nWings(); iw++) names += (iw ? ", \"" : "\"") + pPlaneXfl->wingAt(iw)->name() + "\"";
            traceStdLog(prefix + "error: the wing \"" + stiff.m_WingName + "\" of the structure file is not in the plane; wings: "
                        + names + "\nAborting analysis\n");
            return false;
        }
        if(pWing->isFin())
        {
            traceStdLog(prefix + "error: the wing \"" + stiff.m_WingName + "\" is a fin; the elastic twist is applied in the "
                        "plane of symmetry and is implemented for main wings and elevators only\nAborting analysis\n");
            return false;
        }
        double const halfSpan_m = pWing->tipPos(); // m, root to tip along the planform
        if(stiff.m_y_m.size()>1 && stiff.yMax()<halfSpan_m) // a single row is a constant
        {
            traceStdLog(prefix + std::format("warning: the stiffness table of \"{:s}\" ends at |y|={:g} m, the strips reach {:g} m: "
                                             "GJ and EI are held constant beyond the last row\n", stiff.m_WingName, stiff.yMax(), halfSpan_m));
        }
        traceStdLog(prefix + std::format("wing \"{:s}\": x_ea/c={:g}, {:d} stiffness rows, GJ(0)={:g} N.m2, EI(0)={:g} N.m2\n",
                                         stiff.m_WingName, stiff.m_xEA_c, stiff.m_y_m.size(), stiff.GJ(0.0), stiff.EI(0.0)));
    }
    traceStdLog("\n");
    m_bAeroelastic = true;
    return true;
}


/**
 * The coupling loop of one T1/T2/T3 operating point, at unit speed. On entry m_pPA->m_Mu holds the rigid doublet strengths
 * of (m_Alpha, m_Beta) and m_pPA->m_uVLocal... the unit local velocities. On exit, if converged, m_pPA->m_Mu holds the
 * strengths of the twisted wing, m_ElasticDVLocal the local velocities of the twist increment, m_ElasticTwist_deg and
 * m_ElasticDefl_m the deflections, m_Aeroelastic the summary.
 * @returns false, with the reason in the log, if the loop diverged, did not converge or failed: the point must not be stored.
 */
bool PlaneTask::solveAeroelastic(std::string &log)
{
    int const nStations = m_pPlane->nStations();
    m_ElasticTwist_deg.assign(nStations, 0.0);
    m_ElasticDefl_m.assign(nStations, 0.0);
    m_ElasticDVLocal.clear();
    m_Aeroelastic = AeroelasticResult();
    m_Aeroelastic.m_bValid = true;
    log.clear();

    int const nPanels = m_pPA->nPanels();
    std::vector<double> const MuRigid = m_pPA->m_Mu;
    std::vector<Vector3d> VLocalRigid, VLocal;
    m_pPA->combineLocalVelocities(m_Alpha, m_Beta, VLocalRigid);
    std::vector<Vector3d> const VInf(nPanels, objects::windDirection(m_Alpha, m_Beta)); // unit speed

    // the right hand side of the untwisted field: the twist increment is the difference to it, so that theta = 0 gives
    // exactly the rigid solution whatever the differences between makeRHS and the unit RHS vectors
    std::vector<double> const zeroTwist(nStations, 0.0);
    std::vector<Vector3d> VField(nPanels, objects::windDirection(m_Alpha, m_Beta));
    addTwistedVelField(1.0, m_Alpha, zeroTwist, VField);
    std::vector<double> RHS0(m_pPA->m_uRHS.size(), 0.0), dRHS(m_pPA->m_uRHS.size(), 0.0);
    m_pPA->makeRHS(VField, RHS0, nullptr);

    std::vector<Vector3d> dVLocal(VLocalRigid.size()), dummyV(VLocalRigid.size()), dummyW(VLocalRigid.size());
    std::vector<double> newTwist_deg, newDefl_m;
    AeroelasticResult tips;

    log += std::format("       Aeroelastic coupling (relax={:g}, tol={:g} deg, max {:d} iterations)\n",
                       s_ElasticRelax, s_ElasticTol_deg, s_ElasticMaxIter);

    double prevDelta_deg = -1.0;
    int nGrowing = 0;
    for(int it=1; it<=s_ElasticMaxIter; it++)
    {
        m_Aeroelastic.m_nIter = it;

        // 1. the solution of the wing with the current twist, at unit speed
        m_pPA->m_Mu = MuRigid;
        std::fill(dVLocal.begin(), dVLocal.end(), Vector3d());
        bool bTwisted = false;
        for(double t : m_ElasticTwist_deg) if(std::abs(t)>0.0) {bTwisted = true; break;}
        if(bTwisted)
        {
            std::fill(VField.begin(), VField.end(), objects::windDirection(m_Alpha, m_Beta));
            addTwistedVelField(1.0, m_Alpha, m_ElasticTwist_deg, VField);
            m_pPA->makeRHS(VField, dRHS, nullptr);
            for(size_t i=0; i<dRHS.size(); i++) dRHS[i] -= RHS0.at(i);
            m_pPA->backSubUnitRHS(dRHS.data(), nullptr, nullptr, nullptr, nullptr, nullptr);
            if(m_pPlPolar->isQuadMethod())
            {
                for(int p=0; p<nPanels; p++) m_pPA->m_Mu[p] += dRHS.at(p);
            }
            else
            {
                // uniform triangles: the same value at the 3 vertices, as P3UniAnalysis::makeUnitDoubletStrengths
                for(int p=0; p<nPanels; p++) for(int k=0; k<3; k++) m_pPA->m_Mu[3*p+k] += dRHS.at(p);
            }
            std::vector<double> const empty;
            m_pPA->makeLocalVelocities(dRHS, empty, empty, dVLocal, dummyV, dummyW, objects::windDirection(m_Alpha, m_Beta));
        }
        VLocal = VLocalRigid;
        for(size_t i=0; i<VLocal.size(); i++) VLocal[i] += dVLocal.at(i);
        m_pPA->computeOnBodyCp(VInf, VLocal, m_pPA->m_Cp);

        // 2. the speed of the point, as in T123458Loop
        computeInducedForces(m_Alpha, m_Beta, 1.0);
        double QInf = m_pPlPolar->velocity();
        std::string strspeed;
        if(m_pPlPolar->isType2())
        {
            bool bWarning = false;
            QInf = computeBalanceSpeeds(m_Alpha, m_pPlPolar->mass(), bWarning, "", strspeed);
        }
        else if(m_pPlPolar->isType3()) QInf = computeGlideSpeed(m_Alpha, m_pPlPolar->mass(), strspeed);
        if(!(QInf>0.0) || !std::isfinite(QInf))
        {
            log += std::format("       Aeroelastic error: no valid speed at iteration {:d} ({:s}); skipping the operating point\n", it, strspeed);
            return false;
        }

        // 3. loads -> beam -> twist
        std::string err;
        if(!elasticTwistFromLoads(QInf, newTwist_deg, newDefl_m, tips, err))
        {
            log += "       Aeroelastic error: " + err + "; skipping the operating point\n";
            return false;
        }

        double delta_deg = 0.0, maxTwist_deg = 0.0;
        bool bFinite = true;
        for(int i=0; i<nStations; i++)
        {
            if(!std::isfinite(newTwist_deg.at(i))) bFinite = false;
            delta_deg = std::max(delta_deg, std::abs(newTwist_deg.at(i)-m_ElasticTwist_deg.at(i)));
            maxTwist_deg = std::max(maxTwist_deg, std::abs(newTwist_deg.at(i)));
        }
        m_Aeroelastic.m_MaxDelta_deg = delta_deg;
        std::string line = std::format("         iter={:3d}   max|dtheta|={:10.6f} deg   max|theta|={:9.5f} deg   V={:9.4f} m/s",
                                       it, delta_deg, maxTwist_deg, QInf);
        for(size_t iw=0; iw<tips.m_WingNames.size(); iw++)
            line += std::format("   {:s}: tip theta={:8.4f} deg, w={:8.5f} m", tips.m_WingNames.at(iw), tips.m_TipTwist_deg.at(iw), tips.m_TipDefl_m.at(iw));
        log += line + "\n";

        if(!bFinite)
        {
            log += "       Aeroelastic error: non-finite elastic twist; skipping the operating point\n";
            return false;
        }
        if(delta_deg<s_ElasticTol_deg)
        {
            // converged: the solution in m_pPA is that of m_ElasticTwist_deg, within the tolerance of newTwist_deg
            m_ElasticDefl_m = newDefl_m;
            m_ElasticDVLocal = dVLocal;
            m_Aeroelastic.m_bConverged = true;
            m_Aeroelastic.m_WingNames = tips.m_WingNames;
            m_Aeroelastic.m_TipTwist_deg = tips.m_TipTwist_deg;
            m_Aeroelastic.m_TipDefl_m = tips.m_TipDefl_m;
            log += std::format("         --- Aeroelastic loop converged in {:d} iterations ---\n", it);
            m_Aeroelastic.m_Log = log;
            return true;
        }

        // torsional divergence: the twist leaves the small-angle range, or the change keeps growing
        if(maxTwist_deg>s_ElasticTwistMax_deg)
        {
            log += std::format("       Aeroelastic error: DIVERGED, elastic twist {:g} deg > {:g} deg (above the torsional divergence "
                               "dynamic pressure?); skipping the operating point\n", maxTwist_deg, s_ElasticTwistMax_deg);
            return false;
        }
        nGrowing = (prevDelta_deg>=0.0 && delta_deg>prevDelta_deg) ? nGrowing+1 : 0;
        prevDelta_deg = delta_deg;
        if(nGrowing>=s_ElasticGrowthIters)
        {
            log += std::format("       Aeroelastic error: DIVERGED, the twist change grew for {:d} iterations (above the torsional "
                               "divergence dynamic pressure?); skipping the operating point\n", nGrowing);
            return false;
        }

        // 4. under-relaxed update
        for(int i=0; i<nStations; i++)
            m_ElasticTwist_deg[i] += s_ElasticRelax*(newTwist_deg.at(i)-m_ElasticTwist_deg.at(i));
    }

    log += std::format("       Aeroelastic error: unconverged after {:d} iterations, max|dtheta|={:g} deg; skipping the operating point\n",
                       s_ElasticMaxIter, m_Aeroelastic.m_MaxDelta_deg);
    return false;
}


/**
 * Computes the strips' loads of the elastic wings from the current Cp/Mu at unit speed and solves their beams.
 * @param QInf the speed of the operating point, m/s
 * @param twist_deg, defl_m out: twist (deg, nose up > 0) and bending deflection (m) of each plane station; 0 on rigid wings
 * @param tips out: the names and tip values of the elastic wings
 */
bool PlaneTask::elasticTwistFromLoads(double QInf, std::vector<double> &twist_deg, std::vector<double> &defl_m,
                                      AeroelasticResult &tips, std::string &err)
{
    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(m_pPlane);
    if(!pPlaneXfl)
    {
        err = "not an xfl-type plane";
        return false;
    }
    twist_deg.assign(m_pPlane->nStations(), 0.0);
    defl_m.assign(m_pPlane->nStations(), 0.0);
    tips = AeroelasticResult();

    double const q_Pa = 0.5*m_pPlPolar->density()*QInf*QInf;
    Vector3d CoG; // dummy, the strip moments about the CoG are not used here
    double *Cp3Vtx = m_pPlPolar->isTriangleMethod() ? m_pP3A->m_Cp.data() : nullptr;
    double *mu4 = m_pPlPolar->isQuadMethod() ? m_pP4A->m_Mu.data() : nullptr;
    double *cp4 = m_pPlPolar->isQuadMethod() ? m_pP4A->m_Cp.data() : nullptr;

    int iStation0 = 0;
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl *pWing = pPlaneXfl->wing(iw);
        int const nst = pWing->nStations();
        WingStiffness const *pStiff = m_ViscExt.m_Elastic.wing(pWing->name());
        if(!pStiff)
        {
            iStation0 += nst;
            continue;
        }

        // strip Cl and Cm_c/4 from the panel pressures (or vortex forces), as updateVirtualTwist; unit speed
        if(m_pPlPolar->isTriangleMethod())
            pWing->panel3ComputeStrips(m_pP3A->m_Panel3, m_pPlPolar, CoG, m_Alpha, m_Beta, 1.0, Cp3Vtx, m_SpanDistFF[iw]);
        else
            pWing->panel4ComputeStrips(m_pP4A->m_Panel4, m_pPlPolar, CoG, m_Alpha, m_Beta, 1.0, cp4, mu4, m_SpanDistFF[iw]);
        SpanDistribs const &sd = m_SpanDistFF.at(iw);

        // each half wing is a cantilever clamped at the root; one-sided wings have one half (all strips y<0)
        double tipTheta_rad = 0.0, tipW_m = 0.0;
        bool bTipSet = false;
        for(int side : {+1, -1})
        {
            std::vector<int> strips;
            for(int m=0; m<nst; m++)
                if((side>0 && sd.m_StripPos.at(m)>0.0) || (side<0 && sd.m_StripPos.at(m)<=0.0)) strips.push_back(m);
            if(strips.empty()) continue;
            std::sort(strips.begin(), strips.end(), [&sd](int a, int b) {return std::abs(sd.m_StripPos.at(a))<std::abs(sd.m_StripPos.at(b));});

            // strip edges: the stations are the mid-points of their strips along the planform, from the root at 0
            // (WingXfl::computeStations), so that each edge follows from the previous one: e_k = 2 yc_k - e_k-1
            wingbeam::HalfSpanLoads loads;
            double yEdge_m = 0.0;
            for(int m : strips)
            {
                double const chord_m = sd.m_Chord.at(m);
                double const area_m2 = sd.m_StripArea.at(m);
                double const yc_m = std::abs(sd.m_StripPos.at(m));
                loads.yc_m.push_back(yc_m);
                loads.dy_m.push_back(2.0*(yc_m-yEdge_m));
                yEdge_m = 2.0*yc_m - yEdge_m;
                loads.torque_Nm.push_back(wingbeam::stripTorque_Nm(q_Pa, area_m2, chord_m, sd.m_Cl.at(m), sd.m_CmC4.at(m), pStiff->m_xEA_c));
                loads.force_N.push_back(q_Pa*area_m2*sd.m_Cl.at(m));
            }
            wingbeam::HalfSpanDeflection defl;
            std::string beamErr;
            if(!wingbeam::solveHalfSpan(*pStiff, loads, defl, beamErr))
            {
                err = "wing \"" + pWing->name() + "\": " + beamErr;
                return false;
            }
            for(size_t k=0; k<strips.size(); k++)
            {
                twist_deg[iStation0+strips.at(k)] = defl.theta_rad.at(k)*180.0/PI;
                defl_m[iStation0+strips.at(k)]    = defl.w_m.at(k);
            }
            if(!bTipSet)
            {
                tipTheta_rad = defl.tipTheta_rad;
                tipW_m = defl.tipW_m;
                bTipSet = true;
            }
        }
        tips.m_WingNames.push_back(pWing->name());
        tips.m_TipTwist_deg.push_back(tipTheta_rad*180.0/PI);
        tips.m_TipDefl_m.push_back(tipW_m);
        iStation0 += nst;
    }
    return true;
}


/** Adds the local velocities of the converged elastic twist increment to the rigid ones, at unit speed */
void PlaneTask::addElasticLocalVelocities(std::vector<Vector3d> &VLocal) const
{
    if(m_ElasticDVLocal.size()!=VLocal.size()) return; // untwisted: nothing to add
    for(size_t i=0; i<VLocal.size(); i++) VLocal[i] += m_ElasticDVLocal.at(i);
}


/** Copies the aeroelastic results of the point to the operating point; StripExt is filled on the elastic wings only */
void PlaneTask::storeAeroelasticResults(PlaneOpp *pPOpp) const
{
    if(!pPOpp) return;
    pPOpp->m_Aeroelastic = m_Aeroelastic;
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    if(!pPlaneXfl) return;
    int iStation0 = 0;
    for(int iw=0; iw<pPlaneXfl->nWings() && iw<int(pPOpp->m_WingOpp.size()); iw++)
    {
        WingXfl const *pWing = pPlaneXfl->wingAt(iw);
        int const nst = pWing->nStations();
        if(m_ViscExt.m_Elastic.wing(pWing->name()))
        {
            SpanDistribs &sd = pPOpp->m_WingOpp[iw].m_SpanDistrib;
            if(sd.m_Ext.size()!=nst) sd.m_Ext.resize(nst);
            for(int m=0; m<nst; m++)
            {
                sd.m_Ext.m_ElasticTwist_deg[m] = m_ElasticTwist_deg.at(iStation0+m);
                sd.m_Ext.m_BendDefl_m[m]       = m_ElasticDefl_m.at(iStation0+m);
            }
        }
        iStation0 += nst;
    }
}
