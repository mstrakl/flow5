/****************************************************************************
 *
 * 	flow5 application
 *
 * 	Copyright (C) 2025 André Deperrois
 *
 *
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

 *
 *****************************************************************************/


/**
 * PlaneTask: two-mode decambering (Axis fork, viscous extension decamber=1). See decambering.h and
 * meta/doc/viscous_extensions.md section 2. Kept out of planetask.cpp to keep the diff to upstream small.
 *
 * How the decambering enters the linear problem: as the upstream virtual twist (addTwistedVelField), by rotating the onset
 * velocity of the panels of a strip instead of the panels themselves; rotating the onset velocity by +theta is, to first order,
 * the same boundary condition as rotating the panel normals by -theta. delta1 rotates all the panels of the strip, delta2
 * only those aft of the hinge. The matrix and its LU factorisation are unchanged: each 3D evaluation is one RHS and one
 * back-substitution.
 */

#include <algorithm>
#include <cmath>
#include <format>

#include <planetask.h>
#include <constants.h>
#include <geom_params.h>
#include <objects2d.h>
#include <objects_global.h>
#include <p3analysis.h>
#include <p4analysis.h>
#include <panelanalysis.h>
#include <planeopp.h>
#include <planepolar.h>
#include <planexfl.h>
#include <surface.h>
#include <sweepcorrection.h>
#include <wingxfl.h>


namespace
{
    /**
     * ASSUMPTION: strips of surfaces whose normal has a vertical component below this (dihedral > 60 deg, fins) are not decambered:
     * their strip Cl (lift along the wind normal) does not respond to a rotation about their span axis, and the Newton matrix
     * would be singular. Their decambering angles stay 0 (upstream behaviour without virtual twist).
     */
    constexpr double MIN_NORMAL_Z = 0.5;

    /** T2: fixed-point iterations on the balance speed around the decambering solve, and their relative tolerance on the speed */
    constexpr int    SPEED_ITER_MAX = 10;
    constexpr double SPEED_RELTOL = 1.0e-4;

    /** rotates a point or a vector as QuadMesh/TriMesh::rotate rotate the mesh (panel4.cpp Panel4::rotate); angles in degrees */
    void rotateLikeMesh(Vector3d &v, double alpha, double beta, double phi)
    {
        Vector3d const origin;
        if(std::abs(phi)>ANGLEPRECISION)   v.rotateX(origin, phi);
        if(std::abs(beta)>ANGLEPRECISION)  v.rotateZ(origin, beta);
        if(std::abs(alpha)>ANGLEPRECISION) v.rotateY(origin, alpha);
    }

    /** search of the zero-lift angle on the attached branch: step and largest |alpha|, in degrees */
    constexpr double ALPHA0_SEARCH_STEP_DEG = 0.25;
    constexpr double ALPHA0_SEARCH_MAX_DEG  = 25.0;
    /** search of the stall angle: largest angle above the zero-lift angle, in degrees */
    constexpr double STALL_SEARCH_SPAN_DEG = 40.0;

    /**
     * Zero-lift angle of the interpolated 2D polar on its attached branch, in degrees: the first sign change of Cl found by walking
     * from alpha = 0 towards negative lift, linearly interpolated.
     * Objects2d::getZeroLiftAngle takes the first sign change from the start of each polar, which can be a crossing in the
     * negative stall region (e.g. -13.7 deg instead of about -5 deg for NACA 6412 at Re 1e5 in the Evis test project).
     * @returns false if no sign change within +-ALPHA0_SEARCH_MAX_DEG
     */
    bool attachedZeroLiftAngle(Foil const *pFoil0, Foil const *pFoil1, double Re, double tau, double &alpha0_deg)
    {
        auto cl = [&](double a)
        {
            bool bOutRe=false, bOutAlpha=false;
            return Objects2d::getPlrPointFromAlpha(Polar::CL, pFoil0, pFoil1, Re, a, tau, bOutRe, bOutAlpha);
        };
        double a = 0.0;
        double c = cl(a);
        if(c==0.0) {alpha0_deg = 0.0; return true;}
        double const dir = c>0.0 ? -1.0 : 1.0;
        while(std::abs(a)<ALPHA0_SEARCH_MAX_DEG)
        {
            double const an = a + dir*ALPHA0_SEARCH_STEP_DEG;
            double const cn = cl(an);
            if((cn>0.0)!=(c>0.0) || cn==0.0)
            {
                alpha0_deg = a + (an-a)*(0.0-c)/(cn-c);
                return std::isfinite(alpha0_deg);
            }
            a = an;
            c = cn;
        }
        return false;
    }

    /** Rodrigues rotation of V about the unit axis a by theta_deg */
    Vector3d rotateAbout(Vector3d const &V, Vector3d const &a, double theta_deg)
    {
        double const th = theta_deg*PI/180.0;
        double const c = std::cos(th), s = std::sin(th);
        return V*c + (a*V)*s + a*(a.dot(V)*(1.0-c));
    }
}


// Not combined with the propeller slipstream (prop=1): both re-solve the linear system with their own onset field and the
// decambering's 3D evaluations do not include the slipstream; ViscExtOptions::parse refuses the combination.
bool PlaneTask::decamberT6Active() const
{
    return m_ViscExt.m_DecamberMode==1 && !m_ViscExt.propActive() && m_pPlane && m_pPlane->isXflType() && m_pPlPolar && m_pPlPolar->isType6()
            && m_pPlPolar->isViscous() && m_pPlPolar->bViscousLoop();
}


bool PlaneTask::decamberT12Active() const
{
    return m_ViscExt.m_DecamberMode==1 && !m_ViscExt.propActive() && m_pPlane && m_pPlane->isXflType() && m_pPlPolar
            && (m_pPlPolar->isType1() || m_pPlPolar->isType2()) && m_pPlPolar->isViscous() && !m_pPlPolar->bVortonWake();
}


/**
 * Maps the panels to the plane stations, as addTwistedVelField does, and finds the panels aft of the hinge and the rotation
 * axis of each strip. The mesh may have been rotated by (alpha, beta, phi) in degrees (T6); the surface geometry is rotated
 * the same way.
 */
void PlaneTask::makeDecamberPanelMap(double alpha, double beta, double phi)
{
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    int const nP = m_pPA->nPanels();
    m_DecPanelStrip.assign(nP, -1);
    m_DecPanelAft.assign(nP, 0);
    m_DecStripAxis.assign(m_pPlane->nStations(), Vector3d());
    m_DecStations.clear();
    if(!pPlaneXfl) return;

    int iStrip = 0;
    int iPanel = 0;
    int coef = m_pPlPolar->bThinSurfaces() ? 1 : 2; // top and bottom surfaces
    if(m_pPlPolar->isTriangleMethod()) coef *= 2; // 2 triangles/quad
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl const *pWing = pPlaneXfl->wingAt(iw);
        int nWingPanels = m_pPlPolar->isQuadMethod() ? pWing->nPanel4() : pWing->nPanel3();
        int iWingPanel0 = iPanel;
        for(int is=0; is<pWing->nSurfaces(); is++)
        {
            Surface const &surf = pWing->surfaceAt(is);

            if(m_pPlPolar->bThickSurfaces() && surf.isClosedLeftSide())
            {
                do iPanel++;
                while (m_pPA->panelAt(iPanel)->isSidePanel());
            }

            for(int iy=0; iy<surf.NYPanels(); iy++)
            {
                Vector3d LE, TE;
                surf.getLeadingPt(iy, LE);
                surf.getTrailingPt(iy, TE);
                Vector3d normal = surf.normal();
                bool const bDecambered = std::abs(normal.z)>=MIN_NORMAL_Z;
                if(normal.z<0.0) normal = normal*(-1.0); // lift up
                rotateLikeMesh(LE, alpha, beta, phi);
                rotateLikeMesh(TE, alpha, beta, phi);
                rotateLikeMesh(normal, alpha, beta, phi);
                Vector3d const chord = TE-LE;
                double const c2 = chord.dot(chord);
                if(bDecambered && c2>0.0)
                {
                    // axis t x n: rotating the chord direction t about it by +theta turns it towards the normal, i.e. the
                    // onset velocity gets a larger component along the normal = more lift (the upstream virtual twist sign)
                    m_DecStripAxis[iStrip] = (chord*normal).normalized();
                    m_DecStations.push_back(iStrip);
                }

                for(int ix=0; ix<surf.NXPanels()*coef; ix++)
                {
                    if(m_pPA->panelAt(iPanel)->isSidePanel()) continue; // as addTwistedVelField
                    if(bDecambered && c2>0.0)
                    {
                        m_DecPanelStrip[iPanel] = iStrip;
                        double const xc = (m_pPA->panelAt(iPanel)->CoG()-LE).dot(chord)/c2;
                        m_DecPanelAft[iPanel] = xc>decambering::HINGE_XC ? 1 : 0;
                    }
                    iPanel++;
                }
                iStrip++;
            }

            if(m_pPlPolar->bThickSurfaces() && surf.isClosedRightSide())
            {
                if ( (!pWing->isTwoSided() && pWing->isClosedInnerSide()) ||
                      (pWing->isTwoSided() && surf.isTipRight()))
                do iPanel++;
                while ((iPanel-iWingPanel0)<nWingPanels && (iPanel<m_pPA->nPanels()) && (m_pPA->panelAt(iPanel)->isSidePanel()));
            }
        }
    }
}


/** rotates the onset velocity of the panels of the decambered strips by delta1 (+ delta2 aft of the hinge) */
void PlaneTask::addDecamberVelField(std::vector<Vector3d> &VField) const
{
    for(int p=0; p<int(VField.size()) && p<int(m_DecPanelStrip.size()); p++)
    {
        int const s = m_DecPanelStrip[p];
        if(s<0) continue;
        double theta = m_gamma.at(s);
        if(m_DecPanelAft[p]) theta += m_Decamber2.at(s);
        if(theta==0.0) continue; // exact zero: leave the onset velocity untouched
        VField[p] = rotateAbout(VField[p], m_DecStripAxis.at(s), theta);
    }
}


bool PlaneTask::decamberEval3D(std::vector<double> const &d1, std::vector<double> const &d2, std::vector<double> &Cl, std::vector<double> &Cm)
{
    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(m_pPlane);
    if(!pPlaneXfl) return false;
    int const n = int(m_DecStations.size());
    for(int k=0; k<n; k++)
    {
        m_gamma[m_DecStations[k]]     = d1[k];
        m_Decamber2[m_DecStations[k]] = d2[k];
    }

    int const nP = m_pPA->nPanels();
    std::vector<Vector3d> VField(nP, m_DecVInf);
    addDecamberVelField(VField);
    if(m_pDecVVPW) for(int i=0; i<nP && i<int(m_pDecVVPW->size()); i++) VField[i] += m_pDecVVPW->at(i);

    // makeRHS and makeLocalVelocities write into sized arrays: same sizes as the task's own solution arrays
    m_DecRHS.resize(m_pPA->m_uRHS.size());
    m_DecULocal.resize(m_pPA->m_uVLocal.size());
    m_DecVLocal.resize(m_pPA->m_uVLocal.size());
    m_DecWLocal.resize(m_pPA->m_uVLocal.size());
    m_pPA->makeRHS(VField, m_DecRHS, nullptr);
    // the base class back-substitution: P3LinAnalysis's override would overwrite the unit vertex solutions of T1/T2
    m_pPA->PanelAnalysis::backSubUnitRHS(m_DecRHS.data(), nullptr, nullptr, nullptr, nullptr, nullptr);

    if(m_pPlPolar->isQuadMethod())             m_pP4A->m_Mu = m_DecRHS;
    else if(m_pPlPolar->isTriLinearMethod())   m_pP3A->m_Mu = m_DecRHS;
    else if(m_pPlPolar->isTriUniformMethod())  m_pPA->makeVertexDoubletDensities(m_DecRHS, m_pP3A->m_Mu);

    computeInducedForces(m_DecAlpha, m_DecBeta, m_DecQInf); // strip Cl, as in the upstream virtual twist loop

    // Cp, for the strip Cm about c/4; uniform onset velocity as in T6Loop
    m_pPA->makeLocalVelocities(m_DecRHS, m_DecRHS, m_DecRHS, m_DecULocal, m_DecVLocal, m_DecWLocal, m_DecVInf);
    std::vector<Vector3d> const VUniform(nP, m_DecVInf);
    m_pPA->computeOnBodyCp(VUniform, m_DecULocal, m_pPA->m_Cp);

    Vector3d const CoG; // unused by the strip coefficients used here
    Cl.assign(n, 0.0);
    Cm.assign(n, 0.0);
    std::vector<int> stationToK(m_pPlane->nStations(), -1);
    for(int k=0; k<n; k++) stationToK[m_DecStations[k]] = k;
    int iStation = 0;
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl *pWing = pPlaneXfl->wing(iw);
        SpanDistribs &sd = m_SpanDistFF[iw];
        if(m_pPlPolar->isTriangleMethod())
            pWing->panel3ComputeStrips(m_pP3A->m_Panel3, m_pPlPolar, CoG, m_DecAlpha, m_DecBeta, m_DecQInf, m_pP3A->m_Cp.data(), sd);
        else if(m_pPlPolar->isQuadMethod())
            pWing->panel4ComputeStrips(m_pP4A->m_Panel4, m_pPlPolar, CoG, m_DecAlpha, m_DecBeta, m_DecQInf, m_pP4A->m_Cp.data(), m_pP4A->m_Mu.data(), sd);
        for(int m=0; m<pWing->nStations(); m++)
        {
            int const k = stationToK[iStation+m];
            if(k<0) continue;
            Cl[k] = sd.m_Cl.at(m);
            Cm[k] = sd.m_CmC4.at(m);
        }
        iStation += pWing->nStations();
    }
    return true;
}


decambering::Problem PlaneTask::makeDecamberProblem(double QInf, std::string &log)
{
    struct StripData
    {
        Foil const *pFoil0 = nullptr, *pFoil1 = nullptr;
        double tau = 0.0, Re = 0.0, alpha0 = 0.0, alpha0Normal = 0.0;
        sweepcorrection::SweepSection sweep;
    };

    decambering::Problem pb;
    PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(m_pPlane);
    if(!pPlaneXfl) return pb;

    int const n = int(m_DecStations.size());
    std::vector<int> stationToK(m_pPlane->nStations(), -1);
    for(int k=0; k<n; k++) stationToK[m_DecStations[k]] = k;

    pb.nStrips = n;
    pb.alpha0_deg.assign(n, 0.0);
    pb.liftSlope_perDeg.assign(n, 2.0*PI*PI/180.0);
    pb.alphaStall_deg.assign(n, 0.0);
    pb.clWeight.assign(n, 0.0);
    pb.cmWeightCl.assign(n, 0.0);
    pb.cmWeightCm.assign(n, 0.0);
    std::vector<StripData> strips(n);

    double const Sref = m_pPlPolar->referenceArea();
    double const cref = m_pPlPolar->referenceChordLength();
    double const xCoG = m_pPlPolar->CoGCtrl(m_Ctrl).x;

    int iStation = 0;
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        WingXfl *pWing = pPlaneXfl->wing(iw);
        SpanDistribs const &sd = m_SpanDistFF.at(iw);
        int m = 0;
        for(int jSurf=0; jSurf<pWing->nSurfaces(); jSurf++)
        {
            Surface const &surf = pWing->surface(jSurf);
            for(int k=0; k<surf.NYPanels(); k++, m++, iStation++)
            {
                int const ik = stationToK[iStation];
                if(ik<0) continue;
                StripData &s = strips[ik];
                Foil *pFoil0=nullptr, *pFoil1=nullptr;
                pWing->getFoils(&pFoil0, &pFoil1, sd.m_StripPos.at(m), s.tau);
                s.pFoil0 = pFoil0;
                s.pFoil1 = pFoil1;
                s.Re = sd.m_Chord.at(m)*QInf/m_pPlPolar->viscosity();
                if(!attachedZeroLiftAngle(pFoil0, pFoil1, s.Re, s.tau, s.alpha0))
                {
                    s.alpha0 = Objects2d::getZeroLiftAngle(pFoil0, pFoil1, s.Re, s.tau);
                    log += std::format("         Decambering warning: station {:d}: no zero-lift angle within +-{:g} deg of 0; using the upstream value {:.3f} deg\n",
                                            iStation, ALPHA0_SEARCH_MAX_DEG, s.alpha0);
                }
                if(m_ViscExt.m_bSweepCorrection)
                {
                    // same lookup as updateVirtualTwist with the sweep correction (sweepcorrection.h)
                    s.sweep = sweepcorrection::makeSection(sweepcorrection::stripSweep_deg(surf, k));
                    if(s.sweep.m_bActive)
                    {
                        if(!attachedZeroLiftAngle(pFoil0, pFoil1, s.sweep.normalRe(s.Re), s.tau, s.alpha0Normal))
                            s.alpha0Normal = Objects2d::getZeroLiftAngle(pFoil0, pFoil1, s.sweep.normalRe(s.Re), s.tau);
                        pb.liftSlope_perDeg[ik] = 2.0*PI*s.sweep.m_CosL*PI/180.0; // = 1/angleFromLift_deg(1)
                    }
                }
                pb.alpha0_deg[ik] = s.alpha0;
                pb.alphaStall_deg[ik] = s.alpha0;
                m_DecAlpha0[iStation] = s.alpha0;

                double const S = sd.m_StripArea.at(m);
                pb.clWeight[ik]   = S/Sref;
                pb.cmWeightCm[ik] = sd.m_Chord.at(m)*S/(Sref*cref);
                // lift at the strip's c/4, moment about the CoG, nose up positive: lift ahead of the CoG pitches up
                pb.cmWeightCl[ik] = -(sd.m_PtC4.at(m).x-xCoG)*S/(Sref*cref);
            }
        }
    }

    pb.eval3D = [this](std::vector<double> const &d1, std::vector<double> const &d2, std::vector<double> &Cl, std::vector<double> &Cm)
    {
        return decamberEval3D(d1, d2, Cl, Cm);
    };
    pb.lookup2D = [strips](int i, double alpha_deg)
    {
        StripData const &s = strips[i];
        double ReLookup = s.Re;
        double aLookup  = alpha_deg;
        if(s.sweep.m_bActive)
        {
            ReLookup = s.sweep.normalRe(s.Re);
            aLookup  = s.sweep.normalAlpha(alpha_deg, s.alpha0, s.alpha0Normal);
        }
        decambering::Sample2D out;
        bool bOutRe=false, bOutAlpha=false;
        out.Cl = s.sweep.liftFromNormal(Objects2d::getPlrPointFromAlpha(Polar::CL, s.pFoil0, s.pFoil1, ReLookup, aLookup, s.tau, bOutRe, bOutAlpha));
        out.bClamped = bOutRe || bOutAlpha;
        // ASSUMPTION: Cm of the normal section, not scaled by cos^2(Lambda), as the LLT sweep convention (viscous_extensions.md section 1)
        out.Cm = Objects2d::getPlrPointFromAlpha(Polar::CM, s.pFoil0, s.pFoil1, ReLookup, aLookup, s.tau, bOutRe, bOutAlpha);
        out.bClamped = out.bClamped || bOutRe || bOutAlpha;
        return out;
    };

    // positive stall angle of each strip, for the "stalled" start guess: the first maximum of Cl above alpha_0 (or the polar's end)
    for(int i=0; i<n; i++)
    {
        double a = pb.alpha0_deg[i];
        double c = pb.lookup2D(i, a).Cl;
        while(a<pb.alpha0_deg[i]+STALL_SEARCH_SPAN_DEG)
        {
            double const cn = pb.lookup2D(i, a+ALPHA0_SEARCH_STEP_DEG).Cl;
            if(cn<=c) break;
            a += ALPHA0_SEARCH_STEP_DEG;
            c = cn;
        }
        pb.alphaStall_deg[i] = a;
    }
    return pb;
}


/**
 * Solves the decambering at the current operating point. QInf is the physical speed, for the Reynolds numbers.
 * bMultiStart: the first solve of an operating point, from all the start guesses; else one solve continued from the current angles.
 * error: largest change of a decambering angle from the angles on entry, in degrees.
 */
bool PlaneTask::decamberStep(double opp, double QInf, bool bMultiStart, double &error, std::string &log)
{
    error = 0.0;
    decambering::Problem pb = makeDecamberProblem(QInf, log);
    int const n = pb.nStrips;
    if(n==0)
    {
        log += "         Decambering: no strip to decamber (all surfaces close to vertical)\n";
        return true;
    }
    std::string const err = pb.check();
    if(!err.empty())
    {
        log += "         " + err + "\n";
        return false;
    }

    std::vector<double> d1c(n), d2c(n);
    for(int k=0; k<n; k++)
    {
        d1c[k] = m_gamma.at(m_DecStations[k]);
        d2c[k] = m_Decamber2.at(m_DecStations[k]);
    }

    if(m_DecJ3D.n!=n)
    {
        std::string jerr;
        if(!decambering::computeJacobian3D(pb, d1c, d2c, m_DecJ3D, jerr))
        {
            log += "         " + jerr + "\n";
            return false;
        }
        int nBad = 0;
        for(int i=0; i<n; i++) if(!(m_DecJ3D.at(i, i)>0.0)) nBad++;
        log += std::format("         Decambering: 3D Jacobian from {:d} solutions of the linear system ({:d} strips)\n", 2*n+1, n);
        if(nBad>0)
        {
            log += std::format("         Decambering warning: {:d} strips with dCl/d(delta1)<=0 in the 3D solution\n", nBad);
            m_bWarning = true;
        }
    }

    std::vector<decambering::Solution> sols;
    bool const bHasContinuation = std::any_of(d1c.begin(), d1c.end(), [](double d){return d!=0.0;})
                               || std::any_of(d2c.begin(), d2c.end(), [](double d){return d!=0.0;});
    if(bMultiStart)
    {
        std::vector<double> zero(n, 0.0), Cl0, Cm0, s1, s2;
        if(bHasContinuation) sols.push_back(decambering::solve(pb, m_DecJ3D, d1c, d2c, "continuation"));
        sols.push_back(decambering::solve(pb, m_DecJ3D, zero, zero, "attached"));
        if(!decamberEval3D(zero, zero, Cl0, Cm0)) return false;
        decambering::startFrom2D(pb, Cl0, false, s1, s2);
        sols.push_back(decambering::solve(pb, m_DecJ3D, s1, s2, "2D"));
        decambering::startFrom2D(pb, Cl0, true, s1, s2);
        sols.push_back(decambering::solve(pb, m_DecJ3D, s1, s2, "stalled"));
    }
    else
    {
        sols.push_back(decambering::solve(pb, m_DecJ3D, d1c, d2c, "continuation"));
    }

    // stored: the first converged in the order continuation, attached, 2D, stalled
    int stored = -1;
    for(int i=0; i<int(sols.size()); i++) if(sols[i].converged) {stored = i; break;}

    if(stored<0)
    {
        // the 3D Jacobian may be stale (T1/T2 reuse it across operating points): rebuild it at the best solution and retry once
        int best = 0;
        for(int i=1; i<int(sols.size()); i++)
            if(!sols[i].failed && (sols[best].failed || sols[i].residualHistory.back()<sols[best].residualHistory.back())) best = i;
        std::string jerr;
        if(!sols[best].failed && decambering::computeJacobian3D(pb, sols[best].d1_deg, sols[best].d2_deg, m_DecJ3D, jerr))
        {
            decambering::Solution retry = decambering::solve(pb, m_DecJ3D, sols[best].d1_deg, sols[best].d2_deg, sols[best].start+" (new Jacobian)");
            sols.push_back(retry);
            if(retry.converged) stored = int(sols.size())-1;
        }
    }

    for(decambering::Solution const &s : sols)
    {
        log += std::format("         Decambering start {:<26s}: {}, {:d} iterations, CL~{:.5f}, Cm~{:.5f}, max|R_Cl|={:.1e}, max|R_Cm|={:.1e}\n",
                           "'"+s.start+"'", s.converged ? "converged" : (s.failed ? "failed" : "not converged"),
                           s.iterations, s.CLest, s.CmEst, s.maxResCl, s.maxResCm);
        if(!s.message.empty() && !s.converged) log += "            " + s.message + "\n";
    }

    if(stored<0)
    {
        log += "         Decambering: no start guess converged\n";
        return false;
    }

    std::vector<int> const distinct = decambering::distinctBranches(sols);
    decambering::Solution const &sol = sols[stored];

    if(bMultiStart || m_DecReports.empty())
    {
        decambering::PointReport rep;
        rep.opp = opp;
        for(int i=0; i<int(sols.size()); i++)
        {
            decambering::BranchReport b;
            b.start = sols[i].start;
            b.CL = sols[i].CLest;
            b.Cm = sols[i].CmEst;
            b.converged = sols[i].converged;
            b.iterations = sols[i].iterations;
            b.distinct = std::find(distinct.begin(), distinct.end(), i)!=distinct.end();
            rep.branches.push_back(b);
        }
        rep.stored = stored;
        rep.startDependent = distinct.size()>1;
        m_DecReports.push_back(rep);
        if(rep.startDependent)
        {
            log += std::format("         Decambering: {:d} distinct solution branches; the result depends on the start guess, stored: '{}'\n",
                               int(distinct.size()), sol.start);
            m_bWarning = true;
        }
    }
    decambering::PointReport &rep = m_DecReports.back();
    rep.residualHistory = sol.residualHistory;
    rep.nClamped = sol.nClamped();
    if(rep.nClamped>0)
        log += std::format("         Decambering: {:d} strips with the 2D lookup clamped to the polar mesh (Re or alpha out of range)\n", rep.nClamped);

    for(int k=0; k<n; k++) error = std::max({error, std::abs(sol.d1_deg[k]-d1c[k]), std::abs(sol.d2_deg[k]-d2c[k])});

    // leave the 3D state at the stored solution
    std::vector<double> Cl, Cm;
    if(!decamberEval3D(sol.d1_deg, sol.d2_deg, Cl, Cm)) return false;
    m_DecClamped.assign(m_pPlane->nStations(), 0);
    m_DecAlphaEff.assign(m_pPlane->nStations(), std::nan("")); // not decambered: NaN
    for(int k=0; k<n; k++)
    {
        m_DecClamped[m_DecStations[k]]  = sol.clamped[k];
        m_DecAlphaEff[m_DecStations[k]] = sol.alphaEff_deg[k];
    }
    return true;
}


/**
 * T1/T2: decambering of the current operating point, at alpha = m_Alpha, from the unit-speed solution; m_QInf is the physical
 * speed (T2: the balance speed, iterated with the decambered lift). On return the doublet strengths, the strip Cl, the
 * wing forces and m_DecULocal are those of the decambered solution at unit speed.
 */
bool PlaneTask::decamberT12Point(double mass, std::string &log)
{
    m_DecAlpha = m_Alpha;
    m_DecBeta  = m_Beta;
    m_DecQInf  = 1.0;
    m_DecVInf  = objects::windDirection(m_Alpha, m_Beta);
    m_pDecVVPW = nullptr;

    double QPhys = m_QInf;
    for(int it=0; it<SPEED_ITER_MAX; it++)
    {
        double error = 0.0;
        if(!decamberStep(m_Alpha, QPhys, it==0, error, log)) return false;
        if(!m_pPlPolar->isType2()) break;

        std::string str;
        double q = computeBalanceSpeeds(m_Alpha, mass, m_bError, "", str);
        if(!(q>0.0))
        {
            log += "         Decambering: no balance speed with the decambered lift; " + str + "\n";
            return false;
        }
        bool const bDone = std::abs(q-QPhys)<SPEED_RELTOL*QPhys;
        QPhys = q;
        if(bDone) break;
        if(it==SPEED_ITER_MAX-1) log += std::format("         Decambering warning: balance speed not converged to {:g} in {:d} iterations\n", SPEED_RELTOL, SPEED_ITER_MAX);
    }
    m_QInf = QPhys;
    computeInducedDrag(m_Alpha, m_Beta, 1.0);
    return true;
}


/** stores the decambering angles and flags in the operating point's per-strip results */
void PlaneTask::storeDecamberExt(PlaneOpp *pPOpp) const
{
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    if(!pPOpp || !pPlaneXfl) return;
    std::vector<char> bDec(m_pPlane->nStations(), 0);
    for(int st : m_DecStations) bDec[st] = 1;
    int iStation = 0;
    for(int iw=0; iw<pPlaneXfl->nWings() && iw<pPOpp->nWOpps(); iw++)
    {
        int const n = pPlaneXfl->wingAt(iw)->nStations();
        StripExt &ext = pPOpp->m_WingOpp[iw].m_SpanDistrib.m_Ext;
        if(ext.size()!=n) ext.resize(n);
        for(int m=0; m<n; m++, iStation++)
        {
            ext.m_Decamber1_deg[m] = m_gamma.at(iStation);
            ext.m_Decamber2_deg[m] = m_Decamber2.at(iStation);
            if(bDec[iStation]) ext.setFlag(m, StripExt::Decambered);
            if(iStation<int(m_DecClamped.size()) && m_DecClamped[iStation]) ext.setFlag(m, StripExt::Clamped);
        }
    }
}
