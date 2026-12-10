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
 * PlaneTask: coupling of the propeller slipstream (item 8 of the viscous extensions, Axis fork) to the panel analysis.
 * Kept in its own file to keep the diff to upstream planetask.cpp small.
 * See meta/doc/viscous_extensions.md, section "8 Propeller slipstream".
 */

#include <cmath>
#include <format>

#include <planetask.h>
#include <objects_global.h>
#include <p3analysis.h>
#include <p4analysis.h>
#include <panelanalysis.h>
#include <planepolar.h>
#include <planexfl.h>
#include <wingxfl.h>
#include <propslipstream.h>


namespace
{
    /** relative tolerance on the balance speed of T2/T3 polars when iterating with the speed-dependent slipstream */
    constexpr double PROP_SPEED_RELTOL = 1.e-7;
    /** maximum number of balance speed iterations */
    constexpr int PROP_MAX_ITER = 50;
}


bool PlaneTask::propSlipstreamSupported(std::string &why) const
{
    why.clear();
    if(!m_pPlane || !m_pPlane->isXflType())
        why = "the plane is not made of wings (STL planes are not supported)";
    else if(!m_pPlPolar->isType123458())
        why = "the polar is of type T6 or T7; only T1 to T5 and T8 polars are supported";
    else if(m_pPlPolar->isVLM())
        why = "the polar uses a VLM method; only the quad panel and the uniform-triangle panel methods are supported";
    else if(m_pPlPolar->isTriLinearMethod())
        why = "the polar uses the linear-triangle method; only the quad panel and the uniform-triangle panel methods are supported";
    else if(m_pPlPolar->bVortonWake())
        why = "the polar uses a vorton wake, which is not supported";
    return why.empty();
}


Vector3d PlaneTask::propFieldPoint(int iPanel) const
{
    // the collocation point of the panel, where makeRHSBlock() evaluates the boundary condition
    if(m_pPlPolar->isQuadMethod()) return m_pP4A->m_Panel4.at(iPanel).m_CollPt;
    return m_pPA->panelAt(iPanel)->CoG();
}


void PlaneTask::makePropFields(double alpha, double beta, double QInf)
{
    int const N = m_pPA->nPanels();
    double const qDyn = 0.5*m_pPlPolar->density()*QInf*QInf;     // Pa
    m_PropW.assign(N, Vector3d());
    m_PropDHq.assign(N, 0.0);
    for(int i=0; i<N; i++)
    {
        propslip::FieldPoint const fp = propslip::inducedFlow(m_PropDisks, propFieldPoint(i));
        m_PropW[i]   = fp.m_V/QInf;                                // dimensionless, body axes
        m_PropDHq[i] = fp.m_dH/qDyn;                               // dimensionless
    }

    // the strips: velocity at the quarter-chord point for the Kutta-Joukowski force and the viscous lookups
    Vector3d const winddir = objects::windDirection(alpha, beta);
    double const windnorm = winddir.norm();
    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(m_pPlane);
    for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
    {
        SpanDistribs &sd = m_SpanDistFF[iw];
        int const n = pPlaneXfl->wingAt(iw)->nStations();
        if(sd.m_Ext.size()!=n) sd.m_Ext.resize(n);
        for(int m=0; m<n && m<int(sd.m_PtC4.size()); m++)
        {
            propslip::FieldPoint const fp = propslip::inducedFlow(m_PropDisks, sd.m_PtC4.at(m));
            sd.m_Ext.m_VSlip[m]  = fp.m_V/QInf;
            // ratio to |winddir| and not to 1, so that the ratio is exactly 1 where there is no slipstream
            sd.m_Ext.m_VRatio[m] = (winddir + sd.m_Ext.m_VSlip.at(m)).norm()/windnorm;
        }
    }
}


bool PlaneTask::solvePropSlipstream(double alpha, double beta, double mass)
{
    int const N = m_pPA->nPanels();
    bool const bTri = m_pPlPolar->isTriangleMethod();
    bool const bFreeSpeed = m_pPlPolar->isFixedLiftPolar() || m_pPlPolar->isGlidePolar();

    // the unit speed solution without the slipstream, made by makeUnitDoubletStrengths() and makeSourceStrengths()
    std::vector<double> const mu0    = m_pPA->m_Mu;
    std::vector<double> const sigma0 = m_pPA->m_Sigma;

    std::vector<Vector3d> VField(N);
    std::vector<double> muProp(N, 0.0);
    double V = m_QInf;
    bool bConverged = !bFreeSpeed;

    for(int iter=0; iter<PROP_MAX_ITER; iter++)
    {
        std::string err;
        if(!propslip::makeDiskStates(m_ViscExt.m_Props, objects::windDirection(alpha, beta)*V, m_pPlPolar->density(), m_PropDisks, err))
        {
            traceStdLog("       Propeller slipstream: " + err + ", skipping the operating point\n");
            m_bWarning = true;
            return false;
        }
        makePropFields(alpha, beta, V);

        // RHS of the slipstream alone: -w.n on the collocation points and the sources of the thick panels set from the local w
        VField = m_PropW;
        m_pPA->m_bLocalSourceField = true;
        m_pPA->makeRHS(VField, muProp, nullptr);
        m_pPA->m_bLocalSourceField = false;
        if(!m_pPA->backSubRHS(muProp))
        {
            traceStdLog("       Propeller slipstream: the RHS could not be solved, skipping the operating point\n");
            m_bWarning = true;
            return false;
        }

        // superposition, at unit speed
        m_pPA->m_Mu    = mu0;
        m_pPA->m_Sigma = sigma0;
        for(int i=0; i<N; i++)
        {
            if(bTri)
            {
                m_pPA->m_Mu[3*i]   += muProp.at(i);
                m_pPA->m_Mu[3*i+1] += muProp.at(i);
                m_pPA->m_Mu[3*i+2] += muProp.at(i);
            }
            else m_pPA->m_Mu[i] += muProp.at(i);

            Panel const *pPanel = m_pPA->panelAt(i);
            if(!pPanel->isMidPanel()) m_pPA->m_Sigma[i] += m_pPA->sourceStrength(pPanel->normal(), m_PropW.at(i));
        }

        computePropInducedForces(alpha, beta);

        if(!bFreeSpeed) break;

        std::string str;
        double Vnew = 0.0;
        if(m_pPlPolar->isFixedLiftPolar()) Vnew = computeBalanceSpeeds(alpha, mass, m_bError, "", str);
        else                               Vnew = computeGlideSpeed(alpha, mass, str);
        if(Vnew<=0.0)
        {
            traceStdLog("       Propeller slipstream: no balance speed " + str + ", skipping the operating point\n");
            return false;
        }
        double const dV = std::abs(Vnew-V);
        V = Vnew;
        if(dV<PROP_SPEED_RELTOL*V)
        {
            bConverged = true;
            break;
        }
    }

    if(!bConverged)
    {
        traceStdLog(std::format("       Propeller slipstream: the balance speed did not converge in {:d} iterations, skipping the operating point\n", PROP_MAX_ITER));
        m_bWarning = true;
        return false;
    }

    if(bFreeSpeed)
    {
        // last pass at the converged speed, so that the field, the solution and the speed are consistent
        std::string err;
        if(!propslip::makeDiskStates(m_ViscExt.m_Props, objects::windDirection(alpha, beta)*V, m_pPlPolar->density(), m_PropDisks, err)) return false;
        makePropFields(alpha, beta, V);
        VField = m_PropW;
        m_pPA->m_bLocalSourceField = true;
        m_pPA->makeRHS(VField, muProp, nullptr);
        m_pPA->m_bLocalSourceField = false;
        if(!m_pPA->backSubRHS(muProp)) return false;
        m_pPA->m_Mu    = mu0;
        m_pPA->m_Sigma = sigma0;
        for(int i=0; i<N; i++)
        {
            if(bTri) {for(int k=0; k<3; k++) m_pPA->m_Mu[3*i+k] += muProp.at(i);}
            else m_pPA->m_Mu[i] += muProp.at(i);
            Panel const *pPanel = m_pPA->panelAt(i);
            if(!pPanel->isMidPanel()) m_pPA->m_Sigma[i] += m_pPA->sourceStrength(pPanel->normal(), m_PropW.at(i));
        }
        computePropInducedForces(alpha, beta);
    }
    m_QInf = V;

    // perturbation velocities of the slipstream's doublets at unit speed, in the layout of combineLocalVelocities()
    int const nLocal = bTri ? 3*N : N;
    m_PropVLocal.assign(nLocal, Vector3d());
    std::vector<Vector3d> vDummy(nLocal), wDummy(nLocal);
    std::vector<double> const empty;
    m_pPA->makeLocalVelocities(muProp, empty, empty, m_PropVLocal, vDummy, wDummy, objects::windDirection(alpha, beta));

    traceStdLog("       Propeller slipstream:\n");
    // the induced drag mixes a far-field and a near-field term: see computePropInducedForces()
    traceStdLog(std::format("          CDi = {:.5f}: Trefftz plane {:.5f}, slipstream Kutta-Joukowski term {:.5f} "
                            "(swirl recovery); not valid for performance\n",
                            m_PropCDiTrefftz+m_PropCDiKJ, m_PropCDiTrefftz, m_PropCDiKJ));
    std::string const summary = propslip::summary(m_ViscExt.m_Props, m_PropDisks);
    size_t pos = 0;
    while(pos<summary.size())
    {
        size_t eol = summary.find('\n', pos);
        if(eol==std::string::npos) eol = summary.size();
        traceStdLog("          " + summary.substr(pos, eol-pos) + "\n");
        pos = eol+1;
    }
    return true;
}


void PlaneTask::computePropInducedForces(double alpha, double beta)
{
    // computeInducedForces() applies Kutta-Joukowski with the local velocity V_inf + v_prop on the bound vortices.
    // V_inf x Gamma has no component along the wind, so the streamwise part of these forces is the slipstream term alone:
    // mainly the swirl's normal velocity times the bound circulation, a near-field thrust (swirl recovery).
    // computeInducedDrag() then adds the Trefftz plane drag, which sees the wake circulation in the free stream only.
    // The two are kept apart here so that they can be reported.
    Vector3d const winddir = objects::windDirection(alpha, beta);
    double const S = m_pPlPolar->referenceArea();    // m2
    computeInducedForces(alpha, beta, 1.0);
    Vector3d kj;
    for(Vector3d const &f : m_WingForce) kj += f;    // N/q, body axes
    computeInducedDrag(alpha, beta, 1.0);
    Vector3d all;
    for(Vector3d const &f : m_WingForce) all += f;   // N/q, body axes
    m_PropCDiKJ      = S>0.0 ? kj.dot(winddir)/S : 0.0;
    m_PropCDiTrefftz = S>0.0 ? all.dot(winddir)/S - m_PropCDiKJ : 0.0;
}


void PlaneTask::addPropToCpInputs(std::vector<Vector3d> &VInf, std::vector<Vector3d> &VLocal) const
{
    for(int i=0; i<int(VInf.size()) && i<int(m_PropW.size()); i++) VInf[i] += m_PropW.at(i);
    for(int k=0; k<int(VLocal.size()) && k<int(m_PropVLocal.size()); k++) VLocal[k] += m_PropVLocal.at(k);
}


void PlaneTask::correctPropCp(double alpha, double beta, std::vector<double> &Cp) const
{
    // computeOnBodyCp() normalizes with the local onset speed |V_inf + w|; convert to the free stream dynamic pressure and add
    // the total pressure jump of the slipstream: Cp = (p - p_inf)/q_inf = 1 + dH/q_inf - |V_surface|^2/V_inf^2.
    // Thin surfaces carry the pressure difference only: dH cancels and Cp_inf = Cp_local |V_inf + w|^2/V_inf^2.
    Vector3d const winddir = objects::windDirection(alpha, beta);
    double const wind2 = winddir.dot(winddir);
    int const nValues = m_pPlPolar->isTriangleMethod() ? 3 : 1;
    for(int i=0; i<int(m_PropW.size()); i++)
    {
        Vector3d const &w = m_PropW.at(i);
        double const dHq = m_PropDHq.at(i);
        if(w.x==0.0 && w.y==0.0 && w.z==0.0 && dHq==0.0) continue; // outside the slipstream: unchanged, bit for bit

        Vector3d const onset = winddir + w;
        double const r2 = onset.dot(onset)/wind2;
        bool const bThin = m_pPA->panelAt(i)->isMidPanel();
        for(int k=0; k<nValues; k++)
        {
            double &cp = Cp[nValues*i+k];
            if(bThin) cp *= r2;
            else      cp = 1.0 + dHq - (1.0-cp)*r2;
        }
    }
}


void PlaneTask::addPropForces(double QInf, Vector3d const &CoG, Vector3d &Force, Vector3d &Moment) const
{
    double const qDyn = 0.5*m_pPlPolar->density()*QInf*QInf;     // Pa
    if(qDyn<=0.0) return;
    Force  += propslip::thrustForce(m_PropDisks)*(1.0/qDyn);             // N/q, body axes
    Moment += propslip::thrustMoment(m_PropDisks, CoG)*(1.0/qDyn);       // N.m/q, body axes
}
