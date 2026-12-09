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

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

#include <tailwake.h>

#include <constants.h>
#include <objects_global.h>
#include <planexfl.h>
#include <surface.h>
#include <wingxfl.h>


namespace
{
    // Constants of the 2D turbulent far wake. ASSUMPTION: from memory of Schlichting & Gersten, Boundary-Layer Theory,
    // chapter on turbulent free shear flows, wake behind a 2D body (Prandtl mixing length): half-width at half deficit
    // b_half = 0.25 sqrt(x c_D d) with c_D d = 2 theta_inf, deficit profile exp(-0.693 (y/b_half)^2). Not verified against the book.
    constexpr double WAKE_HALF_WIDTH_COEF = 0.25;     // b_half = coef * sqrt(x * c_D d), dimensionless
    constexpr double WAKE_HALF_DEFICIT_EXP = 0.693;   // = ln 2, exponent of the Gaussian at the half-deficit width, dimensionless
    constexpr double CD_D_PER_THETA = 2.0;            // c_D d = 2 theta_inf (momentum theorem, per unit span), dimensionless
    // Gaussian sigma = b_half / sqrt(2 ln 2): sigma = K sqrt(theta x), K = coef sqrt(2) / sqrt(2 * 0.693)
    const double WAKE_SIGMA_COEF = WAKE_HALF_WIDTH_COEF * std::sqrt(CD_D_PER_THETA) / std::sqrt(2.0*WAKE_HALF_DEFICIT_EXP);
    // ASSUMPTION: initial wake thickness at the trailing edge, sigma_0 = 2 theta (a boundary layer is of the order of 8 theta thick,
    // a Gaussian of that extent has sigma of about 2 theta). Avoids the x -> 0 singularity of the far-wake law.
    constexpr double WAKE_SIGMA0_PER_THETA = 2.0;     // dimensionless
    constexpr double MAX_PEAK_DEFICIT = 0.7071067811865476; // 1/sqrt(2): the maximum of A - A^2/sqrt(2) is reached there
    constexpr double MAX_TOTAL_DEFICIT = 0.99;        // sum of the deficits of several wings is limited, so that eta stays > 0
    constexpr double MIN_WAKE_LENGTH_M = 1.e-3;       // tail points less than 1 mm downstream of the TE are treated as outside the wake, m

    double s_ForcedEta = -1.0;

    /** TE point and momentum thickness of the strips of a main wing */
    struct WakeSource
    {
        std::vector<Vector3d> TE;     // m
        std::vector<double> theta;    // m
        std::vector<double> y;        // m
        std::vector<double> halfGap;  // m, half the largest distance to a neighbouring strip
    };

    bool collectSource(WingXfl const &wing, SpanDistribs const &sd, WakeSource &src)
    {
        int n = wing.nStations();
        if(n<1 || int(sd.m_PCd.size())!=n || int(sd.m_Chord.size())!=n || int(sd.m_PtC4.size())!=n) return false;
        src.TE.clear(); src.theta.clear(); src.y.clear(); src.halfGap.clear();
        for(int j=0; j<wing.nSurfaces(); j++)
        {
            Surface const &surf = wing.surfaceAt(j);
            for(int k=0; k<surf.NYPanels(); k++)
            {
                if(int(src.TE.size())>=n) return false;
                Vector3d te;
                surf.getTrailingPt(k, te);
                int m = int(src.TE.size());
                src.TE.push_back(te);
                src.theta.push_back(tailwake::momentumThickness(sd.m_PCd.at(m), sd.m_Chord.at(m)));
                src.y.push_back(sd.m_PtC4.at(m).y);
            }
        }
        if(int(src.TE.size())!=n) return false;
        src.halfGap.assign(n, 0.0);
        for(int m=0; m<n; m++)
        {
            double gap = 0.0;
            if(m>0)   gap = std::max(gap, std::abs(src.y[m]-src.y[m-1]));
            if(m<n-1) gap = std::max(gap, std::abs(src.y[m+1]-src.y[m]));
            src.halfGap[m] = 0.5*gap;
        }
        return true;
    }

    bool isMain(WingXfl const &w) {return w.wingType()==xfl::Main;}
    bool isTail(WingXfl const &w) {return w.isElevator();}
}


double tailwake::momentumThickness(double Cd_p, double chord)
{
    return 0.5 * Cd_p * chord;   // Squire-Young, momentum form: Cd c = 2 theta_inf
}


double tailwake::wakeSigma(double theta, double dx)
{
    return WAKE_SIGMA_COEF * std::sqrt(std::max(theta*dx, 0.0)) + WAKE_SIGMA0_PER_THETA * theta;
}


double tailwake::peakDeficit(double theta, double sigma, bool *bLimited)
{
    // u_d/V = A exp(-z^2/(2 sigma^2)); momentum: int u_d (V-u_d) dz / V^2 = A sigma sqrt(2 pi) - A^2 sigma sqrt(pi) = theta
    // with k = theta/(sigma sqrt(2 pi)):  A - A^2/sqrt(2) = k  ->  A = (1 - sqrt(1 - 2 sqrt(2) k)) / sqrt(2)
    if(bLimited) *bLimited = false;
    if(theta<=0.0 || sigma<=0.0) return 0.0;
    double k = theta/(sigma*std::sqrt(2.0*PI));
    double disc = 1.0 - 2.0*std::sqrt(2.0)*k;
    if(disc<0.0)
    {
        if(bLimited) *bLimited = true;
        return MAX_PEAK_DEFICIT;
    }
    return (1.0 - std::sqrt(disc))/std::sqrt(2.0);
}


double tailwake::deficit(double theta, double dx, double dz)
{
    if(dx<=0.0 || theta<=0.0) return 0.0;
    double sigma = wakeSigma(theta, dx);
    return peakDeficit(theta, sigma) * std::exp(-dz*dz/(2.0*sigma*sigma));
}


double tailwake::etaFromDeficit(double ud)
{
    return (1.0-ud)*(1.0-ud);
}


void tailwake::setForcedEta(double eta)
{
    s_ForcedEta = eta;
}


bool tailwake::compute(PlaneXfl const &plane, double alpha, double beta, double QInf,
                       std::vector<SpanDistribs> &sd, std::string &log)
{
    int nWings = plane.nWings();
    if(int(sd.size())<nWings)
    {
        log += "Tail wake: span distributions missing for some wings, eta_t not computed\n";
        return false;
    }
    for(int iw=0; iw<nWings; iw++)
    {
        int n = plane.wingAt(iw)->nStations();
        if(sd[iw].m_Ext.size()!=n) sd[iw].m_Ext.resize(n);
        std::fill(sd[iw].m_Ext.m_EtaT.begin(), sd[iw].m_Ext.m_EtaT.end(), 1.0);
    }

    // wake direction in body axes: the free stream direction (x aft), turned down by the downwash angle eps
    Vector3d const windD = objects::windDirection(alpha, beta);
    Vector3d const windN = objects::windNormal(alpha, beta);

    std::vector<WakeSource> sources;
    for(int iw=0; iw<nWings; iw++)
    {
        WingXfl const &wing = *plane.wingAt(iw);
        if(!isMain(wing)) continue;
        WakeSource src;
        if(!collectSource(wing, sd[iw], src))
        {
            log += "Tail wake: could not read the trailing edge points of wing '" + wing.name() + "', skipped as a wake source\n";
            continue;
        }
        sources.push_back(std::move(src));
    }

    bool bAnyDrag = false;
    for(WakeSource const &src : sources)
        for(double th : src.theta) if(th>0.0) bAnyDrag = true;
    if(!bAnyDrag && s_ForcedEta<=0.0)
    {
        log += "Tail wake: no profile drag on the main wing (the analysis must be viscous); eta_t = 1\n";
        return false;
    }

    for(int iw=0; iw<nWings; iw++)
    {
        WingXfl const &tail = *plane.wingAt(iw);
        if(tail.isFin())
        {
            log += "Tail wake: fin '" + tail.name() + "' skipped (eta_t = 1); only elevators are handled\n";
            continue;
        }
        if(!isTail(tail)) continue;

        SpanDistribs &tsd = sd[iw];
        int n = tail.nStations();
        if(int(tsd.m_PtC4.size())!=n || int(tsd.m_Vd.size())!=n || int(tsd.m_StripArea.size())!=n)
        {
            log += "Tail wake: geometry or downwash of '" + tail.name() + "' not available, eta_t = 1\n";
            continue;
        }

        double areaSum=0.0, etaSum=0.0, etaMin=1.0, epsSum=0.0;
        int nInRange=0, nTooClose=0, nLimited=0;
        for(int m=0; m<n; m++)
        {
            double eta = 1.0;
            if(s_ForcedEta>0.0)
            {
                eta = s_ForcedEta;
            }
            else
            {
                // downwash angle at the tail strip, from the VLM/panel downwash at the strip (ASSUMPTION, see the documentation).
                // Vd is the induced velocity: negative along windN for a downwash.
                double eps = std::atan2(-tsd.m_Vd.at(m).dot(windN), QInf);   // rad, > 0 down
                if(!std::isfinite(eps)) eps = 0.0;
                epsSum += eps;
                Vector3d const wakeDir  = windD*std::cos(eps) - windN*std::sin(eps);   // unit, along the wake
                Vector3d const wakeNorm = windN*std::cos(eps) + windD*std::sin(eps);   // unit, normal to the wake, in the x-z plane, up

                Vector3d const T = tsd.m_PtC4.at(m);    // c/4 point of the tail strip
                double ud = 0.0;
                for(WakeSource const &src : sources)
                {
                    // the wing strip at the same span position (nearest), none outside the wing's span
                    int ib=-1;
                    double dBest = std::numeric_limits<double>::max();
                    for(int i=0; i<int(src.y.size()); i++)
                    {
                        double d = std::abs(src.y[i]-T.y);
                        if(d<dBest) {dBest=d; ib=i;}
                    }
                    if(ib<0 || dBest>src.halfGap[ib]) continue;
                    double theta = src.theta[ib];
                    if(!(theta>0.0)) continue;
                    Vector3d const r = T - src.TE[ib];
                    double s    = r.dot(wakeDir);
                    double zeta = r.dot(wakeNorm);
                    if(s<MIN_WAKE_LENGTH_M)
                    {
                        nTooClose++;
                        continue;
                    }
                    bool bLim=false;
                    peakDeficit(theta, wakeSigma(theta, s), &bLim);
                    if(bLim) nLimited++;
                    ud += deficit(theta, s, zeta);
                }
                ud = std::min(ud, MAX_TOTAL_DEFICIT);
                eta = etaFromDeficit(ud);
                if(!std::isfinite(eta))
                {
                    log += std::format("Tail wake: non finite eta_t at strip {:d} of '{}', set to 1\n", m, tail.name());
                    eta = 1.0;
                }
                if(ud>0.0) nInRange++;
            }
            tsd.m_Ext.m_EtaT[m] = eta;
            double a = tsd.m_StripArea.at(m);
            areaSum += a;
            etaSum  += a*eta;
            etaMin = std::min(etaMin, eta);
        }
        if(areaSum>0.0)
        {
            log += std::format("Tail wake: elevator '{}': eta_t mean {:.4f}, min {:.4f}, {:d} of {:d} strips in the wake, mean downwash angle {:.2f} deg\n",
                               tail.name(), etaSum/areaSum, etaMin, nInRange, n, n>0 ? epsSum/n*180.0/PI : 0.0);
            if(nTooClose>0) log += std::format("Tail wake: {:d} strip/wake pairs skipped, tail point not downstream of the trailing edge\n", nTooClose);
            if(nLimited>0)  log += std::format("Tail wake: peak deficit limited to 1/sqrt(2) for {:d} strip/wake pairs (tail too close to the TE for the far-wake model)\n", nLimited);
        }
    }
    return true;
}


bool tailwake::apply(PlaneXfl const &plane, double alpha, double beta, bool bGeomAxes, bool bType6,
                     Vector3d const &polarCoG, std::vector<SpanDistribs> &sd,
                     AeroForces &AF, std::vector<AeroForces> &partAF, Vector3d &Fff, Vector3d &Mi, std::string &log)
{
    Vector3d const windD = objects::windDirection(alpha, beta);
    bool bOk = true;
    for(int iw=0; iw<plane.nWings(); iw++)
    {
        WingXfl const &tail = *plane.wingAt(iw);
        if(!isTail(tail) || iw>=int(sd.size()) || iw>=int(partAF.size())) continue;
        SpanDistribs &s = sd[iw];
        int n = tail.nStations();
        StripExt &ext = s.m_Ext;
        if(ext.size()!=n || int(ext.m_EtaT.size())!=n || int(ext.m_PanelForce.size())!=n || int(s.m_PCd.size())!=n)
        {
            log += "Tail wake: eta_t NOT applied to '" + tail.name() + "': the strip forces are not available\n";
            bOk = false;
            continue;
        }

        Vector3d dF, dM, dM0, dMv;   // changes of the wing's sums
        double dDrag = 0.0;
        for(int m=0; m<n; m++)
        {
            double d = ext.m_EtaT[m] - 1.0;
            if(d==0.0) continue;    // exact: eta_t is set to exactly 1 where there is no deficit
            dF  += ext.m_PanelForce[m]  * d;
            dM  += ext.m_PanelMoment[m] * d;
            dM0 += ext.m_PanelM0[m]     * d;
            double dragStrip = d * s.m_PCd.at(m) * s.m_StripArea.at(m);   // N/q
            dDrag += dragStrip;
            dMv   += (s.m_PtC4.at(m)-polarCoG) * (windD*dragStrip);       // N.m/q, as WingXfl::computeViscousForces
        }

        Vector3d dFsum = bGeomAxes ? objects::windToGeomAxes(dF, alpha, beta) : dF;
        Vector3d dFff  = dFsum;
        Vector3d dMi   = bGeomAxes ? objects::windToGeomAxes(dM, alpha, beta) : dM;
        if(bType6) dFsum.y *= -1.0;   // as the plane's sum in PlaneTask::computePlane

        AF.addFsum(dFsum);
        AF.addProfileDrag(dDrag);
        AF.addMv(dMv);
        partAF[iw].addFsum(dFsum);
        partAF[iw].addFff(dFff);
        partAF[iw].addMi(dMi);
        partAF[iw].setM0(partAF[iw].M0() + dM0);
        partAF[iw].addProfileDrag(dDrag);
        partAF[iw].addMv(dMv);
        Fff += dFff;
        Mi  += dMi;

        // strip results are those of the strip in the reduced dynamic pressure; the circulation m_Gamma is not changed
        for(int m=0; m<n; m++)
        {
            double e = ext.m_EtaT[m];
            if(e==1.0) continue;
            s.m_F[m] *= e;
            s.m_Cl[m] *= e;
            s.m_ICd[m] *= e;
            s.m_PCd[m] *= e;
            s.m_CmViscous[m] *= e;
            s.m_CmPressure[m] *= e;
            s.m_CmC4[m] *= e;
            s.m_BendingMoment[m] *= e;
        }
    }
    return bOk;
}


double tailwake::meanTailEta(WingXfl const &wing, SpanDistribs const &sd)
{
    int n = wing.nStations();
    if(!isTail(wing) || sd.m_Ext.size()!=n || int(sd.m_Ext.m_EtaT.size())!=n || int(sd.m_StripArea.size())!=n)
        return std::numeric_limits<double>::quiet_NaN();
    double a=0.0, e=0.0;
    for(int m=0; m<n; m++)
    {
        a += sd.m_StripArea[m];
        e += sd.m_StripArea[m]*sd.m_Ext.m_EtaT[m];
    }
    if(a<=0.0) return std::numeric_limits<double>::quiet_NaN();
    return e/a;
}
