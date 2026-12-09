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

#include <bodybl.h>
#include <constants.h>


namespace
{
    constexpr double MIN_LENGTH_M      = 1.e-6;   /**< bodies shorter than this are refused */
    constexpr double MIN_UE_OVER_V     = 0.05;    /**< ASSUMPTION: floor of Ue/V, avoids division by ~0 where Cp ~ 1 (stagnation) */
    constexpr int    UE_SMOOTH_PASSES  = 2;       /**< ASSUMPTION: 3-point smoothing passes on Ue/V, to damp panel Cp noise before differentiating */
    constexpr double LAMBDA_MAX        = 0.1;     /**< upper limit of the Thwaites correlations' validity */
    constexpr double RETHETA_MIN       = 100.0;   /**< lower limit of Re_theta in the Ludwieg-Tillmann law (limit of its validity is ~250) */
    constexpr double H_MAX_TURB        = 3.0;     /**< ASSUMPTION: clamp of Head's shape factor after separation, to keep the integration finite */
    constexpr double H1_MIN            = 3.3 + 1.e-3;  /**< H1(H) tends to infinity at H=1.1... and to 3.3 for large H; keeps the inversion finite */
    constexpr double HOERNER_BASE_COEF = 0.029;   /**< Hoerner, Fluid-Dynamic Drag (1965), ch. 3: Cd_base = 0.029/sqrt(Cd_forebody) */
    constexpr double MICHEL_A          = 1.174;   /**< Michel's criterion, White, Viscous Fluid Flow, sect. 6 (transition): Re_theta = 1.174 (1+22400/Re_x) Re_x^0.46 */
    constexpr double MICHEL_B          = 22400.0;
    constexpr double MICHEL_EXP        = 0.46;
    constexpr double THWAITES_COEF     = 0.45;    /**< Thwaites: theta^2 Ue^6 = 0.45 nu int Ue^5 ds (White, sect. 4.6) */
    constexpr int    LOG_STATIONS      = 6;       /**< number of stations whose Cf is written to the log */

    inline double sqr(double a) {return a*a;}


    /** Steps (theta, Phi) of Head's method with Heun's method; Phi = r Ue theta H1. Returns false if the values become invalid */
    struct HeadState {double theta, Phi;};

    /** Right-hand sides of the axisymmetric momentum and entrainment equations (White, sect. 4.? / Cousteix), per unit arc length.
     *  H and r are those at the evaluation point. */
    bool headRhs(HeadState const &st, double r, double rs, double Ue, double Ues, double nu, double &H, double &Cf, double &dTheta, double &dPhi)
    {
        double const H1 = st.Phi / (r*Ue*st.theta);
        H = BodyBL::headHofH1(std::max(H1, H1_MIN));
        H = std::min(H, H_MAX_TURB);
        double const Retheta = Ue*st.theta/nu;
        Cf = BodyBL::ludwiegTillmannCf(H, Retheta);
        // momentum: dtheta/ds = cf/2 - theta (H+2)/Ue dUe/ds - theta/r dr/ds
        dTheta = 0.5*Cf - st.theta*(H+2.0)/Ue*Ues - st.theta/r*rs;
        // entrainment: d(r Ue theta H1)/ds = r Ue F(H1)
        dPhi = r*Ue*BodyBL::headF(std::max(H1, H1_MIN));
        return std::isfinite(dTheta) && std::isfinite(dPhi);
    }
}


double BodyBL::thwaitesH(double lambda)
{
    // White, Viscous Fluid Flow 3rd ed., sect. 4.6 (curve fits of Thwaites' table)
    double const l = std::clamp(lambda, LAMBDA_SEP, LAMBDA_MAX);
    if(l>=0.0) return 2.61 - 3.75*l + 5.24*l*l;
    return 0.0731/(0.14+l) + 2.088;
}


double BodyBL::thwaitesL(double lambda)
{
    double const l = std::clamp(lambda, LAMBDA_SEP, LAMBDA_MAX);
    if(l>=0.0) return 0.22 + 1.57*l - 1.8*l*l;
    return 0.22 + 1.402*l + 0.018*l/(l+0.107);
}


double BodyBL::headH1(double H)
{
    // Head's entrainment shape factor H1 = (delta - delta*)/theta; White, Viscous Fluid Flow, sect. 6 (Head's method)
    if(H<=1.6) return 3.3 + 0.8234*std::pow(std::max(H-1.1, 1.e-3), -1.287);
    return 3.3 + 1.5501*std::pow(H-0.6778, -3.064);
}


double BodyBL::headHofH1(double H1)
{
    double const h = std::max(H1, H1_MIN);
    double const H1AtH16 = 3.3 + 0.8234*std::pow(0.5, -1.287);  // H1 at H = 1.6
    if(h>=H1AtH16) return 1.1 + std::pow((h-3.3)/0.8234, -1.0/1.287);
    return 0.6778 + std::pow((h-3.3)/1.5501, -1.0/3.064);
}


double BodyBL::headF(double H1)
{
    // F = 0.0306 (H1-3)^-0.6169
    return 0.0306*std::pow(std::max(H1-3.0, 1.e-3), -0.6169);
}


double BodyBL::ludwiegTillmannCf(double H, double Retheta)
{
    return 0.246*std::pow(10.0, -0.678*H)*std::pow(std::max(Retheta, RETHETA_MIN), -0.268);
}


bool BodyBL::sliceBody(std::vector<BodyTriangle> const &tris, int nSlices, bool bUseCp, BodySections &secs)
{
    secs = BodySections();
    if(tris.empty() || nSlices<2) return false;

    double xmin = tris[0].x[0], xmax = xmin;
    for(BodyTriangle const &t : tris)
        for(int k=0; k<3; k++) {xmin = std::min(xmin, t.x[k]); xmax = std::max(xmax, t.x[k]);}
    double const L = xmax-xmin;
    if(!(L>MIN_LENGTH_M)) return false;

    secs.m_xMin_m = xmin;
    secs.m_xMax_m = xmax;
    secs.m_bHasCp = bUseCp;

    // cosine spacing refines the nose and tail; the tips themselves (i=0, i=n) are degenerate and excluded
    for(int i=1; i<=nSlices-1; i++)
    {
        double const xs = xmin + 0.5*L*(1.0-std::cos(PI*double(i)/double(nSlices)));

        struct Seg {double y0,z0,y1,z1,cp;};
        std::vector<Seg> segs;
        for(BodyTriangle const &t : tris)
        {
            // classification d>=0 consistently for shared edges, so that slices through vertices are closed
            bool side[3];
            for(int k=0; k<3; k++) side[k] = t.x[k]>=xs;
            if(side[0]==side[1] && side[1]==side[2]) continue;

            double py[2], pz[2], pc[2];
            int n=0;
            for(int k=0; k<3 && n<2; k++)
            {
                int const a=k, b=(k+1)%3;
                if(side[a]==side[b]) continue;
                double const f = (xs-t.x[a])/(t.x[b]-t.x[a]);   // t.x[b]!=t.x[a] since the sides differ
                py[n] = t.y[a]+f*(t.y[b]-t.y[a]);
                pz[n] = t.z[a]+f*(t.z[b]-t.z[a]);
                pc[n] = t.cp[a]+f*(t.cp[b]-t.cp[a]);
                n++;
            }
            if(n==2) segs.push_back({py[0], pz[0], py[1], pz[1], 0.5*(pc[0]+pc[1])});
        }
        if(segs.empty()) {secs.m_x_m.push_back(xs); secs.m_Perimeter_m.push_back(0.0); secs.m_Area_m2.push_back(0.0); secs.m_Cp.push_back(0.0); continue;}

        double perimeter=0.0, cy=0.0, cz=0.0, cpSum=0.0;
        for(Seg const &s : segs)
        {
            double const len = std::hypot(s.y1-s.y0, s.z1-s.z0);
            perimeter += len;
            cy += len*0.5*(s.y0+s.y1);
            cz += len*0.5*(s.z0+s.z1);
            cpSum += len*s.cp;
        }
        double area = 0.0;
        if(perimeter>0.0)
        {
            cy /= perimeter;  cz /= perimeter;
            for(Seg const &s : segs)
                area += 0.5*std::fabs((s.y0-cy)*(s.z1-cz) - (s.y1-cy)*(s.z0-cz));
        }
        secs.m_x_m.push_back(xs);
        secs.m_Perimeter_m.push_back(perimeter);
        secs.m_Area_m2.push_back(area);
        secs.m_Cp.push_back(perimeter>0.0 ? cpSum/perimeter : 0.0);
    }
    return true;
}


bool BodyBL::solve(std::vector<double> const &x_m, std::vector<double> const &r_m, std::vector<double> const &UeOverVIn,
                   double V_ms, double nu_m2s, double xtrForcedOverL, BodyBLResult &res)
{
    double const FlatPlateSave = res.m_FlatPlateOverQ_m2;
    res = BodyBLResult();
    res.m_FlatPlateOverQ_m2 = FlatPlateSave;
    std::string &log = res.m_Log;

    int const N = int(x_m.size());
    if(N<4 || int(r_m.size())!=N || int(UeOverVIn.size())!=N)
    {
        log += std::format("body BL: invalid input, expected at least 4 stations with equal-length x, r, Ue arrays; found {:d}, {:d}, {:d}\n",
                           N, int(r_m.size()), int(UeOverVIn.size()));
        return false;
    }
    if(!(V_ms>0.0) || !(nu_m2s>0.0) || !std::isfinite(V_ms) || !std::isfinite(nu_m2s))
    {
        log += std::format("body BL: invalid V={:g} m/s or nu={:g} m2/s (both must be finite and > 0)\n", V_ms, nu_m2s);
        return false;
    }
    if(!(xtrForcedOverL>=0.0 && xtrForcedOverL<=1.0))
    {
        log += std::format("body BL: forced transition x/L={:g} outside [0, 1]\n", xtrForcedOverL);
        return false;
    }
    for(int i=0; i<N; i++)
    {
        if(!std::isfinite(x_m[i]) || !std::isfinite(r_m[i]) || !std::isfinite(UeOverVIn[i]) || r_m[i]<0.0 || (i>0 && !(x_m[i]>x_m[i-1])))
        {
            log += std::format("body BL: invalid station {:d}: x={:g}, r={:g}, Ue/V={:g} (x must increase, r>=0, all finite)\n",
                               i, x_m[i], r_m[i], UeOverVIn[i]);
            return false;
        }
    }

    double const L = x_m.back()-x_m.front();
    double rmax = 0.0;
    for(double r : r_m) rmax = std::max(rmax, r);
    if(!(L>MIN_LENGTH_M) || !(rmax>0.0))
    {
        log += std::format("body BL: degenerate body, length {:g} m, max radius {:g} m\n", L, rmax);
        return false;
    }

    // arc length s (the boundary layer develops along the meridian)
    std::vector<double> s(N, 0.0);
    for(int i=1; i<N; i++) s[i] = s[i-1] + std::hypot(x_m[i]-x_m[i-1], r_m[i]-r_m[i-1]);

    // edge velocity: floor, smoothing; the nose value is 0 for a pointed nose (stagnation point)
    std::vector<double> Ue(N);
    int nClamped = 0;
    for(int i=0; i<N; i++)
    {
        Ue[i] = std::max(UeOverVIn[i], MIN_UE_OVER_V);
        if(Ue[i]>BodyBL::MAX_UE_OVER_V) {Ue[i] = BodyBL::MAX_UE_OVER_V; nClamped++;}
    }
    if(nClamped>0)
        log += std::format("body BL: warning: Ue/V limited to {:.1f} at {:d} of {:d} stations (panel Cp too low, e.g. in a wing wake or near a wing junction): Ue is unreliable there\n", BodyBL::MAX_UE_OVER_V, nClamped, N);
    for(int p=0; p<UE_SMOOTH_PASSES; p++)
    {
        std::vector<double> tmp = Ue;
        for(int i=1; i<N-1; i++) tmp[i] = 0.25*Ue[i-1] + 0.5*Ue[i] + 0.25*Ue[i+1];
        Ue = tmp;
    }
    bool const bPointedNose = r_m[0] < TAIL_RADIUS_FRACTION*rmax*0.1;
    std::vector<double> UeD = Ue;       // for derivatives: the nose value is that of the next station
    if(bPointedNose) Ue[0] = 0.0;

    // derivatives along s; central differences, forward/backward at the ends and at the first station after a pointed nose
    std::vector<double> Ues(N), rs(N);
    for(int i=0; i<N; i++)
    {
        int a = std::max(i-1, 0), b = std::min(i+1, N-1);
        if(bPointedNose && i==1) a = 1;
        if(b==a) {Ues[i]=0.0; rs[i]=0.0; continue;}
        Ues[i] = (UeD[b]-UeD[a])/(s[b]-s[a]);
        rs[i]  = (r_m[b]-r_m[a])/(s[b]-s[a]);
    }

    // tail station: last station with r >= fraction of rmax
    int iTail = 0;
    for(int i=0; i<N; i++) if(r_m[i] >= TAIL_RADIUS_FRACTION*rmax) iTail = i;
    res.m_bBluntBase = (iTail==N-1);
    if(iTail<3)
    {
        log += "body BL: the body is too short (fewer than 4 stations above the tail radius threshold)\n";
        return false;
    }

    std::vector<double> theta(N, 0.0), H(N, 0.0), Cf(N, 0.0);
    int const iForced = [&]() {
        if(xtrForcedOverL<=0.0) return -1;
        for(int i=0; i<=iTail; i++) if((x_m[i]-x_m[0])/L >= xtrForcedOverL) return i;
        return N;   // beyond the tail station: stays laminar
    }();

    // ---- laminar: Thwaites with Mangler: r^2 Ue^6 theta^2 = 0.45 nu int r^2 Ue^5 ds; lambda = theta^2 dUe/ds / nu; cf = 2 l(lambda)/Re_theta
    double integral = 0.0;
    int iTr = -1;
    double sTr = 0.0;
    std::string trReason;
    double fprev = std::pow(r_m[0], 2)*std::pow(Ue[0], 5);
    for(int i=0; i<=iTail; i++)
    {
        if(i>0)
        {
            double const f = sqr(r_m[i])*std::pow(Ue[i], 5);
            integral += 0.5*(f+fprev)*(s[i]-s[i-1]);
            fprev = f;
        }
        if(i==0) {theta[0]=0.0; H[0]=thwaitesH(0.0); Cf[0]=0.0; continue;}

        double const denom = sqr(r_m[i])*std::pow(Ue[i], 6);
        // Ue is Ue/V here: dimensional theta^2 = 0.45 (nu/V) int r^2 u^5 ds / (r^2 u^6), u = Ue/V, s and r in m
        theta[i] = std::sqrt(THWAITES_COEF*(nu_m2s/V_ms)*integral/denom);
        double const lambda = sqr(theta[i])*(V_ms*Ues[i])/nu_m2s;
        H[i]  = thwaitesH(lambda);
        double const Retheta = V_ms*Ue[i]*theta[i]/nu_m2s;
        Cf[i] = 2.0*thwaitesL(lambda)/std::max(Retheta, PRECISION);

        bool bTrans = false;
        if(iForced>=0)
        {
            if(i==iForced) {bTrans = true; trReason = "forced";}
        }
        else
        {
            double const Rex = V_ms*Ue[i]*s[i]/nu_m2s;
            double const ReThTr = MICHEL_A*(1.0+MICHEL_B/Rex)*std::pow(Rex, MICHEL_EXP);
            if(Retheta>=ReThTr) {bTrans = true; trReason = "Michel";}
        }
        if(!bTrans && lambda<LAMBDA_SEP)
        {
            bTrans = true;
            trReason = "laminar separation";
            res.m_bLaminarSep = true;
        }
        if(bTrans) {iTr = i; sTr = s[i]; break;}
    }

    // ---- turbulent: Head's entrainment method, axisymmetric terms
    int iEnd = iTail;
    if(iTr>=0)
    {
        res.m_bTransition = true;
        res.m_bForcedTransition = (trReason=="forced");
        // transition location: interpolated between the last laminar and the first turbulent station, except if forced
        double sTrLoc = sTr;
        double xTr = x_m[iTr];
        if(!res.m_bForcedTransition && iTr>0) {sTrLoc = 0.5*(s[iTr]+s[iTr-1]); xTr = 0.5*(x_m[iTr]+x_m[iTr-1]);}
        (void)sTrLoc;
        res.m_XTrOverL = (xTr-x_m[0])/L;
        log += std::format("body BL: transition at x/L={:.4f} ({:s}), Re_theta={:.0f}\n", res.m_XTrOverL, trReason,
                           V_ms*Ue[iTr]*theta[iTr]/nu_m2s);

        HeadState st;
        st.theta = theta[iTr];
        H[iTr] = H_TURB_START;
        st.Phi = r_m[iTr]*Ue[iTr]*st.theta*headH1(H_TURB_START);
        double dummyH, dTh, dPh;
        {
            double Cfi;
            headRhs(st, r_m[iTr], rs[iTr], Ue[iTr], Ues[iTr], nu_m2s/V_ms, dummyH, Cfi, dTh, dPh);
            Cf[iTr] = Cfi;
        }
        for(int i=iTr+1; i<=iTail; i++)
        {
            // Heun step; velocities are Ue/V, lengths in m, nu/V in m
            double const ds = s[i]-s[i-1];
            double H0, Cf0, dTh0, dPh0, H1v, Cf1, dTh1, dPh1;
            double const nuV = nu_m2s/V_ms;
            if(!headRhs(st, r_m[i-1], rs[i-1], Ue[i-1], Ues[i-1], nuV, H0, Cf0, dTh0, dPh0)) {iEnd=i-1; break;}
            HeadState pred{st.theta+ds*dTh0, st.Phi+ds*dPh0};
            if(!(pred.theta>0.0) || !(pred.Phi>0.0)) {iEnd=i-1; break;}
            if(!headRhs(pred, r_m[i], rs[i], Ue[i], Ues[i], nuV, H1v, Cf1, dTh1, dPh1)) {iEnd=i-1; break;}
            st.theta += 0.5*ds*(dTh0+dTh1);
            st.Phi   += 0.5*ds*(dPh0+dPh1);
            if(!(st.theta>0.0) || !(st.Phi>0.0) || !std::isfinite(st.theta)) {iEnd=i-1; break;}
            double Hn, Cfn, dTn, dPn;
            headRhs(st, r_m[i], rs[i], Ue[i], Ues[i], nuV, Hn, Cfn, dTn, dPn);
            theta[i] = st.theta;
            H[i] = Hn;
            Cf[i] = Cfn;
            if(Hn>=H_SEP_TURB && !res.m_bTurbulentSep)
            {
                res.m_bTurbulentSep = true;
                res.m_XSepOverL = (x_m[i]-x_m[0])/L;
                log += std::format("body BL: turbulent separation (H={:.2f} >= {:.1f}) at x/L={:.4f}; the Squire-Young drag is unreliable\n",
                                   Hn, H_SEP_TURB, res.m_XSepOverL);
            }
        }
    }
    else log += std::format("body BL: laminar to the tail station (x/L={:.3f})\n", (x_m[iTail]-x_m[0])/L);

    if(iEnd<iTail)
    {
        log += std::format("body BL: Head integration stopped at station {:d} of {:d} (invalid values); the tail values are from there\n", iEnd, iTail);
    }
    // stations past iEnd keep the last valid values
    for(int i=iEnd+1; i<N; i++) {theta[i]=theta[iEnd]; H[i]=H[iEnd]; Cf[i]=Cf[iEnd];}

    // ---- friction drag (diagnostic): D/q = int cf (Ue/V)^2 2 pi r ds
    double friction = 0.0;
    for(int i=1; i<=iEnd; i++)
    {
        double const f0 = Cf[i-1]*sqr(Ue[i-1])*r_m[i-1], f1 = Cf[i]*sqr(Ue[i])*r_m[i];
        friction += 0.5*(f0+f1)*(s[i]-s[i-1]);
    }
    res.m_FrictionOverQ_m2 = 2.0*PI*friction;
    double wetted = 0.0;
    for(int i=1; i<N; i++) wetted += 0.5*(r_m[i]+r_m[i-1])*(s[i]-s[i-1]);
    res.m_WettedArea_m2 = 2.0*PI*wetted;

    // ---- Squire-Young at the tail station, axisymmetric form: D = rho V^2 2 pi r theta (Ue/V)^((H+5)/2); D/q = 4 pi r theta (Ue/V)^((H+5)/2)
    // ASSUMPTION: the 2D Squire-Young exponent is used with the circumference 2 pi r (Young, 1953; as in Cebeci & Cousteix, Modeling and Computation of Boundary-Layer Flows)
    int const it = iEnd;
    res.m_rTail_m = r_m[it];
    res.m_ThetaTail_m = theta[it];
    res.m_HTail = H[it];
    res.m_UeTailOverV = Ue[it];
    double const SY = 4.0*PI*r_m[it]*theta[it]*std::pow(Ue[it], 0.5*(H[it]+5.0));

    double base = 0.0;
    if(res.m_bBluntBase)
    {
        double const baseArea = PI*sqr(r_m[it]);
        double const cdFore = SY/baseArea;
        // ASSUMPTION: Hoerner's forebody drag coefficient is based on the base area, as the base drag coefficient
        double const cdBase = std::min(HOERNER_BASE_COEF/std::sqrt(std::max(cdFore, PRECISION)), CD_BASE_MAX);
        base = cdBase*baseArea;
        log += std::format("body BL: blunt base r={:.4f} m, forebody Cd (base area)={:.4f}, base Cd={:.4f}\n", r_m[it], cdFore, cdBase);
    }
    res.m_BaseOverQ_m2 = base;
    res.m_DragOverQ_m2 = SY + base;

    // ---- outputs
    res.m_Length_m = L;
    res.m_x_m = x_m;
    res.m_r_m = r_m;
    res.m_UeOverV = Ue;
    res.m_Theta_m = theta;
    res.m_H = H;
    res.m_Cf = Cf;
    res.m_bValid = std::isfinite(res.m_DragOverQ_m2) && res.m_DragOverQ_m2>=0.0;
    if(!res.m_bValid)
    {
        log += std::format("body BL: non-finite or negative drag {:g}\n", res.m_DragOverQ_m2);
        return false;
    }

    log += std::format("body BL: tail station x/L={:.4f}: r={:.4f} m, theta={:.3e} m, H={:.3f}, Ue/V={:.3f}\n",
                       (x_m[it]-x_m[0])/L, r_m[it], theta[it], H[it], Ue[it]);
    log += std::format("body BL: D/q: Squire-Young {:.5f} m2, base {:.5f} m2, total {:.5f} m2; friction integral {:.5f} m2; wetted area {:.4f} m2\n",
                       SY, base, res.m_DragOverQ_m2, res.m_FrictionOverQ_m2, res.m_WettedArea_m2);
    for(int k=1; k<=LOG_STATIONS; k++)
    {
        int const i = std::min(iEnd, std::max(1, k*iEnd/LOG_STATIONS));
        log += std::format("body BL:   x/L={:.3f}  Ue/V={:.3f}  theta={:.3e} m  H={:.3f}  Cf={:.5f}\n",
                           (x_m[i]-x_m[0])/L, Ue[i], theta[i], H[i], Cf[i]);
    }
    return true;
}


bool BodyBL::solveFromMesh(std::vector<BodyTriangle> const &tris, bool bHasCp, double V_ms, double nu_m2s,
                           double xtrForcedOverL, BodyBLResult &res)
{
    BodySections secs;
    if(!sliceBody(tris, N_SLICES, bHasCp, secs))
    {
        res = BodyBLResult();
        res.m_Log = "body BL: the fuselage surface mesh is empty or has no length; cannot slice it\n";
        return false;
    }

    // nose point on the axis: ASSUMPTION: the nose is a point at the axial position of the foremost vertex
    std::vector<double> x, r, ue;
    std::string fallbackMsg;
    x.push_back(secs.m_xMin_m);
    r.push_back(0.0);
    ue.push_back(0.0);
    for(size_t i=0; i<secs.m_x_m.size(); i++)
    {
        double const radius = secs.m_Perimeter_m[i]/(2.0*PI);   // equal-perimeter circle, preserves the wetted area
        if(radius<=0.0) continue;                                // empty slice (mesh hole): skipped, counted below
        x.push_back(secs.m_x_m[i]);
        r.push_back(radius);
        ue.push_back(bHasCp ? std::sqrt(std::max(1.0-secs.m_Cp[i], 0.0)) : 1.0);
    }
    int const skipped = int(secs.m_x_m.size()) - (int(x.size())-1);

    // unreliable panel Cp (wing wake, junction panels in the ring): do not let it feed the drag
    bool bFallback = false;
    if(bHasCp)
    {
        int nHigh = 0, nSt = 0;
        for(size_t i=1; i<ue.size(); i++) {nSt++; if(ue[i]>MAX_UE_OVER_V) nHigh++;}
        if(nSt>0 && double(nHigh) > UE_FALLBACK_FRACTION*double(nSt))
        {
            bFallback = true;
            std::fill(ue.begin()+1, ue.end(), 1.0);   // ue[0] stays 0 (stagnation point at the nose), as without Cp
            fallbackMsg = std::format("body BL: panel Cp unreliable at {:d} of {:d} stations (Ue/V > {:.1f}), using Ue = V\n", nHigh, nSt, MAX_UE_OVER_V);
        }
    }
    bool const bUseCp = bHasCp && !bFallback;

    bool const bOk = solve(x, r, ue, V_ms, nu_m2s, xtrForcedOverL, res);
    std::string head = std::format("body BL: Ue source: {:s}; {:d} cross-sections ({:d} empty skipped), length {:.4f} m\n",
                                   bUseCp ? "panel Cp, Ue/V = sqrt(1-Cp) averaged over each section" : (bFallback ? "Ue = V (panel Cp unreliable)" : "Ue = V (no panel Cp available)"),
                                   int(x.size())-1, skipped, secs.m_xMax_m-secs.m_xMin_m);
    res.m_Log = head + fallbackMsg + res.m_Log;
    res.m_bEdgeVelocityFromCp = bUseCp;
    res.m_bUeFallback = bFallback;
    return bOk;
}
