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


#include <cmath>

#include <stripbl.h>
#include <xfoil.h>


namespace
{
    /** Smallest chord length squared accepted from XFoil, in foil units^2; the foils are normalized to chord 1 */
    constexpr double MIN_CHORD_SQUARED = 1.0e-12;

    /** Smallest momentum thickness for the shape factor H=dstar/theta, in foil units; XFoil's theta at the
     * first stations is O(1e-5) at Re 1e6, so this only excludes degenerate values */
    constexpr double MIN_THETA = 1.0e-15;

    /** Reads one side is (1 top, 2 bottom) of the converged BL, from the stagnation point to the trailing edge.
     * Follows XFoil::createXBL and XFoilTask::addXFoilData for the indexing: stations ibl = 2..iblte[is], panel node ipan[ibl][is].
     * @returns false if the indices are out of range or a value is not finite */
    bool readSide(XFoil const &xf, int is, double xle, double yle, double chx, double chy, double chsq,
                  std::vector<double> &x, std::vector<double> &cf, std::vector<double> &h,
                  std::vector<double> &dstar, std::vector<double> &theta, std::vector<double> &ue)
    {
        double const chord = std::sqrt(chsq);
        double const qinf = xf.qinf;
        // Cf based on the free stream dynamic pressure, as XFoil's BL plots: tau is the wall shear normalized
        // with the density and qinf^2 (XFoil, xbl.f, BLSUM/UPDATE: tau = 0.5 r u^2 cf)
        double const qDyn = 0.5*qinf*qinf;
        if(!(chord>0.0) || !(qDyn>0.0)) return false;

        int const ilast = xf.iblte[is];
        if(ilast<2 || ilast>=IVX) return false;
        int const n = ilast-1;
        x.resize(n); cf.resize(n); h.resize(n); dstar.resize(n); theta.resize(n); ue.resize(n);

        for(int ibl=2; ibl<=ilast; ibl++)
        {
            int const i = xf.ipan[ibl][is];
            if(i<1 || i>=IZX) return false;
            int const k = ibl-2;
            // chordwise position along the chord line, as XFoil's xoctr (xfoil.cpp, transition location)
            x[k]     = ((xf.x[i]-xle)*chx + (xf.y[i]-yle)*chy)/chsq;
            cf[k]    = xf.tau[ibl][is]/qDyn;
            dstar[k] = xf.dstr[ibl][is]/chord;
            theta[k] = xf.thet[ibl][is]/chord;
            ue[k]    = xf.uedg[ibl][is]/qinf;
            h[k]     = std::abs(xf.thet[ibl][is])>MIN_THETA ? xf.dstr[ibl][is]/xf.thet[ibl][is] : 0.0;
            if(!std::isfinite(x[k]) || !std::isfinite(cf[k]) || !std::isfinite(dstar[k]) ||
               !std::isfinite(theta[k]) || !std::isfinite(ue[k]) || !std::isfinite(h[k]))
                return false;
        }
        return true;
    }

    /** x at the zero crossing of f between stations k-1 and k */
    double zeroCrossing(std::vector<double> const &x, std::vector<double> const &f, int k)
    {
        double const df = f.at(k-1)-f.at(k);
        if(std::abs(df)<=0.0) return x.at(k);
        return x.at(k-1) + (x.at(k)-x.at(k-1)) * f.at(k-1)/df;
    }

    /** linear interpolation of a position which may be missing (-1) on one side; then the nearer foil's value */
    double blendPosition(double a, double b, double tau)
    {
        if(a>=0.0 && b>=0.0) return a*(1.0-tau) + b*tau;
        return tau<0.5 ? a : b;
    }
}


StripBL stripbl::fromXFoil(XFoil const &xf)
{
    StripBL bl;
    if(!xf.lvisc || !xf.lvconv) return bl;

    double xle=0, yle=0, xte=0, yte=0;
    xf.leadingTrailingEdges(xle, yle, xte, yte);
    double const chx = xte - xle;
    double const chy = yte - yle;
    double const chsq = chx*chx + chy*chy;
    if(!(chsq>MIN_CHORD_SQUARED)) return bl;

    if(!readSide(xf, 1, xle, yle, chx, chy, chsq, bl.xTop, bl.cfTop, bl.hTop, bl.dstarTop, bl.thetaTop, bl.ueTop)) return StripBL();
    if(!readSide(xf, 2, xle, yle, chx, chy, chsq, bl.xBot, bl.cfBot, bl.hBot, bl.dstarBot, bl.thetaBot, bl.ueBot)) return StripBL();

    bl.xTrTop = xf.xoctr[1];
    bl.xTrBot = xf.xoctr[2];
    if(!std::isfinite(bl.xTrTop) || !std::isfinite(bl.xTrBot)) return StripBL();

    findBubble(bl.xTop, bl.cfTop, bl.xTrTop, bl.xSepTop, bl.xReatTop);
    findBubble(bl.xBot, bl.cfBot, bl.xTrBot, bl.xSepBot, bl.xReatBot);

    // trailing edge: last surface station of each side
    double const thetaTE = bl.thetaTop.back() + bl.thetaBot.back();
    double const dstarTE = bl.dstarTop.back() + bl.dstarBot.back();
    bl.thetaTE = thetaTE;
    bl.hTE = thetaTE>MIN_THETA ? dstarTE/thetaTE : -1.0;

    bl.bCaptured = true;
    return bl;
}


void stripbl::findBubble(std::vector<double> const &x, std::vector<double> const &cf, double xTr, double &xSep, double &xReat)
{
    xSep = xReat = -1.0;
    int const n = int(std::min(x.size(), cf.size()));

    // the transition station: the first station at or downstream of xTr
    int iTr = n-1;
    for(int k=0; k<n; k++)
    {
        if(x.at(k)>=xTr) {iTr = k; break;}
    }

    int iSep = -1;
    for(int k=1; k<=iTr && k<n; k++)
    {
        if(cf.at(k-1)>=0.0 && cf.at(k)<0.0)
        {
            iSep = k;
            xSep = zeroCrossing(x, cf, k);
            break;
        }
    }
    if(iSep<0) return;

    for(int k=iSep+1; k<n; k++)
    {
        if(cf.at(k-1)<0.0 && cf.at(k)>=0.0)
        {
            xReat = zeroCrossing(x, cf, k);
            return;
        }
    }
}


StripBL stripbl::blend(StripBL const &a, StripBL const &b, double tau)
{
    StripBL bl = tau<0.5 ? a : b;
    if(!a.bCaptured || !b.bCaptured)
    {
        bl = StripBL();
        return bl;
    }

    bl.xTrTop   = a.xTrTop*(1.0-tau)  + b.xTrTop*tau;
    bl.xTrBot   = a.xTrBot*(1.0-tau)  + b.xTrBot*tau;
    bl.thetaTE  = a.thetaTE*(1.0-tau) + b.thetaTE*tau;
    bl.hTE      = blendPosition(a.hTE, b.hTE, tau);
    bl.xSepTop  = blendPosition(a.xSepTop,  b.xSepTop,  tau);
    bl.xReatTop = blendPosition(a.xReatTop, b.xReatTop, tau);
    bl.xSepBot  = blendPosition(a.xSepBot,  b.xSepBot,  tau);
    bl.xReatBot = blendPosition(a.xReatBot, b.xReatBot, tau);
    // a reattachment without a separation, or upstream of it, mixed from two different foils, is not a bubble
    if(bl.xSepTop<0.0 || bl.xReatTop<bl.xSepTop) bl.xReatTop = -1.0;
    if(bl.xSepBot<0.0 || bl.xReatBot<bl.xSepBot) bl.xReatBot = -1.0;
    return bl;
}
