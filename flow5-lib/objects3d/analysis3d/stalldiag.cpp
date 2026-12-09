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

#include <constants.h>
#include <foil.h>
#include <objects2d.h>
#include <polar.h>
#include <spandistribs.h>
#include <stalldiag.h>


namespace
{
    /** midpoint rule on theta; x = (1-cos(theta))/2 on a unit chord; returns (1/pi) integral of slope(x(theta)) dtheta */
    template<typename Slope>
    double integrate(Slope const &slope)
    {
        double sum = 0.0;
        for(int i=0; i<StallDiag::s_NThetaIntervals; i++)
        {
            double theta = (double(i)+0.5) * PI / double(StallDiag::s_NThetaIntervals);
            double x = 0.5*(1.0-cos(theta));
            sum += slope(x);
        }
        return sum / double(StallDiag::s_NThetaIntervals);
    }

    /** (2/pi) integral_0^pi slope(x(theta)) cos(theta) dtheta, midpoint rule; thin airfoil A1 */
    template<typename Slope>
    double integrateA1(Slope const &slope)
    {
        double sum = 0.0;
        for(int i=0; i<StallDiag::s_NThetaIntervals; i++)
        {
            double theta = (double(i)+0.5) * PI / double(StallDiag::s_NThetaIntervals);
            double x = 0.5*(1.0-cos(theta));
            sum += slope(x)*cos(theta);
        }
        return 2.0*sum / double(StallDiag::s_NThetaIntervals);
    }

    /** the fixed-speed polars of a foil that have data, sorted by Reynolds number */
    std::vector<Polar const*> foilPolars(Foil const *pFoil)
    {
        std::vector<Polar const*> polars;
        if(!pFoil) return polars;
        for(int i=0; i<Objects2d::nPolars(); i++)
        {
            Polar const *pPolar = Objects2d::polarAt(i);
            if(pPolar->isFixedSpeedPolar() && pPolar->foilName().compare(pFoil->name())==0 && pPolar->dataSize()>0)
                polars.push_back(pPolar);
        }
        std::sort(polars.begin(), polars.end(), [](Polar const *a, Polar const *b){return a->Reynolds()<b->Reynolds();});
        return polars;
    }

    /** the polars enclosing Re; p1==p2 if Re is outside the mesh; v is the interpolation weight of p2 */
    void enclosing(std::vector<Polar const*> const &polars, double Re, Polar const *&p1, Polar const *&p2, double &v, bool &bOutRe)
    {
        bOutRe = false;
        v = 0.0;
        if(Re<=polars.front()->Reynolds())
        {
            bOutRe = Re<polars.front()->Reynolds();
            p1 = p2 = polars.front();
            return;
        }
        if(Re>=polars.back()->Reynolds())
        {
            bOutRe = Re>polars.back()->Reynolds();
            p1 = p2 = polars.back();
            return;
        }
        for(size_t i=0; i+1<polars.size(); i++)
        {
            if(polars.at(i)->Reynolds()<=Re && Re<polars.at(i+1)->Reynolds())
            {
                p1 = polars.at(i);
                p2 = polars.at(i+1);
                v = (Re-p1->Reynolds())/(p2->Reynolds()-p1->Reynolds());
                return;
            }
        }
        p1 = p2 = polars.back();
    }

    /** Cl of one foil's mesh at (Re, alpha); bOutAlpha if alpha is outside the alpha range of the polars used */
    double clAt(std::vector<Polar const*> const &polars, double Re, double alpha_deg, bool &bOutAlpha, bool &bOutRe)
    {
        Polar const *p1(nullptr), *p2(nullptr);
        double v=0;
        enclosing(polars, Re, p1, p2, v, bOutRe);
        bool o1=false, o2=false;
        double c1 = p1->interpolateFromAlpha(alpha_deg, Polar::CL, o1);
        double c2 = p2->interpolateFromAlpha(alpha_deg, Polar::CL, o2);
        bOutAlpha = o1 || o2;
        return c1 + v*(c2-c1);
    }
}


double StallDiag::camberIntegral_rad(Foil const *pFoil)
{
    if(!pFoil || pFoil->baseCbLine().size()<2) return 0.0;
    // Foil::camberSlope returns the angle atan(dz/dx) of the piecewise linear camber line
    return integrate([pFoil](double x){return tan(pFoil->camberSlope(x));});
}


double StallDiag::camberIntegral_rad(double (*slope)(double x))
{
    return integrate(slope);
}


double StallDiag::camberA1(Foil const *pFoil)
{
    if(!pFoil || pFoil->baseCbLine().size()<2) return 0.0;
    return integrateA1([pFoil](double x){return tan(pFoil->camberSlope(x));});
}


double StallDiag::camberA1(double (*slope)(double x))
{
    return integrateA1(slope);
}


double StallDiag::lesp(Foil const *pFoilA, Foil const *pFoilB, double tau, double Cl)
{
    tau = std::clamp(tau, 0.0, 1.0);
    double A0A = Cl/(2.0*PI) - 0.5*camberA1(pFoilA);
    double A0B = Cl/(2.0*PI) - 0.5*camberA1(pFoilB);
    return (1.0-tau)*A0A + tau*A0B;
}


double StallDiag::clAlphaSlope2D(Foil const *pFoilA, Foil const *pFoilB, double Re, double alpha_deg, double tau, bool &bClamped, bool &bValid)
{
    bClamped = false;
    bValid = false;
    std::vector<Polar const*> const pA = foilPolars(pFoilA);
    std::vector<Polar const*> const pB = foilPolars(pFoilB);
    if(pA.empty() || pB.empty()) return 0.0;
    bValid = true;
    tau = std::clamp(tau, 0.0, 1.0);

    // blended Cl, the blend of the viscous lookup (Objects2d::getPlrPointFromAlpha)
    auto cl = [&](double a, bool &bOutAlpha, bool &bOutRe)
    {
        bool oaA=false, oaB=false, orA=false, orB=false;
        double cA = clAt(pA, Re, a, oaA, orA);
        double cB = clAt(pB, Re, a, oaB, orB);
        bOutAlpha = oaA || oaB;
        bOutRe = orA || orB;
        return (1.0-tau)*cA + tau*cB;
    };

    double h = s_dAlphaStep_deg;
    bool oa0=false, oaP=false, oaM=false, oRe=false;
    double c0 = cl(alpha_deg,   oa0, oRe); bClamped |= oRe;
    double cP = cl(alpha_deg+h, oaP, oRe);
    double cM = cl(alpha_deg-h, oaM, oRe);

    if(oa0)
    {
        bClamped = true; // beyond the polar: the lookup holds Cl constant, slope 0
        return 0.0;
    }
    if(!oaP && !oaM) return (cP-cM)/(2.0*h);
    bClamped = true;
    if(oaP && !oaM) return (c0-cM)/h;    // backward difference at the upper edge
    if(!oaP && oaM) return (cP-c0)/h;    // forward difference at the lower edge
    return 0.0;
}


double StallDiag::clMax2D(Foil const *pFoilA, Foil const *pFoilB, double Re, double tau, bool &bOutRe, bool &bValid)
{
    bOutRe = false;
    bValid = false;
    std::vector<Polar const*> const pA = foilPolars(pFoilA);
    std::vector<Polar const*> const pB = foilPolars(pFoilB);
    if(pA.empty() || pB.empty()) return 0.0;
    bValid = true;
    tau = std::clamp(tau, 0.0, 1.0);

    auto clmax = [&](std::vector<Polar const*> const &polars, bool &bOut)
    {
        Polar const *p1(nullptr), *p2(nullptr);
        double v=0;
        enclosing(polars, Re, p1, p2, v, bOut);
        double c1 = *std::max_element(p1->m_Cl.begin(), p1->m_Cl.end());
        double c2 = *std::max_element(p2->m_Cl.begin(), p2->m_Cl.end());
        return c1 + v*(c2-c1);
    };
    bool oA=false, oB=false;
    double cA = clmax(pA, oA);
    double cB = clmax(pB, oB);
    bOutRe = oA || oB;
    return (1.0-tau)*cA + tau*cB;
}


void StallDiag::prepare(SpanDistribs &sd)
{
    int n = sd.nStations();
    if(sd.m_Ext.size()!=n || int(sd.m_Ext.m_ClMargin.size())!=n || int(sd.m_Ext.m_LESP.size())!=n)
    {
        sd.m_Ext.resize(n); // an Ext of another size belongs to another geometry
    }
    for(int m=0; m<n; m++) sd.m_Ext.m_Flags[m] &= ~s_FlagMask;
}


StallDiag::Summary StallDiag::summarize(std::vector<SpanDistribs const*> const &sds)
{
    Summary s;
    double area=0, aCell=0, aLE=0, aMargin=0, aAny=0;
    double yFirst = 0;
    for(size_t iw=0; iw<sds.size(); iw++)
    {
        SpanDistribs const &sd = *sds.at(iw);
        int n = sd.nStations();
        if(sd.m_Ext.isEmpty() || sd.m_Ext.size()!=n || int(sd.m_Ext.m_ClMargin.size())!=n) continue;
        s.bValid = true;
        for(int m=0; m<n; m++)
        {
            int f = sd.m_Ext.m_Flags.at(m);
            double a = sd.m_StripArea.at(m);
            s.nStrips++;
            area += a;
            if(f & StripExt::Clamped)     s.nClamped++;
            if(f & StripExt::StallCell)   {s.nStallCell++;   aCell   += a;}
            if(f & StripExt::LEStall)     {s.nLEStall++;     aLE     += a;}
            if(f & StripExt::StallMargin) {s.nStallMargin++; aMargin += a;}
            if(f & (StripExt::StallCell | StripExt::LEStall | StripExt::StallMargin))
            {
                s.nAny++;
                aAny += a;
                double y = fabs(sd.m_StripPos.at(m));
                if(s.firstStrip<0 || y<yFirst)
                {
                    yFirst = y;
                    s.firstWing = int(iw);
                    s.firstStrip = m;
                    s.firstY_m = sd.m_StripPos.at(m);
                    s.firstFlags = f;
                }
            }
        }
    }
    if(area>0.0)
    {
        s.fracStallCell = aCell/area;
        s.fracLEStall = aLE/area;
        s.fracStallMargin = aMargin/area;
        s.fracAny = aAny/area;
    }
    return s;
}


std::string StallDiag::summaryText(Summary const &s)
{
    if(!s.bValid) return "Stall diagnostics: no data";
    std::string text = std::format("Stall diagnostics, {:d} strips: StallCell {:d} ({:.1f}% of area), LEStall {:d} ({:.1f}%), "
                                   "Cl margin < {:.2f}: {:d} ({:.1f}%); clamped lookups {:d}",
                                   s.nStrips, s.nStallCell, 100.0*s.fracStallCell, s.nLEStall, 100.0*s.fracLEStall,
                                   s_ClMarginThreshold, s.nStallMargin, 100.0*s.fracStallMargin, s.nClamped);
    if(s.firstStrip>=0)
        text += std::format("; first strip to stall: wing {:d} strip {:d} at y = {:.3f} m (flags {:d})", s.firstWing, s.firstStrip, s.firstY_m, s.firstFlags);
    return text;
}
