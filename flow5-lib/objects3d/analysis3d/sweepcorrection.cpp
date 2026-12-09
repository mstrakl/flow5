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

#include <sweepcorrection.h>
#include <constants.h>
#include <surface.h>

namespace sweepcorrection
{

double SweepSection::normalRe(double Re) const
{
    return m_bActive ? Re*m_CosL : Re;
}


double SweepSection::normalAlpha(double alpha_deg, double alpha0_deg, double alpha0Normal_deg) const
{
    // the angle from zero lift is scaled, the zero-lift angle is a property of the normal section
    // ASSUMPTION: the scaling applies to (alpha - alpha_0), not to the angle from the chord line
    return m_bActive ? alpha0Normal_deg + (alpha_deg-alpha0_deg)/m_CosL : alpha_deg;
}


double SweepSection::normalCl(double Cl) const
{
    return m_bActive ? Cl/(m_CosL*m_CosL) : Cl;
}


double SweepSection::liftFromNormal(double ClNormal) const
{
    return m_bActive ? ClNormal*m_CosL*m_CosL : ClNormal;
}


double SweepSection::angleFromLift_deg(double Cl) const
{
    return (Cl/(2.0*PI)) * 180.0/PI / m_CosL;
}


std::string SweepSection::clampMessage(double rawSweep_deg) const
{
    if(!m_bClamped) return {};
    return std::format("sweep angle {:.1f} deg clamped to {:.0f} deg for the 2D polar lookup", rawSweep_deg, MAX_SWEEP_DEG);
}


SweepSection makeSection(double sweep_deg)
{
    SweepSection sec;
    if(!std::isfinite(sweep_deg)) return sec;
    if(fabs(sweep_deg*PI/180.0) < MIN_SWEEP_RAD) return sec; // exact identity: skip the code path

    sec.m_bActive = true;
    sec.m_Sweep_deg = sweep_deg;
    if(fabs(sweep_deg) > MAX_SWEEP_DEG)
    {
        sec.m_bClamped = true;
        sec.m_Sweep_deg = sweep_deg>0.0 ? MAX_SWEEP_DEG : -MAX_SWEEP_DEG;
    }
    sec.m_CosL = cos(sec.m_Sweep_deg*PI/180.0);
    return sec;
}


void fillStripExt(StripExt &ext, int m, SweepSection const &sec, double Re)
{
    ext.m_Sweep_deg[m] = sec.m_Sweep_deg;
    ext.m_ReNormal[m]  = sec.normalRe(Re);
    if(sec.m_bActive)  ext.setFlag(m, StripExt::SweepCorrected);
    if(sec.m_bClamped) ext.setFlag(m, StripExt::Clamped);
}


double sweepBetween_deg(Vector3d const &c4Inboard, Vector3d const &c4Outboard)
{
    double dx = c4Outboard.x - c4Inboard.x;
    double span = std::hypot(c4Outboard.y-c4Inboard.y, c4Outboard.z-c4Inboard.z);
    if(span<=0.0) return 0.0;
    return atan2(dx, span)*180.0/PI;
}


double stripSweep_deg(Surface const &surf, int k)
{
    Vector3d LA, LB, TA, TB;
    surf.getPanel(k, surf.NXPanels()-1, xfl::MIDSURFACE, LA, LB, TA, TB);
    Vector3d leadA = LA, leadB = LB;
    surf.getPanel(k, 0, xfl::MIDSURFACE, LA, LB, TA, TB);
    Vector3d pA = leadA*0.75 + TA*0.25;
    Vector3d pB = leadB*0.75 + TB*0.25;

    // ASSUMPTION: the outboard side is the one farther from the y=0 plane; for a vertical surface (|dz|>|dy|), the higher one
    double dy = pB.y-pA.y;
    double dz = pB.z-pA.z;
    bool bBOutboard = true;
    if(fabs(dy)>=fabs(dz)) bBOutboard = (dy*(pA.y+pB.y)) >= 0.0;
    else                   bBOutboard = dz>0.0;

    return bBOutboard ? sweepBetween_deg(pA, pB) : sweepBetween_deg(pB, pA);
}


double lltSweep_deg(std::vector<double> const &y, std::vector<double> const &chord, std::vector<double> const &offset, int k)
{
    int N = int(y.size())-1; // stations 0..N
    int i = std::max(k-1, 1); // neighbouring stations, restricted to 1..N-1 (tip chords may be undefined)
    int j = std::min(k+1, N-1);
    if(i>=j) return 0.0;

    double xi = offset.at(i) + 0.25*chord.at(i);
    double xj = offset.at(j) + 0.25*chord.at(j);
    double dy = y.at(i) - y.at(j); // > 0: the stations run from +b/2 to -b/2
    if(dy<=0.0) return 0.0;
    double slope = (xi-xj)/dy; // dx/dy
    double sign = y.at(k)>=0.0 ? 1.0 : -1.0; // aft sweep on the left side means x increasing towards -y
    return atan(slope*sign)*180.0/PI;
}

}
