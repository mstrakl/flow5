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
#include <format>
#include <set>

#include <wingbeam.h>


bool WingStiffness::check(std::string &error) const
{
    std::string const where = "elastic model, wing \"" + m_WingName + "\": ";
    if(m_WingName.empty())
    {
        error = "elastic model: a wing entry has no name";
        return false;
    }
    if(!std::isfinite(m_xEA_c) || m_xEA_c<0.0 || m_xEA_c>1.0)
    {
        error = where + std::format("x_ea_over_c must be in [0, 1], found {:g}", m_xEA_c);
        return false;
    }
    if(m_y_m.empty())
    {
        error = where + "the stiffness table is empty; expected at least one row of y_m, GJ_Nm2, EI_Nm2";
        return false;
    }
    if(m_GJ_Nm2.size()!=m_y_m.size() || m_EI_Nm2.size()!=m_y_m.size())
    {
        error = where + std::format("y_m, GJ_Nm2 and EI_Nm2 must have the same length, found {:d}, {:d}, {:d}",
                                    m_y_m.size(), m_GJ_Nm2.size(), m_EI_Nm2.size());
        return false;
    }
    for(size_t i=0; i<m_y_m.size(); i++)
    {
        if(!std::isfinite(m_y_m.at(i)) || m_y_m.at(i)<0.0 || (i>0 && m_y_m.at(i)<=m_y_m.at(i-1)))
        {
            error = where + std::format("y_m must be >= 0 and strictly increasing, found {:g} at row {:d}", m_y_m.at(i), i);
            return false;
        }
        if(!std::isfinite(m_GJ_Nm2.at(i)) || m_GJ_Nm2.at(i)<=0.0)
        {
            error = where + std::format("GJ_Nm2 must be > 0, found {:g} at row {:d}", m_GJ_Nm2.at(i), i);
            return false;
        }
        if(!std::isfinite(m_EI_Nm2.at(i)) || m_EI_Nm2.at(i)<=0.0)
        {
            error = where + std::format("EI_Nm2 must be > 0, found {:g} at row {:d}", m_EI_Nm2.at(i), i);
            return false;
        }
    }
    return true;
}


double WingStiffness::interpolate(std::vector<double> const &values, double y_m) const
{
    if(values.empty() || values.size()!=m_y_m.size()) return std::nan("");
    if(y_m<=m_y_m.front()) return values.front();
    if(y_m>=m_y_m.back())  return values.back();
    for(size_t i=1; i<m_y_m.size(); i++)
    {
        if(y_m<=m_y_m.at(i))
        {
            double const t = (y_m-m_y_m.at(i-1))/(m_y_m.at(i)-m_y_m.at(i-1));
            return values.at(i-1) + t*(values.at(i)-values.at(i-1));
        }
    }
    return values.back();
}


WingStiffness const *ElasticModel::wing(std::string const &name) const
{
    for(WingStiffness const &w : m_Wings)
        if(w.m_WingName==name) return &w;
    return nullptr;
}


bool ElasticModel::check(std::string &error) const
{
    std::set<std::string> names;
    for(WingStiffness const &w : m_Wings)
    {
        if(!w.check(error)) return false;
        if(!names.insert(w.m_WingName).second)
        {
            error = "elastic model: the wing \"" + w.m_WingName + "\" is listed twice";
            return false;
        }
    }
    return true;
}


double wingbeam::stripTorque_Nm(double q_Pa, double area_m2, double chord_m, double Cl, double CmC4, double xEA_c)
{
    constexpr double xAC_c = 0.25; // the strip's lift acts at the quarter chord, where SpanDistribs::m_CmC4 is taken
    return q_Pa*area_m2*chord_m*(Cl*(xEA_c-xAC_c) + CmC4);
}


bool wingbeam::solveHalfSpan(WingStiffness const &stiff, HalfSpanLoads const &loads, HalfSpanDeflection &defl, std::string &error)
{
    defl = HalfSpanDeflection();
    int const n = int(loads.yc_m.size());
    if(n==0)
    {
        error = "beam: no strips";
        return false;
    }
    if(int(loads.dy_m.size())!=n || int(loads.torque_Nm.size())!=n || int(loads.force_N.size())!=n)
    {
        error = "beam: the load arrays do not have the same size";
        return false;
    }
    for(int k=0; k<n; k++)
    {
        if(!std::isfinite(loads.yc_m.at(k)) || !std::isfinite(loads.dy_m.at(k)) || loads.dy_m.at(k)<=0.0
           || !std::isfinite(loads.torque_Nm.at(k)) || !std::isfinite(loads.force_N.at(k)))
        {
            error = std::format("beam: invalid load or geometry at strip {:d} (y={:g} m, dy={:g} m, M={:g} N.m, F={:g} N)",
                                k, loads.yc_m.at(k), loads.dy_m.at(k), loads.torque_Nm.at(k), loads.force_N.at(k));
            return false;
        }
        if(k>0 && loads.yc_m.at(k)<=loads.yc_m.at(k-1))
        {
            error = std::format("beam: the strips are not ordered from the root to the tip at strip {:d}", k);
            return false;
        }
    }

    // Nodes along the span: s_nSubSteps sub-intervals per strip; a gap between two strips is one unloaded interval.
    // mDensity[j], fDensity[j]: torque (N.m/m) and force (N/m) densities on the interval [s[j], s[j+1]].
    std::vector<double> s;
    std::vector<double> mDensity, fDensity;
    std::vector<int> centreNode(n, 0);
    double const overlapTol_m = 1.e-9; // m, tolerance on the continuity of successive strip edges
    for(int k=0; k<n; k++)
    {
        double const y0 = loads.yc_m.at(k) - loads.dy_m.at(k)/2.0;
        double const y1 = loads.yc_m.at(k) + loads.dy_m.at(k)/2.0;
        if(s.empty()) s.push_back(y0);
        else if(y0>s.back()+overlapTol_m)
        {
            // gap: unloaded segment
            mDensity.push_back(0.0);
            fDensity.push_back(0.0);
            s.push_back(y0);
        }
        else if(y0<s.back()-overlapTol_m)
        {
            error = std::format("beam: strip {:d} overlaps the previous one (inner edge {:g} m < {:g} m)", k, y0, s.back());
            return false;
        }
        double const h = (y1-y0)/double(s_nSubSteps);
        for(int i=1; i<=s_nSubSteps; i++)
        {
            mDensity.push_back(loads.torque_Nm.at(k)/loads.dy_m.at(k));
            fDensity.push_back(loads.force_N.at(k)/loads.dy_m.at(k));
            s.push_back(y0 + double(i)*h);
            if(i==s_nSubSteps/2) centreNode[k] = int(s.size())-1;
        }
    }
    int const nNodes = int(s.size());

    // internal torque T, shear V and bending moment Mb, integrated from the free tip (T = V = Mb = 0) to the root
    std::vector<double> T(nNodes, 0.0), V(nNodes, 0.0), Mb(nNodes, 0.0);
    for(int j=nNodes-2; j>=0; j--)
    {
        double const ds = s.at(j+1)-s.at(j);
        T[j]  = T.at(j+1)  + mDensity.at(j)*ds;
        V[j]  = V.at(j+1)  + fDensity.at(j)*ds;
        Mb[j] = Mb.at(j+1) + (V.at(j)+V.at(j+1))/2.0*ds;   // exact: V is linear on the interval
    }

    // twist, slope and deflection from the clamped root (theta = w = w' = 0)
    std::vector<double> theta(nNodes, 0.0), slope(nNodes, 0.0), w(nNodes, 0.0);
    for(int j=1; j<nNodes; j++)
    {
        double const ds = s.at(j)-s.at(j-1);
        theta[j] = theta.at(j-1) + (T.at(j-1)/stiff.GJ(s.at(j-1))  + T.at(j)/stiff.GJ(s.at(j)))/2.0*ds;
        slope[j] = slope.at(j-1) + (Mb.at(j-1)/stiff.EI(s.at(j-1)) + Mb.at(j)/stiff.EI(s.at(j)))/2.0*ds;
        w[j]     = w.at(j-1)     + (slope.at(j-1)+slope.at(j))/2.0*ds;
    }

    defl.theta_rad.resize(n);
    defl.w_m.resize(n);
    defl.slope_rad.resize(n);
    for(int k=0; k<n; k++)
    {
        int const j = centreNode.at(k);
        defl.theta_rad[k] = theta.at(j);
        defl.w_m[k]       = w.at(j);
        defl.slope_rad[k] = slope.at(j);
        if(!std::isfinite(theta.at(j)) || !std::isfinite(w.at(j)) || !std::isfinite(slope.at(j)))
        {
            error = std::format("beam: non-finite deflection at strip {:d}", k);
            return false;
        }
    }
    defl.tipTheta_rad = theta.back();
    defl.tipW_m = w.back();
    return true;
}
