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

#include <propslipstream.h>
#include <constants.h>


namespace
{
    /** smallest free stream component through the disk, m/s; momentum theory has no forward-flight solution below (static thrust) */
    constexpr double MIN_AXIAL_SPEED = 0.1;

    /** smallest accepted |m_Axis| before normalisation, m (any unit vector-like input passes) */
    constexpr double MIN_AXIS_NORM = 1.e-6;

    constexpr double SECONDS_PER_MINUTE = 60.0;

    /** Swirl core radius as a fraction of the tip radius; the core radius is the larger of this and the hub radius.
     *  ASSUMPTION: real propellers carry little torque inboard of about 0.2-0.3 R (root cut-out, low dynamic pressure);
     *  with a pure free vortex r v_theta = K the swirl would grow as 1/r down to the hub. 0.25 is a round value inside
     *  that range, not fitted to data. */
    constexpr double SWIRL_CORE_FRACTION = 0.25;

    /** the integral of r (1 - exp(-r^2/rc^2)) dr from r0 to r1, m^2 */
    double coreWeightedArea(double r0, double r1, double rc)
    {
        double const rc2 = rc*rc;
        return 0.5*(r1*r1 - r0*r0) + 0.5*rc2*(std::exp(-r1*r1/rc2) - std::exp(-r0*r0/rc2));
    }

    bool sameVector(Vector3d const &a, Vector3d const &b)
    {
        return a.x==b.x && a.y==b.y && a.z==b.z;
    }

    std::string propLabel(PropDef const &prop)
    {
        return prop.m_Name.empty() ? std::string("propeller") : "propeller '" + prop.m_Name + "'";
    }
}


bool PropDef::operator==(PropDef const &other) const
{
    return m_Name==other.m_Name && sameVector(m_Hub, other.m_Hub) && sameVector(m_Axis, other.m_Axis)
        && m_Diameter_m==other.m_Diameter_m && m_HubDiameter_m==other.m_HubDiameter_m && m_Rotation==other.m_Rotation
        && m_Mode==other.m_Mode && m_Thrust_N==other.m_Thrust_N && m_Torque_Nm==other.m_Torque_Nm
        && m_CT==other.m_CT && m_CP==other.m_CP && m_rpm==other.m_rpm;
}


bool PropDef::check(std::string &error) const
{
    error.clear();
    std::string const who = propLabel(*this);
    for(double v : {m_Hub.x, m_Hub.y, m_Hub.z, m_Axis.x, m_Axis.y, m_Axis.z, m_Diameter_m, m_HubDiameter_m,
                    m_Thrust_N, m_Torque_Nm, m_CT, m_CP, m_rpm})
    {
        if(!std::isfinite(v))
        {
            error = who + ": a value is not a finite number";
            return false;
        }
    }
    if(m_Axis.norm()<MIN_AXIS_NORM)
        error = who + ": the thrust axis is a null vector; expected a direction, e.g. (-1, 0, 0) for a tractor";
    else if(m_Diameter_m<=0.0)
        error = who + std::format(": diameter {:g} m; expected > 0", m_Diameter_m);
    else if(m_HubDiameter_m<0.0 || m_HubDiameter_m>=m_Diameter_m)
        error = who + std::format(": hub diameter {:g} m; expected 0 <= hub < diameter {:g} m", m_HubDiameter_m, m_Diameter_m);
    else if(m_Rotation!=1 && m_Rotation!=-1)
        error = who + std::format(": rotation {:d}; expected +1 (right-handed about the thrust axis) or -1", m_Rotation);
    else if(m_Mode==ThrustTorque && m_Torque_Nm<0.0)
        error = who + std::format(": torque {:g} N.m; expected >= 0, the sense is given by the rotation", m_Torque_Nm);
    else if(m_Mode==Coefficients && m_rpm<=0.0)
        error = who + std::format(": rpm {:g}; expected > 0", m_rpm);
    else if(m_Mode==Coefficients && m_CP<0.0)
        error = who + std::format(": CP {:g}; expected >= 0", m_CP);
    return error.empty();
}


double PropDef::thrust_N(double rho) const
{
    if(m_Mode==ThrustTorque) return m_Thrust_N;
    double const n = m_rpm/SECONDS_PER_MINUTE;     // rev/s
    return m_CT * rho * n*n * std::pow(m_Diameter_m, 4);
}


double PropDef::torque_Nm(double rho) const
{
    if(m_Mode==ThrustTorque) return m_Torque_Nm;
    double const n = m_rpm/SECONDS_PER_MINUTE;     // rev/s
    return m_CP * rho * n*n * std::pow(m_Diameter_m, 5) / (2.0*PI);
}


double propslip::axialInduction(double T_N, double rho, double area_m2, double V_ms)
{
    if(rho<=0.0 || area_m2<=0.0 || V_ms<=0.0) return std::numeric_limits<double>::quiet_NaN();
    double const disc = 1.0 + 2.0*T_N/(rho*area_m2*V_ms*V_ms);
    if(disc<=0.0) return std::numeric_limits<double>::quiet_NaN();
    return 0.5*(std::sqrt(disc)-1.0);
}


double propslip::thrustFromInduction(double a, double rho, double area_m2, double V_ms)
{
    return 2.0*rho*area_m2*V_ms*V_ms*a*(1.0+a);
}


double propslip::axialVelocity(double a, double V_ms, double R_m, double s_m)
{
    return a*V_ms*(1.0 + s_m/std::sqrt(s_m*s_m + R_m*R_m));
}


double propslip::tubeRadius(double a, double V_ms, double R_m, double s_m)
{
    double const u = axialVelocity(a, V_ms, R_m, s_m);
    return R_m*std::sqrt(V_ms*(1.0+a)/(V_ms+u));
}


bool propslip::makeDiskState(PropDef const &prop, Vector3d const &VInf, double rho, DiskState &state, std::string &error)
{
    error.clear();
    if(!prop.check(error)) return false;
    std::string const who = propLabel(prop);

    state = DiskState();
    state.m_Hub      = prop.m_Hub;
    state.m_Axis     = prop.axis();
    state.m_R        = prop.m_Diameter_m/2.0;
    state.m_RHub     = prop.m_HubDiameter_m/2.0;
    state.m_Rotation = prop.m_Rotation;
    state.m_T        = prop.thrust_N(rho);
    state.m_Q        = prop.torque_Nm(rho);

    // the air goes through the disk against the thrust
    state.m_Vax = -VInf.dot(state.m_Axis);
    if(state.m_Vax<MIN_AXIAL_SPEED)
    {
        error = who + std::format(": the free stream component through the disk is {:.3g} m/s; the actuator disk model needs forward flow "
                                  ">= {:g} m/s (static thrust and reverse flow are not modelled); check the thrust axis direction",
                                  state.m_Vax, MIN_AXIAL_SPEED);
        return false;
    }

    double const area = PI*state.m_R*state.m_R;
    state.m_a = axialInduction(state.m_T, rho, area, state.m_Vax);
    if(!std::isfinite(state.m_a))
    {
        error = who + std::format(": thrust {:g} N is below the momentum theory limit -rho A V^2/2 = {:g} N (windmilling brake state)",
                                  state.m_T, -0.5*rho*area*state.m_Vax*state.m_Vax);
        return false;
    }

    // swirl: free vortex (McCormick 1995, sec. 6.3, constant circulation) with a Lamb-Oseen type core, so that v_theta
    // stays bounded near the axis: r v_theta = K (1 - exp(-r^2/rc^2)) at the disk, conserved along the streamlines.
    // K from the angular momentum flux through the annulus between the hub and the tip:
    // Q = integral rho V(1+a) 2 pi r dr r v_theta = rho V (1+a) 2 pi K integral r (1 - exp(-r^2/rc^2)) dr
    state.m_RCore = std::max(state.m_RHub, SWIRL_CORE_FRACTION*state.m_R);
    double const weighted = coreWeightedArea(state.m_RHub, state.m_R, state.m_RCore);
    state.m_K  = state.m_Q / (rho*state.m_Vax*(1.0+state.m_a)*2.0*PI*weighted);
    state.m_dH = state.m_T / area;
    return true;
}


bool propslip::makeDiskStates(std::vector<PropDef> const &props, Vector3d const &VInf, double rho,
                              std::vector<DiskState> &states, std::string &error)
{
    states.resize(props.size());
    for(size_t ip=0; ip<props.size(); ip++)
    {
        if(!makeDiskState(props.at(ip), VInf, rho, states[ip], error)) return false;
    }
    return true;
}


propslip::FieldPoint propslip::inducedFlow(DiskState const &disk, Vector3d const &P)
{
    FieldPoint fp;
    Vector3d const downstream = disk.m_Axis * (-1.0);
    Vector3d const d = P - disk.m_Hub;
    double const s = d.dot(downstream);                 // m, distance downstream of the disk
    Vector3d const radial = d - downstream*s;           // m, from the axis to P
    double const r = radial.norm();

    double const Rs = tubeRadius(disk.m_a, disk.m_Vax, disk.m_R, s);
    if(r>Rs) return fp;                                 // outside the slipstream tube: no induced velocity (tube model)

    fp.m_bInside = true;
    double const R2 = disk.m_R*disk.m_R;

    // axial velocity, uniform across the section of the tube
    double const u = axialVelocity(disk.m_a, disk.m_Vax, disk.m_R, s);
    fp.m_V = downstream * u;

    // radial velocity from continuity with a uniform axial velocity: (1/r) d(r v_r)/dr = -du/ds  ->  v_r = -(r/2) du/ds
    double const duds = disk.m_a*disk.m_Vax*R2/std::pow(s*s+R2, 1.5);
    if(r>0.0) fp.m_V += radial * (-0.5*duds);

    if(s>0.0)
    {
        // behind the disk: total pressure jump and swirl
        fp.m_dH = disk.m_dH;

        // r v_theta is conserved along a streamline; the streamlines contract like the tube (radius ratio Rs/R)
        double const rHubLocal = disk.m_RHub*Rs/disk.m_R;
        if(r>rHubLocal && r>0.0)
        {
            Vector3d const er = radial/r;
            Vector3d const etheta = disk.m_Axis * er;    // right-handed about the thrust axis
            double const rDisk = r*disk.m_R/Rs;          // m, radius of this streamline at the disk
            double const core = disk.m_RCore>0.0 ? 1.0-std::exp(-rDisk*rDisk/(disk.m_RCore*disk.m_RCore)) : 1.0;
            fp.m_V += etheta * (double(disk.m_Rotation)*disk.m_K*core/r);
        }
    }
    return fp;
}


propslip::FieldPoint propslip::inducedFlow(std::vector<DiskState> const &disks, Vector3d const &P)
{
    FieldPoint sum;
    for(DiskState const &disk : disks)
    {
        FieldPoint const fp = inducedFlow(disk, P);
        sum.m_V += fp.m_V;
        sum.m_dH += fp.m_dH;
        sum.m_bInside = sum.m_bInside || fp.m_bInside;
    }
    return sum;
}


Vector3d propslip::thrustForce(std::vector<DiskState> const &disks)
{
    Vector3d F;
    for(DiskState const &disk : disks) F += disk.m_Axis * disk.m_T;
    return F;
}


Vector3d propslip::thrustMoment(std::vector<DiskState> const &disks, Vector3d const &CoG)
{
    Vector3d M;
    for(DiskState const &disk : disks)
    {
        M += (disk.m_Hub - CoG) * (disk.m_Axis * disk.m_T);
        M -= disk.m_Axis * (double(disk.m_Rotation)*disk.m_Q);
    }
    return M;
}


std::string propslip::summary(std::vector<PropDef> const &props, std::vector<DiskState> const &states)
{
    std::string str;
    for(size_t ip=0; ip<props.size() && ip<states.size(); ip++)
    {
        DiskState const &s = states.at(ip);
        str += std::format("{}: T = {:.4g} N, Q = {:.4g} N.m, V_axial = {:.4g} m/s, a = {:.4f}, far wake V/V_axial = {:.4f}, swirl r.v_theta = {:.4g} m2/s\n",
                           propLabel(props.at(ip)), s.m_T, s.m_Q, s.m_Vax, s.m_a, 1.0+2.0*s.m_a, s.m_K*double(s.m_Rotation));
    }
    return str;
}
