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
 * Viscous wake of the main wing at the tail (item 5 of the viscous extensions, Axis fork).
 * See meta/doc/viscous_extensions.md, section "5 Tail wake", for the model, the equations and the assumptions.
 */

#pragma once

#include <string>
#include <vector>

#include <fl5lib_global.h>
#include <aeroforces.h>
#include <spandistribs.h>
#include <vector3d.h>

class PlaneXfl;
class WingXfl;


namespace tailwake
{
    // ---- 2D far-wake model (pure functions; lengths in one common unit, velocities as ratios to the free stream) ----

    /** Squire-Young far-field relation in its momentum form: theta_inf = Cd_p * c / 2 (per unit span), in the unit of c */
    FL5LIB_EXPORT double momentumThickness(double Cd_p, double chord);

    /** Standard deviation sigma of the Gaussian wake deficit at the distance dx downstream of the trailing edge, in the unit of theta */
    FL5LIB_EXPORT double wakeSigma(double theta, double dx);

    /**
     * Peak velocity deficit u_d/V on the wake centreline for the momentum thickness theta and the standard deviation sigma;
     * solves the momentum integral of the Gaussian profile exactly (quadratic in the amplitude).
     * Limited to 1/sqrt(2), the largest amplitude the integral can reach; bLimited is set when the limit applies.
     */
    FL5LIB_EXPORT double peakDeficit(double theta, double sigma, bool *bLimited=nullptr);

    /** Velocity deficit u_d/V at the distance dz normal to the wake centreline and dx downstream of the trailing edge */
    FL5LIB_EXPORT double deficit(double theta, double dx, double dz);

    /** Dynamic pressure ratio q/q_inf = (1 - u_d/V)^2 for the deficit ratio u_d/V */
    FL5LIB_EXPORT double etaFromDeficit(double ud_over_V);

    // ---- on the plane ----

    /** For tests only: when > 0, compute() sets this value on every elevator strip instead of the wake model. Not thread safe. */
    FL5LIB_EXPORT void setForcedEta(double eta);

    /**
     * Computes eta_t on the strips of the elevators of a plane from the profile drag of the main wings (their SpanDistribs::m_PCd
     * must be filled). Sets SpanDistribs::m_Ext.m_EtaT on every wing (1 where there is no deficit, fins included).
     * @param sd the span distributions of the wings, in the order of the wings of the plane
     * @param log lines for the task log
     * @returns false (and a message in log) if eta_t could not be computed
     */
    FL5LIB_EXPORT bool compute(PlaneXfl const &plane, double alpha_deg, double beta_deg, double QInf,
                               std::vector<SpanDistribs> &sd, std::string &log);

    /**
     * Applies eta_t (SpanDistribs::m_Ext.m_EtaT) to the elevator strips: scales the pressure and viscous forces and moments of
     * the strips in the sums, and the strip results. Post-hoc: the circulation is not re-solved.
     * Needs SpanDistribs::m_Ext.m_PanelForce etc. filled by the strip computation.
     * @param partAF the AeroForces of the wings, indexed like the wings
     * @param Fff,Mi the plane's far-field force and pressure moment, in the axes of the task (N/q, N.m/q)
     * @param polarCoG the CoG of the polar, used by WingXfl::computeViscousForces for the viscous moment
     * @returns false (and a message in log) if the strip forces are missing
     */
    FL5LIB_EXPORT bool apply(PlaneXfl const &plane, double alpha_deg, double beta_deg, bool bGeomAxes, bool bType6,
                             Vector3d const &polarCoG, std::vector<SpanDistribs> &sd,
                             AeroForces &AF, std::vector<AeroForces> &partAF, Vector3d &Fff, Vector3d &Mi, std::string &log);

    /** @returns the strip-area weighted mean of eta_t over the elevator strips, NaN if eta_t was not computed */
    FL5LIB_EXPORT double meanTailEta(WingXfl const &wing, SpanDistribs const &sd);
}
