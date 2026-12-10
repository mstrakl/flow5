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
 * Body boundary layer and drag (viscous extension item 9, Axis fork), opt-in via ViscExtOptions::m_bBodyBL.
 * Axisymmetric-equivalent model of a fuselage: Thwaites + Mangler (laminar), Michel transition, Head (turbulent),
 * Squire-Young drag at the tail, Hoerner base drag. All lengths in m, velocities in m/s, drag in N/q (= m^2).
 * Equations, conventions and assumptions: meta/doc/viscous_extensions.md, section 9.
 */

#pragma once

#include <string>
#include <vector>

#include <fl5lib_global.h>


/** A triangle of the fuselage surface mesh, in the global frame, with the pressure coefficient at its vertices (if known) */
struct FL5LIB_EXPORT BodyTriangle
{
    double x[3], y[3], z[3];    /**< vertex coordinates, in m */
    double cp[3];               /**< pressure coefficient at the vertices, dimensionless; ignored if no Cp is available */
};


/** Result of the body boundary layer computation for one operating point; stored with the operating point in the .fl5 fork block */
struct FL5LIB_EXPORT BodyBLResult
{
    bool   m_bValid = false;         /**< true if the computation ran and the values below are usable */
    bool   m_bEdgeVelocityFromCp = false;  /**< true if Ue/V came from the panel Cp, false if Ue = V was used */
    bool   m_bUeFallback = false;    /**< true if panel Cp was available but judged unreliable, so Ue = V was used */
    bool   m_bTransition = false;    /**< true if the boundary layer became turbulent on the body */
    bool   m_bLaminarSep = false;    /**< true if the transition was triggered by laminar separation */
    bool   m_bForcedTransition = false;  /**< true if the transition was imposed by the user */
    bool   m_bTurbulentSep = false;  /**< true if Head's shape factor exceeded the separation limit before the tail */
    bool   m_bBluntBase = false;     /**< true if a base drag was added */

    double m_Length_m = 0.0;         /**< body length, in m */
    double m_XTrOverL = -1.0;        /**< transition location x/L, -1 if the flow stays laminar */
    double m_XSepOverL = -1.0;       /**< turbulent separation location x/L, -1 if none */

    double m_DragOverQ_m2 = 0.0;     /**< total body drag D/q (friction + form + base), in m^2 */
    double m_FrictionOverQ_m2 = 0.0; /**< friction drag D/q integrated from the skin friction, in m^2; diagnostic */
    double m_BaseOverQ_m2 = 0.0;     /**< base drag D/q, in m^2 */
    double m_WettedArea_m2 = 0.0;    /**< 2 pi int r ds of the equivalent body, in m^2 */
    double m_FlatPlateOverQ_m2 = 0.0;/**< fuselage drag D/q of the flat-plate model that the body boundary layer replaced, in m^2; set by the caller */

    double m_rTail_m = 0.0;          /**< radius at the tail station where the Squire-Young formula is applied, in m */
    double m_ThetaTail_m = 0.0;      /**< momentum thickness there, in m */
    double m_HTail = 0.0;            /**< shape factor there */
    double m_UeTailOverV = 0.0;      /**< edge velocity there, divided by V */

    std::vector<double> m_x_m;       /**< station positions along the axis, in m */
    std::vector<double> m_r_m;       /**< radius of the equivalent body, in m */
    std::vector<double> m_UeOverV;   /**< edge velocity ratio, dimensionless */
    std::vector<double> m_Theta_m;   /**< momentum thickness, in m */
    std::vector<double> m_H;         /**< shape factor */
    std::vector<double> m_Cf;        /**< skin friction coefficient based on the local edge velocity */

    std::string m_Log;               /**< multi-line log: path taken, transition, separation, Cf at a few stations, warnings */
};


/** Cross-section properties of a body sliced normal to the x axis */
struct FL5LIB_EXPORT BodySections
{
    std::vector<double> m_x_m;           /**< slice positions, in m */
    std::vector<double> m_Perimeter_m;   /**< perimeter of the slice, in m */
    std::vector<double> m_Area_m2;       /**< area of the slice, in m^2 (fan from the centroid: exact for star-shaped sections) */
    std::vector<double> m_Cp;            /**< perimeter-weighted mean Cp, dimensionless; valid only if m_bHasCp */
    bool m_bHasCp = false;
    double m_xMin_m = 0.0;               /**< nose position, in m */
    double m_xMax_m = 0.0;               /**< tail position, in m */
};


namespace BodyBL
{
    constexpr int    N_SLICES = 100;                 /**< number of cross-sections used along the body */
    constexpr double TAIL_RADIUS_FRACTION = 0.05;    /**< tail station = last station with r >= this fraction of the maximum radius; a body ending above it has a blunt base */
    constexpr double H_TURB_START = 1.4;             /**< ASSUMPTION: shape factor at the start of the turbulent boundary layer */
    constexpr double H_SEP_TURB = 2.4;               /**< shape factor at which Head's turbulent boundary layer is taken as separated (ASSUMPTION: typical 2.4 to 2.8) */
    constexpr double LAMBDA_SEP = -0.09;             /**< Thwaites parameter at laminar separation (White, Viscous Fluid Flow, sect. 4.6) */
    constexpr double MAX_UE_OVER_V = 1.5;            /**< ASSUMPTION: ceiling of Ue/V from panel Cp; potential flow on a streamlined body stays below ~1.3 (sphere: 1.5) */
    constexpr double UE_FALLBACK_FRACTION = 0.10;    /**< ASSUMPTION: if more than this fraction of the stations exceeds MAX_UE_OVER_V, the panel Cp is judged unreliable (wing wake, junction) and Ue = V is used */
    constexpr double CD_BASE_MAX = 0.3;              /**< ASSUMPTION: upper limit of the base drag coefficient, based on base area */

    /**
     * Slices a closed triangulated surface by planes x = const.
     * @param tris the surface triangles
     * @param nSlices number of slices (cosine-spaced, excluding the two tips)
     * @param bUseCp true to average the vertex Cp over each slice
     * @param secs the sections
     * @returns false if the mesh is empty or has zero length; secs is then empty.
     */
    FL5LIB_EXPORT bool sliceBody(std::vector<BodyTriangle> const &tris, int nSlices, bool bUseCp, BodySections &secs);

    /**
     * Boundary layer and drag of an axisymmetric body.
     * @param x_m  station positions, strictly increasing, in m; the first station is the nose (r may be 0)
     * @param r_m  radius at each station, in m
     * @param UeOverV edge velocity at each station divided by the free stream velocity, dimensionless; the first value is taken as 0 if r_m[0] is 0
     * @param V_ms free stream speed, in m/s
     * @param nu_m2s kinematic viscosity, in m^2/s
     * @param xtrForcedOverL forced transition at x/L if in (0,1], Michel's criterion if 0
     * @param res the result; res.m_Log tells what ran
     * @returns false (with a message in res.m_Log) if the input is invalid
     */
    FL5LIB_EXPORT bool solve(std::vector<double> const &x_m, std::vector<double> const &r_m, std::vector<double> const &UeOverV,
                             double V_ms, double nu_m2s, double xtrForcedOverL, BodyBLResult &res);

    /**
     * Full chain from a triangulated fuselage surface: slice, equivalent radius from the perimeter (r = P/2pi),
     * Ue/V = sqrt(1-Cp), solve.
     * @param bHasCp true if the triangles carry the panel Cp; otherwise Ue = V
     */
    FL5LIB_EXPORT bool solveFromMesh(std::vector<BodyTriangle> const &tris, bool bHasCp, double V_ms, double nu_m2s,
                                     double xtrForcedOverL, BodyBLResult &res);

    /** Thwaites' correlations (White, Viscous Fluid Flow, 3rd ed., sect. 4.6): shape factor and shear function of lambda */
    FL5LIB_EXPORT double thwaitesH(double lambda);
    FL5LIB_EXPORT double thwaitesL(double lambda);
    /** Head's entrainment shape factor H1(H), its inverse, and the entrainment function F(H1) */
    FL5LIB_EXPORT double headH1(double H);
    FL5LIB_EXPORT double headHofH1(double H1);
    FL5LIB_EXPORT double headF(double H1);
    /** Ludwieg-Tillmann skin friction coefficient, based on the edge velocity */
    FL5LIB_EXPORT double ludwiegTillmannCf(double H, double Retheta);
}
