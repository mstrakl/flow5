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
 * Static aeroelastic twist and bending of wings (viscous extension item 15, Axis fork), opt-in via
 * ViscExtOptions::m_bAeroelastic. Linear cantilever beam along the wing's planform span coordinate |y| (m), clamped at the
 * wing root, free at the tip: St-Venant torsion d/dy(GJ dtheta/dy) = -m(y) and Euler-Bernoulli bending EI w'' = M_b(y).
 *
 * Conventions (meta/doc/viscous_extensions.md, section 15):
 *  - y: the planform span coordinate of the strips (SpanDistribs::m_StripPos), |y| measured from the wing root, in m;
 *  - theta: elastic twist about the elastic axis, positive nose up (leading edge up), in rad in this module, deg in StripExt;
 *  - torsion moment: about the elastic axis, positive nose up, same sign as flow5's Cm (body axes x aft, y right, z up: +My);
 *  - force and deflection w: normal to the planform, positive up (lift direction), in N and m.
 * All stiffnesses in N.m^2. No Qt: the JSON input is read by flow5-io-lib (elasticio.h).
 */

#pragma once

#include <string>
#include <vector>

#include <fl5lib_global.h>


/** The stiffness of one wing: elastic axis and GJ(|y|), EI(|y|) tables; linear interpolation between the rows */
struct FL5LIB_EXPORT WingStiffness
{
    public:
        /** @returns false with a message if the tables are empty, of different sizes, not increasing in y, or not > 0 */
        bool check(std::string &error) const;

        /** the torsional stiffness at |y| = y_m, in N.m^2; linear interpolation, constant beyond the first and last rows */
        double GJ(double y_m) const {return interpolate(m_GJ_Nm2, y_m);}
        /** the bending stiffness at |y| = y_m, in N.m^2; linear interpolation, constant beyond the first and last rows */
        double EI(double y_m) const {return interpolate(m_EI_Nm2, y_m);}

        /** the largest y_m of the table, in m */
        double yMax() const {return m_y_m.empty() ? 0.0 : m_y_m.back();}

        bool operator==(WingStiffness const &other) const = default;

    private:
        double interpolate(std::vector<double> const &values, double y_m) const;

    public:
        static constexpr double s_DefaultXEA = 0.35; /**< ASSUMPTION: default elastic axis at 35 % of the chord, typical of a spar-box wing; not owner-verified */

        std::string m_WingName;          /**< the name of the wing in the plane, case sensitive */
        double m_xEA_c = s_DefaultXEA;   /**< chordwise position of the elastic axis, fraction of the local chord from the leading edge */
        std::vector<double> m_y_m;       /**< |y| from the wing root along the planform, in m, increasing */
        std::vector<double> m_GJ_Nm2;    /**< torsional stiffness, in N.m^2 */
        std::vector<double> m_EI_Nm2;    /**< bending stiffness (flapwise), in N.m^2 */
};


/** The structural input of the aeroelastic option: one entry per wing; wings not listed are rigid */
struct FL5LIB_EXPORT ElasticModel
{
    public:
        bool isEmpty() const {return m_Wings.empty();}
        /** @returns the stiffness of the wing of that name, or nullptr */
        WingStiffness const *wing(std::string const &name) const;
        /** @returns false with a message if a wing entry is invalid or two entries have the same name */
        bool check(std::string &error) const;

        bool operator==(ElasticModel const &other) const = default;

    public:
        std::string m_FilePath;              /**< the JSON file it was read from, for the logs; empty if built in code */
        std::vector<WingStiffness> m_Wings;
};


/** The aeroelastic summary of an operating point; stored with it in the .fl5 fork block */
struct FL5LIB_EXPORT AeroelasticResult
{
    bool m_bValid = false;         /**< true if the aeroelastic option ran for this point */
    bool m_bConverged = false;     /**< true if the coupling loop converged; unconverged points are not stored */
    int m_nIter = 0;               /**< the number of coupling iterations */
    double m_MaxDelta_deg = 0.0;   /**< the last largest twist change between two iterations, in deg */
    std::vector<std::string> m_WingNames; /**< the elastic wings */
    std::vector<double> m_TipTwist_deg;   /**< elastic twist at the y>0 tip (y<0 for one-sided wings) of each elastic wing, deg, nose up > 0 */
    std::vector<double> m_TipDefl_m;      /**< bending deflection at that tip, m, up > 0 */
    std::string m_Log;             /**< the convergence history */
};


namespace wingbeam
{
    /** The loads of the strips of one half wing, ordered from the root to the tip */
    struct HalfSpanLoads
    {
        std::vector<double> yc_m;       /**< |y| of the strip centres, m, increasing */
        std::vector<double> dy_m;       /**< strip widths along the span, m, > 0 */
        std::vector<double> torque_Nm;  /**< torsion moment of the strip about the elastic axis, N.m, nose up > 0 */
        std::vector<double> force_N;    /**< force of the strip normal to the planform, N, up > 0 */
    };

    /** The deflections at the strip centres of one half wing and at its tip */
    struct HalfSpanDeflection
    {
        std::vector<double> theta_rad;  /**< elastic twist at the strip centres, rad, nose up > 0 */
        std::vector<double> w_m;        /**< bending deflection at the strip centres, m, up > 0 */
        std::vector<double> slope_rad;  /**< bending slope dw/dy at the strip centres, rad */
        double tipTheta_rad = 0.0;      /**< twist at the tip edge of the last strip, rad */
        double tipW_m = 0.0;            /**< deflection at the tip edge of the last strip, m */
    };

    /** integration sub-steps per strip; even, so that the strip centre is a node; trapezoidal error O((dy/16)^2) on the slope and w */
    constexpr int s_nSubSteps = 16;

    /**
     * Torsion moment of a strip about the elastic axis, N.m, nose up > 0:
     *     M = q S c (Cl (xEA/c - 1/4) + Cm_c/4)
     * with the lift acting at the quarter chord and Cm_c/4 the strip's pitching moment coefficient about c/4 (SpanDistribs::m_CmC4,
     * normalized by the strip's chord and area, nose up > 0). The lift ahead of the elastic axis (xEA > c/4) twists nose up.
     * @param q_Pa dynamic pressure, Pa; @param area_m2 strip area, m^2; @param chord_m strip chord, m
     */
    FL5LIB_EXPORT double stripTorque_Nm(double q_Pa, double area_m2, double chord_m, double Cl, double CmC4, double xEA_c);

    /**
     * Solves the cantilever beam of one half wing clamped at the inner edge of the first strip, free at the tip edge of the last.
     * The loads are uniform over each strip. Torque T(y) = int_y^tip m, theta = int_root^y T/GJ (trapezoidal: exact for a
     * piecewise linear T/GJ); shear V(y) = int_y^tip f and M_b = int_y^tip V (exact), slope = int M_b/EI, w = int slope
     * (trapezoidal, s_nSubSteps per strip). Gaps between strips are unloaded beam segments.
     * @returns false with a message if the input is inconsistent or a result is not finite
     */
    FL5LIB_EXPORT bool solveHalfSpan(WingStiffness const &stiff, HalfSpanLoads const &loads, HalfSpanDeflection &defl, std::string &error);
}
