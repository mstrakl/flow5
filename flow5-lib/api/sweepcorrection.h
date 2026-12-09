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
 * Simple sweep theory for the 2D polar lookups of the strips (Axis fork, viscous extension "sweep").
 * Conventions (see meta/doc/viscous_extensions.md, section 1):
 *  - Lambda = local quarter-chord sweep of the strip, in the plane containing x and the spanwise direction, positive aft.
 *    |Lambda| is used in the corrections.
 *  - Streamwise chord c and streamwise Re. Normal section: Re_n = Re cos(L), Cl_n = Cl / cos^2(L),
 *    alpha_n = alpha_0n + (alpha - alpha_0) / cos(L); lift back-conversion Cl = Cl_n cos^2(L).
 *  - Profile drag and transition locations are taken from the normal section without scaling.
 */

#pragma once

#include <string>
#include <vector>

#include <fl5lib_global.h>
#include <vector3d.h>
#include <viscext.h>

class Surface;

namespace sweepcorrection
{
    /** below this |Lambda| the correction is skipped and the lookup is exactly the uncorrected one; in radians */
    constexpr double MIN_SWEEP_RAD = 1.0e-6;

    /** ASSUMPTION: |Lambda| is clamped to this value, simple sweep theory is not meaningful beyond; in degrees */
    constexpr double MAX_SWEEP_DEG = 60.0;

    /** The sweep correction of one strip */
    struct FL5LIB_EXPORT SweepSection
    {
        bool   m_bActive  = false;  /**< false: use the uncorrected lookup */
        bool   m_bClamped = false;  /**< |Lambda| was clamped to MAX_SWEEP_DEG */
        double m_Sweep_deg = 0.0;   /**< the signed sweep angle used, after clamping, positive aft, in degrees */
        double m_CosL = 1.0;        /**< cos(Lambda) */

        /** @returns the Reynolds number of the normal section */
        double normalRe(double Re) const;
        /** @returns the polar angle of the normal section, in degrees; alpha, alpha0 and alpha0n in degrees */
        double normalAlpha(double alpha_deg, double alpha0_deg, double alpha0Normal_deg) const;
        /** @returns the lift coefficient of the normal section */
        double normalCl(double Cl) const;
        /** @returns the lift coefficient of the swept strip, from the normal section's */
        double liftFromNormal(double ClNormal) const;
        /**
         * @returns the effective angle of attack from zero lift implied by a strip lift coefficient Cl, in degrees, using the swept
         * inviscid lift slope 2.pi.cos(L) (simple sweep theory); the corrected lookup is then the identity in the linear range
         */
        double angleFromLift_deg(double Cl) const;
        /** @returns the log message of a clamped sweep angle, empty if not clamped; rawSweep_deg is the unclamped value */
        std::string clampMessage(double rawSweep_deg) const;
    };

    /** @returns the correction for a strip of sweep angle sweep_deg (signed, positive aft); inactive if |Lambda|<MIN_SWEEP_RAD or not finite */
    FL5LIB_EXPORT SweepSection makeSection(double sweep_deg);

    /** stores the sweep angle, the normal Reynolds number and the SweepCorrected/Clamped flags of strip m in ext, which must be sized; Re is the streamwise Reynolds number */
    FL5LIB_EXPORT void fillStripExt(StripExt &ext, int m, SweepSection const &sec, double Re);

    /**
     * Quarter-chord sweep between the inboard and outboard c/4 points of a strip, in degrees, positive aft.
     * The spanwise direction is that of the segment projected on the y-z plane, so that dihedral is not counted as sweep.
     */
    FL5LIB_EXPORT double sweepBetween_deg(Vector3d const &c4Inboard, Vector3d const &c4Outboard);

    /** Quarter-chord sweep of strip k of a surface, from the c/4 points at the strip's two sides, in degrees, positive aft */
    FL5LIB_EXPORT double stripSweep_deg(Surface const &surf, int k);

    /**
     * Quarter-chord sweep at LLT station k, between its neighbouring stations (one-sided at the ends), degrees, positive aft.
     * @param y span position of the stations, in m, from +b/2 (k=0) to -b/2 (k=N); chord and offset (leading edge x) in m.
     * Stations 1..N-1 are valid.
     */
    FL5LIB_EXPORT double lltSweep_deg(std::vector<double> const &y, std::vector<double> const &chord, std::vector<double> const &offset, int k);
}
