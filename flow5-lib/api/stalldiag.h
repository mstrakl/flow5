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
 * Stall-mode diagnostics (viscous extension, item 6): cheap, output-only indicators computed from the strip results
 * of a viscous analysis. They never feed back into the forces or moments. See meta/doc/viscous_extensions.md.
 */

#pragma once

#include <string>
#include <vector>

#include <fl5lib_global.h>
#include <viscext.h>

class Foil;
class SpanDistribs;

namespace StallDiag
{
    /** finite difference step of the 2D lift slope on the polar mesh, in degrees; ASSUMPTION: 0.5 deg resolves the polar's alpha spacing (typically 0.5 to 1 deg) without noise */
    constexpr double s_dAlphaStep_deg = 0.5;

    /** a strip is flagged StallMargin if Clmax_2D - Cl_strip is below this value; dimensionless; ASSUMPTION: engineering threshold, not from a reference */
    constexpr double s_ClMarginThreshold = 0.1;

    /** number of midpoint intervals of the camber line integral over theta in [0, pi] */
    constexpr int s_NThetaIntervals = 400;

    /** the bits of StripExt::m_Flags owned by the stall diagnostics */
    constexpr int s_FlagMask = StripExt::Clamped | StripExt::StallCell | StripExt::LEStall | StripExt::StallMargin;

    /**
     * (1/pi) integral_0^pi (dz/dx)(theta) dtheta of a camber line, in radians, with x = c/2 (1-cos theta); thin airfoil theory.
     * dz/dx is the slope of the foil's base mid camber line (Foil::camberSlope, piecewise linear), the chord is normalised to 1.
     * @returns 0 if the foil is null or has no camber line.
     */
    FL5LIB_EXPORT double camberIntegral_rad(Foil const *pFoil);

    /** same for a function dz/dx(x), x in [0,1]; used for the unit tests */
    FL5LIB_EXPORT double camberIntegral_rad(double (*slope)(double x));

    /**
     * Thin airfoil Fourier coefficient A1 = (2/pi) integral_0^pi (dz/dx)(theta) cos(theta) dtheta of the foil's base mid camber line
     * (dimensionless, chord normalised to 1); 0 if the foil is null or has no camber line.
     */
    FL5LIB_EXPORT double camberA1(Foil const *pFoil);

    /** same for a function dz/dx(x), x in [0,1]; used for the unit tests */
    FL5LIB_EXPORT double camberA1(double (*slope)(double x));

    /**
     * Leading edge suction parameter = thin airfoil Fourier coefficient A0, blended between the two foils with tau.
     * Thin airfoil theory: Cl = 2 pi (A0 + A1/2), hence A0 = Cl/(2 pi) - A1/2, with the 3D strip Cl and the camber line only:
     * independent of any polar derived zero lift angle. (Equivalent to A0 = alpha - (1/pi) integral (dz/dx) dtheta, alpha from the chord line.)
     * Ref.: Ramesh et al., J. Fluid Mech. 751 (2014); Katz and Plotkin, Low-Speed Aerodynamics, thin airfoil theory.
     * @param Cl the strip's lift coefficient, dimensionless
     */
    FL5LIB_EXPORT double lesp(Foil const *pFoilA, Foil const *pFoilB, double tau, double Cl);

    /**
     * Slope dCl/dalpha, in 1/degree, of the 2D polar mesh at (Re, alpha), by central finite difference of step s_dAlphaStep_deg.
     * At the edge of the polar's alpha range a one-sided difference is used and bClamped is set; outside the range, or outside
     * the Re range of the mesh, bClamped is set too (slope 0 outside the alpha range, as the lookup holds Cl constant there).
     * @param bValid false if the mesh has no data for the foils
     */
    FL5LIB_EXPORT double clAlphaSlope2D(Foil const *pFoilA, Foil const *pFoilB, double Re, double alpha_deg, double tau, bool &bClamped, bool &bValid);

    /**
     * Maximum Cl of the polar mesh at Re (maximum of Cl over each polar, interpolated linearly in Re between the two polars
     * enclosing it, the first or last polar outside the range), blended between the two foils with tau.
     * @param bOutRe true if Re is outside the Re range of the mesh
     * @param bValid false if the mesh has no data for the foils
     */
    FL5LIB_EXPORT double clMax2D(Foil const *pFoilA, Foil const *pFoilB, double Re, double tau, bool &bOutRe, bool &bValid);

    /** sizes sd.m_Ext for the diagnostics (keeps the other extensions' data if it has the right size) and clears the diagnostics' own flag bits */
    FL5LIB_EXPORT void prepare(SpanDistribs &sd);

    /** summary of the stall diagnostics of an operating point, all wings */
    struct FL5LIB_EXPORT Summary
    {
        int nStrips = 0;
        int nClamped = 0;
        int nStallCell = 0;
        int nLEStall = 0;
        int nStallMargin = 0;
        int nAny = 0;                   /**< strips with StallCell, LEStall or StallMargin */
        double fracStallCell = 0.0;     /**< fraction of the strip area, 0 to 1 */
        double fracLEStall = 0.0;
        double fracStallMargin = 0.0;
        double fracAny = 0.0;
        int firstWing = -1;             /**< wing index and strip index of the flagged strip with the lowest |y|; -1 if none */
        int firstStrip = -1;
        double firstY_m = 0.0;
        int firstFlags = 0;
        bool bValid = false;            /**< false if no wing has diagnostics */
    };

    /** @param sds the span distributions of the wings of an operating point */
    FL5LIB_EXPORT Summary summarize(std::vector<SpanDistribs const*> const &sds);

    /** one-line description for the task log */
    FL5LIB_EXPORT std::string summaryText(Summary const &s);
}
