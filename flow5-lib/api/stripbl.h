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
 * Boundary layer of one strip, read from a converged XFoil on-the-fly calculation (viscous extensions, item 4).
 * See meta/doc/viscous_extensions.md, section "4 BL visualisation".
 */

#pragma once

#include <vector>

#include <fl5lib_global.h>

class XFoil;


/**
 * The boundary layer of one strip, on the foil's surface from the stagnation point to the trailing edge; wake excluded.
 * Positions x are fractions of the foil's chord, measured along the chord line from the leading edge, as XFoil's
 * transition positions. Lengths are fractions of the chord. Velocities are fractions of the free stream velocity.
 * Cf is the skin friction coefficient based on the free stream dynamic pressure, tau_wall/(1/2 rho Qinf^2), as XFoil
 * plots it; Cf<0 is reversed flow. The arrays of one side have the same size and are ordered from the stagnation point
 * to the trailing edge.
 * Positions which do not exist (no separation, no reattachment) are -1.
 */
struct FL5LIB_EXPORT StripBL
{
    bool bCaptured = false;             /**< true if the arrays and summaries were filled from a converged XFoil point */

    std::vector<double> xTop, cfTop, hTop, dstarTop, thetaTop, ueTop;   /**< top side: x/c, Cf, H=dstar/theta, dstar/c, theta/c, Ue/Qinf */
    std::vector<double> xBot, cfBot, hBot, dstarBot, thetaBot, ueBot;   /**< bottom side, same quantities */

    double xTrTop = -1.0, xTrBot = -1.0;    /**< transition positions x/c, XFoil's xoctr */
    double xSepTop = -1.0, xReatTop = -1.0; /**< top side laminar separation and reattachment positions x/c, -1 if none */
    double xSepBot = -1.0, xReatBot = -1.0; /**< bottom side, same */
    double thetaTE = -1.0;              /**< momentum thickness at the trailing edge, top + bottom, divided by the chord */
    double hTE = -1.0;                  /**< shape factor at the trailing edge, (dstar_top+dstar_bot)/(theta_top+theta_bot) */

    /** the length x/c of the top side laminar separation bubble, or -1 if there is no closed bubble */
    double bubbleLengthTop() const {return (xSepTop>=0.0 && xReatTop>=0.0) ? xReatTop-xSepTop : -1.0;}
    /** the length x/c of the bottom side laminar separation bubble, or -1 if there is no closed bubble */
    double bubbleLengthBot() const {return (xSepBot>=0.0 && xReatBot>=0.0) ? xReatBot-xSepBot : -1.0;}
};


namespace stripbl
{
    /**
     * Reads the boundary layer of the converged point of an XFoil instance.
     * @param xfoil the instance, after a converged viscous calculation (lvisc && lvconv)
     * @return the boundary layer with bCaptured=true, or a StripBL with bCaptured=false if the instance
     * has no converged viscous solution or if its data is not finite
     */
    FL5LIB_EXPORT StripBL fromXFoil(XFoil const &xfoil);

    /**
     * Finds the laminar separation and reattachment positions of one side from the arrays x and Cf.
     * Laminar separation: the first crossing of Cf from positive to negative at a station upstream of or at the
     * transition station, i.e. the first station with x >= xTr. Reattachment: the next crossing from negative to
     * positive, anywhere downstream (a bubble usually reattaches turbulent). Crossings are interpolated linearly in x.
     * @param x positions x/c, ordered from the stagnation point to the trailing edge
     * @param cf skin friction coefficients at x, same size
     * @param xTr transition position x/c
     * @param xSep set to the separation position x/c, or -1 if none
     * @param xReat set to the reattachment position x/c, or -1 if none (no separation, or no reattachment before the TE)
     */
    FL5LIB_EXPORT void findBubble(std::vector<double> const &x, std::vector<double> const &cf, double xTr, double &xSep, double &xReat);

    /**
     * The BL of a strip between two foils. The arrays are those of the nearer foil (tau<0.5: foil A), because
     * the two foils' x grids differ and interpolating them would create artificial profiles. The scalar summaries
     * are interpolated linearly in tau, as the strip's drag and transitions are; a separation or reattachment
     * position that exists for only one of the two foils is taken from the nearer foil.
     * @param a the BL of foil A
     * @param b the BL of foil B
     * @param tau the strip's relative position between A (0) and B (1)
     * @return the blended BL; bCaptured is false unless both a and b are captured
     */
    FL5LIB_EXPORT StripBL blend(StripBL const &a, StripBL const &b, double tau);
}
