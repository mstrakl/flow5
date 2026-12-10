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
 * NeuralFoil polar surrogate (viscous extensions, item 13): C++ inference of NeuralFoil v0.3
 * (P. D. Sharpe, R. J. Hansman, "NeuralFoil: an airfoil aerodynamics analysis tool using physics-informed machine
 * learning", arXiv 2503.16323; https://github.com/peterdsharpe/NeuralFoil, MIT licence, weights in
 * objects2d/analysis2d/neuralfoil_weights.cpp) and of AeroSandbox's CST (Kulfan) least-squares fit.
 * The network is a surrogate of XFoil: its results inherit XFoil's assumptions and biases, they are not a
 * correction of XFoil. See meta/doc/viscous_extensions.md, section "13 Polar surrogate (fallback)".
 *
 * Conventions: angles in degrees, positive nose up; Reynolds number based on the chord; Cm about the quarter chord
 * of the input coordinates, positive nose up; transition positions x/c from the leading edge.
 * Thread safety: all functions are pure (constant weights, no state) and can be called from several threads.
 */

#pragma once

#include <array>
#include <string>
#include <vector>

#include <fl5lib_global.h>

class Foil;

namespace neuralfoil
{
    constexpr int s_NWeights = 8; /**< CST weights per side expected by the network */

    /** NeuralFoil's "analysis_confidence" below which a surrogate result is refused (dimensionless, 0..1).
     *  ASSUMPTION: 0.5, the midpoint of the sigmoid output; not a value given by the NeuralFoil authors. */
    constexpr double s_ConfidenceMin = 0.5;

    /** largest |Cl_surrogate(alpha) - Cl_requested| accepted by solveCl, dimensionless.
     *  ASSUMPTION: 1e-3, below the network's own Cl error (MAE 0.02 for the "medium" model, NeuralFoil README). */
    constexpr double s_ClTolerance = 1.0e-3;

    /** Kulfan (CST with leading edge modification) parameters of a normalised foil, chord 1, AeroSandbox convention */
    struct FL5LIB_EXPORT Kulfan
    {
        std::array<double, s_NWeights> upper{};  /**< upper side weights, leading to trailing edge */
        std::array<double, s_NWeights> lower{};  /**< lower side weights, leading to trailing edge */
        double leWeight = 0.0;                   /**< leading edge modification weight */
        double teThickness = 0.0;                /**< trailing edge thickness, fraction of the chord, >= 0 */
    };

    /** result of the CST fit of a foil's coordinates, with the normalisation applied before the fit */
    struct FL5LIB_EXPORT FoilFit
    {
        bool bValid = false;        /**< false if the coordinates could not be fitted; see error */
        std::string error;          /**< why the fit failed: what was expected and what was found */
        Kulfan kulfan;
        int nPoints = 0;            /**< number of coordinate points fitted */
        double rmsResidual = 0.0;   /**< RMS of y_fit - y over the points, fraction of the chord */
        double maxResidual = 0.0;   /**< largest |y_fit - y|, fraction of the chord */
        int nClampedX = 0;          /**< points with x/c < 0 after normalisation, taken as x/c = 0 in the fit (NaN in AeroSandbox) */

        // normalisation of AeroSandbox Airfoil.normalize(): leading edge to (0,0), trailing edge to (1,0)
        double deltaAlpha_deg = 0.0;    /**< rotation applied to the foil, degrees, counter-clockwise positive */
        double scale = 1.0;             /**< scale factor applied, 1/chord */
        double xTranslation = 0.0;      /**< translation applied to the leading edge point, x, chord units of the input */
        double yTranslation = 0.0;      /**< same, y */
    };

    /** surrogate results of one operating point */
    struct FL5LIB_EXPORT Aero
    {
        double confidence = 0.0;    /**< NeuralFoil's analysis_confidence, 0 (none) to 1 (high) */
        double Cl = 0.0;
        double Cd = 0.0;
        double Cm = 0.0;            /**< about the quarter chord, positive nose up */
        double xTrTop = 1.0;        /**< top side transition, x/c in [0,1] */
        double xTrBot = 1.0;        /**< bottom side transition, x/c in [0,1] */
        bool isFinite() const;
    };

    /** result of solveCl */
    struct FL5LIB_EXPORT ClSolution
    {
        bool bFound = false;        /**< true if an angle was found with |Cl - Cl_requested| <= s_ClTolerance */
        double alpha_deg = 0.0;     /**< angle of attack of the solution, degrees */
        Aero aero;                  /**< surrogate results at alpha_deg */
        std::string message;        /**< why no solution was found */
    };

    /** the name of the NeuralFoil model compiled in, e.g. "medium" */
    FL5LIB_EXPORT char const *modelName();

    /**
     * Fits 8+8 CST weights, the leading edge modification weight and the trailing edge thickness to foil coordinates,
     * as AeroSandbox's Airfoil.normalize() followed by get_kulfan_parameters(method="least_squares").
     * @param x, y the coordinates in Selig order: upper side trailing edge, leading edge, lower side trailing edge
     */
    FL5LIB_EXPORT FoilFit fitCoordinates(std::vector<double> const &x, std::vector<double> const &y);

    /** fitCoordinates on the foil's current nodes, i.e. with the flap and repanelling applied */
    FL5LIB_EXPORT FoilFit fitFoil(Foil const &foil);

    /**
     * NeuralFoil's get_aero_from_kulfan_parameters (symmetry-fused network evaluation) for a normalised foil.
     * @param alpha_deg angle of attack, degrees
     * @param Re chord Reynolds number, > 0
     * @param nCrit XFoil's critical amplification factor
     * @param xTrTop, xTrBot forced transition x/c; 1 = free transition
     */
    FL5LIB_EXPORT Aero evaluateKulfan(Kulfan const &k, double alpha_deg, double Re, double nCrit, double xTrTop, double xTrBot);

    /** NeuralFoil's get_aero_from_airfoil: evaluateKulfan with the normalisation of the fit undone on alpha, Re and Cm */
    FL5LIB_EXPORT Aero evaluate(FoilFit const &fit, double alpha_deg, double Re, double nCrit, double xTrTop, double xTrBot);

    /**
     * The angle of attack where the surrogate's Cl equals Cl, on the attached-flow branch: of the crossings with
     * dCl/dalpha > 0 on a 0.5 degree grid from -20 to 25 degrees, the one nearest the zero-lift angle, refined by bisection.
     * No solution if Cl is outside the surrogate's Cl range (e.g. above its Clmax).
     */
    FL5LIB_EXPORT ClSolution solveCl(FoilFit const &fit, double Cl, double Re, double nCrit, double xTrTop, double xTrBot);
}
