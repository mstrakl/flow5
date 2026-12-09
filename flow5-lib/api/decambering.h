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
 * Two-mode decambering with a Newton solver (Axis fork, viscous extension "decamber=1").
 * See meta/doc/viscous_extensions.md, section 2.
 *
 * Model (after Mukherjee & Gopalarathnam, J. Aircraft 43(3), 2006; ASSUMPTION: the paper was not accessible
 * when this was written, the model below is the standard two-mode form, see the doc):
 *  - each strip i has two decambering angles, in degrees:
 *      delta1 = rotation of the full chord (the upstream virtual twist), positive nose up = more lift;
 *      delta2 = rotation of the aft part of the chord, x/c > HINGE_XC, as a plain flap, positive trailing edge down = more lift.
 *  - thin-airfoil theory for a flap hinged at x_h/c (Katz & Plotkin, Low-Speed Aerodynamics, 2nd ed., sec. 5.4 "flapped airfoil";
 *    Abbott & von Doenhoff, Theory of Wing Sections, sec. 8.4), theta_h = acos(1 - 2 x_h/c):
 *      dCl/d(delta1) = 2 pi,   dCm_c4/d(delta1) = 0
 *      dCl/d(delta2) = 2 (pi - theta_h + sin theta_h)
 *      dCm_c4/d(delta2) = -1/2 sin theta_h (1 - cos theta_h)        (per radian, Cm nose up positive)
 *  - effective angle of the strip, as the upstream virtual twist loop (planetask.cpp updateVirtualTwist):
 *      alpha_eff = alpha_0 + Cl_3D/a - delta1 - (dCl/d(delta2))/(2 pi) delta2,
 *    a = inviscid lift slope of the strip (2 pi per radian, 2 pi cos(Lambda) with the sweep correction): the 3D strip
 *    lift less the lift of the decambering, converted to an angle from zero lift.
 *  - residuals: R_Cl = Cl_3D - Cl_2D(alpha_eff, Re), R_Cm = Cm_3D - Cm_2D(alpha_eff, Re), Cm about the strip's c/4.
 * The 3D strip coefficients are those of the panel/VLM solution with the decambered boundary conditions.
 */

#pragma once

#include <functional>
#include <string>
#include <vector>

#include <fl5lib_global.h>

namespace decambering
{
    /** ASSUMPTION: hinge of the aft (flap-like) decambering mode, fraction of the chord (item spec; papers not verified) */
    constexpr double HINGE_XC = 0.8;

    /** perturbation of the decambering angles for the finite-difference 3D Jacobian, in degrees; the 3D response is nearly linear in delta */
    constexpr double FD_STEP_3D_DEG = 1.0;
    /** half step of the central differences on the 2D polar mesh, in degrees; of the order of a polar's alpha spacing */
    constexpr double FD_STEP_2D_DEG = 0.25;
    /** maximum number of Newton iterations for one start guess */
    constexpr int    MAX_NEWTON_ITER = 40;
    /** convergence: max |R_Cl| over the strips, dimensionless; well below the accuracy of a polar mesh */
    constexpr double TOL_CL = 1.0e-4;
    /** convergence: max |R_Cm| over the strips, dimensionless */
    constexpr double TOL_CM = 1.0e-4;
    /** largest change of a decambering angle in one Newton step, in degrees (damping) */
    constexpr double MAX_STEP_DEG = 5.0;
    /** smallest line search factor; below it the step is taken anyway, to leave a kink of the piecewise linear polar mesh */
    constexpr double MIN_LINE_SEARCH = 1.0/16.0;
    /** sufficient decrease of the residual norm in the line search (Armijo constant) */
    constexpr double ARMIJO_C = 1.0e-4;
    /** bound on the decambering angles, in degrees; beyond, the thin-airfoil linearisation is meaningless */
    constexpr double MAX_DECAMBER_DEG = 45.0;
    /** two converged solutions are distinct branches if their strip-integrated CL differ by more than this, dimensionless */
    constexpr double BRANCH_CL_TOL = 1.0e-3;
    /** the "stalled" start guess places each strip at least this far beyond its 2D stall angle, in degrees */
    constexpr double STALL_START_OFFSET_DEG = 2.0;

    /** @returns theta_h = acos(1 - 2 HINGE_XC), in radians */
    FL5LIB_EXPORT double hingeTheta();
    /** @returns dCl/d(delta2) of thin-airfoil flap theory, per radian */
    FL5LIB_EXPORT double dCl_dDelta2();
    /** @returns dCm_c4/d(delta2) of thin-airfoil flap theory, per radian, nose up positive */
    FL5LIB_EXPORT double dCm_dDelta2();

    /** a 2D polar lookup of one strip */
    struct FL5LIB_EXPORT Sample2D
    {
        double Cl = 0.0;
        double Cm = 0.0;           /**< about c/4, nose up positive */
        bool bClamped = false;     /**< Re or alpha outside the polar mesh: the value is that of the mesh's envelope */
    };

    /** The problem: the strips, their 2D data and the 3D solution as a function of the decambering angles */
    struct FL5LIB_EXPORT Problem
    {
        int nStrips = 0;
        std::vector<double> alpha0_deg;       /**< zero-lift angle of each strip's 2D polar, in degrees */
        std::vector<double> liftSlope_perDeg; /**< inviscid lift slope used to convert the strip Cl into alpha_eff, per degree */
        std::vector<double> alphaStall_deg;   /**< positive 2D stall angle of each strip, in degrees; for the "stalled" start guess only */
        std::vector<double> clWeight;         /**< CL estimate = sum clWeight_i Cl_i (S_i/Sref) */
        std::vector<double> cmWeightCl;       /**< Cm estimate = sum cmWeightCl_i Cl_i + cmWeightCm_i Cm_i */
        std::vector<double> cmWeightCm;

        /** evaluates the 3D strip Cl and Cm_c4 for the decambering angles (degrees); false on failure */
        std::function<bool(std::vector<double> const &d1_deg, std::vector<double> const &d2_deg, std::vector<double> &Cl, std::vector<double> &Cm)> eval3D;
        /** the 2D polar values of strip m at the streamwise effective angle alpha_deg */
        std::function<Sample2D(int m, double alpha_deg)> lookup2D;

        /** @returns an empty string if the vectors have the size nStrips and the functions are set, else what is wrong */
        std::string check() const;
    };

    /** d[Cl_3D; Cm_3D]/d[delta1; delta2], 2n x 2n, row-major, per degree */
    struct FL5LIB_EXPORT Jacobian3D
    {
        int n = 0;
        std::vector<double> a;
        bool isEmpty() const {return n==0;}
        double at(int row, int col) const {return a[size_t(row)*size_t(2*n)+size_t(col)];}
    };

    /** one Newton solve */
    struct FL5LIB_EXPORT Solution
    {
        std::string start;                  /**< name of the start guess */
        std::vector<double> d1_deg, d2_deg; /**< the decambering angles, degrees */
        std::vector<double> Cl, Cm;         /**< 3D strip coefficients at the solution */
        std::vector<double> alphaEff_deg;   /**< effective angle of each strip, degrees */
        std::vector<int>    clamped;        /**< 1 if the 2D lookup of the strip was clamped */
        std::vector<double> residualHistory;/**< max(|R_Cl|/TOL_CL, |R_Cm|/TOL_CM) at the start and after each iteration; < 1 = converged */
        double CLest = 0.0;                 /**< strip-integrated CL estimate, see Problem::clWeight */
        double CmEst = 0.0;                 /**< strip-integrated Cm estimate about the CoG, see Problem::cmWeightCl */
        double maxResCl = 0.0, maxResCm = 0.0;
        int  iterations = 0;
        bool converged = false;
        bool failed = false;                /**< the 3D evaluation failed or the Newton matrix was singular */
        std::string message;
        int nClamped() const;
    };

    /** the effective angle of a strip, degrees; see the file comment */
    FL5LIB_EXPORT double effectiveAlpha_deg(double alpha0_deg, double liftSlope_perDeg, double Cl3D, double d1_deg, double d2_deg);

    /** builds the 3D Jacobian by forward differences of eval3D about (d1, d2): 2n+1 evaluations */
    FL5LIB_EXPORT bool computeJacobian3D(Problem const &pb, std::vector<double> const &d1_deg, std::vector<double> const &d2_deg, Jacobian3D &J, std::string &error);

    /**
     * Newton solve from a start guess, with the 2D sensitivities from the polar mesh and the fixed 3D Jacobian J3D:
     * J = J3D - [dCl2D/dalpha; dCm2D/dalpha] d(alpha_eff)/d(delta); residuals evaluated with the full 3D solution.
     * Step limited to MAX_STEP_DEG, backtracking line search on |R|_2.
     * On return the last eval3D call was made at the returned solution.
     */
    FL5LIB_EXPORT Solution solve(Problem const &pb, Jacobian3D const &J3D, std::vector<double> const &d1Start_deg, std::vector<double> const &d2Start_deg,
                                 std::string const &startName);

    /**
     * Start guesses from the 2D polars, given the strip Cl of the undecambered (attached) 3D solution, delta2 = 0:
     * bStalled=false: delta1 so that the strip's 2D Cl at its attached effective angle is matched ("2D");
     * bStalled=true: the same, at max(alpha_eff, alpha_stall + STALL_START_OFFSET_DEG) ("stalled").
     */
    FL5LIB_EXPORT void startFrom2D(Problem const &pb, std::vector<double> const &Cl3D, bool bStalled, std::vector<double> &d1_deg, std::vector<double> &d2_deg);

    /** @returns the indexes of the converged solutions that are distinct branches (CL differs by > BRANCH_CL_TOL from the ones before) */
    FL5LIB_EXPORT std::vector<int> distinctBranches(std::vector<Solution> const &sols);

    /** solves a dense n x n system A x = b, A row-major, by Gaussian elimination with partial pivoting; b is replaced by x; false if singular */
    FL5LIB_EXPORT bool solveDense(std::vector<double> &A, std::vector<double> &b, int n);

    /** one start guess of an operating point, for the reports */
    struct FL5LIB_EXPORT BranchReport
    {
        std::string start;
        double CL = 0.0;        /**< strip-integrated estimate */
        double Cm = 0.0;        /**< strip-integrated estimate */
        bool converged = false;
        bool distinct = false;  /**< converged and distinct from the branches listed before */
        int iterations = 0;
    };

    /** the decambering result of one operating point */
    struct FL5LIB_EXPORT PointReport
    {
        double opp = 0.0;                   /**< the operating point's variable (alpha or control value) */
        std::vector<BranchReport> branches; /**< one per start guess */
        int stored = -1;                    /**< index in branches of the stored solution, -1 if none */
        bool startDependent = false;        /**< more than one distinct converged branch */
        std::vector<double> residualHistory;/**< of the stored branch */
        int nClamped = 0;                   /**< strips with a clamped 2D lookup in the stored branch */
    };
}
