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

#include <decambering.h>
#include <constants.h>


namespace
{
    /** relative pivot below which the Newton matrix is considered singular */
    constexpr double SINGULAR_PIVOT = 1.0e-14;

    struct Residual
    {
        std::vector<double> Cl, Cm, alphaEff, R; // R = [R_Cl; R_Cm]
        std::vector<int> clamped;
        double norm2 = 0.0;      // |R|_2
        double scaledMax = 0.0;  // max(|R_Cl|/TOL_CL, |R_Cm|/TOL_CM)
        double maxCl = 0.0, maxCm = 0.0;
        bool ok = false;
    };

    bool evaluate(decambering::Problem const &pb, std::vector<double> const &d1, std::vector<double> const &d2, Residual &res)
    {
        int const n = pb.nStrips;
        res.ok = false;
        if(!pb.eval3D(d1, d2, res.Cl, res.Cm)) return false;
        if(int(res.Cl.size())!=n || int(res.Cm.size())!=n) return false;
        res.alphaEff.assign(n, 0.0);
        res.R.assign(2*n, 0.0);
        res.clamped.assign(n, 0);
        res.norm2 = res.scaledMax = res.maxCl = res.maxCm = 0.0;
        for(int i=0; i<n; i++)
        {
            if(!std::isfinite(res.Cl[i]) || !std::isfinite(res.Cm[i])) return false;
            res.alphaEff[i] = decambering::effectiveAlpha_deg(pb.alpha0_deg[i], pb.liftSlope_perDeg[i], res.Cl[i], d1[i], d2[i]);
            decambering::Sample2D s = pb.lookup2D(i, res.alphaEff[i]);
            if(!std::isfinite(s.Cl) || !std::isfinite(s.Cm)) return false;
            res.clamped[i] = s.bClamped ? 1 : 0;
            res.R[i]   = res.Cl[i] - s.Cl;
            res.R[n+i] = res.Cm[i] - s.Cm;
            res.maxCl = std::max(res.maxCl, std::abs(res.R[i]));
            res.maxCm = std::max(res.maxCm, std::abs(res.R[n+i]));
            res.norm2 += res.R[i]*res.R[i] + res.R[n+i]*res.R[n+i];
        }
        res.norm2 = std::sqrt(res.norm2);
        res.scaledMax = std::max(res.maxCl/decambering::TOL_CL, res.maxCm/decambering::TOL_CM);
        res.ok = true;
        return true;
    }

    double weightedSum(std::vector<double> const &w, std::vector<double> const &v)
    {
        double s = 0.0;
        for(size_t i=0; i<w.size() && i<v.size(); i++) s += w[i]*v[i];
        return s;
    }

    void fillSolution(decambering::Problem const &pb, Residual const &res, std::vector<double> const &d1, std::vector<double> const &d2,
                      decambering::Solution &sol)
    {
        sol.d1_deg = d1;
        sol.d2_deg = d2;
        sol.Cl = res.Cl;
        sol.Cm = res.Cm;
        sol.alphaEff_deg = res.alphaEff;
        sol.clamped = res.clamped;
        sol.maxResCl = res.maxCl;
        sol.maxResCm = res.maxCm;
        sol.CLest = weightedSum(pb.clWeight, res.Cl);
        sol.CmEst = weightedSum(pb.cmWeightCl, res.Cl) + weightedSum(pb.cmWeightCm, res.Cm);
    }
}


double decambering::hingeTheta()
{
    return std::acos(1.0 - 2.0*HINGE_XC);
}


double decambering::dCl_dDelta2()
{
    double const th = hingeTheta();
    return 2.0*(PI - th + std::sin(th));
}


double decambering::dCm_dDelta2()
{
    double const th = hingeTheta();
    return -0.5*std::sin(th)*(1.0-std::cos(th));
}


std::string decambering::Problem::check() const
{
    if(nStrips<=0) return std::format("decambering: no strips (nStrips={:d})", nStrips);
    for(auto const *v : {&alpha0_deg, &liftSlope_perDeg, &alphaStall_deg, &clWeight, &cmWeightCl, &cmWeightCm})
    {
        if(int(v->size())!=nStrips) return std::format("decambering: a strip vector has {:d} values, expected {:d}", v->size(), nStrips);
    }
    for(int i=0; i<nStrips; i++)
    {
        if(!(liftSlope_perDeg[i]>0.0) || !std::isfinite(liftSlope_perDeg[i]))
            return std::format("decambering: strip {:d}: the lift slope is {:g}, expected a finite value > 0", i, liftSlope_perDeg[i]);
        if(!std::isfinite(alpha0_deg[i])) return std::format("decambering: strip {:d}: the zero-lift angle is not finite", i);
    }
    if(!eval3D || !lookup2D) return "decambering: the 3D evaluation or the 2D lookup function is not set";
    return std::string();
}


int decambering::Solution::nClamped() const
{
    return int(std::count(clamped.begin(), clamped.end(), 1));
}


double decambering::effectiveAlpha_deg(double alpha0_deg, double liftSlope_perDeg, double Cl3D, double d1_deg, double d2_deg)
{
    // lift of the decambering: 2 pi delta1 + dCl/d(delta2) delta2, converted with the 2D thin-airfoil slope 2 pi;
    // delta1 enters as the upstream virtual twist does (alpha_0 + Cl/(2pi) - gamma)
    return alpha0_deg + Cl3D/liftSlope_perDeg - d1_deg - dCl_dDelta2()/(2.0*PI)*d2_deg;
}


bool decambering::computeJacobian3D(Problem const &pb, std::vector<double> const &d1_deg, std::vector<double> const &d2_deg, Jacobian3D &J, std::string &error)
{
    int const n = pb.nStrips;
    J.n = 0;
    J.a.assign(size_t(2*n)*size_t(2*n), 0.0);
    std::vector<double> Cl0, Cm0, Cl, Cm;
    if(!pb.eval3D(d1_deg, d2_deg, Cl0, Cm0))
    {
        error = "decambering: the 3D solution failed for the Jacobian's base point";
        return false;
    }
    for(int j=0; j<2*n; j++)
    {
        std::vector<double> d1 = d1_deg, d2 = d2_deg;
        if(j<n) d1[j]   += FD_STEP_3D_DEG;
        else    d2[j-n] += FD_STEP_3D_DEG;
        if(!pb.eval3D(d1, d2, Cl, Cm))
        {
            error = std::format("decambering: the 3D solution failed for the Jacobian column {:d}", j);
            return false;
        }
        for(int i=0; i<n; i++)
        {
            J.a[size_t(i)*size_t(2*n)+size_t(j)]   = (Cl[i]-Cl0[i])/FD_STEP_3D_DEG;
            J.a[size_t(n+i)*size_t(2*n)+size_t(j)] = (Cm[i]-Cm0[i])/FD_STEP_3D_DEG;
        }
    }
    J.n = n;
    return true;
}


bool decambering::solveDense(std::vector<double> &A, std::vector<double> &b, int n)
{
    double amax = 0.0;
    for(double v : A) amax = std::max(amax, std::abs(v));
    if(!(amax>0.0) || !std::isfinite(amax)) return false;

    for(int k=0; k<n; k++)
    {
        int ipiv = k;
        double pmax = std::abs(A[size_t(k)*n+k]);
        for(int i=k+1; i<n; i++)
        {
            double v = std::abs(A[size_t(i)*n+k]);
            if(v>pmax) {pmax = v; ipiv = i;}
        }
        if(pmax<SINGULAR_PIVOT*amax) return false;
        if(ipiv!=k)
        {
            for(int j=0; j<n; j++) std::swap(A[size_t(k)*n+j], A[size_t(ipiv)*n+j]);
            std::swap(b[k], b[ipiv]);
        }
        for(int i=k+1; i<n; i++)
        {
            double f = A[size_t(i)*n+k]/A[size_t(k)*n+k];
            if(f==0.0) continue;
            for(int j=k; j<n; j++) A[size_t(i)*n+j] -= f*A[size_t(k)*n+j];
            b[i] -= f*b[k];
        }
    }
    for(int i=n-1; i>=0; i--)
    {
        double s = b[i];
        for(int j=i+1; j<n; j++) s -= A[size_t(i)*n+j]*b[j];
        b[i] = s/A[size_t(i)*n+i];
    }
    return true;
}


decambering::Solution decambering::solve(Problem const &pb, Jacobian3D const &J3D, std::vector<double> const &d1Start_deg,
                                         std::vector<double> const &d2Start_deg, std::string const &startName)
{
    Solution sol;
    sol.start = startName;
    int const n = pb.nStrips;
    int const N = 2*n;
    if(J3D.n!=n || int(d1Start_deg.size())!=n || int(d2Start_deg.size())!=n)
    {
        sol.failed = true;
        sol.message = "decambering: the Jacobian or the start guess does not match the number of strips";
        return sol;
    }

    double const k2 = dCl_dDelta2()/(2.0*PI); // d(alpha_eff)/d(delta2) = -k2, dimensionless

    std::vector<double> d1 = d1Start_deg, d2 = d2Start_deg;
    Residual res;
    if(!evaluate(pb, d1, d2, res))
    {
        sol.failed = true;
        sol.message = "decambering: the 3D solution or the 2D lookup failed at the start guess";
        return sol;
    }
    sol.residualHistory.push_back(res.scaledMax);

    std::vector<double> A(size_t(N)*size_t(N));
    std::vector<double> step(N);
    for(int it=0; it<MAX_NEWTON_ITER; it++)
    {
        if(res.scaledMax<1.0)
        {
            sol.converged = true;
            break;
        }

        // Newton matrix
        for(int i=0; i<n; i++)
        {
            double const a = res.alphaEff[i];
            Sample2D const sp = pb.lookup2D(i, a+FD_STEP_2D_DEG);
            Sample2D const sm = pb.lookup2D(i, a-FD_STEP_2D_DEG);
            double const sCl = (sp.Cl-sm.Cl)/(2.0*FD_STEP_2D_DEG); // per degree
            double const sCm = (sp.Cm-sm.Cm)/(2.0*FD_STEP_2D_DEG);
            for(int j=0; j<N; j++)
            {
                double dae = J3D.at(i, j)/pb.liftSlope_perDeg[i];
                if(j==i)   dae -= 1.0;
                if(j==n+i) dae -= k2;
                A[size_t(i)*N+j]     = J3D.at(i, j)   - sCl*dae;
                A[size_t(n+i)*N+j]   = J3D.at(n+i, j) - sCm*dae;
            }
        }
        for(int k=0; k<N; k++) step[k] = -res.R[k];
        if(!solveDense(A, step, N))
        {
            sol.failed = true;
            sol.message = std::format("decambering: singular Newton matrix at iteration {:d}", it+1);
            break;
        }

        // damping: limit the largest change
        double smax = 0.0;
        for(double s : step) smax = std::max(smax, std::abs(s));
        if(!std::isfinite(smax))
        {
            sol.failed = true;
            sol.message = std::format("decambering: non-finite Newton step at iteration {:d}", it+1);
            break;
        }
        if(smax>MAX_STEP_DEG) for(double &s : step) s *= MAX_STEP_DEG/smax;

        // backtracking line search on |R|_2
        double lambda = 1.0;
        Residual trial;
        std::vector<double> t1(n), t2(n);
        bool bAccepted = false;
        while(true)
        {
            for(int i=0; i<n; i++)
            {
                t1[i] = std::clamp(d1[i]+lambda*step[i],   -MAX_DECAMBER_DEG, MAX_DECAMBER_DEG);
                t2[i] = std::clamp(d2[i]+lambda*step[n+i], -MAX_DECAMBER_DEG, MAX_DECAMBER_DEG);
            }
            if(!evaluate(pb, t1, t2, trial))
            {
                sol.failed = true;
                sol.message = std::format("decambering: the 3D solution or the 2D lookup failed at iteration {:d}", it+1);
                break;
            }
            if(trial.norm2<=(1.0-ARMIJO_C*lambda)*res.norm2) {bAccepted = true; break;}
            if(lambda*0.5<MIN_LINE_SEARCH) break; // take the smallest step anyway
            lambda *= 0.5;
        }
        if(sol.failed) break;
        (void)bAccepted;
        d1 = t1;
        d2 = t2;
        res = trial;
        sol.iterations = it+1;
        sol.residualHistory.push_back(res.scaledMax);
    }
    if(!sol.failed && res.scaledMax<1.0) sol.converged = true;

    // leave the 3D state at the returned solution: the last evaluation was the accepted point, or the start
    fillSolution(pb, res, d1, d2, sol);
    if(!sol.converged && !sol.failed)
        sol.message = std::format("decambering: not converged after {:d} iterations, max |R_Cl|={:.2e}, max |R_Cm|={:.2e}",
                                  sol.iterations, sol.maxResCl, sol.maxResCm);
    return sol;
}


void decambering::startFrom2D(Problem const &pb, std::vector<double> const &Cl3D, bool bStalled, std::vector<double> &d1_deg, std::vector<double> &d2_deg)
{
    int const n = pb.nStrips;
    d1_deg.assign(n, 0.0);
    d2_deg.assign(n, 0.0);
    for(int i=0; i<n && i<int(Cl3D.size()); i++)
    {
        double a = effectiveAlpha_deg(pb.alpha0_deg[i], pb.liftSlope_perDeg[i], Cl3D[i], 0.0, 0.0);
        if(bStalled) a = std::max(a, pb.alphaStall_deg[i]+STALL_START_OFFSET_DEG);
        Sample2D s = pb.lookup2D(i, a);
        // full-chord rotation that brings the inviscid lift at a down (or up) to the 2D lift, 2D thin-airfoil slope
        double d = s.Cl/pb.liftSlope_perDeg[i] - (a-pb.alpha0_deg[i]);
        if(!std::isfinite(d)) d = 0.0;
        d1_deg[i] = std::clamp(d, -MAX_DECAMBER_DEG, MAX_DECAMBER_DEG);
    }
}


std::vector<int> decambering::distinctBranches(std::vector<Solution> const &sols)
{
    std::vector<int> idx;
    for(int k=0; k<int(sols.size()); k++)
    {
        if(!sols[k].converged) continue;
        bool bNew = true;
        for(int j : idx) if(std::abs(sols[j].CLest-sols[k].CLest)<=BRANCH_CL_TOL) {bNew = false; break;}
        if(bNew) idx.push_back(k);
    }
    return idx;
}
