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

/*
 * Port of NeuralFoil v0.3 (neuralfoil/main.py, get_aero_from_kulfan_parameters and get_aero_from_airfoil) and of
 * AeroSandbox 4.2 (Airfoil.normalize, airfoil_families.get_kulfan_parameters, method "least_squares").
 * Both are MIT-licensed, Copyright (c) Peter Sharpe. The equations follow the Python code line by line; the
 * comments give the Python names.
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>

#include <foil.h>
#include <neuralfoil.h>

#include "neuralfoil_model.h"


namespace
{
    // degrees to radians with the full double precision of pi, as numpy's sind/cosd/degrees;
    // flow5's PI constant (constants.h) is rounded to 15 digits and would break the comparison with NeuralFoil
    constexpr double DEGTORAD = std::numbers::pi/180.0;

    constexpr double N1 = 0.5;              // CST class function exponents, conventional airfoil (AeroSandbox defaults)
    constexpr double N2 = 1.0;
    constexpr int    NUNKNOWNS = 2*neuralfoil::s_NWeights+2;  // lower, upper, LE weight, TE thickness
    constexpr int    MINPOINTS = 2*NUNKNOWNS;                 // fewer points: the fit is not meaningful

    // Cl solver: alpha grid, degrees. ASSUMPTION: [-20, 25] covers the attached branch of any foil fitted here
    constexpr double ALPHAMIN_DEG  = -20.0;
    constexpr double ALPHAMAX_DEG  =  25.0;
    constexpr double ALPHASTEP_DEG =   0.5;
    constexpr int    BISECTIONS    =  60;   // interval 0.5 deg / 2^60: far below double resolution of alpha

    // input/output scalings of NeuralFoil main.py
    constexpr double TETHICKNESS_SCALE = 50.0;  // TE_thickness * 50
    constexpr double LNRE_CENTRE = 12.5;        // (ln Re - 12.5)/3.5
    constexpr double LNRE_SCALE  = 3.5;
    constexpr double NCRIT_CENTRE = 9.0;        // (n_crit - 9)/4.5
    constexpr double NCRIT_SCALE  = 4.5;

    double binomial(int n, int k)
    {
        double c = 1.0;
        for(int i=1; i<=k; i++) c = c*double(n-k+i)/double(i);
        return c;
    }

    double swish(double x) {return x/(1.0+std::exp(-x));}                  // aerosandbox.numpy.swish, beta=1
    double sigmoid(double x) {return 0.5*(1.0+std::tanh(x/2.0));}          // neuralfoil main.py _sigmoid

    /**
     * Least squares solution of A x = b by Householder QR; A is m x n, row-major, m >= n, full column rank.
     * @returns false if A is rank deficient (a zero pivot)
     */
    bool leastSquares(std::vector<double> A, int m, int n, std::vector<double> b, std::vector<double> &x)
    {
        for(int j=0; j<n; j++)
        {
            double norm = 0.0;
            for(int i=j; i<m; i++) norm += A[i*n+j]*A[i*n+j];
            norm = std::sqrt(norm);
            if(norm<=0.0) return false;
            double const alpha = A[j*n+j]>0.0 ? -norm : norm;
            std::vector<double> v(m-j);
            for(int i=j; i<m; i++) v[i-j] = A[i*n+j];
            v[0] -= alpha;
            double vnorm2 = 0.0;
            for(double vi : v) vnorm2 += vi*vi;
            if(vnorm2<=0.0) continue;
            for(int c=j; c<n; c++)
            {
                double s = 0.0;
                for(int i=j; i<m; i++) s += v[i-j]*A[i*n+c];
                s = 2.0*s/vnorm2;
                for(int i=j; i<m; i++) A[i*n+c] -= s*v[i-j];
            }
            double s = 0.0;
            for(int i=j; i<m; i++) s += v[i-j]*b[i];
            s = 2.0*s/vnorm2;
            for(int i=j; i<m; i++) b[i] -= s*v[i-j];
        }
        x.assign(n, 0.0);
        for(int j=n-1; j>=0; j--)
        {
            double s = b[j];
            for(int c=j+1; c<n; c++) s -= A[j*n+c]*x[c];
            if(A[j*n+j]==0.0) return false;
            x[j] = s/A[j*n+j];
        }
        return true;
    }

    /** the 25 scaled inputs of NeuralFoil main.py, input_rows */
    std::array<double, neuralfoil::model::s_NInputs> scaledInputs(neuralfoil::Kulfan const &k, double alpha_deg, double Re,
                                                                  double nCrit, double xTrTop, double xTrBot)
    {
        std::array<double, neuralfoil::model::s_NInputs> x{};
        for(int i=0; i<neuralfoil::s_NWeights; i++)
        {
            x[i]   = k.upper[i];
            x[8+i] = k.lower[i];
        }
        double const a = alpha_deg*DEGTORAD;
        double const cosa = std::cos(a);
        x[16] = k.leWeight;
        x[17] = k.teThickness*TETHICKNESS_SCALE;
        x[18] = std::sin(2.0*a);
        x[19] = cosa;
        x[20] = 1.0-cosa*cosa;
        x[21] = (std::log(Re)-LNRE_CENTRE)/LNRE_SCALE;
        x[22] = (nCrit-NCRIT_CENTRE)/NCRIT_SCALE;
        x[23] = xTrTop;
        x[24] = xTrBot;
        return x;
    }

    /** the first 6 outputs of the network (confidence logit, CL, CD, CM, Top_Xtr, Bot_Xtr in the latent space),
     *  with the Mahalanobis penalty on the confidence logit; main.py net(x) and the following line */
    std::array<double, 6> network(std::array<double, neuralfoil::model::s_NInputs> const &in)
    {
        using namespace neuralfoil::model;
        std::vector<double> x(in.begin(), in.end()), y;
        int const nl = nLayers();
        for(int l=0; l<nl; l++)
        {
            Layer const &L = layer(l);
            bool const bLast = l==nl-1;
            int const nOut = bLast ? 6 : L.nOut;    // only the first 6 outputs are used
            y.assign(nOut, 0.0);
            for(int r=0; r<nOut; r++)
            {
                double s = 0.0;
                for(int c=0; c<L.nIn; c++) s += double(L.W[r*L.nIn+c])*x[c];
                s += double(L.b[r]);
                y[r] = bLast ? s : swish(s);
            }
            x.swap(y);
        }

        // squared Mahalanobis distance from the training data, main.py _squared_mahalanobis_distance
        float const *mean = meanInputsScaled();
        float const *icov = invCovInputsScaled();
        std::array<double, s_NInputs> d{};
        for(int i=0; i<s_NInputs; i++) d[i] = in[i]-double(mean[i]);
        double dist2 = 0.0;
        for(int j=0; j<s_NInputs; j++)
        {
            double v = 0.0;
            for(int i=0; i<s_NInputs; i++) v += d[i]*double(icov[i*s_NInputs+j]);
            dist2 += v*d[j];
        }

        std::array<double, 6> out{};
        for(int i=0; i<6; i++) out[i] = x[i];
        out[0] -= dist2/(2.0*s_NInputs);
        return out;
    }
}


bool neuralfoil::Aero::isFinite() const
{
    return std::isfinite(confidence) && std::isfinite(Cl) && std::isfinite(Cd) && std::isfinite(Cm)
        && std::isfinite(xTrTop) && std::isfinite(xTrBot);
}


char const *neuralfoil::modelName()
{
    return model::modelName();
}


neuralfoil::FoilFit neuralfoil::fitCoordinates(std::vector<double> const &xin, std::vector<double> const &yin)
{
    FoilFit fit;
    int const n = int(xin.size());
    if(n!=int(yin.size()))
    {
        fit.error = std::format("CST fit: {:d} x and {:d} y coordinates; expected the same number", n, int(yin.size()));
        return fit;
    }
    if(n<MINPOINTS)
    {
        fit.error = std::format("CST fit: {:d} points; expected at least {:d}", n, MINPOINTS);
        return fit;
    }
    for(int i=0; i<n; i++)
    {
        if(!std::isfinite(xin[i]) || !std::isfinite(yin[i]))
        {
            fit.error = std::format("CST fit: point {:d} is NaN or infinite", i);
            return fit;
        }
    }

    // Airfoil.normalize(): step 1, LE = point farthest from the TE midpoint, translated to (0,0)
    double xte = (xin.front()+xin.back())/2.0;
    double yte = (yin.front()+yin.back())/2.0;
    int ile = 0;
    double dmax = -1.0;
    for(int i=0; i<n; i++)
    {
        double const d = std::sqrt((xin[i]-xte)*(xin[i]-xte) + (yin[i]-yte)*(yin[i]-yte));
        if(d>dmax) {dmax = d; ile = i;}   // first maximum, as np.argmax
    }
    if(dmax<=0.0)
    {
        fit.error = "CST fit: zero chord (all points at the trailing edge)";
        return fit;
    }
    fit.xTranslation = -xin[ile];
    fit.yTranslation = -yin[ile];
    fit.scale = 1.0/dmax;
    std::vector<double> x(n), y(n);
    for(int i=0; i<n; i++)
    {
        // step 2: scale to chord 1
        x[i] = (xin[i]+fit.xTranslation)*fit.scale;
        y[i] = (yin[i]+fit.yTranslation)*fit.scale;
    }
    // step 3: rotate about the LE so that the TE midpoint is on the x axis
    xte = (x.front()+x.back())/2.0;
    yte = (y.front()+y.back())/2.0;
    double const rot = -std::atan2(yte, xte);
    fit.deltaAlpha_deg = rot/DEGTORAD;
    double const c = std::cos(rot), s = std::sin(rot);
    for(int i=0; i<n; i++)
    {
        double const xr = c*x[i] - s*y[i];
        double const yr = s*x[i] + c*y[i];
        x[i] = xr;
        y[i] = yr;
    }

    // get_kulfan_parameters, least squares: the LE for the upper/lower split is the point of smallest x
    int ilex = int(std::min_element(x.begin(), x.end())-x.begin());
    if(ilex==0 || ilex==n-1)
    {
        fit.error = std::format("CST fit: the leading edge (smallest x) is point {:d} of {:d}; expected Selig order "
                                "(upper side from the trailing edge, then the lower side)", ilex, n);
        return fit;
    }

    int const nw = s_NWeights;
    int const N = nw-1;
    std::vector<double> A(size_t(n)*NUNKNOWNS, 0.0);
    for(int i=0; i<n; i++)
    {
        double xi = x[i];
        if(xi<0.0)
        {
            xi = 0.0;   // x^0.5 is NaN in AeroSandbox; reported in nClampedX
            fit.nClampedX++;
        }
        bool const bUpper = i<=ilex;
        double const C = std::pow(xi, N1)*std::pow(1.0-xi, N2);
        double *row = A.data()+size_t(i)*NUNKNOWNS;
        for(int k=0; k<nw; k++)
        {
            double const S = binomial(N, k)*std::pow(xi, k)*std::pow(1.0-xi, N-k);
            row[(bUpper ? nw : 0) + k] = C*S;
        }
        row[2*nw]   = xi*std::pow(std::max(1.0-xi, 0.0), nw+0.5);  // leading edge modification
        row[2*nw+1] = bUpper ? xi/2.0 : -xi/2.0;                    // trailing edge thickness
    }

    std::vector<double> sol;
    if(!leastSquares(A, n, NUNKNOWNS, y, sol))
    {
        fit.error = "CST fit: the least squares matrix is rank deficient";
        return fit;
    }
    if(sol[NUNKNOWNS-1]<0.0)
    {
        // negative TE thickness: solved again with TE thickness = 0, as AeroSandbox
        std::vector<double> A2(size_t(n)*(NUNKNOWNS-1));
        for(int i=0; i<n; i++)
            for(int j=0; j<NUNKNOWNS-1; j++) A2[size_t(i)*(NUNKNOWNS-1)+j] = A[size_t(i)*NUNKNOWNS+j];
        if(!leastSquares(A2, n, NUNKNOWNS-1, y, sol))
        {
            fit.error = "CST fit: the least squares matrix is rank deficient";
            return fit;
        }
        sol.push_back(0.0);
    }

    for(int k=0; k<nw; k++)
    {
        fit.kulfan.lower[k] = sol[k];
        fit.kulfan.upper[k] = sol[nw+k];
    }
    fit.kulfan.leWeight    = sol[2*nw];
    fit.kulfan.teThickness = sol[2*nw+1];

    double sum2 = 0.0;
    for(int i=0; i<n; i++)
    {
        double yf = 0.0;
        for(int j=0; j<NUNKNOWNS; j++) yf += A[size_t(i)*NUNKNOWNS+j]*sol[j];
        double const r = yf-y[i];
        sum2 += r*r;
        fit.maxResidual = std::max(fit.maxResidual, std::abs(r));
    }
    fit.rmsResidual = std::sqrt(sum2/n);
    fit.nPoints = n;
    for(double w : sol)
    {
        if(!std::isfinite(w))
        {
            fit.error = "CST fit: NaN or infinite weight";
            return fit;
        }
    }
    fit.bValid = true;
    return fit;
}


neuralfoil::FoilFit neuralfoil::fitFoil(Foil const &foil)
{
    std::vector<double> x(foil.nNodes()), y(foil.nNodes());
    for(int i=0; i<foil.nNodes(); i++)
    {
        x[i] = foil.x(i);
        y[i] = foil.y(i);
    }
    return fitCoordinates(x, y);
}


neuralfoil::Aero neuralfoil::evaluateKulfan(Kulfan const &k, double alpha_deg, double Re, double nCrit, double xTrTop, double xTrBot)
{
    std::array<double, model::s_NInputs> const x = scaledInputs(k, alpha_deg, Re, nCrit, xTrTop, xTrBot);
    std::array<double, 6> const y = network(x);

    // symmetry embedding: the flipped foil at -alpha, main.py x_flipped
    std::array<double, model::s_NInputs> xf = x;
    for(int i=0; i<8; i++)
    {
        xf[i]   = -x[8+i];
        xf[8+i] = -x[i];
    }
    xf[16] = -x[16];
    xf[18] = -x[18];
    xf[23] = x[24];
    xf[24] = x[23];
    std::array<double, 6> const yf = network(xf);

    // unflip and average, main.py y_unflipped and y_fused
    std::array<double, 6> fused{};
    fused[0] = (y[0] + yf[0])/2.0;
    fused[1] = (y[1] - yf[1])/2.0;
    fused[2] = (y[2] + yf[2])/2.0;
    fused[3] = (y[3] - yf[3])/2.0;
    fused[4] = (y[4] + yf[5])/2.0;
    fused[5] = (y[5] + yf[4])/2.0;

    Aero a;
    a.confidence = sigmoid(fused[0]);
    a.Cl = fused[1]/2.0;
    a.Cd = std::exp((fused[2]-2.0)*2.0);
    a.Cm = fused[3]/20.0;
    a.xTrTop = std::clamp(fused[4], 0.0, 1.0);
    a.xTrBot = std::clamp(fused[5], 0.0, 1.0);
    return a;
}


neuralfoil::Aero neuralfoil::evaluate(FoilFit const &fit, double alpha_deg, double Re, double nCrit, double xTrTop, double xTrBot)
{
    Aero a = evaluateKulfan(fit.kulfan, alpha_deg+fit.deltaAlpha_deg, Re/fit.scale, nCrit, xTrTop, xTrBot);

    // moment transfer from the normalised foil's quarter chord to the input's, main.py get_aero_from_airfoil
    double const xqc = -fit.xTranslation + 0.25*(1.0/fit.scale*std::cos(fit.deltaAlpha_deg*DEGTORAD)) - 0.25;
    double const yqc = -fit.yTranslation + 0.25*(1.0/fit.scale*std::sin(-fit.deltaAlpha_deg*DEGTORAD));
    a.Cm += -a.Cl*xqc + a.Cd*yqc;
    return a;
}


neuralfoil::ClSolution neuralfoil::solveCl(FoilFit const &fit, double Cl, double Re, double nCrit, double xTrTop, double xTrBot)
{
    ClSolution res;
    if(!fit.bValid)
    {
        res.message = "no valid CST fit: " + fit.error;
        return res;
    }
    if(!std::isfinite(Cl) || !std::isfinite(Re) || Re<=0.0)
    {
        res.message = std::format("invalid input Cl={}, Re={}; expected finite values and Re>0", Cl, Re);
        return res;
    }

    int const n = int(std::round((ALPHAMAX_DEG-ALPHAMIN_DEG)/ALPHASTEP_DEG))+1;
    std::vector<double> alpha(n), cl(n);
    for(int i=0; i<n; i++)
    {
        alpha[i] = ALPHAMIN_DEG + i*ALPHASTEP_DEG;
        cl[i] = evaluate(fit, alpha[i], Re, nCrit, xTrTop, xTrBot).Cl;
    }

    // zero-lift angle on the attached branch: the rising zero crossing nearest alpha = 0
    double alpha0 = 0.0;
    double best = 1.0e300;
    for(int i=0; i<n-1; i++)
    {
        if(cl[i+1]>cl[i] && cl[i]<=0.0 && cl[i+1]>=0.0)
        {
            double const a = alpha[i] - cl[i]*(alpha[i+1]-alpha[i])/(cl[i+1]-cl[i]);
            if(std::abs(a)<best) {best = std::abs(a); alpha0 = a;}
        }
    }

    // the rising crossing of Cl nearest the zero-lift angle
    int ibest = -1;
    best = 1.0e300;
    for(int i=0; i<n-1; i++)
    {
        if(cl[i+1]>cl[i] && (cl[i]-Cl)*(cl[i+1]-Cl)<=0.0)
        {
            double const d = std::abs(0.5*(alpha[i]+alpha[i+1]) - alpha0);
            if(d<best) {best = d; ibest = i;}
        }
    }
    if(ibest<0)
    {
        double const clmin = *std::min_element(cl.begin(), cl.end());
        double const clmax = *std::max_element(cl.begin(), cl.end());
        res.message = std::format("Cl={:.4f} not reached by the surrogate between alpha={:g} and {:g} deg (Cl range {:.4f} to {:.4f})",
                                  Cl, ALPHAMIN_DEG, ALPHAMAX_DEG, clmin, clmax);
        return res;
    }

    double a0 = alpha[ibest], a1 = alpha[ibest+1];
    for(int it=0; it<BISECTIONS; it++)
    {
        double const am = 0.5*(a0+a1);
        double const cm = evaluate(fit, am, Re, nCrit, xTrTop, xTrBot).Cl;
        if(cm<Cl) a0 = am; else a1 = am;
    }
    res.alpha_deg = 0.5*(a0+a1);
    res.aero = evaluate(fit, res.alpha_deg, Re, nCrit, xTrTop, xTrBot);
    if(!res.aero.isFinite())
    {
        res.message = std::format("NaN or infinite surrogate result at alpha={:.3f} deg", res.alpha_deg);
        return res;
    }
    if(std::abs(res.aero.Cl-Cl)>s_ClTolerance)
    {
        res.message = std::format("Cl check failed: surrogate Cl={:.5f} at alpha={:.3f} deg, requested {:.5f}", res.aero.Cl, res.alpha_deg, Cl);
        return res;
    }
    res.bFound = true;
    return res;
}
