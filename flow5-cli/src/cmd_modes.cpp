/****************************************************************************

    flow5 application
    Copyright (C) 2025 André Deperrois 
    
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


*****************************************************************************/



/**
 * "modes": the eigenvalues, modes, stability derivatives and state matrices of the T7 (stability) operating points of a project.
 * Nothing is computed: the values are those stored in the project by the GUI or by "run-polar".
 *
 * Conventions (meta/doc/T7_stability_and_control.md sections 1 and 5.3; PlaneOpp, planeopp.h; PlaneOpp::buildStateMatrices()):
 *  - stability axes at the trimmed level-flight state (theta0 = alpha0), SI units, angles in radians in the state vector;
 *  - longitudinal state (u, w, q, theta), lateral state (v, p, r, phi); u, w, v in m/s, q, p, r in rad/s, theta, phi in rad;
 *  - eigenvalue lambda = sigma + i.omega in 1/s and rad/s; sigma < 0 decays: time to half amplitude ln2/|sigma|;
 *  - flow5's own identification of the modes (EigenValues::computeModes(), eigenvalues.h): the short period is the longitudinal
 *    complex pair of higher frequency and the phugoid the other pair; the Dutch roll is the lateral complex pair, the roll mode
 *    the most negative real lateral root and the spiral the real lateral root closest to zero. Roots that are not identified
 *    that way (a phugoid split in two real roots, for instance) are left unlabelled, not forced into a mode.
 *  - natural frequency and damping ratio as objects::modeProperties(): omega_n = |lambda|, zeta = -sigma/|lambda| for a complex
 *    pair; a real root has neither (null).
 */

#include <algorithm>
#include <cmath>

#include <QFileInfo>
#include <QJsonArray>

#include <api/constants.h>
#include <api/eigenvalues.h>
#include <api/objects3d.h>
#include <api/objects_global.h>
#include <api/plane.h>
#include <api/planeopp.h>
#include <api/planepolar.h>

#include "cli_common.h"

namespace
{
    constexpr double CTRL_MATCH_TOL = 1.e-3;      /**< control values closer than this are one operating point: Objects3d::insertPlaneOpp(), objects3d.cpp:171 */
    constexpr double LN2 = 0.693147180559945;     /**< ln 2, for the time to half or double amplitude */
    constexpr double PAIR_MATCH_TOL = 1.e-6;      /**< relative tolerance to find a pair representative of EigenValues::splitRoots() among the eigenvalues */
    constexpr int    N_STATES = 4;                /**< states of each of the longitudinal and lateral models */
    constexpr int    N_EIGEN_PER_MODEL = 4;       /**< eigenvalues of each model, PlaneOpp::m_EigenValue holds 4 longitudinal then 4 lateral */

    constexpr char UNITS_TEXT[] = "SI: eigenvalues 1/s (real) and rad/s (imaginary), frequencies Hz and rad/s, times s; state vector u, w, v in m/s, q, p, r in rad/s, theta, phi in rad";
    constexpr char CONVENTIONS_TEXT[] =
        "Stability axes about the trimmed level-flight state (meta/doc/T7_stability_and_control.md). Longitudinal state (u, w, q, theta), lateral state (v, p, r, phi). "
        "Modes identified as flow5 does (EigenValues::computeModes): short period = longitudinal complex pair of higher frequency, phugoid = the other pair, "
        "Dutch roll = lateral complex pair, roll = most negative real lateral root, spiral = real lateral root closest to zero; other roots are unlabelled. "
        "omega_n = |lambda| and zeta = -Re(lambda)/|lambda| for complex roots, null for real roots. Eigenvectors as stored by flow5 (scale and phase arbitrary).";
    constexpr char DERIVATIVES_NOTE[] =
        "Dimensional derivatives in stability axes, SI; units follow PlaneOpp::buildStateMatrices(): forces N per (m/s) or per (rad/s), moments N.m per (m/s) or per (rad/s) "
        "(ASSUMPTION: derivatives w.r.t. angular rates are per rad/s, inferred from the state matrix, not stated in stabderivatives.h). Non-dimensional ones as stored.";

    QStringList const LONG_STATES = {"u", "w", "q", "theta"};
    QStringList const LAT_STATES  = {"v", "p", "r", "phi"};
    QStringList const LONG_STATE_UNITS = {"m/s", "m/s", "rad/s", "rad"};
    QStringList const LAT_STATE_UNITS  = {"m/s", "rad/s", "rad/s", "rad"};

    bool isReal(std::complex<double> const &c) {return std::abs(c.imag())<=1.e-15;}  // as EigenValues::splitRoots()

    /** The index in [first, first+4) of the unlabelled eigenvalue equal to the pair representative (re, +im) or to the real value; -1 if none */
    int findEigenvalue(std::complex<double> const *ev, int first, bool bPair, std::complex<double> target, QStringList const &labels)
    {
        for(int i=first; i<first+N_EIGEN_PER_MODEL; i++)
        {
            if(!labels.at(i).isEmpty()) continue;
            std::complex<double> d = bPair ? (ev[i]-target) : std::complex<double>(ev[i].real()-target.real(), 0.0);
            bool bType = bPair ? (!isReal(ev[i]) && ev[i].imag()>0.0) : isReal(ev[i]);
            if(bType && std::abs(d)<=PAIR_MATCH_TOL*std::max(1.0, std::abs(target))) return i;
        }
        return -1;
    }

    /** Labels the 8 eigenvalues of the point (4 longitudinal, 4 lateral) with flow5's mode names; unidentified roots keep an empty label */
    QStringList modeLabels(PlaneOpp const &opp)
    {
        std::complex<double> ev[2*N_EIGEN_PER_MODEL];
        for(int i=0; i<2*N_EIGEN_PER_MODEL; i++) ev[i] = opp.eigValue(i);

        QStringList labels;
        for(int i=0; i<2*N_EIGEN_PER_MODEL; i++) labels.append(QString());

        EigenValues helper;
        std::vector<std::complex<double>> pairs;
        std::vector<double> reals;

        auto labelPair = [&](int first, std::complex<double> const &pair, QString const &name)
        {
            int i = findEigenvalue(ev, first, true, pair, labels);
            if(i<0) return;
            labels[i] = name;
            // the conjugate, with the same name
            for(int j=first; j<first+N_EIGEN_PER_MODEL; j++)
                if(labels.at(j).isEmpty() && !isReal(ev[j]) && std::abs(std::conj(ev[j])-ev[i])<PAIR_MATCH_TOL*std::max(1.0, std::abs(ev[i]))) {labels[j] = name; break;}
        };
        auto labelReal = [&](int first, double value, QString const &name)
        {
            int i = findEigenvalue(ev, first, false, std::complex<double>(value, 0.0), labels);
            if(i>=0) labels[i] = name;
        };

        helper.splitRoots(ev, N_EIGEN_PER_MODEL, pairs, reals);
        if(pairs.size()>0) labelPair(0, pairs.at(0), "short period");
        if(pairs.size()>1) labelPair(0, pairs.at(1), "phugoid");

        helper.splitRoots(ev+N_EIGEN_PER_MODEL, N_EIGEN_PER_MODEL, pairs, reals);
        if(pairs.size()>0) labelPair(N_EIGEN_PER_MODEL, pairs.at(0), "Dutch roll");
        std::sort(reals.begin(), reals.end());
        if(reals.size()>0) labelReal(N_EIGEN_PER_MODEL, reals.front(), "roll");
        if(reals.size()>1)
        {
            double spiral = reals.at(1);
            for(unsigned int i=2; i<reals.size(); i++) if(std::abs(reals.at(i))<std::abs(spiral)) spiral = reals.at(i);
            labelReal(N_EIGEN_PER_MODEL, spiral, "spiral");
        }
        return labels;
    }

    struct ModeRow
    {
        double ctrl = 0;
        QString set;          /**< "longitudinal" or "lateral" */
        int index = 0;        /**< index in the model, 0 to 3, as stored in the operating point */
        QString name;
        double re = 0, im = 0;
        bool bComplex = false;
        double omegaN = 0, freqN = 0, zeta = 0, omegaD = 0, period = 0;
        double tHalf = 0, tDouble = 0;
        bool bHasTime = false;
        std::complex<double> vec[N_STATES];
    };

    ModeRow makeRow(PlaneOpp const &opp, int iEig, QString const &name)
    {
        ModeRow m;
        m.ctrl = opp.ctrl();
        m.set = iEig<N_EIGEN_PER_MODEL ? "longitudinal" : "lateral";
        m.index = iEig%N_EIGEN_PER_MODEL;
        m.name = name;
        std::complex<double> lambda = opp.eigValue(iEig);
        m.re = lambda.real();
        m.im = lambda.imag();
        m.bComplex = !isReal(lambda);
        if(m.bComplex)
        {
            double omegaN(0), omega1(0), zeta(0);
            objects::modeProperties(lambda, omegaN, omega1, zeta);
            m.omegaN = omegaN;
            m.freqN = omegaN/2.0/PI;
            m.zeta = zeta;
            m.omegaD = omega1;
            m.period = 2.0*PI/omega1;
        }
        if(std::abs(m.re)>PRECISION)
        {
            m.bHasTime = true;
            if(m.re<0.0) {m.tHalf = LN2/std::abs(m.re); m.tDouble = std::nan("");}
            else         {m.tDouble = LN2/m.re;         m.tHalf = std::nan("");}
        }
        for(int k=0; k<N_STATES; k++) m.vec[k] = opp.eigVector(iEig, k);
        return m;
    }

    QJsonValue optNum(cli::Context &ctx, bool bHas, double v, QString const &what)
    {
        if(!bHas) return QJsonValue(QJsonValue::Null);
        return ctx.num(v, what);
    }

    QJsonObject modeJson(cli::Context &ctx, ModeRow const &m)
    {
        QString what = QString("ctrl=%1 %2 mode %3").arg(m.ctrl).arg(m.set).arg(m.index);
        QJsonObject o;
        o["set"] = m.set;
        o["index"] = m.index;
        if(m.name.isEmpty()) o["name"] = QJsonValue(QJsonValue::Null); else o["name"] = m.name;
        o["eigenvalue_real_1s"] = ctx.num(m.re, what);
        o["eigenvalue_imag_rads"] = ctx.num(m.im, what);
        o["oscillatory"] = m.bComplex;
        o["omega_n_rads"]  = optNum(ctx, m.bComplex, m.omegaN, what+" omega_n");
        o["frequency_n_hz"] = optNum(ctx, m.bComplex, m.freqN, what+" frequency");
        o["damping_ratio"] = optNum(ctx, m.bComplex, m.zeta, what+" damping ratio");
        o["omega_d_rads"]  = optNum(ctx, m.bComplex, m.omegaD, what+" omega_d");
        o["period_s"]      = optNum(ctx, m.bComplex, m.period, what+" period");
        o["time_to_half_s"]   = optNum(ctx, m.bHasTime && !std::isnan(m.tHalf), m.tHalf, what+" time to half");
        o["time_to_double_s"] = optNum(ctx, m.bHasTime && !std::isnan(m.tDouble), m.tDouble, what+" time to double");
        QStringList const &names = m.set=="longitudinal" ? LONG_STATES : LAT_STATES;
        QStringList const &units = m.set=="longitudinal" ? LONG_STATE_UNITS : LAT_STATE_UNITS;
        QJsonArray vec;
        for(int k=0; k<N_STATES; k++)
        {
            QJsonObject c;
            c["state"] = names.at(k);
            c["unit"] = units.at(k);
            c["re"] = ctx.num(m.vec[k].real(), what+" eigenvector");
            c["im"] = ctx.num(m.vec[k].imag(), what+" eigenvector");
            vec.append(c);
        }
        o["eigenvector"] = vec;
        return o;
    }

    QJsonObject matrixRows(cli::Context &ctx, double const (&A)[4][4], QString const &what)
    {
        QJsonObject o;
        QJsonArray rows;
        for(int i=0; i<N_STATES; i++)
        {
            QJsonArray row;
            for(int j=0; j<N_STATES; j++) row.append(ctx.num(A[i][j], what));
            rows.append(row);
        }
        o["rows"] = rows;
        return o;
    }

    QJsonArray vectorJson(cli::Context &ctx, std::vector<double> const &v, QString const &what)
    {
        QJsonArray a;
        for(double d : v) a.append(ctx.num(d, what));
        return a;
    }

    QJsonObject derivativesJson(cli::Context &ctx, StabDerivatives const &sd, QString const &where)
    {
        auto put = [&](QJsonObject &o, QList<QPair<QString, double>> const &list)
        {
            for(auto const &p : list) o[p.first] = ctx.num(p.second, where+" "+p.first);
        };
        QJsonObject dim, nd, ctrl;
        put(dim, {{"Xu", sd.Xu}, {"Xw", sd.Xw}, {"Zu", sd.Zu}, {"Zw", sd.Zw}, {"Xq", sd.Xq}, {"Zq", sd.Zq}, {"Mu", sd.Mu}, {"Mw", sd.Mw}, {"Mq", sd.Mq},
                  {"Zwp", sd.Zwp}, {"Mwp", sd.Mwp},
                  {"Yv", sd.Yv}, {"Yp", sd.Yp}, {"Yr", sd.Yr}, {"Lv", sd.Lv}, {"Lp", sd.Lp}, {"Lr", sd.Lr}, {"Nv", sd.Nv}, {"Np", sd.Np}, {"Nr", sd.Nr}});
        put(nd,  {{"CXu", sd.CXu}, {"CZu", sd.CZu}, {"Cmu", sd.Cmu}, {"CXa", sd.CXa}, {"CZa", sd.CZa}, {"Cma", sd.Cma}, {"CXq", sd.CXq}, {"CZq", sd.CZq}, {"Cmq", sd.Cmq},
                  {"CYb", sd.CYb}, {"CYp", sd.CYp}, {"CYr", sd.CYr}, {"Clb", sd.Clb}, {"Clp", sd.Clp}, {"Clr", sd.Clr}, {"Cnb", sd.Cnb}, {"Cnp", sd.Cnp}, {"Cnr", sd.Cnr}});
        QJsonObject o;
        o["dimensional"] = dim;
        o["non_dimensional"] = nd;
        o["x_np_m"] = ctx.num(sd.XNP, where+" XNP");
        QJsonArray controls;
        for(unsigned int i=0; i<sd.ControlNames.size(); i++)
        {
            QJsonObject c;
            c["name"] = QString::fromStdString(sd.ControlNames.at(i));
            // dimensional control derivatives per radian of control deflection (PlaneOpp::buildStateMatrices comment "per radian")
            QList<QPair<QString, double>> dc = {{"Xd", sd.Xde.at(i)}, {"Yd", sd.Yde.at(i)}, {"Zd", sd.Zde.at(i)}, {"Ld", sd.Lde.at(i)}, {"Md", sd.Mde.at(i)}, {"Nd", sd.Nde.at(i)}};
            if(i<sd.CXe.size()) dc += {{"CXd", sd.CXe.at(i)}, {"CYd", sd.CYe.at(i)}, {"CZd", sd.CZe.at(i)}, {"Cld", sd.CLe.at(i)}, {"Cmd", sd.CMe.at(i)}, {"Cnd", sd.CNe.at(i)}};
            for(auto const &p : dc) c[p.first] = ctx.num(p.second, where+" "+c["name"].toString()+" "+p.first);
            controls.append(c);
        }
        o["control_derivatives"] = controls;
        return o;
    }

    QString csvNumber(double v, bool bHas)
    {
        return bHas && std::isfinite(v) ? QString::number(v, 'g', 17) : QString();
    }
}


cli::Result cli::cmdModes(QStringList const &args, Context &ctx)
{
    ParsedArgs parsed;
    QString err = parseArgs(args, {"--plane", "--polar", "--ctrl", "--csv"}, {"--all", "--force"}, parsed);
    if(err.isEmpty()) err = checkPositionals(parsed, 1, "<project.fl5>");
    if(err.isEmpty() && !parsed.options.contains("--plane")) err = "missing --plane <plane name>";
    if(err.isEmpty() && !parsed.options.contains("--polar")) err = "missing --polar <polar name>";
    if(err.isEmpty() && parsed.options.contains("--ctrl") && parsed.hasFlag("--all")) err = "--ctrl and --all exclude each other";
    double ctrl = 0;
    bool bCtrl = parsed.options.contains("--ctrl");
    if(err.isEmpty() && bCtrl)
    {
        bool bOk = false;
        ctrl = parsed.options.value("--ctrl").toDouble(&bOk);
        if(!bOk || !std::isfinite(ctrl)) err = QString("--ctrl: '%1' is not a finite number").arg(parsed.options.value("--ctrl"));
    }
    if(!err.isEmpty()) return usageError("modes: "+err);

    QString projectPath = parsed.positionals.at(0);
    QString planeName = parsed.options.value("--plane");
    QString polarName = parsed.options.value("--polar");
    QString csvPath = parsed.options.value("--csv");

    if(!csvPath.isEmpty())
    {
        if(sameFile(projectPath, csvPath)) return fail(QString("the output file %1 is the project file; the project is never overwritten").arg(csvPath));
        if(QFileInfo::exists(csvPath) && !parsed.hasFlag("--force"))
            return fail(QString("the output file %1 exists; use --force to overwrite it").arg(csvPath));
    }

    ObjectGuard guard;
    err = loadProjectFile(projectPath, ctx.warnings);
    if(!err.isEmpty()) return fail(err);

    Plane const *pPlane = Objects3d::plane(planeName.toStdString());
    if(!pPlane)
        return fail(QString("plane '%1' not found in %2; available planes: %3").arg(planeName, projectPath, planeNamesList()));
    PlanePolar const *pPolar = Objects3d::wPolar(pPlane, polarName.toStdString());
    if(!pPolar)
        return fail(QString("polar '%1' not found for plane '%2'; available polars: %3").arg(polarName, planeName, polarNamesList(pPlane->name())));
    if(!pPolar->isType7())
        return fail(QString("polar '%1' is of type %2: modes needs a T7 (stability) polar; T7 polars of plane '%3': %4")
                    .arg(polarName, polarTypeName(pPolar->type()), planeName, [&]()
                    {
                        QStringList t7;
                        for(PlanePolar const *p : Objects3d::planePolars())
                            if(p->planeName()==pPlane->name() && p->isType7()) t7.append("'"+QString::fromStdString(p->name())+"'");
                        return t7.isEmpty() ? QString("none") : t7.join(", ");
                    }()));

    std::vector<PlaneOpp const*> opps;
    for(PlaneOpp const *pOpp : Objects3d::planeOpps())
        if(pOpp->planeName()==pPlane->name() && pOpp->polarName()==pPolar->name() && pOpp->isType7()) opps.push_back(pOpp);
    std::sort(opps.begin(), opps.end(), [](PlaneOpp const *a, PlaneOpp const *b) {return a->ctrl()<b->ctrl();});

    if(opps.empty())
        return fail(QString("polar '%1' of plane '%2' has no operating points in %3; run them with: flow5-cli run-polar %3 --plane '%2' --polar '%1' --values 0 --save <out.fl5>")
                    .arg(polarName, planeName, projectPath));

    if(bCtrl)
    {
        std::vector<PlaneOpp const*> chosen;
        QStringList available;
        for(PlaneOpp const *p : opps)
        {
            available.append(QString::number(p->ctrl(), 'g', 10));
            if(std::abs(p->ctrl()-ctrl)<CTRL_MATCH_TOL) chosen.push_back(p);
        }
        if(chosen.empty())
            return fail(QString("no operating point at control value %1 (tolerance %2); available control values: %3").arg(ctrl).arg(CTRL_MATCH_TOL).arg(available.join(", ")));
        opps = chosen;
    }

    Result r;
    r.json["plane"] = planeName;
    r.json["polar"] = polarName;
    r.json["type"] = polarTypeName(pPolar->type());
    r.json["units"] = UNITS_TEXT;
    r.json["conventions"] = CONVENTIONS_TEXT;
    r.json["derivatives_note"] = DERIVATIVES_NOTE;
    QJsonObject stateInfo;
    stateInfo["longitudinal"] = QJsonArray::fromStringList(LONG_STATES);
    stateInfo["lateral"] = QJsonArray::fromStringList(LAT_STATES);
    r.json["states"] = stateInfo;

    QJsonArray pointsJson;
    QStringList csvRows;
    for(PlaneOpp const *pOpp : opps)
    {
        QString where = QString("ctrl=%1").arg(pOpp->ctrl());
        QJsonObject p;
        p["ctrl"] = ctx.num(pOpp->ctrl(), where);
        p["alpha_deg"] = ctx.num(pOpp->alpha(), where+" alpha");
        p["V_ms"] = ctx.num(pOpp->QInf(), where+" V");
        p["mass_kg"] = ctx.num(pOpp->mass(), where+" mass");
        p["cog_x_m"] = ctx.num(pOpp->cog().x, where+" cog x");
        p["cog_z_m"] = ctx.num(pOpp->cog().z, where+" cog z");

        bool bHasEigen = false;
        for(int i=0; i<2*N_EIGEN_PER_MODEL; i++) if(std::abs(pOpp->eigValue(i))>PRECISION) bHasEigen = true;
        p["eigenvalues_available"] = bHasEigen;
        if(!bHasEigen)
        {
            ctx.warnings.append(QString("%1: the operating point holds no eigenvalues (null mass, or eigenvalues not computed)").arg(where));
        }
        else
        {
            QStringList labels = modeLabels(*pOpp);
            QJsonArray modes;
            for(int i=0; i<2*N_EIGEN_PER_MODEL; i++)
            {
                ModeRow m = makeRow(*pOpp, i, labels.at(i));
                modes.append(modeJson(ctx, m));
                QStringList row;
                row << csvNumber(m.ctrl, true) << m.set << QString::number(m.index) << m.name << csvNumber(m.re, true) << csvNumber(m.im, true)
                    << csvNumber(m.omegaN, m.bComplex) << csvNumber(m.freqN, m.bComplex) << csvNumber(m.zeta, m.bComplex)
                    << csvNumber(m.omegaD, m.bComplex) << csvNumber(m.period, m.bComplex)
                    << csvNumber(m.tHalf, m.bHasTime) << csvNumber(m.tDouble, m.bHasTime);
                csvRows.append(row.join(','));
            }
            p["modes"] = modes;
        }

        QJsonObject state;
        state["A_longitudinal"] = matrixRows(ctx, pOpp->m_ALong, where+" A long");
        state["A_lateral"] = matrixRows(ctx, pOpp->m_ALat, where+" A lat");
        QJsonArray bLong, bLat;
        for(unsigned int i=0; i<pOpp->m_BLong.size(); i++)
        {
            QString cname = i<pOpp->m_SD.ControlNames.size() ? QString::fromStdString(pOpp->m_SD.ControlNames.at(i)) : QString::number(i);
            QJsonObject bl; bl["control"] = cname; bl["values_per_rad"] = vectorJson(ctx, pOpp->m_BLong.at(i), where+" B long"); bLong.append(bl);
            QJsonObject bt; bt["control"] = cname; bt["values_per_rad"] = vectorJson(ctx, pOpp->m_BLat.at(i), where+" B lat"); bLat.append(bt);
        }
        state["B_longitudinal"] = bLong;
        state["B_lateral"] = bLat;
        p["state_matrices"] = state;
        p["stability_derivatives"] = derivativesJson(ctx, pOpp->m_SD, where);
        pointsJson.append(p);
    }
    r.json["points"] = pointsJson;

    if(!csvPath.isEmpty())
    {
        QString text = "ctrl,set,index,name,eigenvalue_real_1s,eigenvalue_imag_rads,omega_n_rads,frequency_n_hz,damping_ratio,omega_d_rads,period_s,time_to_half_s,time_to_double_s\n"
                       + csvRows.join('\n') + "\n";
        QString werr;
        if(!writeFileAtomic(csvPath, text.toUtf8(), werr)) return fail("could not write the CSV: "+werr);
        r.json["csv"] = QFileInfo(csvPath).absoluteFilePath();
    }
    return r;
}
