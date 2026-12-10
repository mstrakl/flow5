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
 * "run-polar": runs an existing plane polar (types T1 to T7, panel and VLM methods) at the given operating points on a copy
 * of the project and saves the results in it, as the GUI does: the operating points are added to the polar and stored.
 * The input project is never modified.
 *
 * Library sequence mirrored:
 *  - polar and mesh preparation of XPlane::setPolar(), xplane.cpp:4942 (inertia and reference dimensions of the plane,
 *    meshes, flaps, bank angle, wake panels), and XflExecutor::runPanelTask(), xflexecutor.cpp:773;
 *  - the task set-up of PlaneAnalysisDlg::analyze(), planeanalysisdlg.cpp:336 (setKeepOpps, setObjects,
 *    setComputeDerivatives, one operating point list per polar type) and XflExecutor::makePlaneTasks(), xflexecutor.cpp:456;
 *  - PlaneTask::run() on this thread; its log is collected from the task's message queue.
 * Conventions (AeroForces, aeroforces.h): wind axes x aft along the wind, y unchanged, z up; Cl is positive for the starboard
 * wing down, Cm nose up, Cn nose to starboard; moments about the polar's CoG; Cl and Cn use the reference span, Cm the
 * reference chord. Everything is SI, angles in degrees.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QMap>
#include <QStringList>

#include <api/elasticio.h>
#include <api/ncritband.h>
#include <api/objects2d.h>
#include <api/objects3d.h>
#include <api/panelanalysis.h>
#include <api/plane.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planetask.h>
#include <api/planexfl.h>
#include <api/quadmesh.h>
#include <api/task3d.h>
#include <api/trimesh.h>
#include <api/vector3d.h>
#include <api/stalldiag.h>
#include <api/viscext.h>
#include <api/decambering.h>
#include <api/propjson.h>
#include <api/propslipstream.h>
#include <api/objects_global.h>
#include <api/tailwake.h>
#include <numeric>
#include <api/wingxfl.h>

#include "cli_common.h"
#include "stripcsv.h"

namespace
{
    constexpr double VALUE_MERGE_TOL = 1.e-6;     /**< values closer than this are one operating point; as xflexecutor.cpp:553 */
    constexpr double RANGE_COUNT_EPS = 1.e-9;     /**< relative slack so that (end-start)/step = 2.9999999999999996 counts 4 points, not 3 */
    constexpr int    MAX_POINTS      = 1000;      /**< upper limit of operating points of one run, to catch a mistyped step */
    constexpr int    MAX_THREADS     = 256;       /**< upper limit of --threads */
    constexpr double ROW_MATCH_TOL   = 1.e-9;     /**< polar row and operating point of the same run have identical keys; slack for rounding only */
    constexpr double REL_CHANGE_TOL  = 1.e-9;     /**< relative change of a polar definition value reported as a change */
    constexpr int    MAX_LOG_LINES   = 100;       /**< lines of the task log copied to the JSON */

    constexpr char UNITS_TEXT[] = "SI: lengths m, speeds m/s, forces N, moments N.m, masses kg, angles deg; coefficients are dimensionless";
    constexpr char CONVENTIONS_TEXT[] =
        "AeroForces conventions (flow5-lib/api/aeroforces.h): CL, CDi, CDv, CSide in wind axes (x aft along the wind, y unchanged, z up); "
        "CY_body in body axes; Cl positive for the starboard wing down (induced part only, as the GUI), Cm nose up, Cn nose to starboard, "
        "moments about the polar CoG; Cl and Cn are divided by q.S.span, Cm by q.S.chord, with the polar's reference dimensions.";

    /** What the operating point values of a polar type mean */
    struct VariableInfo
    {
        QString key;      /**< JSON key and CSV column of the variable */
        QString unit;
        QString meaning;
    };

    /** Source: PlaneTask::loop() for T1 to T5, T6Loop(), T7Loop() (planetask.cpp) */
    bool variableOf(PlanePolar const &polar, VariableInfo &v)
    {
        switch(polar.type())
        {
            case xfl::T1POLAR: v = {"alpha_deg", "deg", "angle of attack at the fixed speed of the polar (m/s)"}; return true;
            case xfl::T2POLAR: v = {"alpha_deg", "deg", "angle of attack; the speed is solved so that lift equals weight"}; return true;
            case xfl::T3POLAR: v = {"alpha_deg", "deg", "angle of attack; the speed is the glide speed"}; return true;
            case xfl::T4POLAR: v = {"velocity_ms", "m/s", "free stream speed at the fixed angle of attack of the polar"}; return true;
            case xfl::T5POLAR: v = {"beta_deg", "deg", "sideslip angle at the fixed speed and angle of attack of the polar"}; return true;
            case xfl::T6POLAR: v = {"ctrl", "-", "control parameter t: speed, angles, mass and CoG of the polar's ranges at (1-t).min + t.max"}; return true;
            case xfl::T7POLAR: v = {"ctrl", "-", "control parameter: multiplies the flap settings of the polar; the plane is trimmed (level flight) at each value"}; return true;
            default: return false;
        }
    }

    /** One value of a comma separated list; refuses NaN, infinity and text */
    QString parseNumber(QString const &text, QString const &what, double &value)
    {
        bool bOk = false;
        value = text.trimmed().toDouble(&bOk);
        if(!bOk || !std::isfinite(value)) return QString("%1: '%2' is not a finite number").arg(what, text);
        return QString();
    }

    QString parseValuesList(QString const &text, std::vector<double> &values)
    {
        QStringList items = text.split(',');
        for(QString const &item : items)
        {
            double v = 0;
            QString err = parseNumber(item, "--values", v);
            if(!err.isEmpty()) return err;
            values.push_back(v);
        }
        return QString();
    }

    /** start, end and step as AnalysisRange of the GUI, but the end value is included whenever it is reached within rounding */
    QString parseRange(QString const &sStart, QString const &sEnd, QString const &sStep, std::vector<double> &values)
    {
        double start(0), end(0), step(0);
        QString err = parseNumber(sStart, "--range start", start);
        if(err.isEmpty()) err = parseNumber(sEnd,  "--range end",  end);
        if(err.isEmpty()) err = parseNumber(sStep, "--range step", step);
        if(!err.isEmpty()) return err;

        if(std::abs(end-start)<VALUE_MERGE_TOL)
        {
            if(std::abs(step)>VALUE_MERGE_TOL) return QString("--range: start = end = %1 gives one point, the step must be 0 (found %2)").arg(start).arg(step);
            values.push_back(start);
            return QString();
        }
        if(step<=VALUE_MERGE_TOL) return QString("--range: the step must be positive (found %1); the range runs from start towards end").arg(step);
        if(end<start)             return QString("--range: end %1 is below start %2; give the values in increasing order").arg(end).arg(start);

        double dn = (end-start)/step;
        if(dn>double(MAX_POINTS)) return QString("--range: %1 points requested, the limit is %2").arg(std::floor(dn)+1).arg(MAX_POINTS);
        int n = int(std::floor(dn*(1.0+RANGE_COUNT_EPS)))+1;
        for(int i=0; i<n; i++) values.push_back(start+double(i)*step);
        return QString();
    }

    /** Takes the "--range a b c" triplets out of the arguments (the values may be negative, which parseArgs would take for options) */
    QString extractRanges(QStringList const &args, QStringList &rest, std::vector<double> &values, bool &bRange)
    {
        bRange = false;
        for(int i=0; i<args.size(); i++)
        {
            if(args.at(i)!="--range")
            {
                rest.append(args.at(i));
                continue;
            }
            if(i+3>=args.size()) return "option --range needs three values (expected: --range <start> <end> <step>)";
            QString err = parseRange(args.at(i+1), args.at(i+2), args.at(i+3), values);
            if(!err.isEmpty()) return err;
            bRange = true;
            i += 3;
        }
        return QString();
    }

    /** Sorts ascending and merges values closer than VALUE_MERGE_TOL, as the GUI executor; @return the merged values */
    std::vector<double> uniqueSorted(std::vector<double> values, QStringList &merged)
    {
        std::sort(values.begin(), values.end());
        std::vector<double> out;
        for(double v : values)
        {
            if(!out.empty() && std::abs(v-out.back())<VALUE_MERGE_TOL) merged.append(QString::number(v, 'g', 12));
            else out.push_back(v);
        }
        return out;
    }

    /** The value of the variable of the polar type at which an operating point was computed */
    double keyOf(PlaneOpp const &opp)
    {
        switch(opp.polarType())
        {
            case xfl::T4POLAR: return opp.QInf();
            case xfl::T5POLAR: return opp.beta();
            case xfl::T6POLAR:
            case xfl::T7POLAR: return opp.ctrl();
            default:           return opp.alpha();
        }
    }

    struct Column
    {
        QString name;
        double value;
    };

    /** The scalar results of an operating point; the unit is in the name */
    QList<Column> oppColumns(PlaneOpp const &opp, PlanePolar const &polar)
    {
        AeroForces const &af = opp.aeroForces();
        double CD = af.CDi()+af.CDv();
        QList<Column> c =
        {
            {"alpha_deg", opp.alpha()}, {"beta_deg", opp.beta()}, {"phi_deg", opp.phi()}, {"ctrl", opp.ctrl()},
            {"V_ms", opp.QInf()},
            {"CL", af.CL()}, {"CD", CD}, {"CDi", af.CDi()}, {"CDv", af.CDv()},
            {"CY_body", af.Cy()}, {"CSide_wind", af.CSide()},
            {"Cl", af.Cli()}, {"Cm", af.Cm()}, {"Cn", af.Cn()},
            {"L_over_D", CD>0.0 ? af.CL()/CD : std::nan("")},     // CD <= 0 has no meaningful ratio: reported as null
            {"x_cp_m", af.centreOfPressure().x},
            {"mass_kg", opp.mass()}, {"cog_x_m", opp.cog().x}, {"cog_y_m", opp.cog().y}, {"cog_z_m", opp.cog().z},
            {"dynamic_pressure_Pa", 0.5*polar.density()*opp.QInf()*opp.QInf()},
        };
        if(opp.isType7()) c.append({"x_np_m", opp.m_SD.XNP});
        return c;
    }

    /** @return the name of the first non-finite result of the point (including eigenvalues for T7), or an empty string */
    QString firstNonFinite(PlaneOpp const &opp, PlanePolar const &polar)
    {
        for(Column const &col : oppColumns(opp, polar))
        {
            if(col.name=="L_over_D") continue;  // NaN means "undefined", reported as null
            if(!std::isfinite(col.value)) return col.name;
        }
        if(opp.isType7())
        {
            for(int i=0; i<8; i++)
                if(!std::isfinite(opp.eigValue(i).real()) || !std::isfinite(opp.eigValue(i).imag())) return QString("eigenvalue %1").arg(i+1);
        }
        return QString();
    }

    bool sameValue(double a, double b)
    {
        if(std::isnan(a) && std::isnan(b)) return true;
        return std::abs(a-b)<ROW_MATCH_TOL;
    }

    /** Removes the polar row that the task added for this operating point (rows have the keys of the point) */
    void removePolarRowOf(PlanePolar &polar, PlaneOpp const &opp)
    {
        for(int i=0; i<polar.dataSize(); i++)
        {
            if(sameValue(polar.m_Alpha.at(i), opp.alpha()) && sameValue(polar.m_Beta.at(i), opp.beta()) &&
               sameValue(polar.m_QInfinite.at(i), opp.QInf()) && sameValue(polar.m_Ctrl.at(i), opp.ctrl()))
            {
                polar.removeAt(i);
                return;
            }
        }
    }

    QString changeNote(QString const &what, double before, double after)
    {
        if(std::abs(after-before)<=REL_CHANGE_TOL*std::max(1.0, std::abs(before))) return QString();
        return QString("%1 updated from the plane: %2 -> %3").arg(what).arg(before, 0, 'g', 10).arg(after, 0, 'g', 10);
    }

    /** Takes the inertia and reference dimensions from the plane as XPlane::setPolar() does, xplane.cpp:4942; the changes are reported */
    void refreshPolarFromPlane(Plane const &plane, PlanePolar &polar, cli::Context &ctx)
    {
        QStringList notes;
        if(polar.bAutoInertia())
        {
            double m0 = polar.mass();
            Vector3d cog0 = polar.CoG();
            double Ixx0 = polar.Ixx();
            polar.setMass(plane.totalMass());
            polar.setCoG(plane.CoG_t());
            polar.setInertiaTensor(plane.Ixx_t(), plane.Iyy_t(), plane.Izz_t(), plane.Ixz_t());
            notes << changeNote("mass (kg)", m0, polar.mass()) << changeNote("CoG x (m)", cog0.x, polar.CoG().x)
                  << changeNote("CoG y (m)", cog0.y, polar.CoG().y) << changeNote("CoG z (m)", cog0.z, polar.CoG().z)
                  << changeNote("Ixx (kg.m2)", Ixx0, polar.Ixx());
        }
        if(polar.referenceDim()!=xfl::CUSTOM)
        {
            double c0 = polar.referenceChordLength(), s0 = polar.referenceArea(), b0 = polar.referenceSpanLength();
            polar.setReferenceChordLength(plane.mac());
            if(polar.referenceDim()==xfl::PLANFORM)
            {
                polar.setReferenceArea(plane.planformArea(polar.bIncludeOtherWingAreas()));
                polar.setReferenceSpanLength(plane.planformSpan());
            }
            else if(polar.referenceDim()==xfl::PROJECTED)
            {
                polar.setReferenceArea(plane.projectedArea(polar.bIncludeOtherWingAreas()));
                polar.setReferenceSpanLength(plane.projectedSpan());
            }
            notes << changeNote("reference chord (m)", c0, polar.referenceChordLength()) << changeNote("reference area (m2)", s0, polar.referenceArea())
                  << changeNote("reference span (m)", b0, polar.referenceSpanLength());
        }
        for(QString const &n : notes) if(!n.isEmpty()) ctx.warnings.append(n);
    }

    /** Meshes, flaps, bank angle and wake panels for the polar: XPlane::setPolar(), xplane.cpp:4985 to 5110 */
    void prepareMesh(Plane &plane, PlanePolar &polar)
    {
        // a loaded plane has its definition only: the GUI builds the geometry on the fly, xplane.cpp:4897 (the meshes depend on the polar)
        // ASSUMPTION: the GUI's Objects3d::makePlaneTriangulation() (fuselage display triangulation, flow5-app) is not needed for the analysis meshes
        if(!plane.isInitialized()) plane.makePlane(true, false, false);

        PlaneXfl *pPlaneXfl = dynamic_cast<PlaneXfl*>(&plane);
        if(pPlaneXfl && polar.isQuadMethod()) pPlaneXfl->makeQuadMesh(polar.bThickSurfaces(), polar.bIgnoreBodyPanels());
        if(polar.isTriangleMethod() && plane.isXflType()) plane.makeTriMesh(polar.bThickSurfaces());
        plane.restoreMesh();

        constexpr double AOA_PRECISION_DEG = 1.e-4; // AOAPRECISION of the GUI, below which a bank angle is ignored
        if(polar.type()!=xfl::T6POLAR && polar.type()!=xfl::T4POLAR)
        {
            if(pPlaneXfl && polar.hasActiveFlap())
            {
                std::string outstring;
                pPlaneXfl->setFlaps(&polar, 0.0, outstring);
            }
            if(std::abs(polar.phi())>AOA_PRECISION_DEG)
            {
                if(pPlaneXfl && polar.isQuadMethod()) pPlaneXfl->quadMesh().rotate(0, 0, polar.phi());
                else if(polar.isTriangleMethod())     plane.triMesh().rotate(0, 0, polar.phi());
            }
        }
        else if(polar.type()==xfl::T6POLAR && pPlaneXfl)
        {
            // the angle ranges must match the controls of the plane, xplane.cpp:5070 and xflexecutor.cpp:626
            int nctrls = 0;
            for(int iw=0; iw<pPlaneXfl->nWings(); iw++) nctrls += 1 + pPlaneXfl->wingAt(iw)->nFlaps();
            if(nctrls!=polar.nAngleRangeCtrls()) polar.resetAngleRanges(&plane);
        }

        constexpr int NX_BUFFER_WAKE_PANELS = 3; // as xplane.cpp:5088 and xflexecutor.cpp:790
        if(pPlaneXfl && polar.isQuadMethod())
        {
            if(!polar.bVortonWake())
                pPlaneXfl->refQuadMesh().makeWakePanels(polar.NXWakePanel4(), polar.wakePanelFactor(), polar.wakeLength(), Vector3d(1.0, 0, 0), true);
            else
                pPlaneXfl->refQuadMesh().makeWakePanels(NX_BUFFER_WAKE_PANELS, 1.0, polar.bufferWakeLength(), Vector3d(1.0, 0, 0), false);
        }
        if(polar.isTriangleMethod())
        {
            if(!polar.bVortonWake())
                plane.triMesh().makeWakePanels(polar.NXWakePanel4(), polar.wakePanelFactor(), polar.wakeLength(), Vector3d(1.0, 0, 0), true);
            else
                plane.triMesh().makeWakePanels(NX_BUFFER_WAKE_PANELS, 1.0, polar.bufferWakeLength(), Vector3d(1.0, 0, 0), false);
        }
    }

    /** True if the line of the task log reports a problem */
    bool isNotableLine(QString const &line)
    {
        static QStringList const words = {"error", "warning", "unsuccessful", "skipping", "discarding", "aborting", "caution",
                                          "singular", "clamp", "outside", "not converge", "failed", "incompatible"};
        QString low = line.toLower();
        for(QString const &w : words) if(low.contains(w)) return true;
        return false;
    }

    QString csvNumber(double v)
    {
        return std::isfinite(v) ? QString::number(v, 'g', 17) : QString();
    }

    /** The task set-up of PlaneAnalysisDlg::analyze(), planeanalysisdlg.cpp:336; the task takes the polar's viscous extension options */
    void setupTask(PlaneTask &task, Plane *pPlane, PlanePolar *pPolar, std::vector<double> const &values)
    {
        task.setKeepOpps(true);              // the operating points are moved to the object store, as for "Store operating points"
        task.setObjects(pPlane, pPolar);     // copies the polar's viscous extension options, set to the effective options before
        task.setComputeDerivatives(true);    // default of the GUI (Analysis3dSettings::bStabDerivatives) and of the library; T1 to T5 only
        if(pPolar->isType6())      task.setCtrlOppList(values);
        else if(pPolar->isType7()) task.setStabOppList(values);
        else                       task.setOppList(values);
    }

    /** The keys of a "key=value,..." string, trimmed; the syntax is checked by ViscExtOptions::fromKeyValues() */
    QStringList extKeysOf(QString const &keyvalues)
    {
        QStringList keys;
        for(QString const &item : keyvalues.split(',', Qt::SkipEmptyParts))
        {
            int const eq = item.indexOf('=');
            keys.append((eq<0 ? item : item.left(eq)).trimmed());
        }
        return keys;
    }

    /**
     * The viscous extension options of a run: the options stored with the polar (none with --ext-clear), changed by the
     * command line (--ext keys, --props, --elastic), and where the active ones come from, for the messages
     */
    struct EffectiveExt
    {
        ViscExtOptions opts;
        QMap<QString, QString> fromPolar;   /**< key -> "key=value" of the active options taken from the polar's stored options */
        bool bStoredUsed = false;           /**< the polar has stored options other than the defaults, and they were used */
        bool bCommandLine = false;          /**< --ext, --props or --elastic was given */

        /** @returns "" or a note naming those of the keys whose value comes from the options stored with the polar */
        QString note(QStringList const &keys) const
        {
            QStringList items;
            for(QString const &k : keys) if(fromPolar.contains(k)) items.append(fromPolar.value(k));
            if(items.isEmpty()) return QString();
            return QString(" [%1 from the options stored with the polar; change it with --ext or ignore the stored options with --ext-clear]")
                   .arg(items.join(", "));
        }

        /** the "ext_source" entry of the JSON output */
        QString source() const
        {
            if(bStoredUsed && bCommandLine) return "polar+command line";
            return bStoredUsed ? "polar" : "command line";
        }
    };

    /**
     * Applies the command line options on top of the stored options and checks the combination.
     * @param pProps, pElastic the content of --props and --elastic, nullptr if not given
     * @returns an error message (a usage error), or an empty string
     */
    QString makeEffectiveExt(ViscExtOptions const &stored, QString const &extText, std::vector<PropDef> const *pProps,
                             ElasticModel const *pElastic, EffectiveExt &ext)
    {
        ext.opts = stored;
        ext.bStoredUsed = stored!=ViscExtOptions();
        ext.bCommandLine = !extText.isEmpty() || pProps || pElastic;

        // the active stored options that the command line does not set
        QStringList cmdKeys = extKeysOf(extText);
        if(pProps)   cmdKeys.append("prop");
        if(pElastic) cmdKeys.append("elastic");
        auto fromStored = [&](bool bActive, QString const &key, QString const &value)
        {
            if(bActive && !cmdKeys.contains(key)) ext.fromPolar.insert(key, key+"="+value);
        };
        fromStored(stored.m_DecamberMode!=0,  "decamber",    QString::number(stored.m_DecamberMode));
        fromStored(stored.m_bPropSlipstream,  "prop",        "1");
        fromStored(stored.m_bPropForces,      "prop_forces", "1");
        fromStored(stored.m_bAeroelastic,     "elastic",     "1");
        fromStored(stored.m_NcritBand!=ViscExtOptions::NcritBandOff, "ncrit_band", "dlr");

        if(!extText.isEmpty())
        {
            std::string exterr;
            // the syntax was checked before the project was loaded: a refusal here is a conflict with a stored option
            if(!ext.opts.fromKeyValues(extText.toStdString(), exterr))
                return "--ext: " + QString::fromStdString(exterr) + ext.note({"decamber", "prop"});
        }
        if(pProps)
        {
            ext.opts.m_Props = *pProps;
            ext.opts.m_bPropSlipstream = true;
        }
        if(pElastic)
        {
            ext.opts.m_Elastic = *pElastic;
            ext.opts.m_bAeroelastic = true;
        }

        ViscExtOptions const &o = ext.opts;
        if(o.m_Props.empty() && (o.m_bPropSlipstream || o.m_bPropForces))
            return "--ext prop=1 or prop_forces=1 needs the propellers: give --props <file.json>" + ext.note({"prop", "prop_forces"});
        if(o.m_DecamberMode!=0 && o.m_bPropSlipstream)
            return "--ext decamber=1 cannot be combined with --props (the decambering does not include the propeller slipstream)" + ext.note({"decamber", "prop"});
        if(o.m_bAeroelastic && o.m_Elastic.isEmpty())
            return "--ext elastic=1 needs the wing stiffness file: give --elastic <structure.json>" + ext.note({"elastic"});
        if(o.m_bAeroelastic && (o.m_DecamberMode!=0 || o.m_bPropSlipstream))
            return "--elastic cannot be combined with --ext decamber=1 or with --props: their loops replace the solution the aeroelastic loop builds on (not implemented)"
                   + ext.note({"elastic", "decamber", "prop"});
        return QString();
    }

    /** The log of a task that has run: it queues the messages when nobody reads them */
    QString takeTaskLog(PlaneTask &task)
    {
        QString taskLog;
        while(!task.m_QueueVPW.empty())
        {
            taskLog += QString::fromStdString(task.m_QueueVPW.front().message());
            task.m_QueueVPW.pop();
        }
        return taskLog;
    }

    /** The results of one Ncrit band run (meta/doc/viscous_extensions.md section 3) */
    struct BandRun
    {
        double ncrit = 0.0;
        QString polarName;
        std::vector<double> keys;                  /**< the operating point variable of each stored point */
        std::vector<std::array<double, 3>> coefs;  /**< CL, CD = CDi+CDv, Cm of each stored point */
        int nDropped = 0;                          /**< points dropped because a result is NaN or infinite */
        bool bErrors = false;

        /** @returns CL, CD, Cm at the key, NaN if the band run has no point there */
        std::array<double, 3> at(double key) const
        {
            for(size_t i=0; i<keys.size(); i++)
                if(std::abs(keys.at(i)-key)<VALUE_MERGE_TOL) return coefs.at(i);
            return {std::nan(""), std::nan(""), std::nan("")};
        }
    };

    /**
     * Runs a copy of the polar at another Ncrit, stored in the project copy as the polar "<polar> Ncrit=<x>"; a polar of
     * that name is replaced, with its points. The source polar is not changed.
     */
    BandRun runBandPolar(Plane *pPlane, PlanePolar const &source, double ncrit, std::vector<double> const &values,
                         QString &taskLog, cli::Context &ctx)
    {
        std::unique_ptr<PlanePolar> pNew = ncritband::makeBandPolar(source, ncrit);
        BandRun run;
        run.ncrit = ncrit;
        run.polarName = QString::fromStdString(pNew->name());

        PlanePolar *pOld = Objects3d::wPolar(pPlane, pNew->name());
        if(pOld)
        {
            ctx.warnings.append(QString("Ncrit band: the existing polar '%1' and its operating points are replaced").arg(run.polarName));
            Objects3d::deletePlanePolar(pOld);
        }
        PlanePolar *pBand = pNew.release();
        Objects3d::insertPlanePolar(pBand);   // owned by the object store from here
        prepareMesh(*pPlane, *pBand);

        PlaneTask task;
        setupTask(task, pPlane, pBand, values);   // the band polar has the source's options without the band, ncritband.cpp
        task.setAnalysisStatus(xfl::RUNNING);
        task.run();
        taskLog += QString("\n--- Ncrit band run: polar '%1' ---\n").arg(run.polarName) + takeTaskLog(task);
        run.bErrors = task.hasErrors();

        for(PlaneOpp *pOpp : task.planeOppList())
        {
            if(!firstNonFinite(*pOpp, *pBand).isEmpty())
            {
                // never saved with a NaN, as the points of the main run
                run.nDropped++;
                removePolarRowOf(*pBand, *pOpp);
                Objects3d::deletePlaneOpp(pOpp);
                continue;
            }
            AeroForces const &af = pOpp->aeroForces();
            run.keys.push_back(keyOf(*pOpp));
            run.coefs.push_back({af.CL(), af.CDi()+af.CDv(), af.Cm()});
        }
        return run;
    }
}


cli::Result cli::cmdRunPolar(QStringList const &args, Context &ctx)
{
    std::vector<double> values;
    bool bRange = false;
    QStringList rest;
    QString err = extractRanges(args, rest, values, bRange);
    if(!err.isEmpty()) return usageError("run-polar: "+err);

    ParsedArgs parsed;
    err = parseArgs(rest, {"--plane", "--polar", "--values", "--save", "--csv", "--threads", "--log", "--ext", "--strip-csv", "--bl-csv", "--props", "--elastic"}, {"--force", "--ext-clear"}, parsed);
    if(err.isEmpty()) err = checkPositionals(parsed, 1, "<project.fl5>");
    if(err.isEmpty() && !parsed.options.contains("--plane")) err = "missing --plane <plane name>";
    if(err.isEmpty() && !parsed.options.contains("--polar")) err = "missing --polar <polar name>";
    if(err.isEmpty() && !parsed.options.contains("--save")) err = "missing --save <out.fl5> (the project is never modified in place)";
    if(err.isEmpty() && parsed.options.contains("--values")) err = parseValuesList(parsed.options.value("--values"), values);
    if(err.isEmpty() && !bRange && !parsed.options.contains("--values")) err = "no operating points: give --range <start> <end> <step> and/or --values v1,v2,...";
    int nThreads = 0;
    if(err.isEmpty() && parsed.options.contains("--threads"))
    {
        bool bOk = false;
        nThreads = parsed.options.value("--threads").toInt(&bOk);
        if(!bOk || nThreads<1 || nThreads>MAX_THREADS) err = QString("--threads must be an integer from 1 to %1 (found '%2')").arg(MAX_THREADS).arg(parsed.options.value("--threads"));
    }
    // viscous extensions: the options stored with the polar (none with --ext-clear), changed by --ext, --props and --elastic;
    // the files and the --ext syntax are checked here, the combination with the stored options once the polar is loaded
    bool const bExtClear = parsed.hasFlag("--ext-clear");
    QString const extText = parsed.options.value("--ext");
    if(err.isEmpty() && !extText.isEmpty())
    {
        ViscExtOptions check;
        std::string exterr;
        if(!check.fromKeyValues(extText.toStdString(), exterr)) err = "--ext: " + QString::fromStdString(exterr);
    }
    // propeller slipstream: the propellers are defined in a JSON file; --props replaces the stored propellers and turns the slipstream on
    std::vector<PropDef> cmdProps;
    if(err.isEmpty() && parsed.options.contains("--props"))
    {
        QString properr;
        if(!propjson::readFile(parsed.options.value("--props"), cmdProps, properr)) err = "--props: " + properr;
        else if(cmdProps.empty()) err = "--props: the file defines no propeller";
    }
    // item 15: the structure file replaces the stored one and turns the aeroelastic option on
    ElasticModel cmdElastic;
    if(err.isEmpty() && parsed.options.contains("--elastic"))
    {
        QString elasticErr;
        if(!io::readElasticModel(parsed.options.value("--elastic"), cmdElastic, elasticErr)) err = "--elastic: " + elasticErr;
    }
    if(!err.isEmpty()) return usageError("run-polar: "+err);

    QStringList merged;
    values = uniqueSorted(values, merged);
    if(int(values.size())>MAX_POINTS) return usageError(QString("run-polar: %1 operating points requested, the limit is %2").arg(values.size()).arg(MAX_POINTS));
    if(!merged.isEmpty()) ctx.warnings.append(QString("duplicate values merged (closer than %1): %2").arg(VALUE_MERGE_TOL).arg(merged.join(", ")));

    QString projectPath = parsed.positionals.at(0);
    QString planeName = parsed.options.value("--plane");
    QString polarName = parsed.options.value("--polar");
    QString savePath = parsed.options.value("--save");
    QString csvPath = parsed.options.value("--csv");
    QString logPath = parsed.options.value("--log");
    QString stripCsvPath = parsed.options.value("--strip-csv");
    QString blCsvPath = parsed.options.value("--bl-csv");

    if(sameFile(projectPath, savePath))
        return fail(QString("--save %1 is the input project; the input is never modified, give another file").arg(savePath));
    if(QFileInfo::exists(savePath) && !parsed.hasFlag("--force"))
        return fail(QString("--save file %1 exists; use --force to overwrite it").arg(savePath));
    for(QString const &outPath : {csvPath, logPath, stripCsvPath, blCsvPath})
    {
        if(outPath.isEmpty()) continue;
        if(sameFile(projectPath, outPath) || sameFile(savePath, outPath))
            return fail(QString("the output file %1 is a project file; give another file").arg(outPath));
        if(QFileInfo::exists(outPath) && !parsed.hasFlag("--force"))
            return fail(QString("the output file %1 exists; use --force to overwrite it").arg(outPath));
    }

    ObjectGuard guard;
    err = loadProjectFile(projectPath, ctx.warnings);
    if(!err.isEmpty()) return fail(err);

    Plane *pPlane = Objects3d::plane(planeName.toStdString());
    if(!pPlane)
        return fail(QString("plane '%1' not found in %2; available planes: %3").arg(planeName, projectPath, planeNamesList()));
    PlanePolar *pPolar = Objects3d::wPolar(pPlane, polarName.toStdString());
    if(!pPolar)
        return fail(QString("polar '%1' not found for plane '%2'; available polars: %3").arg(polarName, planeName, polarNamesList(pPlane->name())));

    // the effective viscous extension options; checked as a whole, as the command line options alone were before
    EffectiveExt ext;
    err = makeEffectiveExt(bExtClear ? ViscExtOptions() : pPolar->viscExt(), extText,
                           parsed.options.contains("--props") ? &cmdProps : nullptr,
                           parsed.options.contains("--elastic") ? &cmdElastic : nullptr, ext);
    if(!err.isEmpty()) return usageError("run-polar: "+err);
    if(bExtClear && pPolar->viscExt()!=ViscExtOptions())
        ctx.warnings.append(QString("--ext-clear: the options stored with the polar (%1) are ignored and replaced in the saved project")
                            .arg(QString::fromStdString(pPolar->viscExt().toString())));
    ViscExtOptions const &viscExt = ext.opts;

    VariableInfo var;
    if(pPolar->isType8())
        return fail(QString("polar '%1' is of type T8, which needs (alpha, beta, speed) triples; run-polar supports T1 to T7").arg(polarName));
    if(!variableOf(*pPolar, var))
        return fail(QString("polar '%1' is of type %2, which cannot be run; run-polar supports T1 to T7").arg(polarName, polarTypeName(pPolar->type())));
    if(!pPolar->isPanelMethod())
        return fail(QString("polar '%1' uses the LLT method, which run-polar does not support (panel and VLM methods only)").arg(polarName));
    if(viscExt.m_bAeroelastic && (!pPolar->isType123() || pPolar->isTriLinearMethod()))
        return fail(QString("polar '%1': the aeroelastic option (--elastic) is implemented for T1, T2 and T3 polars with the VLM, quad panel or uniform triangle methods only%2")
                    .arg(polarName, ext.note({"elastic"})));
    if(pPolar->planeName()!=pPlane->name())
        return fail(QString("polar '%1' belongs to plane '%2', not '%3'").arg(polarName, QString::fromStdString(pPolar->planeName()), planeName));

    // Ncrit band: checked before anything runs
    bool const bBand = viscExt.m_NcritBand!=ViscExtOptions::NcritBandOff;
    ncritband::Band band;
    if(bBand)
    {
        std::string why;
        if(!ncritband::isApplicable(*pPolar, why)) return fail(QString::fromStdString(why) + ext.note({"ncrit_band"}));
        if(!ncritband::computeBand(viscExt.m_Tu_pct, pPolar->NCrit(), band, why)) return fail(QString::fromStdString(why) + ext.note({"ncrit_band"}));
        if(band.m_bClamped) ctx.warnings.append(QString::fromStdString(band.m_Message));
        ctx.err << "Ncrit band at Tu = " << band.m_Tu_pct << " %: low " << band.m_Low << ", nominal " << band.m_Nominal
                << ", high " << band.m_High << " (Mack " << band.m_Mack << ")\n";
    }

    if(pPlane->isXflType())
    {
        // as XPlane::onCalculate(), xplane.cpp:4742: all the foils of the plane must be in the project
        PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(pPlane);
        QStringList missing;
        for(int iw=0; iw<pPlaneXfl->nWings(); iw++)
        {
            WingXfl const *pWing = pPlaneXfl->wingAt(iw);
            for(int l=0; l<pWing->nSections(); l++)
            {
                for(std::string const &foilName : {pWing->rightFoilName(l), pWing->leftFoilName(l)})
                    if(!Objects2d::foil(foilName) && !missing.contains(QString::fromStdString(foilName))) missing.append(QString::fromStdString(foilName));
            }
        }
        if(!missing.isEmpty()) return fail(QString("plane '%1': foil(s) not found in the project: %2; nothing computed").arg(planeName, missing.join(", ")));
    }

    int nPOppsBefore = countPolarPOpps(pPlane->name(), pPolar->name());
    int nRowsBefore = pPolar->dataSize();

    // the effective options are written into the polar: the task takes them from it, and --save stores them with the results
    pPolar->setViscExt(viscExt);

    // the same polar, plane and settings as the GUI would use
    refreshPolarFromPlane(*pPlane, *pPolar, ctx);
    prepareMesh(*pPlane, *pPolar);

    // hysteresis sweep (--ext hysteresis=1): the range is run up, then down on a copy of the polar, continued from the last point
    bool const bHysteresis = viscExt.m_bHysteresis;
    QString const downName = polarName + " down";
    if(bHysteresis && Objects3d::wPolar(pPlane, downName.toStdString()))
        return fail(QString("hysteresis: the plane '%1' already has a polar '%2', which would receive the down sweep; rename or delete it").arg(planeName, downName));

    QElapsedTimer clock;
    clock.start();

    Task3d::setCancelled(false);
    TriMesh::setCancelled(false);
    PlaneTask task;
    setupTask(task, pPlane, pPolar, values);

    // PanelAnalysis::s_MaxThreads is global: restored after the run
    if(nThreads>0) PanelAnalysis::setMaxThreadCount(nThreads);
    ctx.err << "running " << polarTypeName(pPolar->type()) << " polar '" << polarName << "' of plane '" << planeName << "' at "
            << int(values.size()) << " point(s)" << (bHysteresis ? ", up then down" : "") << "\n";
    ctx.err.flush();

    task.setAnalysisStatus(xfl::RUNNING);
    task.run();

    // the log of the task: it queues the messages when nobody reads them, so that it is complete here
    QString taskLog = takeTaskLog(task);

    // the Ncrit band runs: copies of the polar at the low and high Ncrit, added to the project copy
    BandRun bandLow, bandHigh;
    if(bBand)
    {
        ctx.err << "running the Ncrit band polars\n";
        ctx.err.flush();
        bandLow  = runBandPolar(pPlane, *pPolar, band.m_Low,  values, taskLog, ctx);
        bandHigh = runBandPolar(pPlane, *pPolar, band.m_High, values, taskLog, ctx);
        prepareMesh(*pPlane, *pPolar);   // the plane's meshes as for the main polar again
    }

    PlaneTask taskDown;
    PlanePolar *pDown = nullptr;
    if(bHysteresis)
    {
        pDown = new PlanePolar;
        pDown->duplicateSpec(pPolar);
        pDown->setPlaneName(pPlane->name());
        pDown->setName(downName.toStdString());
        // the copy has the effective options (duplicateSpec); it is one sweep, a run of it does not make a copy of the copy
        ViscExtOptions downExt = pDown->viscExt();
        downExt.m_bHysteresis = false;
        pDown->setViscExt(downExt);
        Objects3d::insertPlPolar(pDown); // owned by the object store from here
        refreshPolarFromPlane(*pPlane, *pDown, ctx);
        prepareMesh(*pPlane, *pDown);
        Task3d::setCancelled(false);
        TriMesh::setCancelled(false);
        std::vector<double> const valuesDown(values.rbegin(), values.rend());
        setupTask(taskDown, pPlane, pDown, valuesDown);
        std::vector<double> d1, d2;
        task.decamberState(d1, d2);
        taskDown.setDecamberStart(d1, d2); // continuation from the last point of the up sweep
        taskDown.setAnalysisStatus(xfl::RUNNING);
        taskDown.run();
        taskLog += "\n--- hysteresis: down sweep on polar '" + downName + "' ---\n" + takeTaskLog(taskDown);
        prepareMesh(*pPlane, *pPolar);
    }
    double elapsed_s = double(clock.elapsed())/1000.0;

    // the decambering report of an operating point, matched by its variable's value
    auto decamberJson = [&](PlaneTask const &t, double key) -> QJsonValue
    {
        for(decambering::PointReport const &rep : t.decamberReports())
        {
            if(std::abs(rep.opp-key)>=VALUE_MERGE_TOL) continue;
            QJsonObject o;
            QJsonArray branches;
            for(decambering::BranchReport const &b : rep.branches)
            {
                QJsonObject bo;
                bo["start"] = QString::fromStdString(b.start);
                bo["CL"] = ctx.num(b.CL, "decambering branch CL");
                bo["Cm"] = ctx.num(b.Cm, "decambering branch Cm");
                bo["converged"] = b.converged;
                bo["distinct"] = b.distinct;
                bo["iterations"] = b.iterations;
                branches.append(bo);
            }
            o["branches"] = branches;
            o["stored_start"] = rep.stored>=0 ? QString::fromStdString(rep.branches.at(rep.stored).start) : QString();
            o["start_dependent"] = rep.startDependent;
            QJsonArray hist;
            for(double h : rep.residualHistory) hist.append(ctx.num(h, "decambering residual"));
            o["residual_history"] = hist;
            o["clamped_strips"] = rep.nClamped;
            return o;
        }
        return QJsonValue(QJsonValue::Undefined);
    };

    // the stored points: those of the up sweep, then (hysteresis) those of the down sweep
    std::vector<PlaneOpp*> stored = task.planeOppList();
    std::vector<bool> isDown(stored.size(), false);
    if(bHysteresis)
    {
        for(PlaneOpp *pOpp : taskDown.planeOppList())
        {
            stored.push_back(pOpp);
            isDown.push_back(true);
        }
    }
    QJsonArray resultsJson, downJson, droppedJson;
    QStringList csvRows;
    QStringList csvHeader;
    std::vector<double> storedKeys, droppedKeys, storedDownKeys;
    std::vector<StripCsvPoint> stripPoints;
    int nStored = 0, nDropped = 0, nOutOfRange = 0;
    for(size_t is=0; is<stored.size(); is++)
    {
        PlaneOpp *pOpp = stored.at(is);
        bool const bDown = isDown.at(is);
        PlanePolar &pol = bDown ? *pDown : *pPolar;
        QString const branch = !bHysteresis ? QString() : (bDown ? QString("down") : QString("up"));
        QString const branchNote = branch.isEmpty() ? QString() : " ("+branch+")";
        QString bad = firstNonFinite(*pOpp, pol);
        if(!bad.isEmpty())
        {
            // the task has already stored it: removed again, never saved with a NaN
            QJsonObject d;
            d[var.key] = ctx.num(keyOf(*pOpp), "dropped point value");
            d["reason"] = QString("%1 is NaN or infinite").arg(bad);
            if(!branch.isEmpty()) d["branch"] = branch;
            droppedJson.append(d);
            nDropped++;
            droppedKeys.push_back(keyOf(*pOpp));
            removePolarRowOf(pol, *pOpp);
            Objects3d::deletePlaneOpp(pOpp);
            continue;
        }

        QList<Column> cols = oppColumns(*pOpp, pol);
        if(viscExt.m_bTailWake)
        {
            // tail dynamic pressure ratio eta_t: strip-area weighted mean over the elevator strips (NaN, reported as null, if not computed)
            double etaT = std::nan("");
            PlaneXfl const *pXfl = dynamic_cast<PlaneXfl const*>(pPlane);
            if(pXfl)
            {
                double areaSum = 0.0, etaSum = 0.0;
                for(int iw=0; iw<pXfl->nWings() && iw<pOpp->nWOpps(); iw++)
                {
                    SpanDistribs const &sd = pOpp->WOpp(iw).m_SpanDistrib;
                    double e = tailwake::meanTailEta(*pXfl->wingAt(iw), sd);
                    if(!std::isfinite(e)) continue;
                    double a = std::accumulate(sd.m_StripArea.begin(), sd.m_StripArea.end(), 0.0);
                    areaSum += a;
                    etaSum  += a*e;
                }
                if(areaSum>0.0) etaT = etaSum/areaSum;
            }
            cols.append({"eta_t", etaT});
        }
        if(viscExt.m_bAeroelastic)
        {
            // item 15: the first elastic wing's tip (y > 0 side); every wing in the "aeroelastic" object
            AeroelasticResult const &ae = pOpp->m_Aeroelastic;
            bool const bTip = ae.m_bValid && !ae.m_TipTwist_deg.empty();
            cols.append({"tip_twist_deg", bTip ? ae.m_TipTwist_deg.front() : std::nan("")});
            cols.append({"tip_defl_m",    bTip ? ae.m_TipDefl_m.front()    : std::nan("")});
            cols.append({"elastic_iter",  ae.m_bValid ? double(ae.m_nIter) : std::nan("")});
        }
        QJsonObject o;
        QStringList row;
        for(Column const &c : cols)
        {
            o[c.name] = ctx.num(c.value, QString("%1=%2: %3").arg(var.key).arg(keyOf(*pOpp)).arg(c.name));
            if(csvRows.isEmpty()) csvHeader << c.name;
            row << csvNumber(c.value);
        }
        if(viscExt.m_bStallDiagnostics)
        {
            std::vector<SpanDistribs const*> sds;
            for(int iw=0; iw<pOpp->nWOpps(); iw++) sds.push_back(&pOpp->WOpp(iw).m_SpanDistrib);
            StallDiag::Summary const sum = StallDiag::summarize(sds);
            QJsonObject sd;
            sd["available"] = sum.bValid;
            if(sum.bValid)
            {
                sd["strips"] = sum.nStrips;
                sd["strips_stall_cell"] = sum.nStallCell;
                sd["strips_le_stall"] = sum.nLEStall;
                sd["strips_cl_margin"] = sum.nStallMargin;
                sd["strips_any"] = sum.nAny;
                sd["strips_clamped"] = sum.nClamped;
                sd["area_fraction_stall_cell"] = ctx.num(sum.fracStallCell, "stall cell area fraction");
                sd["area_fraction_le_stall"] = ctx.num(sum.fracLEStall, "LE stall area fraction");
                sd["area_fraction_cl_margin"] = ctx.num(sum.fracStallMargin, "Cl margin area fraction");
                sd["area_fraction_any"] = ctx.num(sum.fracAny, "any stall flag area fraction");
                if(sum.firstStrip>=0)
                {
                    QJsonObject first;
                    first["wing"] = sum.firstWing;
                    first["strip"] = sum.firstStrip;
                    first["y_m"] = ctx.num(sum.firstY_m, "first stalling strip y");
                    first["flags"] = sum.firstFlags;
                    sd["first_strip"] = first;
                }
            }
            o["stall_diagnostics"] = sd;
        }
        if(viscExt.propActive())
        {
            // the disks at this point (thrust and torque are reported separately; added to the forces only with prop_forces=1)
            std::vector<propslip::DiskState> disks;
            std::string diskerr;
            QJsonArray props;
            Vector3d const VInf = objects::windDirection(pOpp->alpha(), pOpp->beta())*pOpp->QInf();
            if(propslip::makeDiskStates(viscExt.m_Props, VInf, pPolar->density(), disks, diskerr))
            {
                for(size_t ip=0; ip<disks.size(); ip++)
                {
                    QJsonObject p;
                    p["name"] = QString::fromStdString(viscExt.m_Props.at(ip).m_Name);
                    p["thrust_N"] = ctx.num(disks.at(ip).m_T, "propeller thrust");
                    p["torque_Nm"] = ctx.num(disks.at(ip).m_Q, "propeller torque");
                    p["v_axial_ms"] = ctx.num(disks.at(ip).m_Vax, "propeller axial speed");
                    p["induction_a"] = ctx.num(disks.at(ip).m_a, "propeller induction");
                    props.append(p);
                }
            }
            else ctx.warnings.append(QString("%1=%2: %3").arg(var.key).arg(keyOf(*pOpp), 0, 'g', 10).arg(QString::fromStdString(diskerr)));
            o["propellers"] = props;

            // the share of each wing in the inviscid coefficients, referred to the polar's reference area and chord,
            // to show where the slipstream acts
            double const S = pPolar->referenceArea(), c = pPolar->referenceChordLength();   // m2, m
            QJsonArray wings;
            for(int iw=0; iw<pOpp->nWOpps() && S>0.0 && c>0.0; iw++)
            {
                AeroForces const &waf = pOpp->WOpp(iw).aeroForces();
                QJsonObject w;
                w["name"] = QString::fromStdString(pOpp->WOpp(iw).wingName());
                w["CL"]  = ctx.num(waf.CL() *waf.refArea()/S, "wing CL");
                w["CDi"] = ctx.num(waf.CDi()*waf.refArea()/S, "wing CDi");
                w["Cmi"] = ctx.num(waf.Cmi()*waf.refArea()*waf.refChord()/S/c, "wing Cmi");
                wings.append(w);
            }
            o["wings"] = wings;
            o["cdi_valid"] = false;   // see r.json["propellers"]["cdi_note"]
        }
        if(viscExt.m_bSurrogateFallback)
        {
            // item 13: strips whose Cd and XTr come from the NeuralFoil surrogate (XFoil on the fly did not converge)
            int nSurrogate = 0;
            for(int iw=0; iw<pOpp->nWOpps(); iw++)
            {
                StripExt const &ext = pOpp->WOpp(iw).m_SpanDistrib.m_Ext;
                for(int m=0; m<ext.size(); m++)
                    if(ext.hasFlag(m, StripExt::Surrogate)) nSurrogate++;
            }
            o["surrogate_strips"] = nSurrogate;
            if(nSurrogate>0)
                ctx.warnings.append(QString("%1=%2: %3 strips from the NeuralFoil surrogate, XFoil did not converge there (see the log)")
                                    .arg(var.key).arg(keyOf(*pOpp), 0, 'g', 10).arg(nSurrogate));
        }
        bool bOut = pOpp->isOut();
        o["outside_foil_polar_range"] = bOut;
        if(bOut)
        {
            nOutOfRange++;
            ctx.warnings.append(QString("%1=%2%3: viscous interpolation outside the foil polars (%4)").arg(var.key).arg(keyOf(*pOpp), 0, 'g', 10)
                                .arg(branchNote, QString::fromStdString(pOpp->m_ViscClampSummary)));
        }
        if(pOpp->m_Aeroelastic.m_bValid)
        {
            AeroelasticResult const &ae = pOpp->m_Aeroelastic;
            QJsonObject a;
            a["converged"] = ae.m_bConverged;
            a["iterations"] = ae.m_nIter;
            a["max_dtheta_deg"] = ctx.num(ae.m_MaxDelta_deg, "aeroelastic max twist change");
            QJsonArray wings;
            for(size_t iw=0; iw<ae.m_WingNames.size(); iw++)
            {
                QJsonObject w;
                w["wing"] = QString::fromStdString(ae.m_WingNames.at(iw));
                w["tip_twist_deg"] = ctx.num(ae.m_TipTwist_deg.at(iw), "aeroelastic tip twist");
                w["tip_deflection_m"] = ctx.num(ae.m_TipDefl_m.at(iw), "aeroelastic tip deflection");
                wings.append(w);
            }
            a["wings"] = wings;
            o["aeroelastic"] = a;
        }
        if(!pOpp->m_ViscClampSummary.empty()) o["viscous_clamp"] = QString::fromStdString(pOpp->m_ViscClampSummary);
        if(pOpp->m_BodyBL.m_bValid)
        {
            // CD = D/q / reference area; x_tr_over_L = -1 if the body boundary layer stays laminar
            BodyBLResult const &bb = pOpp->m_BodyBL;
            double const sref = pPolar->referenceArea();
            QJsonObject b;
            b["x_tr_over_L"]    = ctx.num(bb.m_XTrOverL, QString("%1=%2: body_bl.x_tr_over_L").arg(var.key).arg(keyOf(*pOpp)));
            b["CD_body"]        = ctx.num(bb.m_DragOverQ_m2/sref, QString("%1=%2: body_bl.CD_body").arg(var.key).arg(keyOf(*pOpp)));
            b["CD_flatplate"]   = ctx.num(bb.m_FlatPlateOverQ_m2/sref, QString("%1=%2: body_bl.CD_flatplate").arg(var.key).arg(keyOf(*pOpp)));
            b["x_sep_over_L"]   = ctx.num(bb.m_XSepOverL, QString("%1=%2: body_bl.x_sep_over_L").arg(var.key).arg(keyOf(*pOpp)));
            b["Ue_from_cp"]     = bb.m_bEdgeVelocityFromCp;
            b["ue_source"]      = bb.m_bEdgeVelocityFromCp ? "panel_cp" : (bb.m_bUeFallback ? "freestream_fallback" : "freestream");
            o["body_bl"] = b;
        }
        if(csvRows.isEmpty()) csvHeader << "outside_foil_polar_range";
        row << (bOut ? "1" : "0");
        if(bBand)
        {
            // [low, nominal, high]; null where a band run has no point at this value
            std::array<double, 3> const lo = bandLow.at(keyOf(*pOpp));
            std::array<double, 3> const hi = bandHigh.at(keyOf(*pOpp));
            AeroForces const &af = pOpp->aeroForces();
            std::array<double, 3> const nom = {af.CL(), af.CDi()+af.CDv(), af.Cm()};
            auto triple = [](double l, double n, double h)
            {
                QJsonArray a;
                for(double v : {l, n, h}) a.append(std::isfinite(v) ? QJsonValue(v) : QJsonValue(QJsonValue::Null));
                return a;
            };
            QJsonObject b;
            b["ncrit"] = triple(band.m_Low, band.m_Nominal, band.m_High);
            b["CL"] = triple(lo[0], nom[0], hi[0]);
            b["CD"] = triple(lo[1], nom[1], hi[1]);
            b["Cm"] = triple(lo[2], nom[2], hi[2]);
            o["band"] = b;
            if(!std::isfinite(lo[0]) || !std::isfinite(hi[0]))
                ctx.warnings.append(QString("%1=%2: a Ncrit band run has no converged point here; its band values are null")
                                    .arg(var.key).arg(keyOf(*pOpp), 0, 'g', 10));
            if(csvRows.isEmpty()) csvHeader << "CL_lo" << "CL_hi" << "CD_lo" << "CD_hi" << "Cm_lo" << "Cm_hi";
            row << csvNumber(lo[0]) << csvNumber(hi[0]) << csvNumber(lo[1]) << csvNumber(hi[1]) << csvNumber(lo[2]) << csvNumber(hi[2]);
        }
        if(bHysteresis)
        {
            if(csvRows.isEmpty()) csvHeader << "branch";
            row << branch;
            o["branch"] = branch;
        }
        QJsonValue const dec = decamberJson(bDown ? taskDown : task, keyOf(*pOpp));
        if(!dec.isUndefined())
        {
            o["decamber"] = dec;
            if(dec.toObject().value("start_dependent").toBool())
                ctx.warnings.append(QString("%1=%2%3: the decambering has several solution branches; the stored one depends on the start guess (see decamber.branches)")
                                    .arg(var.key).arg(keyOf(*pOpp), 0, 'g', 10).arg(branchNote));
        }
        csvRows.append(row.join(','));
        (bDown ? downJson : resultsJson).append(o);
        (bDown ? storedDownKeys : storedKeys).push_back(keyOf(*pOpp));
        StripCsvPoint sp{keyOf(*pOpp), pOpp};
        sp.branch = branch;
        stripPoints.push_back(sp);
        nStored++;
    }

    // requested values without a stored point
    QJsonArray missingJson, missingDownJson;
    for(double v : values)
    {
        bool bFound = false;
        for(double k : storedKeys)  if(std::abs(k-v)<VALUE_MERGE_TOL) {bFound = true; break;}
        for(double k : droppedKeys) if(std::abs(k-v)<VALUE_MERGE_TOL) {bFound = true; break;}  // reported under non_finite
        if(!bFound) missingJson.append(ctx.num(v, "missing value"));
        if(bHysteresis)
        {
            bool bFoundDown = false;
            for(double k : storedDownKeys) if(std::abs(k-v)<VALUE_MERGE_TOL) {bFoundDown = true; break;}
            for(double k : droppedKeys)    if(std::abs(k-v)<VALUE_MERGE_TOL) {bFoundDown = true; break;}
            if(!bFoundDown) missingDownJson.append(ctx.num(v, "missing value (down)"));
        }
    }
    int nMissing = int(missingJson.size()) + int(missingDownJson.size());

    // problems reported by the task
    QJsonArray notable;
    int nNotable = 0;
    for(QString const &line : taskLog.split('\n'))
    {
        if(line.trimmed().isEmpty() || !isNotableLine(line)) continue;
        if(nNotable++<MAX_LOG_LINES) notable.append(line.trimmed());
    }
    if(nNotable>MAX_LOG_LINES) ctx.warnings.append(QString("%1 problem lines in the task log, the first %2 are in task.messages; use --log for the full log").arg(nNotable).arg(MAX_LOG_LINES));
    bool const bTaskErrors   = task.hasErrors()  || (bHysteresis && taskDown.hasErrors());
    bool const bTaskWarnings = task.hasWarning() || (bHysteresis && taskDown.hasWarning());
    if(bTaskErrors) ctx.warnings.append("the task reports errors (see task.messages and --log)");
    else if(bTaskWarnings) ctx.warnings.append("the task reports warnings (see task.messages and --log)");

    Result r;
    r.json["plane"] = planeName;
    r.json["polar"] = polarName;
    r.json["type"] = polarTypeName(pPolar->type());
    QJsonObject variable;
    variable["key"] = var.key;
    variable["unit"] = var.unit;
    variable["meaning"] = var.meaning;
    r.json["variable"] = variable;
    r.json["viscous"] = pPolar->isViscous();
    if(viscExt!=ViscExtOptions())
    {
        // the effective options, stored with the polar in the saved project
        r.json["ext"] = QString::fromStdString(viscExt.toString());
        r.json["ext_source"] = ext.source();
    }
    if(viscExt.propActive())
    {
        QJsonObject p;
        if(parsed.options.contains("--props")) p["file"] = QFileInfo(parsed.options.value("--props")).absoluteFilePath();
        else p["file"] = "stored with the polar";
        p["count"] = int(viscExt.m_Props.size());
        p["forces_included"] = viscExt.m_bPropForces;
        p["cdi_valid"] = false;
        p["cdi_note"] = "with the slipstream, CDi is the Trefftz plane drag of the wake in the free stream plus the near-field "
                        "Kutta-Joukowski force of the slipstream velocities (swirl recovery thrust); it is not a valid induced drag "
                        "for performance, and CD inherits it. The split is in the log";
        p["model"] = "actuator disk, momentum theory, uniform loading, slipstream tube with free-vortex swirl with a Lamb-Oseen core; see meta/doc/viscous_extensions.md section 8";
        r.json["propellers"] = p;
    }
    if(viscExt.m_bAeroelastic) r.json["elastic_file"] = QString::fromStdString(viscExt.m_Elastic.m_FilePath);
    if(bBand)
    {
        QJsonObject b;
        b["tu_pct"] = band.m_Tu_pct;
        QString const preset = QString::fromStdString(ncritband::presetName(band.m_Tu_pct));
        if(!preset.isEmpty()) b["tu_preset"] = preset;
        b["correlation"] = "DLR (van Ingen 2008, Heintz & Scholz 2023 eqs. 12-13): low = 2.13 - 6.18 log10(Tu%), high = 5 - 6.18 log10(Tu%); nominal = the polar's NCrit";
        b["ncrit_low"] = band.m_Low;
        b["ncrit_nominal"] = band.m_Nominal;
        b["ncrit_high"] = band.m_High;
        b["ncrit_mack_info"] = band.m_Mack;
        b["clamped"] = band.m_bClamped;
        QJsonArray polars;
        for(BandRun const *pRun : {&bandLow, &bandHigh})
        {
            QJsonObject p;
            p["name"] = pRun->polarName;
            p["ncrit"] = pRun->ncrit;
            p["stored"] = int(pRun->keys.size());
            p["non_finite_dropped"] = pRun->nDropped;
            p["errors"] = pRun->bErrors;
            polars.append(p);
        }
        b["polars"] = polars;
        r.json["ncrit_band"] = b;
    }
    r.json["units"] = UNITS_TEXT;
    r.json["conventions"] = CONVENTIONS_TEXT;
    QJsonArray reqJson;
    for(double v : values) reqJson.append(v);
    r.json["values"] = reqJson;
    QJsonObject counts;
    counts["requested"] = int(values.size())*(bHysteresis ? 2 : 1);
    counts["converged"] = nStored+nDropped;
    counts["stored"] = nStored;
    counts["non_finite_dropped"] = nDropped;
    counts["missing"] = nMissing;
    counts["outside_foil_polar_range"] = nOutOfRange;
    counts["polar_points_before"] = nRowsBefore;
    counts["polar_points_after"] = pPolar->dataSize();
    counts["operating_points_before"] = nPOppsBefore;
    counts["operating_points_after"] = countPolarPOpps(pPlane->name(), pPolar->name());
    r.json["points"] = counts;
    r.json["missing_values"] = missingJson;
    r.json["non_finite"] = droppedJson;
    r.json["results"] = resultsJson;
    if(bHysteresis)
    {
        // up: the requested values in increasing order (also in "results"); down: decreasing, continued from the last up point,
        // stored in the polar "<name> down"
        r.json["up"] = resultsJson;
        r.json["down"] = downJson;
        r.json["down_polar"] = downName;
        r.json["missing_values_down"] = missingDownJson;
    }
    QJsonObject taskJson;
    taskJson["errors"] = bTaskErrors;
    taskJson["warnings"] = bTaskWarnings;
    taskJson["messages"] = notable;
    if(nThreads>0) taskJson["threads"] = nThreads; else taskJson["threads"] = "library default";
    r.json["task"] = taskJson;
    r.json["elapsed_s"] = elapsed_s;

    if(nThreads>0) PanelAnalysis::setMaxThreadCount(1); // library default, panelanalysis.cpp:55

    if(!logPath.isEmpty())
    {
        QString werr;
        if(!writeFileAtomic(logPath, taskLog.toUtf8(), werr)) ctx.warnings.append("the log file was not written: "+werr);
        else r.json["log"] = QFileInfo(logPath).absoluteFilePath();
    }

    if(nStored==0)
    {
        r.code = EXIT_FAILED;
        r.error = QString("no operating point was computed (%1 requested); nothing saved; see task.messages").arg(values.size()*(bHysteresis ? 2 : 1));
        return r;
    }

    if(!csvPath.isEmpty())
    {
        QString text = csvHeader.join(',') + "\n" + csvRows.join('\n') + "\n";
        QString werr;
        if(!writeFileAtomic(csvPath, text.toUtf8(), werr)) return fail("could not write the CSV: "+werr);
        r.json["csv"] = QFileInfo(csvPath).absoluteFilePath();
    }

    if(!stripCsvPath.isEmpty())
    {
        QString werr;
        if(!writeFileAtomic(stripCsvPath, stripCsvText(var.key, stripPoints).toUtf8(), werr)) return fail("could not write the strip CSV: "+werr);
        r.json["strip_csv"] = QFileInfo(stripCsvPath).absoluteFilePath();
    }

    if(!blCsvPath.isEmpty())
    {
        QString werr;
        int nBLRows = 0;
        QString const text = blCsvText(var.key, stripPoints, nBLRows);
        if(!writeFileAtomic(blCsvPath, text.toUtf8(), werr)) return fail("could not write the BL CSV: "+werr);
        r.json["bl_csv"] = QFileInfo(blCsvPath).absoluteFilePath();
        if(nBLRows==0)
            ctx.warnings.append("--bl-csv: no boundary layer was captured; it needs --ext bl=1 and a viscous polar with XFoil on-the-fly calculations");
    }

    err = saveProjectAtomic(savePath);
    if(!err.isEmpty()) return fail(err);
    ctx.err << "project saved to " << savePath << "\n";
    r.json["saved"] = QFileInfo(savePath).absoluteFilePath();

    if(nMissing>0 || nDropped>0)
    {
        r.code = EXIT_FAILED;
        r.error = QString("%1 of %2 operating points stored (%3 not computed, %4 with NaN or infinity dropped); the stored points are saved in %5")
                  .arg(nStored).arg(values.size()*(bHysteresis ? 2 : 1)).arg(nMissing).arg(nDropped).arg(savePath);
    }
    return r;
}
