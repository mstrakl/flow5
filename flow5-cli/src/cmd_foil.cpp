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
 * "foil" commands: foil design operations on the foils of a project or of .dat files, headless.
 * Each operation reproduces the library call sequence of the corresponding dialog in
 * flow5-app/interfaces/editors/foiledit/ (cited at each operation) and stores the result like the GUI does:
 * as a new foil (XDirect::addNewFoil -> Objects2d::insertThisFoil), which replaces a foil of the same name
 * together with its foil polars and operating points. Planes refer to foils by name and are not touched.
 * The inputs are never modified: the result goes to a copy of the project (--save) and/or a .dat file (-o).
 */

#include <cmath>
#include <functional>
#include <memory>

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>

#include <api/foil.h>
#include <api/objects2d.h>
#include <api/objects2d_globals.h>
#include <api/objects3d.h>
#include <api/oppoint.h>
#include <api/planeopp.h>
#include <api/polar.h>
#include <api/planepolar.h>
#include <api/plane.h>
#include <api/wingxfl.h>
#include <api/geom_params.h>
#include <api/neuralfoil.h>
#include <api/xfoiltask.h>
#include <xfoil.h>

#include "cli_common.h"

namespace
{
    using namespace cli;

    constexpr int    NACA_PANELS_DEFAULT = 100;     /**< foilnacadlg.cpp:36 */
    constexpr int    NACA_PANELS_MIN     = 10;      /**< foilnacadlg.cpp:57 */
    constexpr int    NACA_PANELS_MAX     = 10000;   /**< foilnacadlg.cpp:75 */
    constexpr int    REPANEL_NODES_MIN   = 3;       /**< Foil::rePanel refuses 2 or fewer; the dialog uses max(n,2) */
    constexpr int    REPANEL_NODES_MAX   = 10000;   /**< same bound as the NACA dialog; no bound in foilrepaneldlg */
    constexpr int    XFOIL_NODES_MAX     = IQX-2;   /**< foilrepaneldlg.cpp:168: "XFoil requires NPanels<=IQX-2" */
    constexpr double TEGAP_MAX           = 0.1;     /**< chord fraction; no bound in foiltegapdlg, 10 % is far beyond any real foil */
    constexpr double TEGAP_BLEND_DEFAULT = 0.8;     /**< foiltegapdlg.cpp:44 */
    constexpr double LE_BLEND_DEFAULT    = 0.1;     /**< foilledlg.cpp:46 */
    constexpr double LE_FACTOR_MAX       = 100.0;   /**< foilledlg.cpp:128 */
    constexpr double THICKNESS_MAX       = 0.5;     /**< chord fraction; no bound in foilscaledlg */
    constexpr double CAMBER_MAX          = 0.3;     /**< chord fraction, absolute value; no bound in foilscaledlg */
    constexpr double SCALE_WARN_TOL      = 1.e-4;   /**< chord fraction: warn if the achieved thickness/camber differs more from the request */
    constexpr double SCALE_WARN_TOL_X    = 0.02;    /**< chord fraction: the positions are taken on the camber line points (spacing up to ~0.03 chord) */
    constexpr double NO_CAMBER_LIMIT     = 1.e-4;   /**< foilscaledlg.cpp:231: a foil with less camber has no camber to scale */

    QStringList const targetValueOptions = {"--save", "-o", "--name", "--project"};
    QStringList const targetFlagOptions  = {"--replace", "--force"};

    // ---------------------------------------------------------------- arguments

    /** Reads a finite number in [lo, hi] from an option, if present. @return an error message or an empty string */
    QString readNumber(ParsedArgs const &p, QString const &opt, double lo, double hi, double &value, bool &bGiven)
    {
        bGiven = p.options.contains(opt);
        if(!bGiven) return QString();
        QString text = p.options.value(opt).trimmed();
        bool bOk = false;
        double v = text.toDouble(&bOk);
        if(!bOk || !std::isfinite(v))
            return QString("option %1: expected a finite number, found '%2'").arg(opt, text);
        if(v<lo || v>hi)
            return QString("option %1: expected a value in [%2, %3], found %4").arg(opt).arg(lo).arg(hi).arg(v);
        value = v;
        return QString();
    }

    QString readInt(ParsedArgs const &p, QString const &opt, int lo, int hi, int &value, bool &bGiven)
    {
        bGiven = p.options.contains(opt);
        if(!bGiven) return QString();
        QString text = p.options.value(opt).trimmed();
        bool bOk = false;
        int v = text.toInt(&bOk);
        if(!bOk) return QString("option %1: expected an integer, found '%2'").arg(opt, text);
        if(v<lo || v>hi) return QString("option %1: expected an integer in [%2, %3], found %4").arg(opt).arg(lo).arg(hi).arg(v);
        value = v;
        return QString();
    }

    QString requireOption(ParsedArgs const &p, QString const &opt, QString const &what)
    {
        if(!p.options.contains(opt)) return QString("missing %1 %2").arg(opt, what);
        return QString();
    }

    bool isProjectPath(QString const &path) {return path.endsWith(".fl5", Qt::CaseInsensitive);}
    bool isDatPath(QString const &path)     {return path.endsWith(".dat", Qt::CaseInsensitive);}

    // ---------------------------------------------------------------- sources and targets

    /** What a command reads: the project (if any) that the result is added to, and the source foils */
    struct SourceDef
    {
        QString path;       /**< a .dat file, or a project if foilName is set */
        QString foilName;   /**< the foil of the project; empty for a .dat file */
    };

    struct Sources
    {
        QString baseProject;                          /**< the project that --save copies and adds to; empty = new project */
        std::vector<std::unique_ptr<Foil>> datFoils;  /**< the foils read from .dat files */
        std::vector<Foil*> foils;                     /**< the source foils, in the order of the definitions (owned by the store or by datFoils) */
    };

    /**
     * Resolves a source argument: "<project.fl5>" with --foil <name>, or "<file.dat>".
     * @param opt the option that names the foil of a project
     */
    QString resolveSource(ParsedArgs const &p, QString const &arg, QString const &opt, SourceDef &def, QString &project)
    {
        if(isProjectPath(arg))
        {
            if(!p.options.contains(opt))
                return QString("the source %1 is a project: name the foil with %2 <name>").arg(arg, opt);
            def.path = arg;
            def.foilName = p.options.value(opt);
            if(def.foilName.trimmed().isEmpty()) return QString("option %1: the foil name is empty").arg(opt);
            if(!project.isEmpty() && project!=arg) return QString("sources come from two different projects (%1, %2)").arg(project, arg);
            project = arg;
        }
        else if(isDatPath(arg))
        {
            def.path = arg;
            def.foilName.clear();
        }
        else return QString("the source '%1' is neither a project (.fl5) nor a foil file (.dat)").arg(arg);
        return QString();
    }

    /** Checks the targets (at least one; never an input; existing files need --force) before anything is read or written */
    Result checkTargets(ParsedArgs const &p, QStringList const &inputs)
    {
        bool bSave = p.options.contains("--save");
        bool bDat  = p.options.contains("-o");
        if(!bSave && !bDat) return usageError("no target: give --save <out.fl5> and/or -o <out.dat>");
        if(p.options.contains("--project") && !bSave) return usageError("--project is the project that --save adds to; give --save too");
        if(p.hasFlag("--replace") && !bSave) return usageError("--replace applies to --save only");

        if(bSave && bDat && sameFile(p.options.value("--save"), p.options.value("-o")) )
            return fail("--save and -o designate the same file");
        if(bSave && !isProjectPath(p.options.value("--save")))
            return usageError(QString("--save: expected a file name ending in .fl5, found '%1'").arg(p.options.value("--save")));
        if(bDat && !isDatPath(p.options.value("-o")))
            return usageError(QString("-o: expected a file name ending in .dat, found '%1'").arg(p.options.value("-o")));

        for(QString const &opt : {QString("--save"), QString("-o")})
        {
            if(!p.options.contains(opt)) continue;
            QString path = p.options.value(opt);
            for(QString const &in : inputs)
                if(!in.isEmpty() && sameFile(in, path))
                    return fail(QString("%1 %2 is an input file; inputs are never modified, give another file").arg(opt, path));
            if(QFileInfo::exists(path) && !p.hasFlag("--force"))
                return fail(QString("%1 file %2 exists; use --force to overwrite it").arg(opt, path));
        }
        return Result();
    }

    /** Loads the base project and the source foils. The object stores must be guarded by the caller. */
    Result openSources(Context &ctx, ParsedArgs const &p, QString const &baseProject, QList<SourceDef> const &defs, Sources &out)
    {
        out.baseProject = baseProject;

        QStringList inputs;
        if(!baseProject.isEmpty()) inputs.append(baseProject);
        for(SourceDef const &d : defs) if(!d.path.isEmpty()) inputs.append(d.path);
        Result chk = checkTargets(p, inputs);
        if(chk.code!=EXIT_SUCCEEDED) return chk;

        if(!baseProject.isEmpty())
        {
            QString err = loadProjectFile(baseProject, ctx.warnings);
            if(!err.isEmpty()) return fail(err);
        }

        for(SourceDef const &d : defs)
        {
            if(!d.foilName.isEmpty())
            {
                Foil *pFoil = Objects2d::foil(d.foilName.toStdString());
                if(!pFoil)
                {
                    QStringList names;
                    for(std::string const &n : Objects2d::foilNames()) names.append(QString::fromStdString(n));
                    return fail(QString("foil '%1' not found in %2; available foils: %3")
                                .arg(d.foilName, d.path, names.isEmpty() ? QString("none") : names.join(", ")));
                }
                out.foils.push_back(pFoil);
            }
            else
            {
                if(!QFileInfo(d.path).isFile()) return fail(QString("foil file not found: %1").arg(d.path));
                std::unique_ptr<Foil> pFoil = std::make_unique<Foil>();
                int iLineError = 0;
                if(!foil::readFoilFile(d.path.toStdString(), pFoil.get(), iLineError))
                {
                    if(iLineError>0)
                        return fail(QString("foil file %1: line %2 is not a coordinate pair (x y) and is followed by more coordinates")
                                    .arg(d.path).arg(iLineError));
                    return fail(QString("could not read the foil file %1").arg(d.path));
                }
                if(pFoil->nBaseNodes()<4)
                    return fail(QString("foil file %1: expected at least 4 coordinate lines (x y), found %2").arg(d.path).arg(pFoil->nBaseNodes()));
                // readFoilFile names the foil after the whole path if the first line is a coordinate pair
                if(pFoil->name()==d.path.toStdString())
                {
                    pFoil->setName(QFileInfo(d.path).completeBaseName().toStdString());
                    ctx.warnings.append(QString("%1 has no name line: the foil is named after the file, '%2' (the GUI uses the full path)")
                                        .arg(d.path, QString::fromStdString(pFoil->name())));
                }
                out.foils.push_back(pFoil.get());
                out.datFoils.push_back(std::move(pFoil));
            }
        }
        return Result();
    }

    // ---------------------------------------------------------------- result

    QStringList planesUsingFoil(std::string const &foilName)
    {
        QStringList names;
        for(Plane *pPlane : Objects3d::planes())
        {
            bool bUses = false;
            for(int iw=0; iw<pPlane->nWings() && !bUses; iw++)
            {
                WingXfl const *pWing = pPlane->wing(iw);
                if(!pWing) continue;
                for(int is=0; is<pWing->nSections() && !bUses; is++)
                {
                    WingSection const &ws = pWing->section(is);
                    bUses = (ws.rightFoilName()==foilName || ws.leftFoilName()==foilName);
                }
            }
            if(bUses) names.append(QString::fromStdString(pPlane->name()));
        }
        return names;
    }

    /** Writes the foil to the .dat file given by -o (Foil::exportFoilToDat, as XDirect::onExportCurFoilToDat) */
    QString exportDat(Foil const *pFoil, QString const &path)
    {
        if(pFoil->nNodes()<3) return QString("foil '%1' has %2 nodes: nothing to export").arg(QString::fromStdString(pFoil->name())).arg(pFoil->nNodes());
        std::string text;
        pFoil->exportFoilToDat(text);
        QString err;
        if(!writeFileAtomic(path, QByteArray::fromStdString(text), err)) return err;
        return QString();
    }

    /**
     * Gives the new foil its name, stores it in the project (--save) and/or writes it to a .dat file (-o).
     * Mirrors XDirect::addNewFoil: an existing foil of that name is only replaced on request (the GUI asks "Overwrite?");
     * Objects2d::insertThisFoil then deletes the old foil with its foil polars and operating points.
     */
    Result finishFoil(Context &ctx, ParsedArgs const &p, Sources const &src, std::unique_ptr<Foil> pNew, QString const &defaultName, QJsonObject payload)
    {
        QString name = p.options.contains("--name") ? p.options.value("--name").trimmed() : defaultName;
        if(name.isEmpty()) return fail("the foil name is empty");
        pNew->setName(name.toStdString());

        Result r;
        r.json = payload;
        r.json["name_default_used"] = !p.options.contains("--name");

        bool bSave = p.options.contains("--save");
        QString savePath = p.options.value("--save");
        QString datPath  = p.options.value("-o");

        if(bSave)
        {
            std::string stdName = name.toStdString();
            bool bExists = Objects2d::foilExists(stdName);
            r.json["replaced"] = false;
            if(bExists)
            {
                if(!p.hasFlag("--replace"))
                    return fail(QString("foil '%1' already exists in the project; use --name <new name> or --replace "
                                        "(replacing deletes its foil polars and operating points, and the results of planes using it)").arg(name));

                int nPolars = 0, nOpps = 0;
                for(Polar const *pPolar : Objects2d::polars())         if(pPolar->foilName()==stdName) nPolars++;
                for(OpPoint const *pOpp : Objects2d::operatingPoints()) if(pOpp->foilName()==stdName)   nOpps++;
                QStringList planes = planesUsingFoil(stdName);
                int nPlanePolars = 0, nPlaneOpps = 0;
                for(PlanePolar const *pPolar : Objects3d::planePolars())
                    if(planes.contains(QString::fromStdString(pPolar->planeName()))) nPlanePolars++;
                for(PlaneOpp const *pOpp : Objects3d::planeOpps())
                    if(planes.contains(QString::fromStdString(pOpp->planeName()))) nPlaneOpps++;

                r.json["replaced"] = true;
                r.json["foil_polars_deleted"] = nPolars;
                r.json["foil_operating_points_deleted"] = nOpps;
                r.json["planes_using_foil"] = QJsonArray::fromStringList(planes);
                // planes refer to the foil by name, so they get the new geometry: their results were computed with the
                // old foil and are deleted, the polars kept and emptied (same rule as plane put --replace).
                // The GUI keeps these results; the CLI does not, so a saved project never holds stale plane results.
                for(Plane *pPlane : Objects3d::planes())
                    if(planes.contains(QString::fromStdString(pPlane->name()))) Objects3d::deletePlaneResults(pPlane, false);
                r.json["plane_polars_kept_emptied"] = nPlanePolars;
                r.json["plane_operating_points_deleted"] = nPlaneOpps;
                ctx.err << "replacing foil '" << name << "': " << nPolars << " foil polar(s) and " << nOpps << " operating point(s) deleted\n";
                if(!planes.isEmpty())
                    ctx.err << "planes using this foil: " << planes.join(", ") << ": " << nPlanePolars << " polar(s) emptied, "
                            << nPlaneOpps << " operating point(s) deleted; rerun them\n";
            }
        }

        r.json["foil"] = foilJson(ctx, pNew.get());

        if(bSave)
        {
            Objects2d::insertThisFoil(pNew.get()); // takes ownership
            Foil const *pStored = pNew.release();
            QString err = saveProjectAtomic(savePath);
            if(!err.isEmpty()) return fail(err);
            ctx.err << "project saved to " << savePath << "\n";
            r.json["saved"] = QFileInfo(savePath).absoluteFilePath();
            r.json["foils_in_project"] = Objects2d::nFoils();
            r.json["new_project"] = src.baseProject.isEmpty();
            if(!datPath.isEmpty())
            {
                err = exportDat(pStored, datPath);
                if(!err.isEmpty()) return fail(err);
            }
        }
        else
        {
            QString err = exportDat(pNew.get(), datPath);
            if(!err.isEmpty()) return fail(err);
        }

        if(!datPath.isEmpty())
        {
            ctx.err << "foil written to " << datPath << "\n";
            r.json["dat_file"] = QFileInfo(datPath).absoluteFilePath();
            r.json["dat_precision"] = "coordinates written with 7 decimals (Foil::exportFoilToDat)";
        }
        return r;
    }

    std::unique_ptr<Foil> copyOf(Foil const *pSrc)
    {
        std::unique_ptr<Foil> pNew = std::make_unique<Foil>();
        pNew->copy(pSrc);   // with name and style, as XDirect does
        return pNew;
    }

    /** The common part of the commands with one source: parse, open, build, finish */
    struct OneSourceCommand
    {
        QString name;                        /**< "foil flap" */
        QStringList valueOptions;            /**< the options of the operation */
        QStringList flagOptions;
        /** reads and checks the operation options; returns an error message */
        std::function<QString(ParsedArgs const &)> readOptions;
        /** builds the new foil from the source; may add warnings and payload; returns an error message */
        std::function<QString(Foil const *pSrc, Foil *pNew, Context &ctx, QJsonObject &payload)> apply;
        /** the default name of the new foil */
        std::function<QString(Foil const *pSrc, Foil const *pNew)> defaultName;
    };

    Result runOneSource(OneSourceCommand const &c, QStringList const &args, Context &ctx)
    {
        ParsedArgs p;
        QString err = parseArgs(args, c.valueOptions + targetValueOptions + QStringList{"--foil"}, c.flagOptions + targetFlagOptions, p);
        if(err.isEmpty()) err = checkPositionals(p, 1, "<source: project.fl5 with --foil <name>, or file.dat>");
        QString project;
        SourceDef def;
        if(err.isEmpty()) err = resolveSource(p, p.positionals.first(), "--foil", def, project);
        if(err.isEmpty() && project.isEmpty() && p.options.contains("--foil")) err = "--foil names a foil of a project; the source is a .dat file";
        if(err.isEmpty() && !project.isEmpty() && p.options.contains("--project")) err = "--project is only for a .dat source; the source project is used";
        if(err.isEmpty()) err = c.readOptions(p);
        if(!err.isEmpty()) return usageError(c.name+": "+err);

        QString baseProject = project.isEmpty() ? p.options.value("--project") : project;

        ObjectGuard guard;
        Sources src;
        Result r = openSources(ctx, p, baseProject, {def}, src);
        if(r.code!=EXIT_SUCCEEDED) return r;

        Foil const *pSrc = src.foils.front();
        std::unique_ptr<Foil> pNew = copyOf(pSrc);
        QJsonObject payload;
        payload["source_foil"] = QString::fromStdString(pSrc->name());
        err = c.apply(pSrc, pNew.get(), ctx, payload);
        if(!err.isEmpty()) return fail(c.name+": "+err);
        QString defaultName = c.defaultName(pSrc, pNew.get());
        return finishFoil(ctx, p, src, std::move(pNew), defaultName, payload);
    }

    // ---------------------------------------------------------------- operations

    QString chordFracText(double v) {return QString::number(v, 'g', 6);}

    OneSourceCommand flapCommand()
    {
        struct State {bool bTE=false, bLE=false, bOff=false, bPermanent=false; double xh=0, yh=0, angle=0; bool bY=false;};
        auto st = std::make_shared<State>();
        OneSourceCommand c;
        c.name = "foil flap";
        c.valueOptions = {"--hinge-x", "--hinge-y", "--angle-deg"};
        c.flagOptions = {"--te", "--le", "--off", "--permanent"};
        c.readOptions = [st](ParsedArgs const &p) -> QString
        {
            *st = State();
            st->bTE = p.hasFlag("--te");
            st->bLE = p.hasFlag("--le");
            st->bOff = p.hasFlag("--off");
            st->bPermanent = p.hasFlag("--permanent");
            if(st->bTE==st->bLE) return "give exactly one of --te or --le";
            bool bG=false;
            if(st->bOff)
            {
                for(QString const o : {"--hinge-x", "--hinge-y", "--angle-deg"})
                    if(p.options.contains(o)) return QString("%1 cannot be combined with --off").arg(o);
                if(st->bPermanent) return "--permanent cannot be combined with --off";
                return QString();
            }
            QString e = requireOption(p, "--hinge-x", "<fraction of chord> (the hinge x position, 0 < x < 1)");
            if(e.isEmpty()) e = readNumber(p, "--hinge-x", 1.e-3, 1.0-1.e-3, st->xh, bG);
            if(e.isEmpty()) e = readNumber(p, "--hinge-y", 0.0, 1.0, st->yh, st->bY);
            if(e.isEmpty()) e = readNumber(p, "--angle-deg", -90.0, 90.0, st->angle, bG);
            if(!e.isEmpty()) return e;
            // the dialog stores no TE deflection (foilflapdlg.cpp:224-226): it defines the hinge; the deflection is set in the polars
            if(st->bTE && fabs(st->angle)>FLAPANGLEPRECISION && !st->bPermanent)
                return "a TE flap angle is not stored in the foil by the GUI (the deflection comes from the polars): use --angle-deg 0, "
                       "or add --permanent to bake the deflection into the geometry (the flap is then removed)";
            if(st->bPermanent && !(st->bTE && fabs(st->angle)>FLAPANGLEPRECISION))
                return "--permanent needs --te with a non-zero --angle-deg";
            return QString();
        };
        c.apply = [st](Foil const *, Foil *pNew, Context &, QJsonObject &payload) -> QString
        {
            // foilflapdlg.cpp:194-206 (onApply), 211-230 (onOK); xdirect.cpp:3295-3303
            if(!st->bOff && !st->bY)
                st->yh = st->bTE ? pNew->TEYHinge() : pNew->LEYHinge(); // default: the foil's current value
            double xh = st->bOff ? (st->bTE ? pNew->TEXHinge() : pNew->LEXHinge()) : st->xh;
            double yh = st->bOff ? (st->bTE ? pNew->TEYHinge() : pNew->LEYHinge()) : st->yh;
            bool bFlap = !st->bOff;
            if(st->bTE) pNew->setTEFlapData(bFlap, xh, yh, st->angle);
            else        pNew->setLEFlapData(bFlap, xh, yh, st->angle);

            // foilflapdlg.cpp:185: the TE hinge must be downstream of the LE hinge
            if(pNew->hasLEFlap() && pNew->hasTEFlap() && pNew->LEXHinge()>=pNew->TEXHinge())
                return QString("the trailing edge hinge must be downstream of the leading edge hinge: LE hinge x=%1, TE hinge x=%2")
                        .arg(chordFracText(pNew->LEXHinge()), chordFracText(pNew->TEXHinge()));

            pNew->initGeometry();
            if(st->bPermanent)
            {
                pNew->makeModPermanent();
                pNew->initGeometry();
            }
            else pNew->setTEFlapAngle(0.0); // the TE deflection is not part of the foil; the LE angle is kept (base geometry)
            pNew->applyBase();              // xdirect.cpp:3302

            payload["flap"] = st->bTE ? "te" : "le";
            payload["flap_enabled"] = bFlap;
            payload["deflection_baked_into_geometry"] = st->bPermanent;
            return QString();
        };
        c.defaultName = [](Foil const *pSrc, Foil const *) {return QString::fromStdString(pSrc->name());};
        return c;
    }

    OneSourceCommand repanelCommand()
    {
        struct State {int n=0; double amp=0; bool bAmp=false; bool bXfoil=false; double cv=1.0, cte=0.15, ctr=1.0, xs1=1.0, xs2=1.0, xp1=1.0, xp2=1.0;};
        auto st = std::make_shared<State>();
        OneSourceCommand c;
        c.name = "foil repanel";
        c.valueOptions = {"--panels", "--amplitude", "--cv-par", "--te-le-ratio", "--refined-le-ratio",
                          "--top-refined-x1", "--top-refined-x2", "--bottom-refined-x1", "--bottom-refined-x2"};
        c.flagOptions = {"--xfoil"};
        c.readOptions = [st](ParsedArgs const &p) -> QString
        {
            *st = State();
            st->bXfoil = p.hasFlag("--xfoil");
            bool bG = false;
            QString e = requireOption(p, "--panels", "<number of nodes>");
            if(e.isEmpty()) e = readInt(p, "--panels", REPANEL_NODES_MIN, st->bXfoil ? XFOIL_NODES_MAX : REPANEL_NODES_MAX, st->n, bG);
            if(!e.isEmpty()) return e;
            if(!st->bXfoil)
            {
                for(QString const o : {"--cv-par", "--te-le-ratio", "--refined-le-ratio", "--top-refined-x1", "--top-refined-x2", "--bottom-refined-x1", "--bottom-refined-x2"})
                    if(p.options.contains(o)) return QString("%1 applies to --xfoil only").arg(o);
                return readNumber(p, "--amplitude", 0.0, 1.0, st->amp, st->bAmp);
            }
            if(p.options.contains("--amplitude")) return "--amplitude applies to the spline repaneling, not to --xfoil";
            // foilrepaneldlg / xfoilpaneldlg: XFoil defaults of xfoilpaneldlg.cpp:38-45
            if(e.isEmpty()) e = readNumber(p, "--cv-par",            0.0, 10.0, st->cv,  bG);
            if(e.isEmpty()) e = readNumber(p, "--te-le-ratio",       0.0, 10.0, st->cte, bG);
            if(e.isEmpty()) e = readNumber(p, "--refined-le-ratio",  0.0, 10.0, st->ctr, bG);
            if(e.isEmpty()) e = readNumber(p, "--top-refined-x1",    0.0, 1.0,  st->xs1, bG);
            if(e.isEmpty()) e = readNumber(p, "--top-refined-x2",    0.0, 1.0,  st->xs2, bG);
            if(e.isEmpty()) e = readNumber(p, "--bottom-refined-x1", 0.0, 1.0,  st->xp1, bG);
            if(e.isEmpty()) e = readNumber(p, "--bottom-refined-x2", 0.0, 1.0,  st->xp2, bG);
            return e;
        };
        c.apply = [st](Foil const *pSrc, Foil *pNew, Context &, QJsonObject &payload) -> QString
        {
            if(!st->bXfoil)
            {
                // foilrepaneldlg.cpp:216-241: the spline of the foil is repaneled with the bunch amplitude (slider 0..100 -> 0..1).
                // Foil::rePanel does the same steps on the foil's own spline and rebuilds the derived arrays.
                double amp = st->bAmp ? st->amp : pSrc->bunchAmp();
                if(!pNew->rePanel(st->n, amp)) return QString("could not repanel the foil to %1 nodes").arg(st->n);
                payload["method"] = "spline";
                payload["amplitude"] = amp;
            }
            else
            {
                // xfoilpaneldlg.cpp:206-250
                if(pSrc->nBaseNodes()>=IQX)
                    return QString("XFoil paneling: expected at most %1 source nodes, found %2").arg(IQX-1).arg(pSrc->nBaseNodes());
                std::unique_ptr<XFoil> pXFoil = std::make_unique<XFoil>();
                for(int i=0; i<pSrc->nBaseNodes(); i++)
                {
                    pXFoil->xb[i+1] = pSrc->xb(i);
                    pXFoil->yb[i+1] = pSrc->yb(i);
                }
                pXFoil->nb = pSrc->nBaseNodes();
                pXFoil->lflap = false;
                pXFoil->lbflap = false;
                if(pXFoil->PreProcess()) pXFoil->CheckAngles();
                pXFoil->npan = st->n;   pXFoil->cvpar = st->cv;    pXFoil->cterat = st->cte;  pXFoil->ctrrat = st->ctr;
                pXFoil->xsref1 = st->xs1; pXFoil->xsref2 = st->xs2; pXFoil->xpref1 = st->xp1;   pXFoil->xpref2 = st->xp2;
                pXFoil->pangen();
                if(pXFoil->n>IQX) return QString("XFoil paneling: the number of panels cannot exceed %1, found %2").arg(IQX).arg(pXFoil->n);
                pNew->resizePointArrays(pXFoil->n);
                for(int j=0; j<pXFoil->n; j++) pNew->setBaseNode(j, pXFoil->x[j+1], pXFoil->y[j+1]);
                pNew->initGeometry();
                pNew->setFlaps();
                payload["method"] = "xfoil";
            }
            payload["nodes_requested"] = st->n;
            return QString();
        };
        c.defaultName = [](Foil const *pSrc, Foil const *) {return QString::fromStdString(pSrc->name());};
        return c;
    }

    OneSourceCommand normalizeCommand()
    {
        auto bDerotate = std::make_shared<bool>(false);
        OneSourceCommand c;
        c.name = "foil normalize";
        c.flagOptions = {"--derotate"};
        c.readOptions = [bDerotate](ParsedArgs const &p) {*bDerotate = p.hasFlag("--derotate"); return QString();};
        c.apply = [bDerotate](Foil const *, Foil *pNew, Context &, QJsonObject &payload) -> QString
        {
            // foilnormalizedlg.cpp:143-159: the two buttons, in the order of the dialog (de-rotate, then normalize)
            if(*bDerotate) foil::deRotate(pNew);
            foil::normalize(pNew);
            payload["derotated"] = *bDerotate;
            return QString();
        };
        c.defaultName = [](Foil const *pSrc, Foil const *) {return QString::fromStdString(pSrc->name());};
        return c;
    }

    OneSourceCommand setCommand()
    {
        struct State {double t=0, xt=0, c=0, xc=0; bool bT=false, bXT=false, bC=false, bXC=false;};
        auto st = std::make_shared<State>();
        OneSourceCommand c;
        c.name = "foil set";
        c.valueOptions = {"--thickness", "--x-thickness", "--camber", "--x-camber"};
        c.readOptions = [st](ParsedArgs const &p) -> QString
        {
            *st = State();
            QString e = readNumber(p, "--thickness", 1.e-3, THICKNESS_MAX, st->t, st->bT);
            if(e.isEmpty()) e = readNumber(p, "--x-thickness", 0.01, 0.99, st->xt, st->bXT);
            if(e.isEmpty()) e = readNumber(p, "--camber", -CAMBER_MAX, CAMBER_MAX, st->c, st->bC);
            if(e.isEmpty()) e = readNumber(p, "--x-camber", 0.01, 0.99, st->xc, st->bXC);
            if(e.isEmpty() && !(st->bT||st->bXT||st->bC||st->bXC)) e = "give at least one of --thickness, --x-thickness, --camber, --x-camber (fractions of the chord)";
            return e;
        };
        c.apply = [st](Foil const *pSrc, Foil *pNew, Context &ctx, QJsonObject &payload) -> QString
        {
            if(pNew->baseCbLine().size()<2) return "the foil has no camber line (not initialised)";
            // foilscaledlg.cpp:339-356: the dialog starts from the foil's own values (initDialog, l.226-229)
            double t  = st->bT  ? st->t  : pSrc->maxThickness();
            double xt = st->bXT ? st->xt : pSrc->xThickness();
            double cm = st->bC  ? st->c  : pSrc->maxCamber();
            double xc = st->bXC ? st->xc : pSrc->xCamber();
            if(st->bC && fabs(pSrc->maxCamber())<NO_CAMBER_LIMIT && fabs(st->c)>=NO_CAMBER_LIMIT)
                ctx.warnings.append(QString("the foil has no camber (%1): the camber line cannot be scaled to %2, the request is likely ignored (the GUI disables the field)")
                                    .arg(pSrc->maxCamber()).arg(st->c));
            foil::scaleFoil(pNew, cm, xc, t, xt);
            pNew->initGeometry();

            auto check = [&](bool bGiven, double requested, double achieved, QString const &what, double tol)
            {
                if(bGiven && fabs(requested-achieved)>tol)
                    ctx.warnings.append(QString("%1 requested %2, achieved %3 (fractions of the chord)").arg(what).arg(requested).arg(achieved));
            };
            check(st->bT,  st->t,  pNew->maxThickness(), "max thickness", SCALE_WARN_TOL);
            check(st->bXT, st->xt, pNew->xThickness(),   "x of max thickness", SCALE_WARN_TOL_X);
            check(st->bC,  st->c,  pNew->maxCamber(),    "max camber", SCALE_WARN_TOL);
            check(st->bXC, st->xc, pNew->xCamber(),      "x of max camber", SCALE_WARN_TOL_X);
            payload["operation"] = "scale thickness and camber";
            return QString();
        };
        c.defaultName = [](Foil const *pSrc, Foil const *) {return QString::fromStdString(pSrc->name());};
        return c;
    }

    OneSourceCommand teGapCommand()
    {
        struct State {double gap=0, blend=TEGAP_BLEND_DEFAULT; bool bG=false, bB=false;};
        auto st = std::make_shared<State>();
        OneSourceCommand c;
        c.name = "foil tegap";
        c.valueOptions = {"--gap", "--blend"};
        c.readOptions = [st](ParsedArgs const &p) -> QString
        {
            *st = State();
            QString e = requireOption(p, "--gap", "<fraction of chord> (the trailing edge gap)");
            if(e.isEmpty()) e = readNumber(p, "--gap", 0.0, TEGAP_MAX, st->gap, st->bG);
            // the dialog allows 100 %, which divides by zero in foil::setTEGap
            if(e.isEmpty()) e = readNumber(p, "--blend", 0.0, 0.99, st->blend, st->bB);
            return e;
        };
        c.apply = [st](Foil const *, Foil *pNew, Context &, QJsonObject &payload) -> QString
        {
            if(pNew->cubicSpline().ctrlPointCount()<3) return "the foil has no spline (not initialised)";
            foil::setTEGap(pNew, st->gap, st->blend); // foiltegapdlg.cpp:129-137
            payload["blend_frac_chord"] = st->blend;
            return QString();
        };
        // foiltegapdlg.cpp:166
        c.defaultName = [](Foil const *pSrc, Foil const *pNew)
        {
            return QString::fromStdString(pSrc->name()) + QString::asprintf("_TEgap %.2f%%", pNew->TEGap()*100.0);
        };
        return c;
    }

    OneSourceCommand leCommand()
    {
        struct State {double factor=0, blend=LE_BLEND_DEFAULT; bool bF=false, bB=false;};
        auto st = std::make_shared<State>();
        OneSourceCommand c;
        c.name = "foil le";
        c.valueOptions = {"--radius-factor", "--blend"};
        c.readOptions = [st](ParsedArgs const &p) -> QString
        {
            *st = State();
            QString e = requireOption(p, "--radius-factor", "<factor> (approximate new/old ratio of the LE radius)");
            if(e.isEmpty()) e = readNumber(p, "--radius-factor", 0.0, LE_FACTOR_MAX, st->factor, st->bF);
            if(e.isEmpty()) e = readNumber(p, "--blend", 1.e-5, 1.0, st->blend, st->bB);
            return e;
        };
        c.apply = [st](Foil const *, Foil *pNew, Context &, QJsonObject &payload) -> QString
        {
            // foilledlg.cpp:149-174
            std::vector<double> newthick = pNew->thickness();
            std::vector<Node2d> const &cbl = pNew->baseCbLine();
            if(newthick.size()!=cbl.size() || cbl.size()<2) return "the foil has no thickness line (not initialised)";
            for(size_t i=0; i<cbl.size(); i++)
            {
                double dcf = exp(-cbl[i].x/st->blend); // decays exponentially from the leading edge
                newthick[i] += newthick[i] * dcf * (st->factor-1.0);
            }
            pNew->setThickness(newthick);
            pNew->makeBaseFromCamberAndThickness();
            pNew->rebuildPointSequenceFromBase();
            pNew->initGeometry();
            payload["blend_frac_chord"] = st->blend;
            return QString();
        };
        c.defaultName = [](Foil const *pSrc, Foil const *) {return QString::fromStdString(pSrc->name());};
        return c;
    }

    // ---------------------------------------------------------------- commands without a single source

    constexpr double SURROGATE_RE_MIN    = 1.0e3;   /**< Reynolds number bounds of the command; NeuralFoil's training Re is log-normal, 10^(5.5 +- 1.5) */
    constexpr double SURROGATE_RE_MAX    = 1.0e9;
    constexpr double SURROGATE_NCRIT_MAX = 20.0;    /**< NeuralFoil's training Ncrit is uniform in [0, 18] */
    constexpr int    SURROGATE_POINTS_MAX = 2000;   /**< alpha points per call */
    constexpr double SURROGATE_RANGE_EPS = 1.0e-9;  /**< relative tolerance to include the end angle of the range */

    /** "foil surrogate": the NeuralFoil surrogate polar of a foil of a project (viscous extensions, item 13) */
    Result cmdSurrogate(QStringList const &args, Context &ctx)
    {
        // --alpha takes three values, which may be negative: taken out before parseArgs
        QStringList rest, alphaArgs;
        for(int i=0; i<args.size(); i++)
        {
            if(args.at(i)!="--alpha")
            {
                rest.append(args.at(i));
                continue;
            }
            if(!alphaArgs.isEmpty()) return usageError("foil surrogate: option --alpha given more than once");
            if(i+3>=args.size()) return usageError("foil surrogate: option --alpha needs three values (expected: --alpha <start> <end> <step>, in degrees)");
            alphaArgs = args.mid(i+1, 3);
            i += 3;
        }

        ParsedArgs p;
        QString err = parseArgs(rest, {"--foil", "--re", "--ncrit", "--csv"}, {"--force", "--xfoil"}, p);
        if(err.isEmpty()) err = checkPositionals(p, 1, "<project.fl5>");
        if(err.isEmpty()) err = requireOption(p, "--foil", "<foil name>");
        if(err.isEmpty()) err = requireOption(p, "--re", "<Reynolds number>");
        if(err.isEmpty() && alphaArgs.isEmpty()) err = "missing --alpha <start> <end> <step> (degrees)";
        if(err.isEmpty() && !isProjectPath(p.positionals.first())) err = QString("expected a project (.fl5), found '%1'").arg(p.positionals.first());
        double Re = 0.0, nCrit = 9.0;
        bool bGiven = false;
        if(err.isEmpty()) err = readNumber(p, "--re", SURROGATE_RE_MIN, SURROGATE_RE_MAX, Re, bGiven);
        if(err.isEmpty()) err = readNumber(p, "--ncrit", 0.0, SURROGATE_NCRIT_MAX, nCrit, bGiven);
        double a[3] = {0.0, 0.0, 0.0};
        for(int i=0; i<3 && err.isEmpty(); i++)
        {
            bool bOk = false;
            a[i] = alphaArgs.at(i).toDouble(&bOk);
            if(!bOk || !std::isfinite(a[i])) err = QString("--alpha: '%1' is not a finite number").arg(alphaArgs.at(i));
        }
        if(err.isEmpty() && a[1]<a[0]) err = QString("--alpha: end %1 is below start %2").arg(a[1]).arg(a[0]);
        if(err.isEmpty() && a[1]>a[0] && a[2]<=0.0) err = QString("--alpha: the step must be positive, found %1").arg(a[2]);
        if(!err.isEmpty()) return usageError("foil surrogate: "+err);

        std::vector<double> alphas;
        if(a[1]==a[0]) alphas.push_back(a[0]);
        else
        {
            double const dn = (a[1]-a[0])/a[2];
            if(dn>=double(SURROGATE_POINTS_MAX)) return usageError(QString("foil surrogate: --alpha gives more than %1 points").arg(SURROGATE_POINTS_MAX));
            int const n = int(std::floor(dn*(1.0+SURROGATE_RANGE_EPS)))+1;
            for(int i=0; i<n; i++) alphas.push_back(a[0]+double(i)*a[2]);
        }

        QString const csvPath = p.options.value("--csv");
        if(!csvPath.isEmpty())
        {
            if(sameFile(p.positionals.first(), csvPath)) return fail(QString("the output file %1 is the project file").arg(csvPath));
            if(QFileInfo::exists(csvPath) && !p.hasFlag("--force")) return fail(QString("the output file %1 exists; use --force to overwrite it").arg(csvPath));
        }

        ObjectGuard guard;
        err = loadProjectFile(p.positionals.first(), ctx.warnings);
        if(!err.isEmpty()) return fail(err);
        Foil const *pFoil = Objects2d::foil(p.options.value("--foil").toStdString());
        if(!pFoil)
        {
            QStringList names;
            for(std::string const &n : Objects2d::foilNames()) names.append(QString::fromStdString(n));
            return fail(QString("foil '%1' not found in %2; available foils: %3").arg(p.options.value("--foil"), p.positionals.first(), names.isEmpty() ? QString("none") : names.join(", ")));
        }

        neuralfoil::FoilFit const fit = neuralfoil::fitFoil(*pFoil);
        if(!fit.bValid) return fail(QString("foil '%1': %2").arg(p.options.value("--foil"), QString::fromStdString(fit.error)));
        if(fit.nClampedX>0)
            ctx.warnings.append(QString("CST fit: %1 points with x/c < 0 after normalisation were taken at x/c = 0").arg(fit.nClampedX));

        QJsonObject fitJson;
        fitJson["points"] = fit.nPoints;
        fitJson["rms_residual"] = ctx.num(fit.rmsResidual, "CST fit RMS residual");
        fitJson["max_residual"] = ctx.num(fit.maxResidual, "CST fit max residual");
        fitJson["delta_alpha_deg"] = ctx.num(fit.deltaAlpha_deg, "normalisation rotation");
        fitJson["scale"] = ctx.num(fit.scale, "normalisation scale");
        QJsonArray up, lo;
        for(int i=0; i<neuralfoil::s_NWeights; i++)
        {
            up.append(ctx.num(fit.kulfan.upper.at(i), "CST upper weight"));
            lo.append(ctx.num(fit.kulfan.lower.at(i), "CST lower weight"));
        }
        fitJson["upper_weights"] = up;
        fitJson["lower_weights"] = lo;
        fitJson["le_weight"] = ctx.num(fit.kulfan.leWeight, "CST LE weight");
        fitJson["te_thickness"] = ctx.num(fit.kulfan.teThickness, "CST TE thickness");

        // --xfoil: the same angles with flow5's XFoil (XFoilTask, type 1 polar, as the foil analysis of the GUI) for comparison
        bool const bXFoil = p.hasFlag("--xfoil");
        Polar xfPolar;
        if(bXFoil)
        {
            Foil foil;
            foil.copy(pFoil, true);
            foil.applyBase();
            xfPolar.setType(xfl::T1POLAR);
            xfPolar.setReType(1);
            xfPolar.setMaType(1);
            xfPolar.setMach(0.0);
            xfPolar.setReynolds(Re);
            xfPolar.setNCrit(nCrit);
            xfPolar.setXTripTop(1.0);
            xfPolar.setXTripBot(1.0);
            auto pTask = std::make_unique<XFoilTask>();   // on the heap: the XFoil instance is several MB, too large for the stack
            if(!pTask->initialize(foil, &xfPolar, false)) return fail(QString("foil '%1': XFoil initialisation failed").arg(p.options.value("--foil")));
            pTask->setAlphaRange(alphas.front(), alphas.back(), alphas.size()>1 ? a[2] : 1.0);
            pTask->run();
        }
        auto xfoilPoint = [&xfPolar](double alpha) -> int
        {
            constexpr double ALPHA_MATCH_TOL = 1.0e-6;   // deg
            for(int i=0; i<xfPolar.dataSize(); i++) if(std::abs(xfPolar.m_Alpha.at(i)-alpha)<ALPHA_MATCH_TOL) return i;
            return -1;
        };
        int nXFoilMissing = 0;

        QStringList csv;
        csv << QString("alpha_deg,Cl,Cd,Cm,XTrTop,XTrBot,confidence") + (bXFoil ? ",Cl_xfoil,Cd_xfoil,Cm_xfoil,XTrTop_xfoil,XTrBot_xfoil" : "");
        QJsonArray results;
        int nLow = 0;
        for(double alpha : alphas)
        {
            neuralfoil::Aero const r = neuralfoil::evaluate(fit, alpha, Re, nCrit, 1.0, 1.0);
            QString const what = QString("alpha=%1").arg(alpha);
            QJsonObject o;
            o["alpha_deg"]  = alpha;
            o["Cl"]         = ctx.num(r.Cl, what+": Cl");
            o["Cd"]         = ctx.num(r.Cd, what+": Cd");
            o["Cm"]         = ctx.num(r.Cm, what+": Cm");
            o["XTrTop"]     = ctx.num(r.xTrTop, what+": XTrTop");
            o["XTrBot"]     = ctx.num(r.xTrBot, what+": XTrBot");
            o["confidence"] = ctx.num(r.confidence, what+": confidence");
            if(r.confidence<neuralfoil::s_ConfidenceMin) nLow++;
            auto num = [](double v) {return std::isfinite(v) ? QString::number(v, 'g', 17) : QString();};
            QStringList row({num(alpha), num(r.Cl), num(r.Cd), num(r.Cm), num(r.xTrTop), num(r.xTrBot), num(r.confidence)});
            if(bXFoil)
            {
                int const ix = xfoilPoint(alpha);
                if(ix>=0)
                {
                    o["Cl_xfoil"] = ctx.num(xfPolar.m_Cl.at(ix), what+": Cl_xfoil");
                    o["Cd_xfoil"] = ctx.num(xfPolar.m_Cd.at(ix), what+": Cd_xfoil");
                    o["Cm_xfoil"] = ctx.num(xfPolar.m_Cm.at(ix), what+": Cm_xfoil");
                    row << num(xfPolar.m_Cl.at(ix)) << num(xfPolar.m_Cd.at(ix)) << num(xfPolar.m_Cm.at(ix)) << num(xfPolar.m_XTrTop.at(ix)) << num(xfPolar.m_XTrBot.at(ix));
                }
                else
                {
                    o["Cl_xfoil"] = QJsonValue(QJsonValue::Null);   // XFoil did not converge
                    row << "" << "" << "" << "" << "";
                    nXFoilMissing++;
                }
            }
            results.append(o);
            csv << row.join(',');
            ctx.err << QString("alpha=%1  Cl=%2  Cd=%3  Cm=%4  XTrTop=%5  XTrBot=%6  confidence=%7\n")
                       .arg(alpha, 7, 'f', 2).arg(r.Cl, 8, 'f', 4).arg(r.Cd, 8, 'f', 5).arg(r.Cm, 8, 'f', 4)
                       .arg(r.xTrTop, 6, 'f', 3).arg(r.xTrBot, 6, 'f', 3).arg(r.confidence, 6, 'f', 3);
        }
        if(nXFoilMissing>0)
            ctx.warnings.append(QString("XFoil did not converge at %1 of %2 angles (null Cl_xfoil, empty CSV cells)").arg(nXFoilMissing).arg(alphas.size()));
        if(nLow>0)
            ctx.warnings.append(QString("%1 of %2 points have a confidence below %3: the surrogate is unreliable there (run-polar --ext surrogate=1 would refuse them)")
                                .arg(nLow).arg(alphas.size()).arg(neuralfoil::s_ConfidenceMin));

        Result r;
        r.json["foil"] = p.options.value("--foil");
        r.json["model"] = QString("NeuralFoil %1 (Sharpe and Hansman, arXiv 2503.16323; MIT licence)").arg(neuralfoil::modelName());
        r.json["Re"] = Re;
        r.json["ncrit"] = nCrit;
        r.json["cst_fit"] = fitJson;
        r.json["confidence_min"] = neuralfoil::s_ConfidenceMin;
        r.json["results"] = results;
        r.json["conventions"] = "alpha in degrees; Cm about the quarter chord, nose up positive; XTr x/c; confidence 0..1 (NeuralFoil analysis_confidence); "
                                "a surrogate of XFoil, not of experiments; CST fit residuals in chord fractions";
        if(!csvPath.isEmpty())
        {
            QString werr;
            if(!writeFileAtomic(csvPath, (csv.join('\n')+'\n').toUtf8(), werr)) return fail(werr);
            r.json["csv"] = QFileInfo(csvPath).absoluteFilePath();
        }
        return r;
    }

    /** "foil get": exports a foil of a project to a .dat file */
    Result cmdGet(QStringList const &args, Context &ctx)
    {
        ParsedArgs p;
        QString err = parseArgs(args, {"-o", "--foil"}, {"--force"}, p);
        if(err.isEmpty()) err = checkPositionals(p, 1, "<project.fl5>");
        if(err.isEmpty()) err = requireOption(p, "--foil", "<foil name>");
        if(err.isEmpty()) err = requireOption(p, "-o", "<file.dat>");
        if(!err.isEmpty()) return usageError("foil get: "+err);
        if(!isProjectPath(p.positionals.first())) return usageError(QString("foil get: expected a project (.fl5), found '%1'").arg(p.positionals.first()));
        if(!isDatPath(p.options.value("-o"))) return usageError(QString("foil get: -o: expected a file name ending in .dat, found '%1'").arg(p.options.value("-o")));

        QString datPath = p.options.value("-o");
        if(sameFile(p.positionals.first(), datPath)) return fail(QString("the output file %1 is the project file").arg(datPath));
        if(QFileInfo::exists(datPath) && !p.hasFlag("--force")) return fail(QString("the output file %1 exists; use --force to overwrite it").arg(datPath));

        ObjectGuard guard;
        err = loadProjectFile(p.positionals.first(), ctx.warnings);
        if(!err.isEmpty()) return fail(err);
        Foil const *pFoil = Objects2d::foil(p.options.value("--foil").toStdString());
        if(!pFoil)
        {
            QStringList names;
            for(std::string const &n : Objects2d::foilNames()) names.append(QString::fromStdString(n));
            return fail(QString("foil '%1' not found in %2; available foils: %3").arg(p.options.value("--foil"), p.positionals.first(), names.isEmpty() ? QString("none") : names.join(", ")));
        }
        err = exportDat(pFoil, datPath);
        if(!err.isEmpty()) return fail(err);
        ctx.err << "foil '" << p.options.value("--foil") << "' written to " << datPath << "\n";

        Result r;
        r.json["foil"] = foilJson(ctx, pFoil);
        r.json["dat_file"] = QFileInfo(datPath).absoluteFilePath();
        r.json["dat_precision"] = "coordinates written with 7 decimals (Foil::exportFoilToDat)";
        return r;
    }

    /** "foil import": adds the foil of a .dat file to a copy of a project (MainFrame::onLoadFoilFile) */
    Result cmdImport(QStringList const &args, Context &ctx)
    {
        ParsedArgs p;
        QString err = parseArgs(args, {"--save", "--name"}, {"--replace", "--force"}, p);
        if(err.isEmpty()) err = checkPositionals(p, 2, "<project.fl5> <file.dat>");
        if(err.isEmpty()) err = requireOption(p, "--save", "<out.fl5> (the project is never modified in place)");
        if(err.isEmpty() && !isProjectPath(p.positionals.at(0))) err = QString("expected a project (.fl5), found '%1'").arg(p.positionals.at(0));
        if(err.isEmpty() && !isDatPath(p.positionals.at(1))) err = QString("expected a foil file (.dat), found '%1'").arg(p.positionals.at(1));
        if(!err.isEmpty()) return usageError("foil import: "+err);

        ObjectGuard guard;
        Sources src;
        SourceDef def;
        def.path = p.positionals.at(1);
        Result r = openSources(ctx, p, p.positionals.at(0), {def}, src);
        if(r.code!=EXIT_SUCCEEDED) return r;

        std::unique_ptr<Foil> pNew = copyOf(src.foils.front());
        QJsonObject payload;
        payload["source_file"] = QFileInfo(def.path).absoluteFilePath();
        QString defaultName = QString::fromStdString(pNew->name());
        return finishFoil(ctx, p, src, std::move(pNew), defaultName, payload);
    }

    /** "foil naca": NACA 4 or 5 digit foil (foilnacadlg.cpp:147-165, xdirect.cpp:2625-2650) */
    Result cmdNaca(QStringList const &args, Context &ctx)
    {
        ParsedArgs p;
        QString err = parseArgs(args, QStringList{"--panels"} + targetValueOptions, targetFlagOptions, p);
        if(err.isEmpty()) err = checkPositionals(p, 1, "<digits>: 4 or 5 digits, e.g. 2412");
        if(!err.isEmpty()) return usageError("foil naca: "+err);

        QString digitsText = p.positionals.first();
        bool bDigits = (digitsText.size()==4 || digitsText.size()==5);
        for(QChar ch : digitsText) if(!ch.isDigit() || ch.unicode()>'9') bDigits = false;
        if(!bDigits) return usageError(QString("foil naca: expected 4 or 5 digits, found '%1'").arg(digitsText));
        int digits = digitsText.toInt();
        // Objects2d::makeNacaFoil takes a number with more than 4 digits for a 5-digit series
        if(digitsText.size()==5 && digits<=10000) return usageError(QString("foil naca: a 5-digit series needs a leading digit 1-9, found '%1'").arg(digitsText));

        int nPanels = NACA_PANELS_DEFAULT;
        bool bG = false;
        err = readInt(p, "--panels", NACA_PANELS_MIN, NACA_PANELS_MAX, nPanels, bG);
        if(!err.isEmpty()) return usageError("foil naca: "+err);

        ObjectGuard guard;
        Sources src;
        Result r = openSources(ctx, p, p.options.value("--project"), {}, src);
        if(r.code!=EXIT_SUCCEEDED) return r;

        std::unique_ptr<Foil> pNew = std::make_unique<Foil>();
        if(!Objects2d::makeNacaFoil(pNew.get(), digits, nPanels))
            return fail(QString("NACA %1 is not a valid 4 or 5 digit foil").arg(digitsText));

        // foilnacadlg.cpp:155-163
        QString name = "NACA " + ((digits>0 && log10(digits)<4) ? QString("%1").arg(digits, 4, 10, QChar('0')) : QString("%1").arg(digits));
        QJsonObject payload;
        payload["digits"] = digitsText;
        payload["nodes_requested"] = nPanels;
        return finishFoil(ctx, p, src, std::move(pNew), name, payload);
    }

    /** "foil interpolate": foil::interpolateFoils of two foils (interpolatefoilsdlg.cpp:265-275) */
    Result cmdInterpolate(QStringList const &args, Context &ctx)
    {
        ParsedArgs p;
        QString err = parseArgs(args, QStringList{"--frac", "--foil-a", "--foil-b"} + targetValueOptions, targetFlagOptions, p);
        if(err.isEmpty() && p.positionals.size()!=1 && p.positionals.size()!=2)
            err = QString("expected <project.fl5> with --foil-a and --foil-b, or <a.dat> <b.dat>; found %1 positional argument(s)").arg(p.positionals.size());
        if(err.isEmpty()) err = requireOption(p, "--frac", "<0..1> (0 gives foil A, 1 gives foil B)");
        double frac = 0.0;
        bool bG = false;
        if(err.isEmpty()) err = readNumber(p, "--frac", 0.0, 1.0, frac, bG);

        QString project;
        QList<SourceDef> defs;
        if(err.isEmpty() && p.positionals.size()==1)
        {
            if(!isProjectPath(p.positionals.first())) err = QString("a single source must be a project (.fl5), found '%1'").arg(p.positionals.first());
            if(err.isEmpty()) err = requireOption(p, "--foil-a", "<foil name>");
            if(err.isEmpty()) err = requireOption(p, "--foil-b", "<foil name>");
            if(err.isEmpty() && p.options.contains("--project")) err = "--project is only for .dat sources";
            if(err.isEmpty())
            {
                project = p.positionals.first();
                defs << SourceDef{project, p.options.value("--foil-a")} << SourceDef{project, p.options.value("--foil-b")};
            }
        }
        else if(err.isEmpty())
        {
            for(QString const &a : p.positionals)
                if(!isDatPath(a)) err = QString("two sources must be .dat files, found '%1'").arg(a);
            if(err.isEmpty() && (p.options.contains("--foil-a") || p.options.contains("--foil-b"))) err = "--foil-a/--foil-b name foils of a project; the sources are .dat files";
            if(err.isEmpty()) {project = p.options.value("--project"); defs << SourceDef{p.positionals.at(0), QString()} << SourceDef{p.positionals.at(1), QString()};}
        }
        if(!err.isEmpty()) return usageError("foil interpolate: "+err);

        ObjectGuard guard;
        Sources src;
        Result r = openSources(ctx, p, project, defs, src);
        if(r.code!=EXIT_SUCCEEDED) return r;

        Foil *pA = src.foils.at(0);
        Foil *pB = src.foils.at(1);
        // Foil::interpolate indexes both camber lines with the same index: the dialog does not check, the node counts must match
        if(pA->baseCbLine().size()!=pB->baseCbLine().size() || pA->thickness().size()!=pB->thickness().size() || pA->baseCbLine().size()!=pA->thickness().size())
            return fail(QString("foil interpolate: expected foils with the same number of camber line points, found %1 ('%2') and %3 ('%4'); repanel them to the same node count first")
                        .arg(pA->baseCbLine().size()).arg(QString::fromStdString(pA->name())).arg(pB->baseCbLine().size()).arg(QString::fromStdString(pB->name())));

        std::unique_ptr<Foil> pNew = std::make_unique<Foil>();
        foil::interpolateFoils(pNew.get(), pA, pB, frac);
        pNew->initGeometry();

        QJsonObject payload;
        payload["source_foil_a"] = QString::fromStdString(pA->name());
        payload["source_foil_b"] = QString::fromStdString(pB->name());
        payload["frac_b"] = frac;
        return finishFoil(ctx, p, src, std::move(pNew), "Interpolated foil", payload); // interpolatefoilsdlg.cpp:179
    }
}


QStringList cli::foilSubcommands()
{
    return {"get", "import", "naca", "flap", "repanel", "normalize", "set", "tegap", "le", "interpolate", "surrogate"};
}


cli::Result cli::cmdFoil(QString const &sub, QStringList const &args, Context &ctx)
{
    if(sub=="get")         return cmdGet(args, ctx);
    if(sub=="import")      return cmdImport(args, ctx);
    if(sub=="naca")        return cmdNaca(args, ctx);
    if(sub=="interpolate") return cmdInterpolate(args, ctx);
    if(sub=="surrogate")   return cmdSurrogate(args, ctx);

    OneSourceCommand c;
    if     (sub=="flap")      c = flapCommand();
    else if(sub=="repanel")   c = repanelCommand();
    else if(sub=="normalize") c = normalizeCommand();
    else if(sub=="set")       c = setCommand();
    else if(sub=="tegap")     c = teGapCommand();
    else if(sub=="le")        c = leCommand();
    else return usageError(QString("foil: unknown subcommand '%1' (expected: %2)").arg(sub, foilSubcommands().join(", ")));
    return runOneSource(c, args, ctx);
}
