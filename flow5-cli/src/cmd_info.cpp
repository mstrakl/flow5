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
 * "info": summary of the foils, foil polars, planes and plane polars of a project, as JSON.
 */

#include <QJsonArray>

#include <api/foil.h>
#include <api/fuse.h>
#include <api/objects2d.h>
#include <api/objects3d.h>
#include <api/plane.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planexfl.h>
#include <api/polar.h>
#include <api/wingxfl.h>

#include "cli_common.h"

namespace
{
    QString wingTypeName(xfl::enumType type)
    {
        switch(type)
        {
            case xfl::Main:      return "main";
            case xfl::Elevator:  return "elevator";
            case xfl::Fin:       return "fin";
            default:             return "other";
        }
    }

    QString fuseTypeName(Fuse::enumType type)
    {
        switch(type)
        {
            case Fuse::FlatFace: return "flat_face";
            case Fuse::NURBS:    return "nurbs";
            case Fuse::Sections: return "sections";
            case Fuse::Occ:      return "occ";
            case Fuse::Stl:      return "stl";
            default:             return "other";
        }
    }

    QJsonObject foilPolarJson(cli::Context &ctx, Polar const *pPolar)
    {
        QString name = QString::fromStdString(pPolar->name());
        QJsonObject o;
        o["foil"] = QString::fromStdString(pPolar->foilName());
        o["name"] = name;
        o["type"] = cli::polarTypeName(pPolar->type());
        o["reynolds"] = ctx.num(pPolar->Reynolds(), name+" Reynolds number");
        o["points"] = pPolar->dataSize();
        return o;
    }

    QJsonObject wingJson(cli::Context &ctx, QString const &planeName, WingXfl const *pWing)
    {
        QString name = QString::fromStdString(pWing->name());
        QString what = planeName+"/"+name;
        QJsonObject o;
        o["name"] = name;
        o["type"] = wingTypeName(pWing->wingType());
        o["span_m"] = ctx.num(pWing->planformSpan(), what+" span");
        o["planform_area_m2"] = ctx.num(pWing->planformArea(), what+" planform area");
        o["mac_m"] = ctx.num(pWing->MAC(), what+" MAC");
        o["sections"] = pWing->nSections();
        return o;
    }

    QJsonObject planeJson(cli::Context &ctx, Plane const *pPlane)
    {
        QString name = QString::fromStdString(pPlane->name());
        QJsonObject o;
        o["name"] = name;
        o["kind"] = pPlane->isXflType() ? "xfl" : (pPlane->isSTLType() ? "stl" : "other");

        o["mass_kg"] = ctx.num(pPlane->totalMass(), name+" mass");
        // ASSUMPTION: Inertia::CoG_t() is the total CoG (structure + point masses), in the plane axis system, in metres
        Vector3d cog = pPlane->CoG_t();
        QJsonArray cogJson;
        cogJson.append(ctx.num(cog.x, name+" CoG x"));
        cogJson.append(ctx.num(cog.y, name+" CoG y"));
        cogJson.append(ctx.num(cog.z, name+" CoG z"));
        o["cog_m"] = cogJson;

        PlaneXfl const *pXfl = dynamic_cast<PlaneXfl const*>(pPlane);
        if(pXfl)
        {
            QJsonArray wings;
            for(WingXfl const *pWing : pXfl->wings()) wings.append(wingJson(ctx, name, pWing));
            o["wings"] = wings;

            QJsonArray fuses;
            for(int i=0; i<pXfl->nFuse(); i++)
            {
                Fuse const *pFuse = pXfl->fuseAt(i);
                if(!pFuse) continue;
                QJsonObject f;
                f["name"] = QString::fromStdString(pFuse->name());
                f["type"] = fuseTypeName(pFuse->fuseType());
                fuses.append(f);
            }
            o["fuses"] = fuses;
        }
        return o;
    }

    QJsonObject planePolarJson(cli::Context &ctx, PlanePolar const *pPolar)
    {
        Q_UNUSED(ctx)
        int nOpps = 0;
        for(PlaneOpp const *pOpp : Objects3d::planeOpps())
            if(pPolar->hasPOpp(pOpp)) nOpps++;

        QJsonObject o;
        o["plane"] = QString::fromStdString(pPolar->planeName());
        o["name"] = QString::fromStdString(pPolar->name());
        o["type"] = cli::polarTypeName(pPolar->type());
        o["operating_points"] = nOpps;

        // viscous extension options: only when they differ from the defaults, so plain polars keep their output
        if(pPolar->viscExt() != ViscExtOptions())
        {
            o["ext"] = QString::fromStdString(pPolar->viscExt().toString());
            o["ext_propellers"] = int(pPolar->viscExt().m_Props.size());
            o["ext_elastic_wings"] = int(pPolar->viscExt().m_Elastic.m_Wings.size());
        }
        return o;
    }
}


cli::Result cli::cmdInfo(QStringList const &args, Context &ctx)
{
    ParsedArgs parsed;
    QString err = parseArgs(args, {}, {}, parsed);
    if(err.isEmpty()) err = checkPositionals(parsed, 1, "<project.fl5>");
    if(!err.isEmpty()) return usageError("info: "+err);

    ObjectGuard guard;
    err = loadProjectFile(parsed.positionals.first(), ctx.warnings);
    if(!err.isEmpty()) return fail(err);

    Result r;
    r.json["project"] = parsed.positionals.first();
    r.json["units"] = "SI: lengths m, areas m2, masses kg, angles deg, chord fractions dimensionless";

    QJsonArray foils;
    for(Foil const *pFoil : Objects2d::foils()) foils.append(cli::foilJson(ctx, pFoil));
    r.json["foils"] = foils;

    QJsonArray foilPolars;
    for(Polar const *pPolar : Objects2d::polars()) foilPolars.append(foilPolarJson(ctx, pPolar));
    r.json["foil_polars"] = foilPolars;

    QJsonArray planes;
    for(Plane const *pPlane : Objects3d::planes()) planes.append(planeJson(ctx, pPlane));
    r.json["planes"] = planes;

    QJsonArray planePolars;
    for(PlanePolar const *pPolar : Objects3d::planePolars()) planePolars.append(planePolarJson(ctx, pPolar));
    r.json["plane_polars"] = planePolars;

    return r;
}
