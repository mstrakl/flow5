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
 * run-polar --strip-csv: the span distributions of the operating points, one row per strip.
 * To add a column, add an entry to stripColumns(); the header and the rows follow.
 */

#include <cmath>
#include <functional>

#include <api/planeopp.h>
#include <api/spandistribs.h>
#include <api/wingopp.h>

#include "stripcsv.h"


namespace
{
    /** A column of the per-strip CSV: its name (with the unit) and its value at strip m; an empty cell if the data is missing */
    struct StripColumn
    {
        QString name;
        std::function<QString(SpanDistribs const &sd, int m)> value;
    };

    QString number(double v)
    {
        return std::isfinite(v) ? QString::number(v, 'g', 17) : QString();
    }

    /** The value at index m of a strip array, or an empty cell if the array does not have it (e.g. empty StripExt) */
    template<typename T>
    QString cell(std::vector<T> const &array, int m)
    {
        if(m<0 || m>=int(array.size())) return QString();
        return number(double(array.at(m)));
    }

    QString quoted(QString const &text)
    {
        if(!text.contains(',') && !text.contains('"') && !text.contains('\n')) return text;
        QString q = text;
        q.replace("\"", "\"\"");
        return "\"" + q + "\"";
    }

    /** Columns after the variable, the wing name and the strip index. Units: SI, angles in deg, transitions in fractions of the chord */
    QList<StripColumn> const &stripColumns()
    {
        static QList<StripColumn> const columns =
        {
            {"y_m",        [](SpanDistribs const &sd, int m) {return cell(sd.m_StripPos, m);}},
            {"chord_m",    [](SpanDistribs const &sd, int m) {return cell(sd.m_Chord, m);}},
            {"Re",         [](SpanDistribs const &sd, int m) {return cell(sd.m_Re, m);}},
            {"Cl",         [](SpanDistribs const &sd, int m) {return cell(sd.m_Cl, m);}},
            {"ICd",        [](SpanDistribs const &sd, int m) {return cell(sd.m_ICd, m);}},
            {"PCd",        [](SpanDistribs const &sd, int m) {return cell(sd.m_PCd, m);}},
            {"XTrTop",     [](SpanDistribs const &sd, int m) {return cell(sd.m_XTrTop, m);}},
            {"XTrBot",     [](SpanDistribs const &sd, int m) {return cell(sd.m_XTrBot, m);}},
            {"VTwist_deg", [](SpanDistribs const &sd, int m) {return cell(sd.m_VTwist, m);}},
            {"converged",  [](SpanDistribs const &sd, int m)
                {
                    if(m<0 || m>=int(sd.m_bConverged.size())) return QString();
                    return QString(sd.m_bConverged.at(m) ? "1" : "0");
                }},
            // viscous extensions, StripExt (viscext.h): empty cells when not computed
            {"sweep_deg",  [](SpanDistribs const &sd, int m) {return cell(sd.m_Ext.m_Sweep_deg, m);}},
            {"re_normal",  [](SpanDistribs const &sd, int m) {return cell(sd.m_Ext.m_ReNormal, m);}},
            {"dclda2d",    [](SpanDistribs const &sd, int m) {return cell(sd.m_Ext.m_dClda2D, m);}},   // 1/deg
            {"lesp",       [](SpanDistribs const &sd, int m) {return cell(sd.m_Ext.m_LESP, m);}},
            {"cl_margin",  [](SpanDistribs const &sd, int m) {return cell(sd.m_Ext.m_ClMargin, m);}},   // Clmax_2D(Re) - Cl_strip
            {"eta_t",      [](SpanDistribs const &sd, int m) {return cell(sd.m_Ext.m_EtaT, m);}},
            {"flags",      [](SpanDistribs const &sd, int m) {return cell(sd.m_Ext.m_Flags, m);}},   // StripExt::StripFlag bitmask
        };
        return columns;
    }
}


QStringList cli::stripCsvHeader(QString const &variableKey)
{
    QStringList header = {variableKey, "wing", "strip"};
    for(StripColumn const &c : stripColumns()) header << c.name;
    return header;
}


QString cli::stripCsvText(QString const &variableKey, std::vector<StripCsvPoint> const &points)
{
    QStringList lines;
    lines << stripCsvHeader(variableKey).join(',');
    for(StripCsvPoint const &pt : points)
    {
        if(!pt.pOpp) continue;
        for(int iw=0; iw<pt.pOpp->nWOpps(); iw++)
        {
            WingOpp const &wopp = pt.pOpp->WOpp(iw);
            SpanDistribs const &sd = wopp.m_SpanDistrib;
            QString const wingName = quoted(QString::fromStdString(wopp.wingName()));
            for(int m=0; m<sd.nStations(); m++)
            {
                QStringList row = {number(pt.key), wingName, QString::number(m)};
                for(StripColumn const &c : stripColumns()) row << c.value(sd, m);
                lines << row.join(',');
            }
        }
    }
    return lines.join('\n') + "\n";
}
