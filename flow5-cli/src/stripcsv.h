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

#pragma once

#include <vector>

#include <QString>
#include <QStringList>

class PlaneOpp;

namespace cli
{
    /** An operating point and the value of the polar's variable at which it was computed */
    struct StripCsvPoint
    {
        double key;               /**< alpha (deg), speed (m/s), beta (deg) or control parameter, as the polar's variable */
        PlaneOpp const *pOpp;
        QString branch = QString(); /**< hysteresis sweep: "up" or "down"; empty otherwise (no branch column) */
    };

    /** The column names of the per-strip CSV; the first column is the polar's variable */
    QStringList stripCsvHeader(QString const &variableKey);

    /**
     * Per-strip results of the operating points: one row per (operating point, wing, strip), in the order of the points,
     * of the wings and of the strips. The columns of the viscous extensions (SpanDistribs::m_Ext) are empty when the
     * extensions did not fill them; non-finite values are written as empty cells.
     * @return the CSV text with its header line
     */
    QString stripCsvText(QString const &variableKey, std::vector<StripCsvPoint> const &points);

    /** The column names of the boundary layer CSV; the first column is the polar's variable */
    QStringList blCsvHeader(QString const &variableKey);

    /**
     * The boundary layers captured with the viscous extension bl=1 (SpanDistribs::m_Ext.m_BL): one row per
     * (operating point, wing, strip, side, BL station), stations from the stagnation point to the trailing edge.
     * Columns: the polar's variable, wing, strip, side (top/bot), x (x/c), cf (based on the free stream dynamic
     * pressure), h (dstar/theta), dstar and theta (fractions of the chord), ue (Ue/Qinf).
     * Strips without captured BL have no row.
     * @param nRows set to the number of data rows
     * @return the CSV text with its header line
     */
    QString blCsvText(QString const &variableKey, std::vector<StripCsvPoint> const &points, int &nRows);
}
