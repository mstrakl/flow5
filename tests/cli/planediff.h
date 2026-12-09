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

#include <QString>
#include <QStringList>

class PlaneXfl;

namespace planediff
{
    /**
     * Compares two xfl planes field by field (plane, inertia, point masses, wings, sections, fuses).
     * @param tolerance values differing by at most this (absolute) are considered equal; 0 for exact equality
     * @return one line per differing field: "<field>: <a> vs <b> (diff <d>)"; empty if the planes are equal
     */
    QStringList differences(PlaneXfl const &a, PlaneXfl const &b, double tolerance=0.0);
}
