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
 * Propeller definitions as JSON text (Axis fork, viscous extensions item 8); used by the CLI (run-polar --props) and by the GUI
 * (stored in the application settings). In the .fl5 project they are stored with the plane polar's options (fl5forkblock.h).
 *
 * Format: {"propellers": [ {...}, ... ]} or directly the array. One propeller (SI units, body axes x aft, y right, z up):
 *     "name": "nose"                 optional
 *     "hub_m": [x, y, z]             hub centre, m
 *     "axis": [ax, ay, az]           thrust direction, optional, default [-1, 0, 0] (tractor)
 *     "diameter_m": D                > 0
 *     "hub_diameter_m": d            optional, default 0, 0 <= d < D
 *     "rotation": 1 or -1            optional, default 1: right-handed about the thrust axis
 *     either "thrust_N": T and "torque_Nm": Q (torque optional, default 0)
 *     or     "CT": ct, "CP": cp and "rpm": n
 * Unknown keys are refused.
 */

#pragma once

#include <vector>

#include <QByteArray>
#include <QString>

#include <flow5-io-lib_global.h>
#include <propslipstream.h>


namespace propjson
{
    /**
     * Reads the propellers from JSON text.
     * @returns false with a message naming the propeller (index and name), the key, what was found and what was expected
     */
    FL5IOLIB_EXPORT bool fromJson(QByteArray const &json, std::vector<PropDef> &props, QString &error);

    /** Reads the propellers from a JSON file; the message also names the file */
    FL5IOLIB_EXPORT bool readFile(QString const &path, std::vector<PropDef> &props, QString &error);

    /** Writes the propellers as JSON text, {"propellers": [...]}, readable by fromJson */
    FL5IOLIB_EXPORT QByteArray toJson(std::vector<PropDef> const &props);
}
