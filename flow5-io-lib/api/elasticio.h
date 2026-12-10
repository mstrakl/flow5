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
 * Reader of the structure file of the aeroelastic option (viscous extension item 15; wingbeam.h), a JSON file:
 *
 *     {
 *       "wings": [
 *         {"name": "Main Wing", "x_ea_over_c": 0.35,
 *          "y_m": [0.0, 1.5], "GJ_Nm2": [20.0, 20.0], "EI_Nm2": [50.0, 50.0]}
 *       ]
 *     }
 *
 * y_m: |y| from the wing root along the planform, m; GJ_Nm2, EI_Nm2: torsional and bending stiffness, N.m^2; a single
 * number instead of an array is a constant. x_ea_over_c: elastic axis, fraction of the chord from the leading edge,
 * optional (default WingStiffness::s_DefaultXEA). Keys starting with "_" or named "comment" are ignored; any other unknown
 * key is an error.
 */

#pragma once

#include <QByteArray>
#include <QString>

#include <flow5-io-lib_global.h>
#include <wingbeam.h>


namespace io
{
    /**
     * Reads and checks a structure file.
     * @param model set with the file's content and m_FilePath = filePath; unchanged on error
     * @param error set with a message naming the file, the item and what was expected, on error
     * @returns false if the file cannot be read, is not valid JSON or fails ElasticModel::check()
     */
    FL5IOLIB_EXPORT bool readElasticModel(QString const &filePath, ElasticModel &model, QString &error);

    /** Same as readElasticModel, from the JSON text; sourceName is used in the messages */
    FL5IOLIB_EXPORT bool parseElasticModel(QByteArray const &json, QString const &sourceName, ElasticModel &model, QString &error);

    /**
     * Writes the model as the JSON text that parseElasticModel accepts (indented, one table array per key, doubles at
     * full precision: the round trip is exact). ElasticModel::m_FilePath is not part of the JSON: the reader sets it from
     * the file or sourceName. An empty model gives {"wings": []}, which the reader refuses (no wing).
     */
    FL5IOLIB_EXPORT QByteArray elasticModelToJson(ElasticModel const &model);
}
