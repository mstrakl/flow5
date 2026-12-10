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
 * The Axis fork block of a .fl5 project: the data of the fork's viscous extensions which the upstream format does not hold.
 *
 * The block is appended after the upstream project data (FileIO::serializeProjectFl5); upstream flow5 stops reading
 * before it and ignores it. It is written only if a plane polar has viscous extension options other than the defaults
 * (ViscExtOptions()) or a saved plane operating point has extension results (a non-empty StripExt, a valid
 * AeroelasticResult or BodyBLResult): projects without extension data are byte-identical to those of upstream flow5.
 *
 * Format, version 1 (QDataStream; version and byte order of the project stream; doubles always 64-bit IEEE 754):
 *     8 raw bytes      magic "FL5AXFK1"
 *     qint32           block version (1)
 *     sections         each: qint32 section id, QByteArray payload; unknown ids are skipped
 *     qint32           0 = end of the block
 * Section payload: qint32 number of records, then each record as a QByteArray. Each record starts with a qint32 record
 * version; a later version appends fields, a reader reads the fields it knows and ignores the rest of the record.
 *     section 1, plane polar options, record version 1: plane name, polar name (QString), then every ViscExtOptions
 *         field in the order of its declaration, the propellers (count, then every PropDef field) and the elastic model
 *         (file path, wing count, then every WingStiffness field). Booleans as bool, enums and ints as qint32, arrays as
 *         qint32 count + values, Vector3d as three doubles, strings as QString.
 *     section 2, plane operating point results, written only if the operating points are saved, record version 1:
 *         plane name, polar name, qint32 k = index of the point among the points of that polar in the saved order,
 *         alpha (deg), ctrl, beta (deg), QInf (m/s) to check the match on loading, qint32 wing count, then per WingOpp
 *         every StripExt array (m_BL with every StripBL field), then the AeroelasticResult and the BodyBLResult.
 *
 * Loading never makes the project fail: a missing block leaves all options off; trailing data without the magic,
 * a truncated block, an unknown polar or operating point, or results whose sizes do not match the loaded point
 * are skipped with a warning in the log.
 */

#pragma once

#include <QByteArray>
#include <QDataStream>
#include <QString>

#include <flow5-io-lib_global.h>


namespace fl5fork
{
    /** the 8 bytes which start the fork block */
    FL5IOLIB_EXPORT QByteArray magic();

    /** @returns true if some plane polar or (if bWithOpps) some plane operating point has data to store in the block */
    FL5IOLIB_EXPORT bool hasForkData(bool bWithOpps);

    /**
     * Writes the fork block for the objects of Objects3d, or nothing if they have no fork data.
     * @param ar the project stream, positioned after the upstream project data
     * @param bWithOpps true if the plane operating points are saved in the project (FileIO::bPOpps())
     * @param log appended with a summary of what was written
     * @returns false if the stream reported an error
     */
    FL5IOLIB_EXPORT bool storeForkBlock(QDataStream &ar, bool bWithOpps, QString &log);

    /**
     * Reads the fork block, if any, and applies it to the loaded objects of Objects3d.
     * @param ar the project stream, positioned after the upstream project data
     * @param log appended with a summary and with a warning for each part which was skipped
     * @returns true if there was no block or if the whole block was read and applied; false if a part was skipped.
     * The project itself is valid in both cases.
     */
    FL5IOLIB_EXPORT bool loadForkBlock(QDataStream &ar, QString &log);
}
