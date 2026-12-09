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

/**
 * flow5-cli: headless command line tool on flow5-lib and flow5-io-lib (QtCore only).
 *
 *   flow5-cli <command> [args]
 *
 * stdout: one JSON object, {"ok":true,...} or {"ok":false,"error":"..."}, both with "flow5_version";
 * stderr: human-readable messages. Exit codes: 0 ok, 1 command failed, 2 usage error.
 */

#include <QStringList>
#include <QTextStream>

namespace cli
{
    /**
     * Runs a command line.
     * @param args the arguments without the program name
     * @param out receives the JSON line
     * @param err receives the human-readable messages
     * @return the exit code
     */
    int run(QStringList const &args, QTextStream &out, QTextStream &err);
}
