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



#pragma once

#include <cmath>
#include <locale>
#include <sstream>
#include <string>

/**
 * Locale independent number parsing for the user-facing option text of the Axis fork (viscous extension options,
 * Tu). std::strtod follows LC_NUMERIC, which QCoreApplication sets from the environment on Unix: under a comma
 * decimal locale "0.3" would be refused. Internal to flow5-lib, not part of the public API.
 */
namespace classicnum
{
    /**
     * Parses the whole of text as a finite decimal number with a '.' decimal separator, whatever the global locale.
     * Same acceptance as strtod on the whole string, except hexadecimal floats (refused): leading blanks allowed,
     * trailing characters, empty text, overflow, inf and nan refused.
     * @returns true and sets d on success; d is left unchanged otherwise
     */
    inline bool parseDouble(std::string const &text, double &d)
    {
        if(text.empty()) return false;
        std::istringstream stream(text);
        stream.imbue(std::locale::classic());
        double value = 0.0;
        stream >> value;
        if(stream.fail()) return false;
        if(stream.peek()!=std::istringstream::traits_type::eof()) return false;
        if(!std::isfinite(value)) return false;
        d = value;
        return true;
    }
}
