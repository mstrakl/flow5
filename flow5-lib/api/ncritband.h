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
 * Ncrit/Tu uncertainty band (Axis fork, viscous extension item 3), see meta/doc/viscous_extensions.md section 3.
 * Maps a free stream turbulence level Tu to a band of critical amplification factors Ncrit of the e^N transition
 * criterion, and makes the copies of a plane polar that run the analysis at the band's Ncrit values.
 * The band is only meaningful for viscous polars with on-the-fly XFoil calculations: the interpolated foil polar
 * lookups (Objects2d::getPlrPointFrom...) select the foil polars by foil name and type only, not by Ncrit.
 */

#pragma once

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <fl5lib_global.h>

class PlanePolar;


namespace ncritband
{
    // ASSUMPTION: range in which the e^N amplification factor of XFoil is meaningful; band values outside it are
    // clamped with a message. The XFoil documentation gives Ncrit 4-8 for noisy and 9-14 for quiet environments.
    constexpr double NCRIT_MIN = 0.5;   /**< lowest Ncrit used for a band run, dimensionless */
    constexpr double NCRIT_MAX = 14.0;  /**< highest Ncrit used for a band run, dimensionless */

    /** the turbulence level presets, in percent: {name, Tu_pct} */
    FL5LIB_EXPORT std::vector<std::pair<std::string, double>> const &tuPresets();

    /**
     * Mack's correlation, as given in the XFoil documentation (xfoil_doc.txt, "Ncrit"): Ncrit = -8.43 - 2.4 ln(Tu).
     * @param Tu_frac turbulence level as a FRACTION (0.0007 for 0.07 %), > 0
     * @returns Ncrit, dimensionless, not clamped
     */
    FL5LIB_EXPORT double ncritMack(double Tu_frac);

    /**
     * Start of the transition region, van Ingen (2008) as given by Heintz & Scholz (DLR), Exp. Fluids 64:76 (2023),
     * eq. 12: Ncrit1 = 2.13 - 6.18 log10(Tu).
     * @param Tu_pct turbulence level in PERCENT (0.07 for 0.07 %), > 0
     * @returns Ncrit1, dimensionless, not clamped
     */
    FL5LIB_EXPORT double ncritDLR1(double Tu_pct);

    /**
     * End of the transition region, same source, eq. 13: Ncrit2 = 5 - 6.18 log10(Tu).
     * @param Tu_pct turbulence level in PERCENT, > 0
     * @returns Ncrit2, dimensionless, not clamped
     */
    FL5LIB_EXPORT double ncritDLR2(double Tu_pct);

    /** an Ncrit band; all Ncrit values dimensionless */
    struct FL5LIB_EXPORT Band
    {
        double m_Tu_pct  = 0.0;   /**< turbulence level, in percent */
        double m_Low     = 0.0;   /**< DLR Ncrit1(Tu), clamped to [NCRIT_MIN, NCRIT_MAX] */
        double m_Nominal = 0.0;   /**< the polar's own Ncrit, unchanged */
        double m_High    = 0.0;   /**< DLR Ncrit2(Tu), clamped to [NCRIT_MIN, NCRIT_MAX] */
        double m_Mack    = 0.0;   /**< Mack(Tu), for information only, not clamped */
        bool m_bClamped  = false; /**< true if m_Low or m_High was clamped */
        std::string m_Message;    /**< describes the clamping, empty if none */
    };

    /**
     * Computes the band for a turbulence level.
     * @param Tu_pct turbulence level in percent; must be finite and > 0
     * @param nominal the Ncrit of the polar
     * @param band the result
     * @param error set if Tu_pct is invalid
     * @returns false if Tu_pct is invalid
     */
    FL5LIB_EXPORT bool computeBand(double Tu_pct, double nominal, Band &band, std::string &error);

    /**
     * Reads a turbulence level: a preset name (tunnel, calm, thermal, propwash) or a number in percent, finite and > 0.
     * @returns false with a message if the text is neither
     */
    FL5LIB_EXPORT bool parseTu(std::string const &text, double &Tu_pct, std::string &error);

    /** @returns the preset name of Tu_pct, or an empty string if it is not a preset value */
    FL5LIB_EXPORT std::string presetName(double Tu_pct);

    /** @returns the name of a band polar: "<polar> Ncrit=<ncrit with 2 decimals>" */
    FL5LIB_EXPORT std::string bandPolarName(std::string const &polarName, double ncrit);

    /**
     * Checks that a band can be run for the polar: viscous, on-the-fly XFoil (interpolated foil polars are refused
     * because their lookup ignores Ncrit), panel/VLM method, not external.
     * @param why set with the reason if not
     */
    FL5LIB_EXPORT bool isApplicable(PlanePolar const &polar, std::string &why);

    /**
     * Makes a copy of the polar's analysis definition, without results, named bandPolarName(), with its Ncrit set
     * and the same plane, drawn with the source's colour and a dashed line. Its viscous extension options are those of the
     * source with the Ncrit band off. The source polar is not changed. The caller owns the copy (usually handed to Objects3d).
     */
    FL5LIB_EXPORT std::unique_ptr<PlanePolar> makeBandPolar(PlanePolar const &source, double ncrit);
}
