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


#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>

#include <ncritband.h>
#include <planepolar.h>


namespace
{
    // Mack's correlation, xfoil_doc.txt: Ncrit = MACK_A - MACK_B ln(Tu), Tu as a fraction
    constexpr double MACK_A = -8.43;
    constexpr double MACK_B = 2.4;

    // van Ingen (2008), Heintz & Scholz, Exp. Fluids 64:76 (2023) eqs. 12-13: Ncrit = A - DLR_B log10(Tu), Tu in percent.
    // The paper does not restate the unit next to the equations; percent follows from its tunnel Tu of 0.075-0.2 %
    // giving Ncrit of about 7-9 (eq. 14, fig. 10); with Tu as a fraction the same tunnel would give Ncrit ~ 20.
    constexpr double DLR1_A = 2.13;
    constexpr double DLR2_A = 5.0;
    constexpr double DLR_B  = 6.18;

    constexpr double PERCENT = 100.0;           /**< percent per unit fraction */
    constexpr double PRESET_MATCH_TOL = 1.e-9;  /**< tolerance to recognise a preset value, in percent */
}


std::vector<std::pair<std::string, double>> const &ncritband::tuPresets()
{
    // ASSUMPTION (owner-approved 2026-12-09): representative free stream turbulence levels, in percent
    static std::vector<std::pair<std::string, double>> const presets =
    {
        {"tunnel",   0.05},  // quiet low-turbulence wind tunnel
        {"calm",     0.1},   // calm air
        {"thermal",  0.5},   // thermal / gusty air
        {"propwash", 2.0},   // propeller wash
    };
    return presets;
}


double ncritband::ncritMack(double Tu_frac)
{
    return MACK_A - MACK_B*std::log(Tu_frac);
}


double ncritband::ncritDLR1(double Tu_pct)
{
    return DLR1_A - DLR_B*std::log10(Tu_pct);
}


double ncritband::ncritDLR2(double Tu_pct)
{
    return DLR2_A - DLR_B*std::log10(Tu_pct);
}


bool ncritband::computeBand(double Tu_pct, double nominal, Band &band, std::string &error)
{
    error.clear();
    if(!std::isfinite(Tu_pct) || Tu_pct<=0.0)
    {
        error = std::format("Ncrit band: the turbulence level must be a finite number > 0 %, found {}", Tu_pct);
        return false;
    }

    band = Band();
    band.m_Tu_pct  = Tu_pct;
    band.m_Nominal = nominal;
    band.m_Mack    = ncritMack(Tu_pct/PERCENT);

    double const low  = ncritDLR1(Tu_pct);
    double const high = ncritDLR2(Tu_pct);
    band.m_Low  = std::clamp(low,  NCRIT_MIN, NCRIT_MAX);
    band.m_High = std::clamp(high, NCRIT_MIN, NCRIT_MAX);

    auto const outside = [](double n) {return n<NCRIT_MIN || n>NCRIT_MAX;};
    if(outside(low) || outside(high))
    {
        band.m_bClamped = true;
        band.m_Message = std::format("Ncrit band: at Tu = {:g} % the DLR correlation gives Ncrit {:.2f} to {:.2f}; "
                                     "clamped to the range [{:g}, {:g}]: {:.2f} to {:.2f}",
                                     Tu_pct, low, high, NCRIT_MIN, NCRIT_MAX, band.m_Low, band.m_High);
    }
    return true;
}


bool ncritband::parseTu(std::string const &text, double &Tu_pct, std::string &error)
{
    error.clear();
    for(auto const &[name, value] : tuPresets())
    {
        if(text==name)
        {
            Tu_pct = value;
            return true;
        }
    }

    if(!text.empty())
    {
        char *end = nullptr;
        double const d = std::strtod(text.c_str(), &end);
        if(end==text.c_str()+text.size() && std::isfinite(d) && d>0.0)
        {
            Tu_pct = d;
            return true;
        }
    }

    error = "a turbulence level in percent > 0, or one of the presets tunnel (0.05), calm (0.1), thermal (0.5), propwash (2)";
    return false;
}


std::string ncritband::presetName(double Tu_pct)
{
    for(auto const &[name, value] : tuPresets())
        if(std::abs(Tu_pct-value)<PRESET_MATCH_TOL) return name;
    return std::string();
}


std::string ncritband::bandPolarName(std::string const &polarName, double ncrit)
{
    return std::format("{} Ncrit={:.2f}", polarName, ncrit);
}


bool ncritband::isApplicable(PlanePolar const &polar, std::string &why)
{
    why.clear();
    if(polar.isExternalPolar())
        why = "the polar is an external polar";
    else if(!polar.isViscous())
        why = "the polar is inviscid: Ncrit has no effect";
    else if(!polar.isPanelMethod())
        why = "the polar does not use a panel or VLM method";
    else if(polar.isViscInterpolated())
        why = "the polar interpolates the foil polars, whose lookup selects the foil polars by foil and Reynolds number "
              "regardless of their Ncrit; use a polar with on-the-fly XFoil calculations";
    if(!why.empty())
    {
        why = "Ncrit band not run for the polar \"" + polar.name() + "\": " + why;
        return false;
    }
    return true;
}


std::unique_ptr<PlanePolar> ncritband::makeBandPolar(PlanePolar const &source, double ncrit)
{
    auto pBand = std::make_unique<PlanePolar>();
    pBand->duplicateSpec(&source);
    pBand->setPlaneName(source.planeName());
    pBand->setName(bandPolarName(source.name(), ncrit));
    pBand->setNCrit(ncrit);
    // the band polar carries the source's extension options, except the band itself: running it does not make a band of the band
    ViscExtOptions opts = source.viscExt();
    opts.m_NcritBand = ViscExtOptions::NcritBandOff;
    pBand->setViscExt(opts);
    pBand->setLineStipple(Line::DASH);   // same colour as the source polar, dashed: read as the band of that polar
    return pBand;
}
