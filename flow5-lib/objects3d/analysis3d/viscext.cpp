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


#include <cmath>
#include <cstdlib>
#include <format>

#include <ncritband.h>
#include <viscext.h>


namespace
{
    constexpr char BOOLVALUES[] = "1/0, true/false, on/off";

    std::string trimmed(std::string const &str)
    {
        size_t first = str.find_first_not_of(" \t");
        if(first==std::string::npos) return std::string();
        size_t last = str.find_last_not_of(" \t");
        return str.substr(first, last-first+1);
    }

    bool parseBool(std::string const &value, bool &b)
    {
        if(value=="1" || value=="true"  || value=="on")  {b=true;  return true;}
        if(value=="0" || value=="false" || value=="off") {b=false; return true;}
        return false;
    }

    bool parseDouble(std::string const &value, double &d)
    {
        if(value.empty()) return false;
        char *end = nullptr;
        d = std::strtod(value.c_str(), &end);
        return end==value.c_str()+value.size() && std::isfinite(d);
    }

    bool parseInt(std::string const &value, int &i)
    {
        if(value.empty()) return false;
        char *end = nullptr;
        long l = std::strtol(value.c_str(), &end, 10);
        if(end!=value.c_str()+value.size()) return false;
        i = int(l);
        return long(i)==l;
    }
}


bool ViscExtOptions::anyActive() const
{
    return m_bSweepCorrection
        || m_DecamberMode!=0
        || m_bCaptureBL
        || m_bTailWake || m_bTailWakeApply
        || m_bStallDiagnostics
        || m_NcritBand!=NcritBandOff
        || m_bBodyBL
        || propActive()
        || m_bAeroelastic
        || m_bSurrogateFallback;
}


std::string ViscExtOptions::toString() const
{
    return std::format("sweep={:d},decamber={:d},hysteresis={:d},bl={:d},tailwake={:d},tailwake_apply={:d},diag={:d},lesp_crit={},bodybl={:d},bodybl_xtr={},"
                       "ncrit_band={},tu={},prop={:d},prop_forces={:d},elastic={:d},surrogate={:d}",
                       int(m_bSweepCorrection), m_DecamberMode, int(m_bHysteresis), int(m_bCaptureBL), int(m_bTailWake), int(m_bTailWakeApply),
                       int(m_bStallDiagnostics), m_LESPCrit, int(m_bBodyBL), m_BodyBLXtr,
                       m_NcritBand==NcritBandDLR ? "dlr" : "off", m_Tu_pct, int(m_bPropSlipstream), int(m_bPropForces), int(m_bAeroelastic), int(m_bSurrogateFallback));
}


bool ViscExtOptions::fromKeyValues(std::string const &keyvalues, std::string &error)
{
    error.clear();
    ViscExtOptions opts = *this; // parse into a copy so that the options are unchanged on error

    size_t pos = 0;
    while(pos<=keyvalues.size())
    {
        size_t comma = keyvalues.find(',', pos);
        if(comma==std::string::npos) comma = keyvalues.size();
        std::string const item = trimmed(keyvalues.substr(pos, comma-pos));
        pos = comma+1;

        if(item.empty())
        {
            if(comma==keyvalues.size()) break; // empty string or trailing comma
            error = "viscous extensions: empty item in \"" + keyvalues + "\"; expected key=value[,key=value...]";
            return false;
        }

        size_t eq = item.find('=');
        if(eq==std::string::npos)
        {
            error = "viscous extensions: \"" + item + "\" is not of the form key=value";
            return false;
        }
        std::string const key   = trimmed(item.substr(0, eq));
        std::string const value = trimmed(item.substr(eq+1));

        bool bOk = true;
        std::string allowed = BOOLVALUES;
        if     (key=="sweep")          bOk = parseBool(value, opts.m_bSweepCorrection);
        else if(key=="diag")           bOk = parseBool(value, opts.m_bStallDiagnostics);
        else if(key=="bl")             bOk = parseBool(value, opts.m_bCaptureBL);
        else if(key=="tailwake")       bOk = parseBool(value, opts.m_bTailWake);
        else if(key=="tailwake_apply") bOk = parseBool(value, opts.m_bTailWakeApply);
        else if(key=="bodybl")         bOk = parseBool(value, opts.m_bBodyBL);
        else if(key=="elastic")        bOk = parseBool(value, opts.m_bAeroelastic);
        else if(key=="surrogate")      bOk = parseBool(value, opts.m_bSurrogateFallback);
        else if(key=="bodybl_xtr")
        {
            allowed = "a number from 0 to 1 (0 = Michel's criterion, else the forced transition x/L)";
            bOk = parseDouble(value, opts.m_BodyBLXtr) && opts.m_BodyBLXtr>=0.0 && opts.m_BodyBLXtr<=1.0;
        }
        else if(key=="prop")           bOk = parseBool(value, opts.m_bPropSlipstream);
        else if(key=="prop_forces")    bOk = parseBool(value, opts.m_bPropForces);
        else if(key=="hysteresis")     bOk = parseBool(value, opts.m_bHysteresis);
        else if(key=="lesp_crit")
        {
            allowed = "a finite number > 0";
            bOk = parseDouble(value, opts.m_LESPCrit) && opts.m_LESPCrit>0.0;
        }
        else if(key=="decamber")
        {
            allowed = std::format("an integer from 0 to {:d} (0 = upstream virtual twist, 1 = two-mode decambering)", s_DecamberModeMax);
            bOk = parseInt(value, opts.m_DecamberMode) && opts.m_DecamberMode>=0 && opts.m_DecamberMode<=s_DecamberModeMax;
        }
        else if(key=="ncrit_band")
        {
            allowed = "off or dlr";
            if     (value=="off") opts.m_NcritBand = NcritBandOff;
            else if(value=="dlr") opts.m_NcritBand = NcritBandDLR;
            else bOk = false;
        }
        else if(key=="tu")
        {
            bOk = ncritband::parseTu(value, opts.m_Tu_pct, allowed);
        }
        else
        {
            error = "viscous extensions: unknown key \"" + key + "\"; "
                    "allowed keys: sweep, diag, lesp_crit, bl, tailwake, tailwake_apply, decamber, hysteresis, bodybl, bodybl_xtr, ncrit_band, tu, prop, prop_forces, elastic, surrogate";
            return false;
        }

        if(!bOk)
        {
            error = "viscous extensions: invalid value \"" + value + "\" for key \"" + key + "\"; expected " + allowed;
            return false;
        }

        if(comma==keyvalues.size()) break;
    }

    if(opts.m_DecamberMode!=0 && opts.m_bPropSlipstream)
    {
        // both re-solve the linear system with their own onset field; the decambering's 3D evaluations ignore the slipstream
        error = "viscous extensions: decamber=1 cannot be combined with prop=1 (the decambering does not include the propeller slipstream)";
        return false;
    }

    *this = opts;
    return true;
}


void StripExt::resize(int n)
{
    m_Sweep_deg.assign(n, 0.0);
    m_ReNormal.assign(n, 0.0);
    m_dClda2D.assign(n, 0.0);
    m_LESP.assign(n, 0.0);
    m_ClMargin.assign(n, 0.0);
    m_EtaT.assign(n, 0.0);
    m_VRatio.assign(n, 1.0);
    m_VSlip.assign(n, Vector3d());
    m_SurrogateConfidence.assign(n, 0.0);
    m_Flags.assign(n, 0);
    m_Decamber1_deg.assign(n, 0.0);
    m_Decamber2_deg.assign(n, 0.0);
    m_PanelForce.assign(n, Vector3d());
    m_PanelMoment.assign(n, Vector3d());
    m_PanelM0.assign(n, Vector3d());
    m_BL.assign(n, StripBL());
    m_ElasticTwist_deg.assign(n, 0.0);
    m_BendDefl_m.assign(n, 0.0);
}


void StripExt::clear()
{
    m_Sweep_deg.clear();
    m_ReNormal.clear();
    m_dClda2D.clear();
    m_LESP.clear();
    m_ClMargin.clear();
    m_EtaT.clear();
    m_VRatio.clear();
    m_VSlip.clear();
    m_SurrogateConfidence.clear();
    m_Flags.clear();
    m_Decamber1_deg.clear();
    m_Decamber2_deg.clear();
    m_PanelForce.clear();
    m_PanelMoment.clear();
    m_PanelM0.clear();
    m_BL.clear();
    m_ElasticTwist_deg.clear();
    m_BendDefl_m.clear();
}
