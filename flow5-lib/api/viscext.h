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
 * Opt-in viscous extensions (Axis fork).
 * The options belong to the plane polar (PlanePolar::viscExt()) and are stored with it in the fork block at the end of
 * the .fl5 project (flow5-io-lib, fl5forkblock.h); they are not in the polar XML. The analysis tasks copy them from the
 * polar in setObjects(). With all options off, the results are those of upstream flow5.
 * See meta/doc/viscous_extensions.md.
 */

#pragma once

#include <string>
#include <vector>

#include <fl5lib_global.h>
#include <vector3d.h>
#include <stripbl.h>
#include <propslipstream.h>
#include <wingbeam.h>


struct FL5LIB_EXPORT ViscExtOptions
{
    public:
        /** true if at least one extension changes or adds to the results; m_LESPCrit alone is a parameter, not an extension */
        bool anyActive() const;

        /** @returns all options as "key=value,key=value,..." with the keys accepted by fromKeyValues, in a fixed order */
        std::string toString() const;

        /**
         * Sets the options listed in a "key=value,key=value,..." string; options not listed keep their value.
         * Boolean values: 1/0, true/false, on/off. Spaces around keys and values are ignored. An empty string changes nothing.
         * @param keyvalues the string to parse
         * @param error set with a message naming the key, the value and the allowed values if the string is invalid
         * @returns false if a key is unknown or a value is invalid; the options are then left unchanged.
         */
        bool fromKeyValues(std::string const &keyvalues, std::string &error);

        bool operator==(ViscExtOptions const &other) const = default;

    public:
        // Each idea item keeps its fields in its own block. To add an option: add the field to the block of its item,
        // then add its key to toString(), fromKeyValues() and, if it changes results, anyActive() in viscext.cpp.

        // item 1: sweep correction (simple sweep theory on the strips' 2D polar lookups)
        bool m_bSweepCorrection = false;    /**< key "sweep" */

        // item 2: decambering
        int m_DecamberMode = 0;             /**< key "decamber"; 0 = upstream virtual twist loop, 1 = two-mode decambering with Newton (decambering.h) */
        static constexpr int s_DecamberModeMax = 1; /**< the largest implemented decambering mode */
        bool m_bHysteresis = false;         /**< key "hysteresis" (item 6 hysteresis sweep): CLI run-polar runs the range up then down; does not change a single point's result */

        // item 3: Ncrit/Tu band (ncritband.h); run by the drivers (CLI run-polar, GUI analysis) as extra polars
        enum NcritBandMode {NcritBandOff=0, NcritBandDLR=1};
        int m_NcritBand = NcritBandOff;     /**< key "ncrit_band" = off|dlr: run the polar again at the DLR Ncrit1(Tu) and Ncrit2(Tu) */
        double m_Tu_pct = 0.1;              /**< key "tu": free stream turbulence level in PERCENT, > 0, or a preset name; default "calm" */

        // item 4: boundary layer capture and visualisation
        bool m_bCaptureBL = false;          /**< key "bl" */

        // item 5: wing wake at the tail
        bool m_bTailWake = false;           /**< key "tailwake": compute the tail dynamic pressure ratio eta_t, output only */
        bool m_bTailWakeApply = false;      /**< key "tailwake_apply": apply eta_t to the tail's forces */

        // item 6: stall diagnostics
        bool m_bStallDiagnostics = false;   /**< key "diag" */
        double m_LESPCrit = 0.2;            /**< key "lesp_crit": critical leading edge suction parameter, dimensionless, > 0 */

        // item 8: propeller slipstream (propslipstream.h); the propellers are stored with the polar's options in the .fl5 fork
        // block; they are set by the drivers (CLI run-polar --props <file.json>, GUI viscous extensions dialog) and are not part of
        // toString()/fromKeyValues()
        bool m_bPropSlipstream = false;     /**< key "prop": add the slipstream of m_Props to the onset flow of the panel analysis */
        bool m_bPropForces = false;         /**< key "prop_forces": add the propellers' thrust and torque reaction to the plane's forces */
        std::vector<PropDef> m_Props;       /**< the propellers; used if m_bPropSlipstream */

        /** true if the slipstream option is on and at least one propeller is defined */
        bool propActive() const {return m_bPropSlipstream && !m_Props.empty();}

        // item 9: body boundary layer
        bool m_bBodyBL = false;             /**< key "bodybl": body boundary layer drag replaces the flat-plate fuselage drag */
        double m_BodyBLXtr = 0.0;           /**< key "bodybl_xtr": forced transition at x/L in (0,1]; 0 = Michel's criterion */

        // item 15: static aeroelastic twist (wingbeam.h); T1, T2 and T3 polars
        bool m_bAeroelastic = false;        /**< key "elastic": couple the wings' elastic twist; needs m_Elastic, read from a JSON file (elasticio.h) */
        ElasticModel m_Elastic;             /**< the stiffness of the elastic wings; not part of toString() (set from a file: CLI --elastic, GUI dialog) */

        // item 13: polar surrogate (neuralfoil.h)
        bool m_bSurrogateFallback = false;  /**< key "surrogate": XFoil on the fly, strips where XFoil does not converge take Cd, XTr from the NeuralFoil surrogate */
};


/**
 * Per-strip results of the viscous extensions; stored with the operating point in the .fl5 fork block (fl5forkblock.h).
 * Empty unless an extension has filled it; a filled StripExt has the size of the span distribution it belongs to.
 */
struct FL5LIB_EXPORT StripExt
{
    public:
        /** bitmask values of m_Flags */
        enum StripFlag
        {
            Clamped        = 1,  /**< the 2D polar lookup was clamped to the polar mesh's envelope */
            StallCell      = 2,  /**< the strip is part of a stall cell */
            LEStall        = 4,  /**< the leading edge suction parameter exceeds the critical value */
            SweepCorrected = 8,  /**< the sweep correction was applied */
            BLCaptured     = 16, /**< boundary layer data was captured for the strip */
            StallMargin    = 32, /**< the strip's Cl is within StallDiag::s_ClMarginThreshold of the local 2D Clmax */
            Decambered     = 64, /**< two-mode decambering was solved for the strip (m_Decamber1_deg, m_Decamber2_deg) */
            Surrogate      = 128 /**< XFoil did not converge on the strip: Cd and XTr are from the NeuralFoil surrogate */
        };

    public:
        /** resizes all arrays to n strips and sets all values to zero, except m_VRatio which is set to 1 */
        void resize(int n);
        void clear();
        bool isEmpty() const {return m_Flags.empty();}
        int size() const {return int(m_Flags.size());}

        bool hasFlag(int m, StripFlag flag) const {return (m_Flags.at(m) & flag) != 0;}
        void setFlag(int m, StripFlag flag) {m_Flags[m] |= flag;}
        void clearFlag(int m, StripFlag flag) {m_Flags[m] &= ~int(flag);}

    public:
        std::vector<double> m_Sweep_deg;    /**< local quarter-chord sweep angle, in degrees */
        std::vector<double> m_ReNormal;     /**< Reynolds number normal to the quarter-chord line, dimensionless */
        std::vector<double> m_dClda2D;      /**< local slope of the 2D polar dCl/dalpha, in 1/degree */
        std::vector<double> m_LESP;         /**< leading edge suction parameter, dimensionless */
        std::vector<double> m_EtaT;         /**< tail dynamic pressure ratio q_local/q_inf, dimensionless; set on the elevator strips (and to 1 elsewhere) by the tail wake option */
        std::vector<double> m_ClMargin;     /**< Clmax_2D(Re) - Cl_strip, dimensionless; Clmax from the polar mesh at the strip's Re */
        std::vector<double> m_VRatio;       /**< item 8: |V_inf + v_prop|/V_inf at the strip's quarter-chord point, dimensionless; 1 outside the slipstream (resize() sets 1) */
        std::vector<Vector3d> m_VSlip;      /**< item 8: propeller induced velocity at the strip's quarter-chord point divided by V_inf, body axes; used in the Kutta-Joukowski strip force */
        std::vector<double> m_SurrogateConfidence; /**< item 13: NeuralFoil analysis_confidence (0..1) of the strip's surrogate result, lowest of its two foils; 0 where the surrogate was not used */
        std::vector<int>    m_Flags;        /**< bitmask of StripFlag values */
        std::vector<double> m_Decamber1_deg;/**< decambering: full-chord rotation delta1, in degrees, positive = more lift */
        std::vector<double> m_Decamber2_deg;/**< decambering: aft (x/c > 0.8) flap-like rotation delta2, in degrees, positive trailing edge down */

        // item 5: pressure force of the strip, kept to scale it by eta_t (filled by panel3/panel4ComputeStrips when sized)
        std::vector<Vector3d> m_PanelForce;  /**< force of the panel pressures on the strip, in N/q and in body axes */
        std::vector<Vector3d> m_PanelMoment; /**< moment of m_PanelForce about the polar's CoG, in N.m/q and in body axes */
        std::vector<Vector3d> m_PanelM0;     /**< sum of (force point) x (panel force . wind normal), in N.m/q: the strip's part of AeroForces::M0 */
        std::vector<StripBL> m_BL;          /**< item 4: boundary layer of the strips, on-the-fly XFoil only; valid where the flag BLCaptured is set */

        // item 15: static aeroelasticity; zero on rigid wings
        std::vector<double> m_ElasticTwist_deg; /**< elastic twist about the elastic axis, in degrees, nose up > 0; added to the strip's incidence */
        std::vector<double> m_BendDefl_m;       /**< bending deflection of the elastic axis, in m, up > 0; output only (no dihedral feedback) */
};
