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
 * Propeller slipstream (item 8 of the viscous extensions, Axis fork).
 * Actuator disk (momentum theory) and slipstream tube; the induced velocity is added to the onset flow of the panel analysis.
 * See meta/doc/viscous_extensions.md, section "8 Propeller slipstream", for the model, the equations and the assumptions.
 *
 * Axes: the body axes of the plane as used by flow5 (aeroforces.h, objects::windDirection): x aft (from the nose to the tail),
 * y to the right wing (starboard), z up. The free stream at alpha = beta = 0 is +x. A tractor propeller in forward flight
 * therefore has the thrust axis m_Axis = (-1, 0, 0). All quantities are SI: m, m/s, N, N.m, Pa, kg/m3.
 */

#pragma once

#include <string>
#include <vector>

#include <fl5lib_global.h>
#include <vector3d.h>


/** The definition of one propeller; stored with the plane polar's viscous extension options in the .fl5 fork block */
struct FL5LIB_EXPORT PropDef
{
    public:
        enum OpMode {ThrustTorque=0, Coefficients=1};

    public:
        bool operator==(PropDef const &other) const;
        bool operator!=(PropDef const &other) const {return !(*this==other);}

        /** @returns false and a message naming the propeller, the field, the value found and the value expected if the definition is invalid */
        bool check(std::string &error) const;

        /** the thrust in N; for Coefficients: T = CT rho n^2 D^4 with n = rpm/60 in 1/s (propeller convention, e.g. UIUC data) */
        double thrust_N(double rho) const;
        /** the shaft torque in N.m; for Coefficients: Q = CP rho n^2 D^5 / (2 pi), from P = CP rho n^3 D^5 = 2 pi n Q */
        double torque_Nm(double rho) const;

        /** the unit thrust axis; m_Axis normalized */
        Vector3d axis() const {return m_Axis.normalized();}

    public:
        std::string m_Name;              /**< used in messages only */
        Vector3d m_Hub;                  /**< hub centre, in m, body axes */
        Vector3d m_Axis{-1.0, 0.0, 0.0}; /**< direction of the thrust, body axes; need not be normalized; (-1,0,0) for a tractor */
        double m_Diameter_m = 0.0;       /**< propeller diameter D, in m, > 0 */
        double m_HubDiameter_m = 0.0;    /**< hub diameter, in m, 0 <= hub < D; no swirl inside the hub radius */
        int m_Rotation = 1;              /**< +1: right-handed rotation about the thrust axis, -1: left-handed */
        OpMode m_Mode = ThrustTorque;
        double m_Thrust_N = 0.0;         /**< ThrustTorque mode: thrust in N */
        double m_Torque_Nm = 0.0;        /**< ThrustTorque mode: shaft torque in N.m, >= 0 (its sense is given by m_Rotation) */
        double m_CT = 0.0;               /**< Coefficients mode: thrust coefficient T/(rho n^2 D^4) */
        double m_CP = 0.0;               /**< Coefficients mode: power coefficient P/(rho n^3 D^5), >= 0 */
        double m_rpm = 0.0;              /**< Coefficients mode: rotation speed in rev/min, > 0 */
};


namespace propslip
{
    /** The state of one actuator disk at one operating point */
    struct FL5LIB_EXPORT DiskState
    {
        Vector3d m_Hub;            /**< m, body axes */
        Vector3d m_Axis;           /**< unit thrust direction, body axes; the slipstream goes along -m_Axis */
        double m_R = 0.0;          /**< disk radius, m */
        double m_RHub = 0.0;       /**< hub radius, m */
        int m_Rotation = 1;        /**< +1 right-handed about m_Axis */
        double m_Vax = 0.0;        /**< free stream component through the disk, along -m_Axis, m/s, > 0 */
        double m_T = 0.0;          /**< thrust, N */
        double m_Q = 0.0;          /**< shaft torque, N.m */
        double m_a = 0.0;          /**< axial induction factor at the disk: V_disk = Vax (1+a) */
        double m_K = 0.0;          /**< swirl constant: r v_theta = K (1 - exp(-r^2/rc^2)) at the disk, m2/s */
        double m_RCore = 0.0;      /**< swirl core radius rc at the disk, m */
        double m_dH = 0.0;         /**< total pressure jump through the disk T/A, Pa */
    };

    /** The flow induced by the propellers at one point */
    struct FL5LIB_EXPORT FieldPoint
    {
        Vector3d m_V;              /**< induced velocity, m/s, body axes (to be added to the free stream velocity) */
        double m_dH = 0.0;         /**< total pressure in excess of the free stream, Pa; > 0 in the slipstream behind a disk */
        bool m_bInside = false;    /**< true if the point is inside at least one slipstream tube */
    };

    /**
     * Axial induction factor of an actuator disk from momentum theory, T = 2 rho A V^2 a (1+a) (Glauert; McCormick 1995, sec. 6.2),
     * solved for the root a > -1/2: a = (sqrt(1 + 2T/(rho A V^2)) - 1)/2.
     * @returns NaN if rho, A or V is not > 0 or if the thrust is at or below the momentum-theory limit -rho A V^2/2.
     */
    FL5LIB_EXPORT double axialInduction(double T_N, double rho, double area_m2, double V_ms);

    /** the thrust T = 2 rho A V^2 a (1+a) for the induction a, in N; inverse of axialInduction */
    FL5LIB_EXPORT double thrustFromInduction(double a, double rho, double area_m2, double V_ms);

    /**
     * Axial velocity induced inside the slipstream of a uniformly loaded actuator disk at the distance s downstream of the disk
     * (s < 0 upstream): u(s) = a V (1 + s/sqrt(s^2+R^2)), the on-axis velocity of a semi-infinite vortex cylinder
     * (McCormick 1995 sec. 6.2; Veldhuis 2005 sec. 3.3), in m/s. u(-inf) = 0, u(0) = aV, u(+inf) = 2aV.
     */
    FL5LIB_EXPORT double axialVelocity(double a, double V_ms, double R_m, double s_m);

    /** radius of the slipstream tube at s from mass conservation, R_s^2 (V + u(s)) = R^2 V (1+a), in m */
    FL5LIB_EXPORT double tubeRadius(double a, double V_ms, double R_m, double s_m);

    /** Makes the disk state of the propeller in the free stream VInf (m/s, body axes) and air density rho (kg/m3) */
    FL5LIB_EXPORT bool makeDiskState(PropDef const &prop, Vector3d const &VInf, double rho, DiskState &state, std::string &error);

    /** Makes the disk states of all the propellers; on error, the message names the propeller */
    FL5LIB_EXPORT bool makeDiskStates(std::vector<PropDef> const &props, Vector3d const &VInf, double rho,
                                      std::vector<DiskState> &states, std::string &error);

    /** The flow induced by one disk at the point P (m, body axes) */
    FL5LIB_EXPORT FieldPoint inducedFlow(DiskState const &disk, Vector3d const &P);

    /** Sum of the flows induced by all the disks at the point P (linear superposition; the disks do not interact) */
    FL5LIB_EXPORT FieldPoint inducedFlow(std::vector<DiskState> const &disks, Vector3d const &P);

    /** The thrust force of the disks, N, body axes */
    FL5LIB_EXPORT Vector3d thrustForce(std::vector<DiskState> const &disks);

    /**
     * The moment of the thrust about the point CoG plus the reaction of the shaft torques on the plane, N.m, body axes:
     * sum of (hub - CoG) x T axis - rotation Q axis (the air is turned in the sense of the propeller, the plane the other way).
     */
    FL5LIB_EXPORT Vector3d thrustMoment(std::vector<DiskState> const &disks, Vector3d const &CoG);

    /** One line per disk for the task log: thrust, torque, induction, far wake velocity ratio */
    FL5LIB_EXPORT std::string summary(std::vector<PropDef> const &props, std::vector<DiskState> const &states);
}
