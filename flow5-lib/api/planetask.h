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

#include <vector>
#include <string>

#include <task3d.h>
#include <t8opp.h>
#include <aeroforces.h>
#include <spandistribs.h>
#include <stabderivatives.h>
#include <vorton.h>
#include <viscext.h>
#include <bodybl.h>
#include <decambering.h>

class Plane;
class PlaneXfl;
class WingXfl;
class Fuse;
class PlanePolar;
class PlaneOpp;
class Node;
class Surface;
class Panel3;
class Panel4;
class AngleControl;
class Polar;
class XFoilTask;


class FL5LIB_EXPORT PlaneTask : public Task3d
{
    public:
        PlaneTask();
        ~PlaneTask();

        void cancelTask() override;

        void setOppList(const std::vector<double> &opplist);
        void setCtrlOppList(const std::vector<double> &opplist);
        void setStabOppList(const std::vector<double> &opplist);
        void setT8OppList(const std::vector<T8Opp> &ranges);

        double ctrl() const {return m_Ctrl;}
        double aoa()  const {return m_Alpha;}

        void setObjects(Plane *pPlane, PlanePolar *pPlPolar);
        std::vector<PlaneOpp*> const & planeOppList() const {return m_PlaneOppList;}

        Plane *plane()  const {return m_pPlane;}
        PlanePolar *planePolar() const {return m_pPlPolar;}

        void loop() override;
        bool initializeTask();

        void getVelocityVector(Vector3d const &C, double coreradius, bool bMultiThread, Vector3d &velocity) const;

        void setComputeDerivatives(bool b) {m_bDerivatives=b;}

        void run() override;

        static void setViscousLoopSettings(bool bInitVTwist, double relaxfactor, double alphaprec, int maxiters);
        static void setMaxViscIter(int n) {s_ViscMaxIter=n;}
        static void setMaxViscError(double err) {s_ViscAlphaPrecision=err;}
        static void setViscRelaxFactor(double r) {s_ViscRelax=r;}
        static int maxViscIter() {return s_ViscMaxIter;}
        static double maxViscError() {return s_ViscAlphaPrecision;}
        static double viscRelaxFactor() {return s_ViscRelax;}
        static bool bViscInitVTwist() {return s_bViscInitTwist;}
        static void setViscInitVTwist(bool bInit) {s_bViscInitTwist=bInit;}

        /** the viscous extension options of this task, copied from s_ViscExt at construction */
        ViscExtOptions const &viscExt() const {return m_ViscExt;}
        void setViscExt(ViscExtOptions const &opts) {m_ViscExt=opts;}

        /** the default viscous extension options of new tasks, set by the GUI settings or the CLI; all off = upstream results */
        static ViscExtOptions s_ViscExt;

        /**
         * Decambering (decamber=1): start the first operating point from these decambering angles, one per plane station, in degrees
         * (continuation from another run, e.g. the hysteresis down sweep); ignored if the sizes do not match the plane's stations.
         */
        void setDecamberStart(std::vector<double> const &d1_deg, std::vector<double> const &d2_deg) {m_DecStart1=d1_deg; m_DecStart2=d2_deg;}
        /** the decambering angles of the last solved operating point, one per plane station, in degrees */
        void decamberState(std::vector<double> &d1_deg, std::vector<double> &d2_deg) const {d1_deg=m_gamma; d2_deg=m_Decamber2;}
        /** the decambering reports, one per operating point for which the decambering was solved, in the order of computation */
        std::vector<decambering::PointReport> const &decamberReports() const {return m_DecReports;}

    private:
        bool T123458Loop();
        bool T6Loop();
        bool T7Loop();

        void allocatePlaneResultArrays();
        void outputStateMatrices(PlaneOpp const *pPOpp);
        bool checkWPolarData(const Plane *pPlane, PlanePolar *pWPolar);
        double computeBalanceSpeeds(double Alpha, double mass, bool &bWarning, const std::string &prefix, std::string &log);
        double computeGlideSpeed(double Alpha, double mass, std::string &log);
        void computeControlDerivatives(double t7ctrl, double alphaeq, double u0, StabDerivatives &SD);
        void outputNDStabDerivatives(double u0, const StabDerivatives &SD);
        PlaneOpp *computePlane(double ctrl, double Alpha, double Beta, double phi, double QInf, double mass, const Vector3d &CoG, bool bInGeomAxes);
        void computeInviscidAero(const std::vector<Panel3> &panel3, const double *Cp3Vtx, const PlanePolar *pWPolar, double Alpha, AeroForces &AF) const;
        void computeInducedForces(double alpha, double beta, double QInf);
        void computeInducedDrag(double alpha, double beta, double QInf);
        bool computeViscousDrag(WingXfl *pWing, double alpha, double beta, double QInf, const PlanePolar *pWPolar, Vector3d const &cog, int iStation0, SpanDistribs &SpanResFF, std::string &logmsg, bool &bClamped, std::string &clampSummary) const;
        void computeStallDiagnostics(WingXfl const *pWing, int iStation0, SpanDistribs &SpanResFF, std::string &logmsg) const;
        bool computeViscousDragOTF(WingXfl *pWing, double alpha, double beta, double QInf, const PlanePolar *pWPolar, Vector3d const &cog, const AngleControl &TEFlapAngles, SpanDistribs &SpanResFF, std::string &logmsg);
        bool computeSurfaceDragOTF(Surface const &surf, int iStartStation, double theta, SpanDistribs &spandist);
        bool computeSectionDragOTF(XFoilTask *pTask) const;

        PlaneOpp *createPlaneOpp(double ctrl, double alpha, double beta, double phi, double QInf, double mass, const Vector3d &CoG, const double *Cp, const double *Gamma, const double *Sigma, bool bCpOnly=false) const;
        void addTwistedVelField(double Qinf, double alpha, std::vector<Vector3d> &VField) const;

        void scaleResultsToSpeed(double vOld, double vNew);

        void setControlPositions(PlaneXfl const*pPlaneXfl, PlanePolar const*pWPolar, std::vector<Panel4> &panel4, double deltactrl, int iAVLCtrl, std::string &outstring);
        void setControlPositions(PlaneXfl const *pPlaneXfl, PlanePolar const *pWPolar, std::vector<Panel3> &panel3, const std::vector<Node> &refnodes, double deltactrl, int iAVLCtrl, std::string &outstring);

        void makeVortonRow(int qrhs) override;

        bool updateVirtualTwist(double QInf, double &error, std::string &log);

        // decambering (viscous extension decamber=1), see decambering.h
        bool decamberT6Active() const;
        bool decamberT12Active() const;
        void makeDecamberPanelMap(double alpha, double beta, double phi);
        void addDecamberVelField(std::vector<Vector3d> &VField) const;
        bool decamberEval3D(std::vector<double> const &d1, std::vector<double> const &d2, std::vector<double> &Cl, std::vector<double> &Cm);
        decambering::Problem makeDecamberProblem(double QInf, std::string &log);
        bool decamberStep(double opp, double QInf, bool bMultiStart, double &error, std::string &log);
        bool decamberT12Point(double mass, std::string &log);
        void storeDecamberExt(PlaneOpp *pPOpp) const;
        // viscous extensions, item 15: static aeroelastic twist (meta/doc/viscous_extensions.md section 15)
        void addTwistedVelField(double QInf, double alpha, std::vector<double> const &twist_deg, std::vector<Vector3d> &VField) const;
        bool initializeAeroelastic();
        bool solveAeroelastic(std::string &log);
        bool elasticTwistFromLoads(double QInf, std::vector<double> &twist_deg, std::vector<double> &defl_m, AeroelasticResult &tips, std::string &err);
        void addElasticLocalVelocities(std::vector<Vector3d> &VLocal) const;
        void storeAeroelasticResults(PlaneOpp *pPOpp) const;

        bool setLinearSolution();

        bool computeStability(PlaneOpp *pPOpp, bool bOutput);
        void addViscousXu(PlaneOpp const *pPOpp, StabDerivatives &SD, bool bOutput);
        void addAlphaDotDerivatives(PlaneOpp const *pPOpp, StabDerivatives &SD, bool bOutput);
        void resetDownwashSamples() {m_bDownwashSamplesSet=false; m_DownwashSamples.clear(); m_DownwashWeights.clear(); m_DownwashCoverage=0.0; m_bWakeCheckDone=false;}
        void selectDownwashSamples(WingXfl const *pWing, WingXfl const *pTail, bool bRegularized, std::string &log);
        double downwashSampleGap(WingXfl const *pWing) const;
        std::vector<double> wakeGaps(WingXfl const *pWing, std::vector<Vector3d> const &pts) const;
        Vector3d regularizedWakeVelocity(Vector3d const &C, double const *Mu, double coreTE, double refLength) const;
        void checkWakeProximity();
        bool computePanelDownwashGradient(WingXfl const *pTail, double alpha0, double &depsda, double &eps0);
        void outputInertiaSummary();

        void storePOpp(PlaneOpp *pPOpp);
        bool applyBodyBL(Fuse const *pFuse, double alpha, double QInf, double const *Cp3Vtx, Vector3d &ForceFuse);

        // item 8: propeller slipstream, in planetask_prop.cpp
        bool propSlipstreamSupported(std::string &why) const;
        Vector3d propFieldPoint(int iPanel) const;
        void makePropFields(double alpha, double beta, double QInf);
        bool solvePropSlipstream(double alpha, double beta, double mass);
        void computePropInducedForces(double alpha, double beta);
        void addPropToCpInputs(std::vector<Vector3d> &VInf, std::vector<Vector3d> &VLocal) const;
        void correctPropCp(double alpha, double beta, std::vector<double> &Cp) const;
        void addPropForces(double QInf, Vector3d const &CoG, Vector3d &Force, Vector3d &Moment) const;

    private:

        Plane *m_pPlane;
        PlanePolar *m_pPlPolar;
        std::vector<PlaneOpp*> m_PlaneOppList;

        bool m_bDerivatives;       /**< if true, computes the eigenthings when running a T123458 polar */

        // downwash gradient from the panel solution: the sample points are selected at the first point of a run and kept for the whole run
        bool m_bDownwashSamplesSet{false};
        std::vector<Vector3d> m_DownwashSamples;
        std::vector<double> m_DownwashWeights;
        double m_DownwashCoverage{0.0};
        bool m_bWakeCheckDone{false};

        double m_Ctrl;             /**< the oppoint currently calculated */
        double m_Alpha;            /**< the aoa currently calculated */
        double m_Beta;             /**< the current sideslip */
        double m_Phi;              /**< the current bank angle*/
        double m_QInf;             /**< the current freestream velocity */

        std::vector<double> m_AngleList, m_T6CtrlList, m_T7CtrlList;   /**< The list of operating points to analyze for each polar type*/
        std::vector<T8Opp> m_T8Opps;

        std::vector<SpanDistribs> m_SpanDistFF; /**< the array of span distributions of the wings */
        std::vector<Vector3d> m_WingForce;   /**< The array of calculated resulting forces acting on the wings in wind axis (N/q) */

        Vector3d m_Force0;  /** The calculated equilibrium force  @todo check body or wind axis*/
        Vector3d m_Moment0; /** The calculated equilibrium moment @todo check body or wind axis */

        // temp variables used to create the operating point
        AeroForces m_AF;               /** the overall aero forces acting on the plane */
        std::vector<AeroForces> m_PartAF;  /** the array of Aero forces acting on each part, for each operating point */

        std::vector<double> m_gamma;    /**< the virtual twist angle for each span section; cf. Computationally Efficient Transonic and Viscous Potential Flow Aero-Structural Method for Rapid Multidisciplinary Design Optimization of Aeroelastic Wing Shaping Control, by Eric Ting and Daniel Chaparro,  Advanced Modeling and Simulation (AMS) Seminar Series, Advanced Advanced Air Air Vehicles Transport Program Technology Project NASA Ames Research Center, June 28, 2017 */

        bool m_bViscClamped;              /**< true if the viscous drag interpolation had to clamp Cl or Re to the polar mesh's envelope for the point being computed */
        std::string m_ViscClampSummary;   /**< bounded summary of the worst clamped station, for display in the operating point's properties */

        BodyBLResult m_BodyBL;            /**< body boundary layer result of the point being computed (item 9); copied to the PlaneOpp */

        // item 15: static aeroelastic twist of the point being computed
        bool m_bAeroelastic{false};               /**< true if the option is on and applicable to this polar; set by initializeAeroelastic() */
        std::vector<double> m_ElasticTwist_deg;   /**< elastic twist of each plane station, deg, nose up > 0; zero on rigid wings */
        std::vector<double> m_ElasticDefl_m;      /**< bending deflection of each plane station, m, up > 0 */
        std::vector<Vector3d> m_ElasticDVLocal;   /**< local panel velocities of the twist increment, at unit speed; empty if untwisted */
        AeroelasticResult m_Aeroelastic;          /**< summary of the point being computed; copied to the PlaneOpp */

        ViscExtOptions m_ViscExt;         /**< the viscous extension options of this run; copied from s_ViscExt at construction so that a run is not affected by later changes of the static */

        // item 8: propeller slipstream; empty unless the option is on and applicable
        bool m_bPropActive{false};                     /**< true if the slipstream is applied in this run */
        std::vector<propslip::DiskState> m_PropDisks;  /**< the disks at the current operating point */
        std::vector<Vector3d> m_PropW;                 /**< per panel: propeller induced velocity / V_inf at the collocation point, body axes */
        std::vector<double> m_PropDHq;                 /**< per panel: total pressure jump of the slipstream / q_inf */
        std::vector<Vector3d> m_PropVLocal;            /**< perturbation surface velocities of the slipstream's doublets at unit speed, panel local axes, layout of combineLocalVelocities() */
        // decambering (decamber=1); the full-chord angle delta1 is m_gamma
        std::vector<double> m_Decamber2;      /**< aft decambering angle delta2 of each plane station, in degrees, positive trailing edge down */
        std::vector<int> m_DecStations;       /**< plane stations solved by the decambering (surfaces not close to vertical) */
        std::vector<int> m_DecPanelStrip;     /**< for each panel, its plane station, -1 if not decambered */
        std::vector<char> m_DecPanelAft;      /**< for each panel, 1 if aft of the decambering hinge */
        std::vector<Vector3d> m_DecStripAxis; /**< for each plane station, the rotation axis of the decambering (positive = more lift), mesh frame */
        decambering::Jacobian3D m_DecJ3D;     /**< 3D Jacobian, reused while the geometry is unchanged */
        std::vector<decambering::PointReport> m_DecReports;
        std::vector<double> m_DecAlpha0;     /**< for each plane station, the zero-lift angle used by the decambering, in degrees */
        std::vector<double> m_DecAlphaEff;   /**< for each plane station, the streamwise effective angle of the stored decambering solution, in degrees */
        std::vector<int> m_DecClamped;        /**< for each plane station, 1 if the 2D lookup of the stored decambering solution was clamped */
        std::vector<double> m_DecStart1, m_DecStart2; /**< start of the first point, see setDecamberStart */
        std::vector<double> m_DecRHS;         /**< work vector: the doublet/vortex strengths of the decambered solution */
        std::vector<Vector3d> m_DecULocal, m_DecVLocal, m_DecWLocal; /**< work vectors: local velocities of the decambered solution */
        Vector3d m_DecVInf;                   /**< uniform onset velocity of the decambered solution, mesh frame */
        std::vector<Vector3d> const *m_pDecVVPW = nullptr; /**< vorton wake velocities added to the onset velocity, or nullptr */
        double m_DecAlpha = 0.0, m_DecBeta = 0.0, m_DecQInf = 1.0; /**< angles (deg) and speed of the force and strip computations */
        double m_PropCDiTrefftz{0.0};                  /**< Trefftz plane induced drag coefficient, last slipstream solution */
        double m_PropCDiKJ{0.0};                       /**< streamwise Kutta-Joukowski force coefficient of the slipstream velocities, last slipstream solution */

    private:
        static bool s_bViscInitTwist;
        static double s_ViscRelax;
        static double s_ViscAlphaPrecision;
        static int s_ViscMaxIter;

        // item 15: aeroelastic coupling loop; numerical settings, not physics
        static constexpr double s_ElasticRelax        = 0.7;   /**< under-relaxation of the twist update; the fixed point theta_n+1 = theta_rigid + K theta_n converges if |1-w+wK|<1: -1.86<K<1 */
        static constexpr double s_ElasticTol_deg      = 1.e-3; /**< convergence: largest twist change between two iterations, deg */
        static constexpr int    s_ElasticMaxIter      = 100;   /**< iterations before the point is declared unconverged */
        static constexpr double s_ElasticTwistMax_deg = 30.0;  /**< divergence: elastic twist beyond the small-angle range of the transpiration model, deg */
        static constexpr int    s_ElasticGrowthIters  = 5;     /**< divergence: number of successive iterations with a growing twist change */

};




