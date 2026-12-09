# Code map: viscous / 2D-polar paths (2026-12-09, commit 2b76185)

Line numbers approximate; grep the symbol. Headers in flow5-lib/api/; .cpp under flow5-lib/analysis3d/, objects2d/, objects3d/.
Line endings: CRLF = planetask.cpp, xplane.cpp, planeopp.cpp, mainframe.cpp (keep them!). LF = planetask.h, spandistribs.h, llttask.cpp, cli sources.

## 1. LLT (flow5-lib/analysis3d/llttask.cpp)
- Statics :45-48 s_IterLim, s_NLLTStations, s_RelaxMax, s_CvPrec.
- Re: initializeVelocity :155, iterate :527 (chord*QInf/visc). alpha_eff = Alpha + m_Ai[k] + m_Twist[k].
- iterate :477-549 -> Objects2d::getPlrPointFromAlpha(Polar::CL, pFoil0, pFoil1, Re, alpha, tau, bOutRe, bOutAlpha).
- setLinearSolution :396-463 uses getZeroLiftAngle, getLinearizedPolar (2D slope).
- alphaLoop :598; computeWing :191-355 (CL, CD, XTRTOP, XTRBOT, CM, XCP lookups; out-of-range msg :290-310).
- createPlaneOpp :757-873 copies into SpanDistribs (:844-857). computeLLTChords :733 (no sweep).
- LLT is refused by flow5-cli run-polar (T8/LLT).

## 2. PlaneTask viscous (planetask.cpp, planetask.h)
- m_bViscClamped h:177; reset :86, :1273; set :1426 with m_ViscClampSummary; -> PlaneOpp::m_bOut :1881. Per strip: sd.m_bConverged[m]=false when clamped (:3405).
- Dispatch :1403-1450: isViscInterpolated() -> computeViscousDrag(...) :1417 else computeViscousDragOTF :1435; then pWing->computeViscousForces :1448.
- computeViscousDrag :3285-3470: Re :3309; tau from surf.getC4(k,PtC4,tau); alpha_0 getZeroLiftAngle; isViscFromCl -> Objects2d::getPlrPointFromCl(foil,Re,Cl,var,PlrInterpolation&) (polar.h:45-52 bOutRe,bClamped,bNoData,ClRequested,ClAvailable); alpha branch :3375 aoa = alpha_0 + Cl/(2pi) deg - m_gamma[...] -> getPlrPointFromAlpha. Writes sd.m_PCd, m_XTrTop, m_XTrBot (blend :3440), m_CmViscous.
- Polar mesh lookups objects2d.cpp (api/objects2d.h:98-105): getZeroLiftAngle, getLinearizedPolar, getPlrPointFromAlpha (2 overloads), getPlrPointFromCl (:531).
- updateVirtualTwist :1113-1190 (h:123), called :938 inside isViscous() && bViscousLoop() in T6 loop. Uses panel4ComputeStrips/panel3ComputeStrips (wingxfl.cpp:1812/:1948). m_gamma += (Cl_visc-Cl_vlm)/(2pi)*180/pi*s_ViscRelax. saved to sd.m_VTwist :1853.
- OTF: computeViscousDragOTF :3643 -> thread per surface computeSurfaceDragOTF :3466 -> temp T1 polars, NCrit from m_pPolar3d->NCrit() (:3497,:3524), forced XTr; computeSectionDragOTF :3614 -> XFoilTask processClList/processCl (xfoiltask.cpp:169) stores only Cd, XTrTop, XTrBot (:208-211). BL arrays in XFoilTask::XFoilInstance() (xfoiltask.h:93); see addXFoilData (xfoiltask.cpp ~926-1014, BLData api/bldata.h). Task deleted planetask.cpp:3556 -> capture BL before. Blend :3576-3579. Unconverged strip -> op point discarded.

## 3. Storage / serialization
- SpanDistribs (api/spandistribs.h; objects3d/analysis3d/spandistribs.cpp resizeResults :78, setGeometry :67): m_Ai, m_Alpha_0, m_Cl, m_ICd, m_PCd, m_Re, m_XTrTop, m_XTrBot, m_CmViscous, m_CmPressure, m_CmC4, m_XCPSpanRel/Abs, m_BendingMoment, m_VTwist, m_Gamma, m_bConverged, m_Vd, m_F; geometry m_Chord, m_Offset, m_Twist, m_StripArea, m_StripPos, m_PtC4.
- PlaneOpp::m_WingOpp (planeopp.h:148), m_bOut :143, m_ViscClampSummary -> WingOpp::m_SpanDistrib (wingopp.h:98). Run-time: PlaneTask::m_SpanDistFF[iw]; WingOpp::createWOpp :1838.
- Serialization field-by-field QDataStream (flow5-io-lib/serialization/serialization.cpp serializeSpanResultsFl5 :6249). DECISION: new per-strip data is runtime-only (not serialized); .fl5 unchanged.

## 4. Analysis definition
- Polar3d: isViscous, isViscInterpolated (inverted m_bViscOnTheFly), isViscFromCl, NCrit (m_NCrit), XTrTop/Bot, bTransAtHinge, m_ExtraDrag, extraDragTotal, AVL drag.
- PlanePolar: bViscousLoop (T6), fuse drag (hasFuseDrag, fuseDragMethod KARMANSCHOENHERR/PRANDTLSCHLICHTING/MANUALFUSECF, fuseDrag = FF*Swet*Cf planepolar.cpp:1611), Fuse::computeViscousForces fuse.cpp:380 called planetask.cpp:1492; ExtraDrag applied :1525.
- Polar XML reader/writer flow5-io-lib/xml/xplane/xmlplanepolar*.cpp; tests check digit-exact roundtrip. DECISION: do not add new polar fields.

## 5. Geometry
- WingXfl: m_Chord, m_Offset, m_Twist, m_StripArea, m_StripPos, m_PtC4; getChord/getOffset/getTwist(yob), getFoils(&f0,&f1,y,tau), averageSweep() (root-tip c/4). No per-strip sweep: derive from successive m_PtC4 or Surface::getC4(k,pt,tau) (surface.h:451).

## 6. GUI
- Span-dist variables: PlaneOpp::s_POppVariables (planeopp.cpp:48, :97); curves XPlane::createWOppCurves (xplane.cpp:731) switch per variable index.
- Plane polar graph vars: PlanePolar::variableNames().
- 3D view: flow5-app/modules/xplane/glview/gl3dxplaneview.cpp; Cp/Gamma flags m_pPOpp3dControls (:406-434...), XTr lines :642, :2837, :2903. Checkboxes in flow5-app/interfaces/controls/poppctrls/.
- Plane polar dialog flow5-app/interfaces/editors/analysis3ddef/planepolardlg.cpp (m_pfeNCrit :255 etc.).
- Settings: QSettings via MainFrame::saveSettings (mainframe.cpp:2926), per-class loadSettings/saveSettings; lib uses statics set by app (PlaneTask::s_ViscRelax, LLTTask::s_*). Analysis settings dialog: MainFrame::on3dAnalysisSettings.

## 7. CLI (flow5-cli/src)
- cli.cpp help table :48-83, dispatch :113-175. cmd_run.cpp run-polar: parseArgs(rest,{valued},{flags}) :383; JSON line on stdout, --csv :503-545 via oppColumns; T8/LLT refused.
- Tests tests/cli/tst_cli.cpp (runPolarT1MatchesInProcess :983, runPolarT5AndCsv :1047, runPolarT7ThenModes :1078); fixture tests/common/fixture.cpp (makePlane, runT1Polar). No viscous CLI test yet.

## 8. Not existing
- Propeller/slipstream/actuator disk: none. Tail q-ratio: none. Stall/LESP/dCl/dalpha<0 diagnostics: none.
