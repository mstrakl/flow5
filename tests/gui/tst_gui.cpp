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



/**
 * GUI tests, run headless with the Qt offscreen platform. They drive the application's own objects
 * (the test links the app's object files) through the same slots as the menus and keys, and check that
 * the graphs, lists and docks follow the deletions.
 */

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QDockWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QStandardItemModel>
#include <QTemporaryDir>
#include <QTest>
#include <QTimer>

#include <cmath>

#include <api/api.h>
#include <api/flow5-io.h>
#include <api/constants.h>
#include <api/foil.h>
#include <api/objects2d.h>
#include <api/objects3d.h>
#include <api/planeopp.h>
#include <api/planepolar.h>
#include <api/planexfl.h>
#include <api/spandistribs.h>
#include <api/planetask.h>
#include <api/viscext.h>

#include <globals/mainframe.h>
#include <interfaces/editors/analysis3ddef/viscextdlg.h>
#include <interfaces/editors/foiledit/foilrepaneldlg.h>
#include <interfaces/graphs/graph/curve.h>
#include <interfaces/graphs/containers/graphwt.h>
#include <interfaces/graphs/controls/graphtiles.h>
#include <interfaces/graphs/graph/graph.h>
#include <interfaces/widgets/customwts/actionitemmodel.h>
#include <interfaces/widgets/customwts/cptableview.h>
#include <interfaces/widgets/customwts/intedit.h>
#include <modules/xplane/controls/planeexplorer.h>
#include <modules/xplane/controls/popp3dctrls.h>
#include <modules/xplane/glview/gl3dxplaneview.h>
#include <modules/xplane/glview/stripoverlay.h>
#include <modules/xplane/controls/stabtimectrls.h>
#include <modules/xplane/xplane.h>

#include "../common/fixture.h"


namespace
{
    /** a dock taller than this does not fit on a 1366x768 laptop screen, once the title bar, menus,
     * tool bar and status bar have taken their share */
    constexpr int MAXDOCKMINHEIGHT = 500; // pixels

    std::vector<double> const ALPHAS_DEG = {-2.0, 2.0, 6.0};

    /** answers the next modal message box, e.g. the "Are you sure?" questions of the delete actions */
    void answerNextMessageBox(QMessageBox::StandardButton answer)
    {
        QTimer::singleShot(0, [answer]()
        {
            QMessageBox *pBox = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            if(pBox && pBox->button(answer)) pBox->button(answer)->click();
        });
    }

    bool hasCurveNamed(Graph const *pGraph, QString const &name)
    {
        for(int ic=0; ic<pGraph->curveCount(); ic++)
            if(pGraph->curve(ic)->name()==name) return true;
        return false;
    }

    int leftCurveCount(Graph const *pGraph)
    {
        int n = 0;
        for(int ic=0; ic<pGraph->curveCount(); ic++)
            if(pGraph->curve(ic)->isLeftAxis()) n++;
        return n;
    }
}


class TestGui : public QObject
{
    Q_OBJECT

    private slots:
        void initTestCase();
        void cleanupTestCase();
        void init();
        void cleanup();

        void docksFitSmallScreens();
        void deletePOppUpdatesGraphsAndPolar();
        void deleteLastPlaneClearsPOppGraphs();
        void deleteKeyAfterBulkPOppDeletion();
        void timeResponseCurveList();
        void timeResponsesComparedAcrossPointsCanBeDeleted();
        void deletingPolarPOppsEmptiesThePolarCurves();
        void deletingAllPOppsEmptiesThePolars();
        void foilRepanelRefreshesDerivedGeometry();
        void viscExtDlgRoundTripsOptions();
        void stripOverlayWithoutData();
        void stripOverlayScreenshots();
        void mainFrameSaveLoadKeepsViscExtResults();
        void evisScreenshots();

    private:
        void loadIntoXPlane();

        MainFrame *m_pMainFrame{nullptr};
        XPlane *m_pXPlane{nullptr};
        PlaneXfl *m_pPlane{nullptr};
        PlanePolar *m_pT1Polar{nullptr};
};


void TestGui::initTestCase()
{
    m_pMainFrame = new MainFrame;
    m_pMainFrame->resize(1366, 768);
    m_pMainFrame->show();
    m_pXPlane = m_pMainFrame->m_pXPlane;
    QVERIFY(m_pXPlane);
}


void TestGui::cleanupTestCase()
{
    MainFrame::s_bSaved = true; // no "Save the current project?" question
    m_pMainFrame->onNewProject(); // empties the object stores and resets the modules
    delete m_pMainFrame;
}


void TestGui::init()
{
    m_pPlane = fixture::makePlane("Test plane");
    m_pT1Polar = fixture::runT1Polar(m_pPlane, ALPHAS_DEG);
}


void TestGui::cleanup()
{
    MainFrame::s_bSaved = true; // no "Save the current project?" question
    m_pMainFrame->onNewProject(); // empties the object stores and resets the modules
}


/** Sets the state that the GUI has after loading a project with the fixture's objects */
void TestGui::loadIntoXPlane()
{
    m_pMainFrame->handleIOResults(false);
    m_pXPlane->setPlane(m_pPlane);
    m_pXPlane->setPolar(m_pT1Polar);
    m_pXPlane->m_pPlaneExplorer->selectObjects();
}


void TestGui::docksFitSmallScreens()
{
    loadIntoXPlane();

    // the time response panel with the tallest page shown
    m_pXPlane->m_pStabTimeControls->m_ResponseType = StabTimeCtrls::FORCEDRESPONSE;
    m_pXPlane->m_pStabTimeControls->setControls();

    for(QDockWidget const *pDock : m_pMainFrame->findChildren<QDockWidget*>())
    {
        int h = pDock->minimumSizeHint().height();
        QVERIFY2(h<=MAXDOCKMINHEIGHT, qPrintable(QString("dock \"%1\" has a minimum height of %2 px").arg(pDock->windowTitle()).arg(h)));
    }
}


void TestGui::deletePOppUpdatesGraphsAndPolar()
{
    loadIntoXPlane();
    m_pXPlane->onPlaneOppView();
    m_pXPlane->m_bCurPOppOnly = false; // show all the operating points

    PlaneOpp *pPOpp = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(Objects3d::POppAt(i)->alpha()>1.0 && Objects3d::POppAt(i)->alpha()<3.0) pPOpp = Objects3d::POppAt(i);
    QVERIFY(pPOpp);
    m_pXPlane->setPlaneOpp(pPOpp);
    m_pXPlane->resetCurves();
    m_pXPlane->updateView();

    QString title = QString::fromStdString(pPOpp->title(true));
    QVERIFY2(hasCurveNamed(m_pXPlane->m_WingGraph.front(), title), "the operating point is not plotted before the deletion");
    int nPoints = m_pT1Polar->dataSize();

    m_pXPlane->onDeleteCurPOpp();

    QCOMPARE(Objects3d::nPOpps(), int(ALPHAS_DEG.size())-1);
    QVERIFY2(!hasCurveNamed(m_pXPlane->m_WingGraph.front(), title), "the deleted operating point is still plotted");
    QCOMPARE(m_pT1Polar->dataSize(), nPoints-1);
    for(double alpha : m_pT1Polar->m_Alpha) QVERIFY2(std::fabs(alpha-2.0)>0.001, "the polar still has the deleted point");
}


void TestGui::deleteLastPlaneClearsPOppGraphs()
{
    loadIntoXPlane();
    m_pXPlane->onPlaneOppView();
    m_pXPlane->m_bCurPOppOnly = false;
    m_pXPlane->resetCurves();
    m_pXPlane->updateView();
    QVERIFY(m_pXPlane->m_WingGraph.front()->curveCount()>0);

    answerNextMessageBox(QMessageBox::Yes);
    m_pXPlane->onDeleteCurPlane();

    QCOMPARE(Objects3d::nPlanes(), 0);
    QVERIFY(!m_pXPlane->curPOpp());
    for(Graph const *pGraph : m_pXPlane->m_WingGraph)
        QCOMPARE(pGraph->curveCount(), 0);
}


void TestGui::deleteKeyAfterBulkPOppDeletion()
{
    loadIntoXPlane();
    m_pXPlane->setPlaneOpp(Objects3d::POppAt(0));
    m_pXPlane->m_pPlaneExplorer->selectPlaneOpp(Objects3d::POppAt(0));

    m_pXPlane->onDeleteWPlrPOpps();
    QCOMPARE(Objects3d::nPOpps(), 0);
    QCOMPARE(Objects3d::nPolars(), 1);

    // the polar is now the highlighted item, so the Delete key deletes it
    answerNextMessageBox(QMessageBox::Yes);
    QTest::keyClick(m_pXPlane->m_pPlaneExplorer, Qt::Key_Delete);
    QCOMPARE(Objects3d::nPolars(), 0);
    QCOMPARE(Objects3d::nPlanes(), 1);
}


void TestGui::timeResponseCurveList()
{
    PlanePolar *pT7Polar = fixture::runT7Polar(m_pPlane);
    PlaneOpp *pT7POpp = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(pT7Polar->hasPOpp(Objects3d::POppAt(i))) pT7POpp = Objects3d::POppAt(i);
    QVERIFY2(pT7POpp, "the T7 analysis did not produce an operating point");

    m_pMainFrame->handleIOResults(false);
    m_pXPlane->setPlane(m_pPlane);
    m_pXPlane->setPolar(pT7Polar);
    m_pXPlane->setPlaneOpp(pT7POpp);
    m_pXPlane->onStabTimeView();

    StabTimeCtrls *pCtrls = m_pXPlane->m_pStabTimeControls;
    QVector<Graph*> const &graphs = m_pXPlane->m_TimeGraph;
    pCtrls->m_ResponseType = StabTimeCtrls::MODALRESPONSE;
    pCtrls->setControls();

    // two curves with the same settings get different names
    pCtrls->onAddCurve();
    pCtrls->onAddCurve();
    pCtrls->onAddCurve();
    QCOMPARE(pCtrls->m_pCurveModel->rowCount(), 3);
    QCOMPARE(leftCurveCount(graphs.front()), 3);
    QStringList names;
    for(int row=0; row<3; row++) names.append(pCtrls->m_pCurveModel->item(row)->text());
    names.removeDuplicates();
    QCOMPARE(names.size(), 3);

    // deleting the selected curve removes it from the list and from all the graphs, also from the right axis
    graphs.front()->showRightAxis(true);
    graphs.front()->setVariables(0, 0, 1);
    pCtrls->fillTimeGraphCurves();
    QString deleted = pCtrls->m_pCurveModel->item(1)->text();
    pCtrls->m_pcpCurveTable->setCurrentIndex(pCtrls->m_pCurveModel->index(1, 0));
    pCtrls->onDeleteCurve();
    QCOMPARE(pCtrls->m_pCurveModel->rowCount(), 2);
    for(Graph const *pGraph : graphs)
        QVERIFY2(!hasCurveNamed(pGraph, deleted), "a curve of the deleted response is still plotted");

    // switching between longitudinal and lateral clears the graphs and the list together
    pCtrls->m_prbLateral->click();
    QCOMPARE(pCtrls->m_pCurveModel->rowCount(), 0);
    for(Graph const *pGraph : graphs) QCOMPARE(pGraph->curveCount(), 0);
    pCtrls->m_prbLongitudinal->click();
}


/** The time responses are kept when another T7 operating point is selected, to compare them;
 * each one must still be deletable from the list */
void TestGui::timeResponsesComparedAcrossPointsCanBeDeleted()
{
    PlanePolar *pT7Polar = fixture::runT7Polar(m_pPlane, {0.0, 0.5});
    std::vector<PlaneOpp*> t7POpps;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(pT7Polar->hasPOpp(Objects3d::POppAt(i))) t7POpps.push_back(Objects3d::POppAt(i));
    QCOMPARE(int(t7POpps.size()), 2);

    m_pMainFrame->handleIOResults(false);
    m_pXPlane->setPlane(m_pPlane);
    m_pXPlane->setPolar(pT7Polar);
    m_pXPlane->onStabTimeView();

    StabTimeCtrls *pCtrls = m_pXPlane->m_pStabTimeControls;
    QVector<Graph*> const &graphs = m_pXPlane->m_TimeGraph;
    pCtrls->m_ResponseType = StabTimeCtrls::MODALRESPONSE;

    // one response for each operating point
    for(PlaneOpp *pPOpp : t7POpps)
    {
        m_pXPlane->setPlaneOpp(pPOpp);
        m_pXPlane->resetCurves();
        m_pXPlane->updateView();
        pCtrls->setControls();
        pCtrls->onAddCurve();
    }
    QCOMPARE(pCtrls->m_pCurveModel->rowCount(), 2);
    QCOMPARE(leftCurveCount(graphs.front()), 2);

    // delete them one by one, the first one computed for the other operating point
    for(int n=2; n>0; n--)
    {
        QString name = pCtrls->m_pCurveModel->item(0)->text();
        pCtrls->m_pcpCurveTable->setCurrentIndex(pCtrls->m_pCurveModel->index(0, 0));
        pCtrls->onDeleteCurve();
        QCOMPARE(pCtrls->m_pCurveModel->rowCount(), n-1);
        for(Graph const *pGraph : graphs)
        {
            QVERIFY2(!hasCurveNamed(pGraph, name), "a curve of the deleted response is still plotted");
            QCOMPARE(leftCurveCount(pGraph), n-1);
        }
    }
}


/** the number of points of the curves which the polar has drawn in the current view */
static int polarCurvePoints(PlanePolar *pPolar)
{
    int n = 0;
    for(int ic=0; ic<pPolar->curveCount(); ic++)
        n += static_cast<Curve*>(pPolar->curve(ic))->count();
    return n;
}


/** "Current polar > Operating points > Delete" on a T7 polar: the polar's points are the results of
 * the operating points, so the polar graphs and the polar's data points become empty */
void TestGui::deletingPolarPOppsEmptiesThePolarCurves()
{
    PlanePolar *pT7Polar = fixture::runT7Polar(m_pPlane, {0.0, 0.5});
    QCOMPARE(pT7Polar->dataSize(), 2);

    m_pMainFrame->handleIOResults(false);
    m_pXPlane->setPlane(m_pPlane);
    m_pXPlane->setPolar(pT7Polar);
    m_pXPlane->setPlaneOpp(nullptr);

    m_pXPlane->onPolarView();
    QVERIFY(polarCurvePoints(pT7Polar)>0);

    m_pXPlane->onDeleteWPlrPOpps();
    QCOMPARE(pT7Polar->dataSize(), 0);          // what "Edit data points" shows
    QCOMPARE(polarCurvePoints(pT7Polar), 0);
    QCOMPARE(m_pT1Polar->dataSize(), int(ALPHAS_DEG.size())); // the other polar is unchanged

    m_pXPlane->onRootLocusView();
    QCOMPARE(polarCurvePoints(pT7Polar), 0);
}


void TestGui::deletingAllPOppsEmptiesThePolars()
{
    PlanePolar *pT7Polar = fixture::runT7Polar(m_pPlane, {0.0, 0.5});
    loadIntoXPlane();
    m_pXPlane->onPolarView();

    m_pXPlane->onDeleteAllPOpps();
    QCOMPARE(Objects3d::nPOpps(), 0);
    QCOMPARE(m_pT1Polar->dataSize(), 0);
    QCOMPARE(pT7Polar->dataSize(), 0);
    QCOMPARE(polarCurvePoints(m_pT1Polar), 0);
}


/**
 * The spline repanel dialog must leave a foil whose derived geometry (surfaces, camber line, normals, LE)
 * matches its new nodes, as the XFoil paneling dialog and a reloaded project do (Foil::initGeometry).
 */
void TestGui::foilRepanelRefreshesDerivedGeometry()
{
    constexpr int NEWNODES = 61;           /**< node count requested in the dialog; differs from the fixture's */
    constexpr double GEOM_TOL = 1.e-12;    /**< same nodes, same computation: equal to rounding */

    Foil *pFoil = Objects2d::foil("NACA 2412");
    QVERIFY(pFoil);
    QVERIFY(pFoil->nBaseNodes()!=NEWNODES);

    FoilRepanelDlg dlg(m_pMainFrame);
    dlg.initDialog(pFoil);
    QList<IntEdit*> edits = dlg.findChildren<IntEdit*>();
    QCOMPARE(edits.size(), 1);
    edits.first()->setValue(NEWNODES);
    QVERIFY(QMetaObject::invokeMethod(&dlg, "onApply"));

    Foil const *pBuffer = dlg.bufferFoil();
    QCOMPARE(pBuffer->nBaseNodes(), NEWNODES);

    // reference: the same nodes with the geometry rebuilt as on project load
    Foil ref;
    ref.copy(pBuffer);
    QVERIFY(ref.initGeometry());

    QCOMPARE(pBuffer->nNodes(), ref.nNodes());
    for(int i=0; i<ref.nNodes(); i++)
    {
        QVERIFY(std::fabs(pBuffer->normal(i).x-ref.normal(i).x)<GEOM_TOL);
        QVERIFY(std::fabs(pBuffer->normal(i).y-ref.normal(i).y)<GEOM_TOL);
    }
    QVERIFY(std::fabs(pBuffer->LE().x-ref.LE().x)<GEOM_TOL);
    QVERIFY(std::fabs(pBuffer->LE().y-ref.LE().y)<GEOM_TOL);
    QCOMPARE(pBuffer->CbLine().size(), ref.CbLine().size());
    for(size_t i=0; i<ref.CbLine().size(); i++)
        QVERIFY(std::fabs(pBuffer->CbLine().at(i).y-ref.CbLine().at(i).y)<GEOM_TOL);
    QVERIFY(std::fabs(pBuffer->maxThickness()-ref.maxThickness())<GEOM_TOL);
}


void TestGui::viscExtDlgRoundTripsOptions()
{
    ViscExtOptions const saved = ViscExtDlg::currentOptions();

    ViscExtOptions opts;
    opts.m_bSweepCorrection  = true;
    opts.m_bCaptureBL        = true;
    opts.m_bTailWake         = true;
    opts.m_bTailWakeApply    = true;
    opts.m_bStallDiagnostics = true;
    opts.m_LESPCrit          = 0.35;
    opts.m_bBodyBL           = true;
    opts.m_NcritBand         = ViscExtOptions::NcritBandDLR;
    opts.m_Tu_pct            = 0.5;   // the "thermal" preset
    opts.m_BodyBLXtr         = 0.35;
    opts.m_bSurrogateFallback = true;

    // last used options -> widgets -> last used options
    ViscExtDlg::applyOptions(opts);
    QVERIFY(ViscExtDlg::currentOptions()==opts);
    {
        ViscExtDlg dlg(m_pMainFrame);
        dlg.initDialog();
        QVERIFY2(dlg.options()==opts, dlg.options().toString().c_str());
        int nChecked = 0;
        for(QCheckBox const *pch : dlg.findChildren<QCheckBox*>()) if(pch->isChecked()) nChecked++;
        QCOMPARE(nChecked, 8);
        QList<double> spinValues;
        for(QDoubleSpinBox const *pdsb : dlg.findChildren<QDoubleSpinBox*>()) spinValues.append(pdsb->value());
        QCOMPARE(spinValues.count(0.35), 2);   // LESP_crit and the body BL forced transition x/L
        QVERIFY(spinValues.contains(0.35));   // LESP_crit
        QVERIFY(spinValues.contains(0.5));    // Tu, percent
        // the band of Tu = 0.5 %: 2.13 + 6.18*0.30103 = 3.99, 5 + 6.18*0.30103 = 6.86; Mack: -8.43 - 2.4 ln(0.005) = 4.29
        QVERIFY2(dlg.bandText().contains("low 3.99, high 6.86 (Mack: 4.29)"), qPrintable(dlg.bandText()));
        QComboBox const *pcbPreset = nullptr;
        for(QComboBox const *pcb : dlg.findChildren<QComboBox*>()) if(pcb->count()==5) pcbPreset = pcb;   // 4 presets + custom
        QVERIFY(pcbPreset);
        QVERIFY2(pcbPreset->currentText().startsWith("thermal"), qPrintable(pcbPreset->currentText()));

        // "Restore defaults": all off; "Last used" loads the last used options again (A24)
        QDialogButtonBox *pButtons = dlg.findChild<QDialogButtonBox*>();
        QVERIFY(pButtons);
        pButtons->button(QDialogButtonBox::RestoreDefaults)->click();
        QVERIFY(!dlg.options().anyActive());
        QPushButton *ppbLastUsed = nullptr;
        for(QAbstractButton *pb : pButtons->buttons()) if(pb->text()=="Last used") ppbLastUsed = qobject_cast<QPushButton*>(pb);
        QVERIFY(ppbLastUsed);
        QVERIFY(ppbLastUsed->isEnabled());
        ppbLastUsed->click();
        QVERIFY2(dlg.options()==opts, dlg.options().toString().c_str());
        pButtons->button(QDialogButtonBox::RestoreDefaults)->click();
        QVERIFY(!dlg.options().anyActive());
        QVERIFY(ViscExtDlg::currentOptions()==opts);  // not applied before OK
        pButtons->button(QDialogButtonBox::Ok)->click();
        QVERIFY(ViscExtDlg::currentOptions()==ViscExtOptions());
    }

    // the decision for the "delete results?" question: a polar without points or operating points has none
    {
        PlanePolar empty;
        QVERIFY(!XPlane::plPolarHasResults(&empty));
        QVERIFY(!XPlane::plPolarHasResults(nullptr));
    }

    // settings round trip; unreadable settings give all off
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    {
        QSettings settings(dir.filePath("settings.ini"), QSettings::IniFormat);
        ViscExtDlg::applyOptions(opts);
        ViscExtDlg::saveSettings(settings);
        ViscExtDlg::applyOptions(ViscExtOptions());
        ViscExtDlg::loadSettings(settings);
        QVERIFY2(ViscExtDlg::currentOptions()==opts, ViscExtDlg::currentOptions().toString().c_str());

        settings.setValue("ViscExtDlg/Options", "sweep=1,nokey=2");
        ViscExtDlg::loadSettings(settings);
        QVERIFY(ViscExtDlg::currentOptions()==ViscExtOptions());
    }

    // the extension results are span graph variables, appended after the upstream ones
    QCOMPARE(PlaneOpp::variableCount(), 32);
    QCOMPARE(PlaneOpp::variableName(26), std::string("Stall flags (bitmask)"));
    QCOMPARE(PlaneOpp::variableName(28), std::string("Decambering delta1 (deg)"));
    QCOMPARE(PlaneOpp::variableName(19), std::string("Circulation"));
    QCOMPARE(PlaneOpp::variableName(20), std::string("Local sweep (deg)"));

    // new polars defined by the user start with all extensions off (A24); the return value says if last used options exist
    {
        PlanePolar polar;
        ViscExtDlg::applyOptions(ViscExtOptions());
        QVERIFY(!ViscExtDlg::applyDefaultsTo(&polar));
        QVERIFY(polar.viscExt()==ViscExtOptions());
        ViscExtDlg::applyOptions(opts);
        QVERIFY(ViscExtDlg::applyDefaultsTo(&polar));
        QVERIFY(polar.viscExt()==ViscExtOptions());
        QVERIFY(!ViscExtDlg::applyDefaultsTo(nullptr));
        // a polar carrying other options (as the definition dialogs' static polar can) is reset to all off
        polar.setViscExt(opts);
        QVERIFY(ViscExtDlg::applyDefaultsTo(&polar));
        QVERIFY(polar.viscExt()==ViscExtOptions());
        // with all off as last used, the dialog's "Last used" button is disabled
        ViscExtDlg::applyOptions(ViscExtOptions());
        ViscExtDlg dlg(m_pMainFrame);
        dlg.initDialog();
        bool bFound = false;
        for(QAbstractButton *pb : dlg.findChild<QDialogButtonBox*>()->buttons())
            if(pb->text()=="Last used") {bFound = true; QVERIFY(!pb->isEnabled());}
        QVERIFY(bFound);
    }
    ViscExtDlg::applyOptions(saved);
}


void TestGui::stripOverlayWithoutData()
{
    // the fixture's T1 polar is inviscid: no StripExt results; every overlay entry must draw nothing and not crash
    loadIntoXPlane();
    PlaneOpp *pPOpp = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(m_pT1Polar->hasPOpp(Objects3d::POppAt(i))) pPOpp = Objects3d::POppAt(i);
    QVERIFY(pPOpp);
    m_pXPlane->setPlaneOpp(pPOpp);
    m_pXPlane->on3dView();
    for(int iw=0; iw<pPOpp->nWOpps(); iw++) QVERIFY(pPOpp->WOpp(iw).m_SpanDistrib.m_Ext.isEmpty());

    POpp3dCtrls *pCtrls = m_pXPlane->m_pPOpp3dCtrls;
    QComboBox *pCombo = nullptr;
    for(QComboBox *pcb : pCtrls->findChildren<QComboBox*>())
        if(pcb->count()>0 && pcb->itemText(0)=="Strip overlay: none") pCombo = pcb;
    QVERIFY2(pCombo, "no strip overlay combo box in the 3D controls");
    QCOMPARE(pCombo->count(), int(stripoverlay::variables().size())+1);
    QCOMPARE(pCtrls->stripOverlay(), 0);   // off by default

    for(int i=0; i<pCombo->count(); i++)
    {
        pCtrls->setStripOverlay(i);
        QCOMPARE(pCtrls->stripOverlay(), i);
        m_pXPlane->updateView();
        m_pXPlane->m_pgl3dXPlaneView->grabFramebuffer();   // renders, if the platform has OpenGL
        QCOMPARE(pCtrls->needsColorLegend(), i>0);
    }
    pCtrls->setStripOverlay(0);
}


namespace
{
    /** a channel difference above which two pixels count as different: well above anti-aliasing and
     *  driver noise, well below the difference between the grey wing and an overlay colour */
    constexpr int PIXELDIFFTOLERANCE = 40;

    /** the minimum number of pixels that an overlay must change in the 1200x800 px view (the wing covers
     *  some 10^4 px at the default zoom), and that the bubble lines must change (a few lines of 3 px) */
    constexpr int MINOVERLAYPIXELS = 5000;
    constexpr int MINBUBBLEPIXELS  = 100;

    /** width of the right-hand band of the view with the colour legend, px; excluded from the comparisons */
    constexpr int LEGENDWIDTH = 300;

    /** the number of pixels outside of the legend which differ between a and b by more than PIXELDIFFTOLERANCE */
    int differentPixels(QImage const &a, QImage const &b)
    {
        if(a.size()!=b.size()) return -1;
        QImage const ac = a.convertToFormat(QImage::Format_RGB32);
        QImage const bc = b.convertToFormat(QImage::Format_RGB32);
        int n = 0;
        for(int y=0; y<ac.height(); y++)
        {
            for(int x=0; x<ac.width()-LEGENDWIDTH; x++)
            {
                QRgb const pa = ac.pixel(x,y), pb = bc.pixel(x,y);
                if(std::abs(qRed(pa)-qRed(pb))>PIXELDIFFTOLERANCE || std::abs(qGreen(pa)-qGreen(pb))>PIXELDIFFTOLERANCE ||
                   std::abs(qBlue(pa)-qBlue(pb))>PIXELDIFFTOLERANCE)
                    n++;
            }
        }
        return n;
    }

    /** SYNTHETIC values of the per-strip arrays that the BL capture run does not fill (sweep, LESP, eta_t, flags),
     *  smooth functions of the strip index, to check that their overlays draw; not physical results */
    void fillSyntheticStripExt(PlaneOpp *pPOpp)
    {
        // flag combinations over the span: none, and each category of the flags overlay at least once
        std::vector<int> const flags = {0, StripExt::BLCaptured, StripExt::SweepCorrected|StripExt::BLCaptured,
                                        StripExt::Clamped, StripExt::StallMargin, StripExt::StallCell|StripExt::StallMargin,
                                        StripExt::LEStall|StripExt::StallCell};
        for(int iw=0; iw<pPOpp->nWOpps(); iw++)
        {
            SpanDistribs &sd = pPOpp->WOpp(iw).m_SpanDistrib;
            int const n = sd.nStations();
            if(n<=0) continue;
            if(sd.m_Ext.size()!=n) sd.m_Ext.resize(n);
            for(int m=0; m<n; m++)
            {
                double const t = n>1 ? double(m)/double(n-1) : 0.5;
                sd.m_Ext.m_Sweep_deg[m] = -10.0 + 40.0*t;                // deg
                sd.m_Ext.m_LESP[m]      = 0.05 + 0.3*t;                  // -
                sd.m_Ext.m_EtaT[m]      = 0.8 + 0.2*std::sin(PI*t);      // -
                sd.m_Ext.m_Flags[m]     = flags.at(m*int(flags.size())/n);
            }
        }
    }

    /** the combo box index of the strip overlay entry with this name; 0 if none */
    int overlayIndex(QString const &name)
    {
        for(int i=0; i<int(stripoverlay::variables().size()); i++)
            if(stripoverlay::variables().at(i).name==name) return i+1;
        return 0;
    }
}


void TestGui::stripOverlayScreenshots()
{
    // a viscous T1 polar with XFoil on the fly and the BL capture, rendered to ./screens/; needs an OpenGL
    // platform (xcb on Xvfb: scripts/gui_screens.sh), skipped on the offscreen platform
    PlanePolar *pPolar = fixture::makePolar(m_pPlane, xfl::T1POLAR, "T1 OTF BL");
    pPolar->setVelocity(10.0);   // m/s
    pPolar->setViscous(true);
    pPolar->setViscOnTheFly(true);
    ViscExtOptions opts;
    opts.m_bCaptureBL = true;
    pPolar->setViscExt(opts);
    {
        PlaneTask task;
        task.setKeepOpps(true);
        task.setObjects(m_pPlane, pPolar);
        task.setOppList({6.0});   // deg
        task.run();
    }

    PlaneOpp *pPOpp = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(pPolar->hasPOpp(Objects3d::POppAt(i))) pPOpp = Objects3d::POppAt(i);
    QVERIFY2(pPOpp, "the OTF operating point did not converge");
    QVERIFY(!pPOpp->WOpp(0).m_SpanDistrib.m_Ext.isEmpty());

    m_pMainFrame->handleIOResults(false);
    m_pXPlane->setPlane(m_pPlane);
    m_pXPlane->setPolar(pPolar);
    m_pXPlane->setPlaneOpp(pPOpp);
    m_pXPlane->on3dView();

    POpp3dCtrls *pCtrls = m_pXPlane->m_pPOpp3dCtrls;
    QDir().mkpath("screens");
    gl3dXPlaneView *pView = m_pXPlane->m_pgl3dXPlaneView;
    pView->resize(1200, 800);

    auto grab = [&](int iOverlay, bool bBubbles, QString const &name) -> QImage
    {
        pCtrls->m_bBubbleLines = bBubbles;
        pCtrls->setStripOverlay(iOverlay);   // also resets the overlay buffers
        m_pXPlane->updateView();
        QImage img = pView->grabFramebuffer();
        if(img.isNull() || img.width()==0) return img;
        QString const file = QString("screens/%1.png").arg(name);
        if(!img.save(file)) return QImage();
        qDebug("screenshot %s (%dx%d)", qPrintable(QFileInfo(file).absoluteFilePath()), img.width(), img.height());
        return img;
    };

    QImage const plain = grab(0, false, "strip_overlay_none");
    if(plain.isNull() || plain.width()==0)
        QSKIP("QOpenGLWidget::grabFramebuffer returned a null image: no OpenGL context on this platform (offscreen)");

    // the bubble lines alone
    QImage const bubbles = grab(0, true, "bubble_lines");
    int const nBubble = differentPixels(plain, bubbles);
    QVERIFY2(nBubble>=MINBUBBLEPIXELS, qPrintable(QString("the bubble lines change %1 px, expected >= %2").arg(nBubble).arg(MINBUBBLEPIXELS)));

    // overlays of the BL capture's results, with the bubble lines
    struct Shot {QString variable, file;};
    for(Shot const &shot : {Shot{"x_tr top", "strip_overlay_xtr_top"}, Shot{"Laminar sep. top", "strip_overlay_sep_top"}})
    {
        int const iOverlay = overlayIndex(shot.variable);
        QVERIFY2(iOverlay>0, qPrintable("no overlay entry " + shot.variable));
        QImage const img = grab(iOverlay, true, shot.file);
        int const n = differentPixels(plain, img);
        QVERIFY2(n>=MINOVERLAYPIXELS, qPrintable(QString("overlay %1 changes %2 px of the wing, expected >= %3")
                                                 .arg(shot.variable).arg(n).arg(MINOVERLAYPIXELS)));
    }

    // overlays of the arrays which this run does not fill: SYNTHETIC values
    fillSyntheticStripExt(pPOpp);
    for(Shot const &shot : {Shot{"Local sweep", "synthetic_sweep_deg"}, Shot{"LESP", "synthetic_lesp"},
                            Shot{"eta_t", "synthetic_eta_t"},       Shot{"Flags", "synthetic_flags"}})
    {
        int const iOverlay = overlayIndex(shot.variable);
        QVERIFY2(iOverlay>0, qPrintable("no overlay entry " + shot.variable));
        QImage const img = grab(iOverlay, false, shot.file);
        int const n = differentPixels(plain, img);
        QVERIFY2(n>=MINOVERLAYPIXELS, qPrintable(QString("overlay %1 changes %2 px of the wing, expected >= %3")
                                                 .arg(shot.variable).arg(n).arg(MINOVERLAYPIXELS)));
    }

    pCtrls->setStripOverlay(0);
    pCtrls->m_bBubbleLines = false;
}


void TestGui::mainFrameSaveLoadKeepsViscExtResults()
{
    // MainFrame::saveProject / loadProjectFile (the loader runs in the FileIO thread): the polar's viscous extension
    // options and the per-strip StripExt of a PlaneOpp survive, and the strip overlay still gets data. The StripExt
    // values are SYNTHETIC (fillSyntheticStripExt), not a physical result
    ViscExtOptions opts;
    opts.m_bSweepCorrection = true;
    opts.m_bCaptureBL       = true;
    opts.m_bTailWake        = true;
    opts.m_LESPCrit         = 0.35;
    opts.m_NcritBand        = ViscExtOptions::NcritBandDLR;
    opts.m_Tu_pct           = 0.5;
    m_pT1Polar->setViscExt(opts);
    QString const polarName = QString::fromStdString(m_pT1Polar->name());

    PlaneOpp *pPOpp = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(m_pT1Polar->hasPOpp(Objects3d::POppAt(i))) pPOpp = Objects3d::POppAt(i);
    QVERIFY(pPOpp);
    fillSyntheticStripExt(pPOpp);
    double const alpha_deg = pPOpp->alpha();
    int const nWOpps = pPOpp->nWOpps();
    std::vector<StripExt> saved;
    for(int iw=0; iw<nWOpps; iw++) saved.push_back(pPOpp->WOpp(iw).m_SpanDistrib.m_Ext);
    QVERIFY(!saved.at(0).isEmpty());

    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    QString const path = dir.filePath("viscext_roundtrip.fl5");
    QVERIFY(m_pMainFrame->saveProject(path));
    QVERIFY(QFileInfo(path).size()>0);

    MainFrame::s_bSaved = true;
    m_pMainFrame->onNewProject();
    QCOMPARE(Objects3d::nPOpps(), 0);
    m_pMainFrame->loadProjectFile(path);
    QTRY_VERIFY_WITH_TIMEOUT(Objects3d::nPOpps()>0 && m_pXPlane->m_pPlaneExplorer, 20000);
    QTest::qWait(300);   // let handleIOResults finish in the GUI thread

    PlanePolar *pPolar = nullptr;
    for(int i=0; i<Objects3d::nPolars(); i++)
        if(QString::fromStdString(Objects3d::planePolarAt(i)->name())==polarName) pPolar = Objects3d::planePolarAt(i);
    QVERIFY2(pPolar, "the polar was not reloaded");
    QVERIFY2(pPolar->viscExt()==opts, pPolar->viscExt().toString().c_str());

    PlaneOpp *pLoaded = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(pPolar->hasPOpp(Objects3d::POppAt(i)) && std::abs(Objects3d::POppAt(i)->alpha()-alpha_deg)<1.e-6) pLoaded = Objects3d::POppAt(i);
    QVERIFY2(pLoaded, "the operating point was not reloaded");
    QCOMPARE(pLoaded->nWOpps(), nWOpps);
    for(int iw=0; iw<nWOpps; iw++)
    {
        StripExt const &a = saved.at(iw);
        StripExt const &b = pLoaded->WOpp(iw).m_SpanDistrib.m_Ext;
        QVERIFY(!b.isEmpty());
        QCOMPARE(b.size(), a.size());
        for(int m=0; m<a.size(); m++)
        {
            QCOMPARE(b.m_Flags.at(m), a.m_Flags.at(m));
            QVERIFY(std::abs(b.m_Sweep_deg.at(m)-a.m_Sweep_deg.at(m))<1.e-9);
            QVERIFY(std::abs(b.m_LESP.at(m)-a.m_LESP.at(m))<1.e-9);
            QVERIFY(std::abs(b.m_EtaT.at(m)-a.m_EtaT.at(m))<1.e-9);
        }
    }

    // the overlay of the reloaded results still draws strips
    PlaneXfl const *pPlane = dynamic_cast<PlaneXfl const*>(Objects3d::planeAt(0));
    QVERIFY(pPlane);
    for(QString const &name : {QString("Local sweep"), QString("LESP"), QString("eta_t")})
    {
        int const iVar = overlayIndex(name);
        QVERIFY2(iVar>0, qPrintable("no overlay entry " + name));
        QVector<float> vertices;
        double lmin=0, lmax=0;
        int const n = stripoverlay::makeColourMap(pPlane, pLoaded, stripoverlay::variables().at(iVar-1), vertices, lmin, lmax);
        QVERIFY2(n>0 && !vertices.isEmpty(), qPrintable("overlay " + name + " has no strips after reload"));
    }
}


void TestGui::evisScreenshots()
{
    // the owner's Evis project (a copy, given by FLOW5_TEST_EVIS; not part of the repository) with an on-the-fly viscous
    // clone of the T2 polar run with the viscous extensions; screenshots to ./screens/evis_*.png. Needs OpenGL (xcb on Xvfb:
    // scripts/gui_screens.sh), skipped on the offscreen platform
    QString const evis = qEnvironmentVariable("FLOW5_TEST_EVIS");
    if(evis.isEmpty() || !QFileInfo(evis).isFile()) QSKIP("set FLOW5_TEST_EVIS to a copy of EvisMk2_v0.43.fl5");

    MainFrame::s_bSaved = true;
    m_pMainFrame->onNewProject();   // drops the fixture objects of init()
    m_pPlane = nullptr;
    m_pT1Polar = nullptr;
    std::string log;
    QVERIFY2(io::loadProject(evis.toStdString(), log), log.c_str());
    PlaneXfl *pPlane = dynamic_cast<PlaneXfl*>(Objects3d::plane("Evis_Mk2_0.41"));
    QVERIFY2(pPlane, "plane Evis_Mk2_0.41 not found");
    PlanePolar *pSrc = Objects3d::wPolar(pPlane, "T2-TriUniform-ThinSurf");
    QVERIFY2(pSrc, "polar T2-TriUniform-ThinSurf not found");

    // the clone: same specification, XFoil on the fly
    PlanePolar *pPolar = new PlanePolar;
    pPolar->duplicateSpec(pSrc);
    pPolar->setPlaneName(pPlane->name());
    pPolar->setName("T2 OTF extensions");
    pPolar->setViscous(true);
    pPolar->setViscOnTheFly(true);
    Objects3d::insertPlPolar(pPolar);   // owned by the object store

    // a loaded plane has its definition only: build the meshes as run-polar does (cmd_run.cpp prepareMesh)
    if(!pPlane->isInitialized()) pPlane->makePlane(true, false, false);
    if(pPolar->isQuadMethod())     pPlane->makeQuadMesh(pPolar->bThickSurfaces(), pPolar->bIgnoreBodyPanels());
    if(pPolar->isTriangleMethod()) pPlane->makeTriMesh(pPolar->bThickSurfaces());
    pPlane->restoreMesh();

    ViscExtOptions opts;
    opts.m_bCaptureBL = true;
    opts.m_bStallDiagnostics = true;
    opts.m_bSweepCorrection = true;
    pPolar->setViscExt(opts);
    {
        PlaneTask task;
        task.setKeepOpps(true);
        task.setObjects(pPlane, pPolar);
        task.setOppList({6.0});   // deg
        task.run();
    }

    PlaneOpp *pPOpp = nullptr;
    for(int i=0; i<Objects3d::nPOpps(); i++)
        if(pPolar->hasPOpp(Objects3d::POppAt(i))) pPOpp = Objects3d::POppAt(i);
    QVERIFY2(pPOpp, "the OTF operating point did not converge");
    QVERIFY(!pPOpp->WOpp(0).m_SpanDistrib.m_Ext.isEmpty());

    m_pMainFrame->handleIOResults(false);
    m_pXPlane->setPlane(pPlane);
    m_pXPlane->setPolar(pPolar);
    m_pXPlane->setPlaneOpp(pPOpp);
    m_pXPlane->on3dView();

    POpp3dCtrls *pCtrls = m_pXPlane->m_pPOpp3dCtrls;
    QDir().mkpath("screens");
    gl3dXPlaneView *pView = m_pXPlane->m_pgl3dXPlaneView;
    pView->resize(1200, 800);
    pView->on3dReset();   // fits the view to the Evis plane, which is larger than the fixture plane

    auto grab = [&](int iOverlay, bool bBubbles, QString const &name) -> QImage
    {
        pCtrls->m_bBubbleLines = bBubbles;
        pCtrls->setStripOverlay(iOverlay);
        m_pXPlane->updateView();
        QImage img = pView->grabFramebuffer();
        if(img.isNull() || img.width()==0) return img;
        QString const file = QString("screens/evis_%1.png").arg(name);
        if(!img.save(file)) return QImage();
        qDebug("screenshot %s (%dx%d)", qPrintable(QFileInfo(file).absoluteFilePath()), img.width(), img.height());
        return img;
    };

    QImage const plain = grab(0, false, "3d_plain");
    if(plain.isNull() || plain.width()==0)
        QSKIP("QOpenGLWidget::grabFramebuffer returned a null image: no OpenGL context on this platform (offscreen)");

    struct Shot {QString variable, file; bool bubbles;};
    for(Shot const &shot : {Shot{"Laminar sep. top", "laminar_sep_top_bubbles", true}, Shot{"x_tr top", "xtr_top", false},
                            Shot{"LESP", "lesp", false}, Shot{"Cl margin", "cl_margin", false},
                            Shot{"Local sweep", "sweep", false}, Shot{"Flags", "flags", false}})
    {
        int const iOverlay = overlayIndex(shot.variable);
        QVERIFY2(iOverlay>0, qPrintable("no overlay entry " + shot.variable));
        QImage const img = grab(iOverlay, shot.bubbles, shot.file);
        int const n = differentPixels(plain, img);
        QVERIFY2(n>=MINOVERLAYPIXELS, qPrintable(QString("overlay %1 changes %2 px of the wing, expected >= %3")
                                                 .arg(shot.variable).arg(n).arg(MINOVERLAYPIXELS)));
    }
    pCtrls->setStripOverlay(0);
    pCtrls->m_bBubbleLines = false;

    // the span distribution graphs, with the Cl margin on the first one
    int iClMargin = -1;
    for(int i=0; i<PlaneOpp::variableCount(); i++)
        if(QString::fromStdString(PlaneOpp::variableName(i)).startsWith("Cl margin")) iClMargin = i;
    QVERIFY2(iClMargin>=0, "no span graph variable Cl margin");
    // only the new operating point, not the stored ones of the project's other polars
    for(int i=0; i<Objects3d::nPOpps(); i++) Objects3d::POppAt(i)->setVisible(Objects3d::POppAt(i)==pPOpp);
    m_pXPlane->onPlaneOppView();   // sets the tiles' variable sets: choose the variable after it
    m_pXPlane->m_WingGraph.at(0)->setYVariable(0, iClMargin);
    m_pXPlane->resetCurves();
    m_pXPlane->updateView();
    QApplication::processEvents();
    Graph *pGraph = m_pXPlane->m_WingGraph.at(0);
    QVERIFY(pGraph->curveCount()>0);
    GraphWt *pGraphWt = m_pMainFrame->m_pPOppTiles->graphWt(pGraph);
    QVERIFY2(pGraphWt, "no widget for the first span graph");
    QImage const graphImg = pGraphWt->grab().toImage();
    QVERIFY(!graphImg.isNull());
    QVERIFY(graphImg.save("screens/evis_span_graph_cl_margin.png"));
    QImage const tilesImg = m_pMainFrame->m_pPOppTiles->grab().toImage();
    QVERIFY(tilesImg.save("screens/evis_span_graphs_all.png"));

    // the dialog of the extensions with some options set
    {
        ViscExtDlg dlg(m_pMainFrame);
        ViscExtOptions o;
        o.m_bSweepCorrection = true;
        o.m_bCaptureBL = true;
        o.m_bStallDiagnostics = true;
        o.m_LESPCrit = 0.25;
        o.m_bTailWake = true;
        dlg.setOptions(o);
        dlg.show();
        QApplication::processEvents();
        QImage const dlgImg = dlg.grab().toImage();
        QVERIFY(!dlgImg.isNull());
        QVERIFY(dlgImg.save("screens/evis_viscext_dialog.png"));
    }
}


int main(int argc, char *argv[])
{
    // as in the app's main(): the 3d views share their OpenGL contexts
    QCoreApplication::setAttribute(Qt::AA_ShareOpenGLContexts);
    QApplication app(argc, argv);
    TestGui test;
    return QTest::qExec(&test, argc, argv);
}

#include "tst_gui.moc"
