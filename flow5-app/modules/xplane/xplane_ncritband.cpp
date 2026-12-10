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
 * Ncrit/Tu band of the plane analyses (Axis fork, viscous extension item 3; meta/doc/viscous_extensions.md section 3).
 * When the band is on, XPlane::onCalculate() queues two copies of the polar at the band's low and high Ncrit;
 * XPlane::onFinishAnalysis() runs them one after the other with the same operating points.
 */

#include <QMessageBox>

#include <modules/xplane/xplane.h>

#include <globals/mainframe.h>
#include <modules/xplane/analysis/planeanalysisdlg.h>
#include <modules/xplane/controls/analysis3dctrls.h>
#include <modules/xplane/controls/planeexplorer.h>

#include <api/ncritband.h>
#include <api/objects3d.h>
#include <api/plane.h>
#include <api/planepolar.h>
#include <api/planetask.h>


void XPlane::prepareNcritBand(std::vector<double> const &opplist, std::vector<T8Opp> const &ranges)
{
    m_NcritBandQueue.clear();
    if(!m_pCurPlane || !m_pCurPlPolar) return;
    ViscExtOptions const &opts = m_pCurPlPolar->viscExt();
    if(opts.m_NcritBand==ViscExtOptions::NcritBandOff) return;

    std::string why;
    if(!ncritband::isApplicable(*m_pCurPlPolar, why))
    {
        displayMessage(QString::fromStdString(why) + tr("; the polar is run without the band.\n"), true, false);
        return;
    }

    ncritband::Band band;
    if(!ncritband::computeBand(opts.m_Tu_pct, m_pCurPlPolar->NCrit(), band, why))
    {
        displayMessage(QString::fromStdString(why) + "\n", true, false);
        return;
    }
    QString info = tr("Ncrit band at Tu = %1 %: low %2, nominal %3, high %4 (Mack %5)\n")
                   .arg(band.m_Tu_pct).arg(band.m_Low, 0, 'f', 2).arg(band.m_Nominal, 0, 'f', 2)
                   .arg(band.m_High, 0, 'f', 2).arg(band.m_Mack, 0, 'f', 2);
    if(band.m_bClamped) info += QString::fromStdString(band.m_Message) + "\n";

    for(double ncrit : {band.m_Low, band.m_High})
    {
        std::string const name = ncritband::bandPolarName(m_pCurPlPolar->name(), ncrit);
        PlanePolar *pBand = Objects3d::wPolar(m_pCurPlane, name);
        if(pBand)
        {
            if(pBand->isLocked())
            {
                displayMessage(tr("The band polar %1 is locked by an analysis; the band is not run.\n").arg(QString::fromStdString(name)), true, false);
                m_NcritBandQueue.clear();
                return;
            }
            // a polar of that name is replaced in place: its definition and results; never without asking
            QString strong = tr("The Ncrit band polar %1 exists.\nReplace its definition and results?").arg(QString::fromStdString(name));
            if(QMessageBox::Yes != QMessageBox::question(s_pMainFrame, tr("Ncrit band"), strong, QMessageBox::Yes|QMessageBox::No))
            {
                displayMessage(tr("Ncrit band not run: the existing band polar %1 was kept.\n").arg(QString::fromStdString(name)), true, false);
                m_NcritBandQueue.clear();
                return;
            }
            Objects3d::deletePlanePolarResults(pBand);
            m_pPlaneExplorer->removePlanePolarPOpps(pBand);
            std::unique_ptr<PlanePolar> pDef = ncritband::makeBandPolar(*m_pCurPlPolar, ncrit);
            pBand->duplicateSpec(pDef.get());
            pBand->setNCrit(ncrit);
        }
        else
        {
            pBand = ncritband::makeBandPolar(*m_pCurPlPolar, ncrit).release();
            pBand->setVisible(true);
            Objects3d::insertPlanePolar(pBand);   // owned by the object store from here
            m_pPlaneExplorer->insertPlanePolar(pBand);
        }
        m_NcritBandQueue.push_back(name);
    }

    m_NcritBandOpps   = opplist;
    m_NcritBandRanges = ranges;
    displayMessage(info, false, false);
    emit projectModified();
}


bool XPlane::launchNextNcritBand()
{
    if(m_NcritBandQueue.empty()) return false;

    if(m_pPanelAnalysisDlg->wasCancelled())
    {
        displayMessage(tr("Analysis cancelled: the remaining Ncrit band polars are not run.\n"), true, false);
        m_NcritBandQueue.clear();
        return false;
    }

    std::string const name = m_NcritBandQueue.front();
    m_NcritBandQueue.erase(m_NcritBandQueue.begin());

    PlanePolar *pBand = m_pCurPlane ? Objects3d::wPolar(m_pCurPlane, name) : nullptr;
    if(!pBand)
    {
        displayMessage(tr("The Ncrit band polar %1 was not found; the band is not complete.\n").arg(QString::fromStdString(name)), true, false);
        m_NcritBandQueue.clear();
        return false;
    }

    // same definition as the polar just run, except Ncrit: the plane's meshes prepared for it apply
    m_pAnalysisControls->enableAnalyze(false);
    m_pPanelAnalysisDlg->show();
    m_pPanelAnalysisDlg->analyze(m_pCurPlane, pBand, m_NcritBandOpps, m_NcritBandRanges);
    return true;
}
