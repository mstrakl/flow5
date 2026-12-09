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

#include <QCheckBox>
#include <QComboBox>
#include <QDebug>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>

#include "viscextdlg.h"

#include <api/llttask.h>
#include <api/ncritband.h>
#include <api/planetask.h>

namespace
{
    constexpr double LESP_CRIT_MIN = 0.001;  /**< lower bound of the LESP_crit field; the value must be > 0 */
    constexpr double LESP_CRIT_MAX = 10.0;   /**< upper bound of the LESP_crit field; typical values are 0.1 to 0.3 */
    constexpr int    LESP_CRIT_DECIMALS = 3;
    constexpr double TU_MIN_PCT = 0.001;     /**< lower bound of the Tu field, percent; the value must be > 0 */
    constexpr double TU_MAX_PCT = 10.0;      /**< upper bound of the Tu field, percent; the band is clamped well before */
    constexpr int    TU_DECIMALS = 3;
    constexpr int    BODY_XTR_DECIMALS = 3;      /**< decimals of the forced body transition x/L field */
}


ViscExtDlg::ViscExtDlg(QWidget *pParent) : QDialog(pParent)
{
    setWindowTitle(tr("Viscous extensions"));
    setupLayout();
}


void ViscExtDlg::setupLayout()
{
    QString const offNote = tr("<p>Off = upstream flow5 behaviour.</p>");

    QVBoxLayout *pMainLayout = new QVBoxLayout;
    {
        QLabel *pIntro = new QLabel(tr("Opt-in extensions of the viscous plane analyses.\n"
                                       "These are application settings: they apply to the analyses started afterwards "
                                       "and are not stored in the project nor in the polar.\n"
                                       "The per-strip results they add are not saved with the operating points."));
        pIntro->setWordWrap(true);

        // item 1
        QGroupBox *pSweepBox = new QGroupBox(tr("Sweep correction"));
        {
            QVBoxLayout *pLayout = new QVBoxLayout;
            m_pchSweep = new QCheckBox(tr("Apply simple sweep theory to the 2D polar lookups"));
            m_pchSweep->setToolTip(tr("<p>Looks up the foil polars with the Reynolds number and angle normal to the local "
                                      "quarter-chord line, and converts the coefficients back to the free stream direction.</p>") + offNote);
            pLayout->addWidget(m_pchSweep);
            pSweepBox->setLayout(pLayout);
        }

        // item 2
        QGroupBox *pDecamberBox = new QGroupBox(tr("Decambering"));
        {
            QFormLayout *pLayout = new QFormLayout;
            m_pcbDecamber = new QComboBox;
            m_pcbDecamber->addItem(tr("Virtual twist (upstream)"));   // index = ViscExtOptions::m_DecamberMode
            m_pcbDecamber->setToolTip(tr("<p>Method of the viscous loop that matches the lift of the potential solution "
                                         "with the lift of the foil polars.</p>") + offNote);
            pLayout->addRow(tr("Viscous loop method:"), m_pcbDecamber);
            pDecamberBox->setLayout(pLayout);
        }

        // item 3
        QGroupBox *pBandBox = new QGroupBox(tr("Ncrit / Tu band"));
        {
            QFormLayout *pLayout = new QFormLayout;
            m_pchNcritBand = new QCheckBox(tr("Also run the polar at the low and high Ncrit of the turbulence level"));
            m_pchNcritBand->setToolTip(tr("<p>Each plane analysis of a viscous polar with on-the-fly XFoil calculations "
                                          "also runs two copies of the polar, named \"&lt;polar&gt; Ncrit=&lt;value&gt;\", "
                                          "at the Ncrit of the DLR two-value correlation: "
                                          "low = 2.13 - 6.18 log10(Tu), high = 5 - 6.18 log10(Tu), Tu in %. "
                                          "The polar graphs then show the band as two extra curves. "
                                          "The polar itself is not changed.</p>") + offNote);
            m_pcbTuPreset = new QComboBox;
            for(auto const &[name, value] : ncritband::tuPresets())
                m_pcbTuPreset->addItem(QString("%1 (%2 %)").arg(QString::fromStdString(name)).arg(value), value);
            m_pcbTuPreset->addItem(tr("custom"), -1.0);
            m_pdsbTu = new QDoubleSpinBox;
            m_pdsbTu->setDecimals(TU_DECIMALS);
            m_pdsbTu->setRange(TU_MIN_PCT, TU_MAX_PCT);
            m_pdsbTu->setSingleStep(0.01);
            m_pdsbTu->setSuffix(" %");
            m_pdsbTu->setToolTip(tr("<p>Free stream turbulence level, in percent of the free stream speed.</p>"));
            m_plabBand = new QLabel;
            connect(m_pchNcritBand, SIGNAL(clicked(bool)), this, SLOT(onEnableControls()));
            connect(m_pcbTuPreset, SIGNAL(activated(int)), this, SLOT(onTuPreset()));
            connect(m_pdsbTu, SIGNAL(valueChanged(double)), this, SLOT(onTuValue()));
            pLayout->addRow(m_pchNcritBand);
            pLayout->addRow(tr("Turbulence level:"), m_pcbTuPreset);
            pLayout->addRow(tr("Tu:"), m_pdsbTu);
            pLayout->addRow(tr("Ncrit:"), m_plabBand);
            pBandBox->setLayout(pLayout);
        }

        // item 4
        QGroupBox *pBLBox = new QGroupBox(tr("Boundary layer"));
        {
            QVBoxLayout *pLayout = new QVBoxLayout;
            m_pchCaptureBL = new QCheckBox(tr("Capture the boundary layer of the on-the-fly XFoil calculations"));
            m_pchCaptureBL->setToolTip(tr("<p>Keeps the boundary layer data of each strip for display; "
                                          "does not change the results.</p>"
                                          "<p>Needs a viscous polar with XFoil on-the-fly calculations; ignored, with a message "
                                          "in the analysis log, for interpolated polars.<br>"
                                          "Display: plane operating point 3D view, <i>Strip overlay</i> and <i>Separation bubbles</i>.</p>") + offNote);
            pLayout->addWidget(m_pchCaptureBL);
            pBLBox->setLayout(pLayout);
        }

        // item 5
        QGroupBox *pTailBox = new QGroupBox(tr("Wing wake at the tail"));
        {
            QVBoxLayout *pLayout = new QVBoxLayout;
            m_pchTailWake = new QCheckBox(tr("Compute the tail dynamic pressure ratio eta_t"));
            m_pchTailWake->setToolTip(tr("<p>Computes the ratio of the local to the free stream dynamic pressure at the tail "
                                         "strips; output only.</p>") + offNote);
            m_pchTailWakeApply = new QCheckBox(tr("Apply eta_t to the tail forces"));
            m_pchTailWakeApply->setToolTip(tr("<p>Scales the tail forces with eta_t; this changes the results.</p>") + offNote);
            connect(m_pchTailWake, SIGNAL(clicked(bool)), this, SLOT(onEnableControls()));
            pLayout->addWidget(m_pchTailWake);
            pLayout->addWidget(m_pchTailWakeApply);
            pTailBox->setLayout(pLayout);
        }

        // item 6
        QGroupBox *pDiagBox = new QGroupBox(tr("Stall diagnostics"));
        {
            QFormLayout *pLayout = new QFormLayout;
            m_pchStallDiag = new QCheckBox(tr("Flag stall cells, leading edge stall, small Cl margin and clamped strips"));
            m_pchStallDiag->setToolTip(tr("<p>Adds per-strip diagnostics (2D dCl/dalpha, LESP, Cl margin to the 2D Clmax, flags) to the span graphs; "
                                          "does not change the results. Needs viscous analyses with interpolated polars for the 2D quantities.</p>") + offNote);
            m_pdsbLESPCrit = new QDoubleSpinBox;
            m_pdsbLESPCrit->setDecimals(LESP_CRIT_DECIMALS);
            m_pdsbLESPCrit->setRange(LESP_CRIT_MIN, LESP_CRIT_MAX);
            m_pdsbLESPCrit->setSingleStep(0.01);
            m_pdsbLESPCrit->setToolTip(tr("<p>Critical leading edge suction parameter, dimensionless; "
                                          "a strip with a larger LESP is flagged as leading edge stall. Default 0.2.</p>"));
            connect(m_pchStallDiag, SIGNAL(clicked(bool)), this, SLOT(onEnableControls()));
            pLayout->addRow(m_pchStallDiag);
            pLayout->addRow(tr("Critical LESP:"), m_pdsbLESPCrit);
            pDiagBox->setLayout(pLayout);
        }

        // item 9
        QGroupBox *pBodyBox = new QGroupBox(tr("Body boundary layer"));
        {
            QVBoxLayout *pLayout = new QVBoxLayout;
            m_pchBodyBL = new QCheckBox(tr("Integrate the boundary layer of the fuselages"));
            m_pchBodyBL->setToolTip(tr("<p>Computes the fuselage friction drag with an integral boundary layer method "
                                       "instead of the polar's fuselage drag method.</p>") + offNote);
            m_pdsbBodyXtr = new QDoubleSpinBox;
            m_pdsbBodyXtr->setDecimals(BODY_XTR_DECIMALS);
            m_pdsbBodyXtr->setRange(0.0, 1.0);
            m_pdsbBodyXtr->setSingleStep(0.05);
            m_pdsbBodyXtr->setSpecialValueText(tr("Michel"));
            m_pdsbBodyXtr->setToolTip(tr("<p>Transition location x/L of the fuselage boundary layer, from the nose, dimensionless. "
                                         "Michel = natural transition from Michel's criterion; a value from 0.001 to 1 forces the transition there.</p>"));
            connect(m_pchBodyBL, SIGNAL(clicked(bool)), this, SLOT(onEnableControls()));
            pLayout->addWidget(m_pchBodyBL);
            QFormLayout *pForm = new QFormLayout;
            pForm->addRow(tr("Transition x/L:"), m_pdsbBodyXtr);
            pLayout->addLayout(pForm);
            pBodyBox->setLayout(pLayout);
        }

        m_pButtonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::RestoreDefaults, this);
        {
            m_pButtonBox->button(QDialogButtonBox::RestoreDefaults)->setToolTip(tr("All extensions off: upstream flow5 behaviour"));
            connect(m_pButtonBox, SIGNAL(clicked(QAbstractButton*)), this, SLOT(onButton(QAbstractButton*)));
        }

        pMainLayout->addWidget(pIntro);
        pMainLayout->addWidget(pSweepBox);
        pMainLayout->addWidget(pDecamberBox);
        pMainLayout->addWidget(pBandBox);
        pMainLayout->addWidget(pBLBox);
        pMainLayout->addWidget(pTailBox);
        pMainLayout->addWidget(pDiagBox);
        pMainLayout->addWidget(pBodyBox);
        pMainLayout->addStretch();
        pMainLayout->addWidget(m_pButtonBox);
    }
    setLayout(pMainLayout);
}


void ViscExtDlg::initDialog()
{
    setOptions(currentOptions());
}


ViscExtOptions ViscExtDlg::options() const
{
    ViscExtOptions opts;
    opts.m_bSweepCorrection  = m_pchSweep->isChecked();
    opts.m_DecamberMode      = m_pcbDecamber->currentIndex();
    opts.m_bCaptureBL        = m_pchCaptureBL->isChecked();
    opts.m_bTailWake         = m_pchTailWake->isChecked();
    opts.m_bTailWakeApply    = m_pchTailWakeApply->isChecked();
    opts.m_bStallDiagnostics = m_pchStallDiag->isChecked();
    opts.m_LESPCrit          = m_pdsbLESPCrit->value();
    opts.m_bBodyBL           = m_pchBodyBL->isChecked();
    opts.m_NcritBand         = m_pchNcritBand->isChecked() ? ViscExtOptions::NcritBandDLR : ViscExtOptions::NcritBandOff;
    opts.m_Tu_pct            = m_pdsbTu->value();
    opts.m_BodyBLXtr         = m_pdsbBodyXtr->value();
    return opts;
}


void ViscExtDlg::setOptions(ViscExtOptions const &opts)
{
    m_pchSweep->setChecked(opts.m_bSweepCorrection);
    m_pcbDecamber->setCurrentIndex(opts.m_DecamberMode);
    m_pchCaptureBL->setChecked(opts.m_bCaptureBL);
    m_pchTailWake->setChecked(opts.m_bTailWake);
    m_pchTailWakeApply->setChecked(opts.m_bTailWakeApply);
    m_pchStallDiag->setChecked(opts.m_bStallDiagnostics);
    m_pdsbLESPCrit->setValue(opts.m_LESPCrit);
    m_pchBodyBL->setChecked(opts.m_bBodyBL);
    m_pchNcritBand->setChecked(opts.m_NcritBand!=ViscExtOptions::NcritBandOff);
    m_pdsbTu->setValue(opts.m_Tu_pct);  // updates the preset and the band through onTuValue()
    onTuValue();
    m_pdsbBodyXtr->setValue(opts.m_BodyBLXtr);
    onEnableControls();
}


void ViscExtDlg::onEnableControls()
{
    m_pchTailWakeApply->setEnabled(m_pchTailWake->isChecked());
    m_pdsbLESPCrit->setEnabled(m_pchStallDiag->isChecked());
    m_pcbTuPreset->setEnabled(m_pchNcritBand->isChecked());
    m_pdsbTu->setEnabled(m_pchNcritBand->isChecked());
    m_pdsbBodyXtr->setEnabled(m_pchBodyBL->isChecked());
}


void ViscExtDlg::onTuPreset()
{
    double const Tu_pct = m_pcbTuPreset->currentData().toDouble();
    if(Tu_pct>0.0) m_pdsbTu->setValue(Tu_pct); // "custom" keeps the value
}


void ViscExtDlg::onTuValue()
{
    // the preset of the value, else "custom"
    std::string const preset = ncritband::presetName(m_pdsbTu->value());
    int index = m_pcbTuPreset->count()-1;
    for(int i=0; i<int(ncritband::tuPresets().size()); i++)
        if(ncritband::tuPresets().at(i).first==preset) index = i;
    m_pcbTuPreset->setCurrentIndex(index);

    // the band; the nominal Ncrit is the polar's, not known here
    ncritband::Band band;
    std::string err;
    if(!ncritband::computeBand(m_pdsbTu->value(), 0.0, band, err))
    {
        m_plabBand->setText(QString::fromStdString(err));
        return;
    }
    QString text = tr("low %1, high %2 (Mack: %3); nominal = the polar's Ncrit")
                   .arg(band.m_Low, 0, 'f', 2).arg(band.m_High, 0, 'f', 2).arg(band.m_Mack, 0, 'f', 2);
    if(band.m_bClamped) text += tr("\nclamped to [%1, %2]").arg(ncritband::NCRIT_MIN).arg(ncritband::NCRIT_MAX);
    m_plabBand->setText(text);
}


QString ViscExtDlg::bandText() const
{
    return m_plabBand->text();
}


void ViscExtDlg::onButton(QAbstractButton *pButton)
{
    if      (m_pButtonBox->button(QDialogButtonBox::Ok) == pButton)              accept();
    else if (m_pButtonBox->button(QDialogButtonBox::Cancel) == pButton)          reject();
    else if (m_pButtonBox->button(QDialogButtonBox::RestoreDefaults) == pButton) setOptions(ViscExtOptions());
}


void ViscExtDlg::accept()
{
    applyOptions(options());
    QDialog::accept();
}


void ViscExtDlg::applyOptions(ViscExtOptions const &opts)
{
    PlaneTask::s_ViscExt = opts;
    LLTTask::setDefaultViscExt(opts);
}


ViscExtOptions const &ViscExtDlg::currentOptions()
{
    return PlaneTask::s_ViscExt;
}


void ViscExtDlg::loadSettings(QSettings &settings)
{
    settings.beginGroup("ViscExtDlg");
    {
        // stored as the key=value string of ViscExtOptions, so that new options need no change here
        QString const text = settings.value("Options", QString()).toString();
        ViscExtOptions opts;
        std::string err;
        if(opts.fromKeyValues(text.toStdString(), err))
            applyOptions(opts);
        else
        {
            // e.g. settings written by another version: all extensions off rather than a partial set
            qWarning() << "Viscous extension settings ignored, all extensions are off:" << QString::fromStdString(err);
            applyOptions(ViscExtOptions());
        }
    }
    settings.endGroup();
}


void ViscExtDlg::saveSettings(QSettings &settings)
{
    settings.beginGroup("ViscExtDlg");
    {
        settings.setValue("Options", QString::fromStdString(currentOptions().toString()));
    }
    settings.endGroup();
}
