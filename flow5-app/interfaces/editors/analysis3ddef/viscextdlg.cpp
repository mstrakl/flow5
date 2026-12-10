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
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

#include <cmath>

#include "viscextdlg.h"

#include <api/elasticio.h>
#include <api/ncritband.h>
#include <api/planepolar.h>
#include <api/propjson.h>

namespace
{
    constexpr double LESP_CRIT_MIN = 0.001;  /**< lower bound of the LESP_crit field; the value must be > 0 */
    constexpr double LESP_CRIT_MAX = 10.0;   /**< upper bound of the LESP_crit field; typical values are 0.1 to 0.3 */
    constexpr int    LESP_CRIT_DECIMALS = 3;
    constexpr double TU_MIN_PCT = 0.001;     /**< lower bound of the Tu field, percent; the value must be > 0 */
    constexpr double TU_MAX_PCT = 10.0;      /**< upper bound of the Tu field, percent; the band is clamped well before */
    constexpr int    TU_DECIMALS = 3;
    constexpr int    BODY_XTR_DECIMALS = 3;      /**< decimals of the forced body transition x/L field */

    // item 8: columns of the propeller table; SI units, body axes (x aft, y right, z up)
    enum PropColumn {PropName=0, PropHubX, PropHubY, PropHubZ, PropAxisX, PropAxisY, PropAxisZ, PropD, PropHubD, PropRot,
                     PropT, PropQ, PropCT, PropCP, PropRpm, PropNColumns};
    constexpr int PROP_TABLE_MIN_HEIGHT = 120; /**< pixels */
}


ViscExtOptions ViscExtDlg::s_LastOptions;


ViscExtDlg::ViscExtDlg(QWidget *pParent) : QDialog(pParent)
{
    setWindowTitle(tr("Viscous extensions"));
    setupLayout();
}


void ViscExtDlg::setPolarContext(QString const &planeName, QString const &polarName)
{
    if(planeName.isEmpty())
        setWindowTitle(tr("Viscous extensions - No polar selected: options for new polars"));
    else
        setWindowTitle(tr("Viscous extensions - Plane polar: %1 / %2").arg(planeName, polarName));
}


void ViscExtDlg::setupLayout()
{
    QString const offNote = tr("<p>Off = upstream flow5 behaviour.</p>");

    QVBoxLayout *pMainLayout = new QVBoxLayout;
    {
        QLabel *pIntro = new QLabel(tr("Opt-in extensions of the viscous plane analyses.\n"
                                       "The options belong to the selected plane polar and are saved in the project. "
                                       "The values of this dialog are also the defaults of the polars defined afterwards.\n"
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
            m_pcbDecamber->addItem(tr("Two-mode decambering, Newton"));
            m_pcbDecamber->setToolTip(tr("<p>Method of the viscous loop that matches the lift of the potential solution "
                                         "with the lift of the foil polars.</p>"
                                         "<p><b>Two-mode decambering</b>: per strip, a full-chord angle and a flap-like angle aft of 80 % "
                                         "of the chord, solved with Newton so that both the strip Cl and Cm about c/4 match the foil polars; "
                                         "several start guesses, distinct solution branches are reported in the log. Applies to viscous "
                                         "T1/T2 polars and to T6 polars with the viscous loop.</p>") + offNote);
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

        // item 8
        QGroupBox *pPropBox = new QGroupBox(tr("Propeller slipstream (experimental, not validated: qualitative trends only)"));
        {
            QVBoxLayout *pLayout = new QVBoxLayout;
            m_pchProp = new QCheckBox(tr("Add the slipstream of the propellers to the onset flow (actuator disks)"));
            m_pchProp->setToolTip(tr("<p>Momentum theory actuator disk with a contracting slipstream tube and swirl; the induced "
                                     "velocity is added to the onset flow of the panel analysis, and the strips in the slipstream "
                                     "use their local speed in the Kutta-Joukowski force and the viscous lookups.</p>"
                                     "<p>T1 to T5 polars, quad and uniform-triangle panel methods only; ignored, with a message "
                                     "in the analysis log, otherwise.</p>") + offNote);
            m_pchPropForces = new QCheckBox(tr("Add the propellers' thrust and torque reaction to the plane forces"));
            m_pchPropForces->setToolTip(tr("<p>If unchecked, the thrust and torque are only listed in the analysis log.</p>"));
            m_ptwProps = new QTableWidget(0, PropNColumns);
            m_ptwProps->setHorizontalHeaderLabels({tr("Name"), tr("Hub x (m)"), tr("Hub y (m)"), tr("Hub z (m)"),
                                                   tr("Axis x"), tr("Axis y"), tr("Axis z"), tr("D (m)"), tr("Hub D (m)"),
                                                   tr("Rotation"), tr("T (N)"), tr("Q (N.m)"), tr("CT"), tr("CP"), tr("rpm")});
            m_ptwProps->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
            m_ptwProps->setMinimumHeight(PROP_TABLE_MIN_HEIGHT);
            m_ptwProps->setToolTip(tr("<p>Body axes: x aft, y to the right wing, z up; the axis is the direction of the thrust, "
                                      "(-1, 0, 0) for a tractor. Rotation: +1 right-handed about the thrust axis, -1 left-handed.</p>"
                                      "<p>Give either T and Q, or CT, CP and rpm (T = CT rho n^2 D^4, P = CP rho n^3 D^5, n = rpm/60); "
                                      "the columns of the other mode stay empty.</p>"
                                      "<p>The propellers belong to the selected plane polar and are saved with the project.</p>"));
            QHBoxLayout *pButtonLayout = new QHBoxLayout;
            {
                QPushButton *ppbAdd = new QPushButton(tr("Add propeller"));
                QPushButton *ppbRemove = new QPushButton(tr("Remove selected"));
                connect(ppbAdd,    SIGNAL(clicked()), this, SLOT(onAddProp()));
                connect(ppbRemove, SIGNAL(clicked()), this, SLOT(onRemoveProp()));
                pButtonLayout->addWidget(ppbAdd);
                pButtonLayout->addWidget(ppbRemove);
                pButtonLayout->addStretch();
            }
            connect(m_pchProp, SIGNAL(clicked(bool)), this, SLOT(onEnableControls()));
            pLayout->addWidget(m_pchProp);
            pLayout->addWidget(m_pchPropForces);
            pLayout->addWidget(m_ptwProps);
            pLayout->addLayout(pButtonLayout);
            pPropBox->setLayout(pLayout);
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

        // item 15
        QGroupBox *pElasticBox = new QGroupBox(tr("Static aeroelastic twist"));
        {
            QVBoxLayout *pLayout = new QVBoxLayout;
            m_pchElastic = new QCheckBox(tr("Twist the wings elastically under load (T1, T2, T3)"));
            m_pchElastic->setToolTip(tr("<p>Couples the wings' torsion to the panel/VLM solution: the strip loads twist each wing "
                                        "listed in the structure file about its elastic axis (nose up &gt; 0), the twist changes "
                                        "the strips' incidence, iterated to convergence. A diverged point is not stored. "
                                        "The bending deflection is computed for output only.</p>"
                                        "<p>The structure file is a JSON file with GJ(y) and EI(y) per wing name; "
                                        "see meta/doc/viscous_extensions.md, section 15.</p>") + offNote);
            connect(m_pchElastic, SIGNAL(clicked(bool)), this, SLOT(onEnableControls()));
            m_pleElasticFile = new QLineEdit;
            m_pleElasticFile->setToolTip(tr("The JSON structure file: wing names, elastic axis x/c, GJ and EI in N.m\u00b2 vs |y| in m"));
            m_ppbElasticFile = new QPushButton(tr("Browse..."));
            connect(m_ppbElasticFile, SIGNAL(clicked()), this, SLOT(onElasticFile()));
            pLayout->addWidget(m_pchElastic);
            QHBoxLayout *pFileLayout = new QHBoxLayout;
            pFileLayout->addWidget(new QLabel(tr("Structure file:")));
            pFileLayout->addWidget(m_pleElasticFile, 1);
            pFileLayout->addWidget(m_ppbElasticFile);
            pLayout->addLayout(pFileLayout);
            pElasticBox->setLayout(pLayout);
        }

        // item 13
        QGroupBox *pSurrogateBox = new QGroupBox(tr("Polar surrogate"));
        {
            QVBoxLayout *pLayout = new QVBoxLayout;
            m_pchSurrogate = new QCheckBox(tr("Use the NeuralFoil surrogate where XFoil does not converge (on-the-fly analyses)"));
            m_pchSurrogate->setToolTip(tr("<p>With XFoil on the fly, a strip where XFoil does not converge gets its drag and transition "
                                          "from the NeuralFoil neural network instead of discarding the operating point. "
                                          "NeuralFoil is a fit of XFoil (a few percent off XFoil, weakest at transitional Reynolds numbers), not of experiments. "
                                          "The strips are flagged, listed in the log with the values and the network's confidence; "
                                          "results with a confidence below 0.5 are refused.</p>") + offNote);
            pLayout->addWidget(m_pchSurrogate);
            pSurrogateBox->setLayout(pLayout);
        }

        m_pButtonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::RestoreDefaults, this);
        {
            m_pButtonBox->button(QDialogButtonBox::RestoreDefaults)->setToolTip(tr("All extensions off: upstream flow5 behaviour"));
            m_ppbLastUsed = m_pButtonBox->addButton(tr("Last used"), QDialogButtonBox::ResetRole);
            connect(m_pButtonBox, SIGNAL(clicked(QAbstractButton*)), this, SLOT(onButton(QAbstractButton*)));
        }

        pMainLayout->addWidget(pIntro);
        pMainLayout->addWidget(pSweepBox);
        pMainLayout->addWidget(pDecamberBox);
        pMainLayout->addWidget(pBandBox);
        pMainLayout->addWidget(pBLBox);
        pMainLayout->addWidget(pTailBox);
        pMainLayout->addWidget(pDiagBox);
        pMainLayout->addWidget(pPropBox);
        pMainLayout->addWidget(pBodyBox);
        pMainLayout->addWidget(pElasticBox);
        pMainLayout->addWidget(pSurrogateBox);
        pMainLayout->addStretch();
        pMainLayout->addWidget(m_pButtonBox);
    }
    setLayout(pMainLayout);
}


void ViscExtDlg::initDialog()
{
    setOptions(currentOptions());
    bool const bHasLast = currentOptions()!=ViscExtOptions();
    m_ppbLastUsed->setEnabled(bHasLast);
    m_ppbLastUsed->setToolTip(bHasLast ? tr("Load the last used options: %1").arg(QString::fromStdString(currentOptions().toString()))
                                       : tr("The last used options are all off"));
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
    opts.m_bPropSlipstream   = m_pchProp->isChecked();
    opts.m_bPropForces       = m_pchPropForces->isChecked();
    QString err;
    if(!readProps(opts.m_Props, err)) opts.m_Props.clear(); // accept() refuses an invalid table
    opts.m_bAeroelastic      = m_pchElastic->isChecked();
    opts.m_Elastic           = m_Elastic;
    opts.m_bSurrogateFallback = m_pchSurrogate->isChecked();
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
    m_pchProp->setChecked(opts.m_bPropSlipstream);
    m_pchPropForces->setChecked(opts.m_bPropForces);
    fillPropTable(opts.m_Props);
    m_pdsbTu->setValue(opts.m_Tu_pct);  // updates the preset and the band through onTuValue()
    onTuValue();
    m_pdsbBodyXtr->setValue(opts.m_BodyBLXtr);
    m_pchElastic->setChecked(opts.m_bAeroelastic);
    m_Elastic = opts.m_Elastic;
    m_pleElasticFile->setText(QString::fromStdString(opts.m_Elastic.m_FilePath));
    m_pchSurrogate->setChecked(opts.m_bSurrogateFallback);
    onEnableControls();
}


void ViscExtDlg::onEnableControls()
{
    m_pchTailWakeApply->setEnabled(m_pchTailWake->isChecked());
    m_pdsbLESPCrit->setEnabled(m_pchStallDiag->isChecked());
    m_pcbTuPreset->setEnabled(m_pchNcritBand->isChecked());
    m_pdsbTu->setEnabled(m_pchNcritBand->isChecked());
    m_pdsbBodyXtr->setEnabled(m_pchBodyBL->isChecked());
    m_pleElasticFile->setEnabled(m_pchElastic->isChecked());
    m_ppbElasticFile->setEnabled(m_pchElastic->isChecked());
    m_pchPropForces->setEnabled(m_pchProp->isChecked());
    m_ptwProps->setEnabled(m_pchProp->isChecked());
}


void ViscExtDlg::fillPropTable(std::vector<PropDef> const &props)
{
    m_ptwProps->setRowCount(int(props.size()));
    for(int row=0; row<int(props.size()); row++)
    {
        PropDef const &p = props.at(row);
        auto set = [this, row](int col, QString const &text) {m_ptwProps->setItem(row, col, new QTableWidgetItem(text));};
        auto num = [](double v) {return QString::number(v, 'g', 10);};
        set(PropName, QString::fromStdString(p.m_Name));
        set(PropHubX, num(p.m_Hub.x));   set(PropHubY, num(p.m_Hub.y));   set(PropHubZ, num(p.m_Hub.z));
        set(PropAxisX, num(p.m_Axis.x)); set(PropAxisY, num(p.m_Axis.y)); set(PropAxisZ, num(p.m_Axis.z));
        set(PropD, num(p.m_Diameter_m));
        set(PropHubD, num(p.m_HubDiameter_m));
        set(PropRot, QString::number(p.m_Rotation));
        bool const bTQ = p.m_Mode==PropDef::ThrustTorque;
        set(PropT,   bTQ ? num(p.m_Thrust_N)  : QString());
        set(PropQ,   bTQ ? num(p.m_Torque_Nm) : QString());
        set(PropCT,  bTQ ? QString() : num(p.m_CT));
        set(PropCP,  bTQ ? QString() : num(p.m_CP));
        set(PropRpm, bTQ ? QString() : num(p.m_rpm));
    }
}


bool ViscExtDlg::readProps(std::vector<PropDef> &props, QString &error) const
{
    props.clear();
    error.clear();
    for(int row=0; row<m_ptwProps->rowCount(); row++)
    {
        auto text = [this, row](int col) {QTableWidgetItem const *pItem = m_ptwProps->item(row, col); return pItem ? pItem->text().trimmed() : QString();};
        auto number = [&](int col, double &value) -> bool
        {
            bool bOk = false;
            value = text(col).toDouble(&bOk);
            if(!bOk || !std::isfinite(value))
            {
                error = tr("Propeller row %1, column \"%2\": \"%3\" is not a number")
                            .arg(row+1).arg(m_ptwProps->horizontalHeaderItem(col)->text(), text(col));
                return false;
            }
            return true;
        };

        PropDef p;
        p.m_Name = text(PropName).toStdString();
        double rot = 1.0;
        if(!number(PropHubX, p.m_Hub.x) || !number(PropHubY, p.m_Hub.y) || !number(PropHubZ, p.m_Hub.z)) return false;
        if(!number(PropAxisX, p.m_Axis.x) || !number(PropAxisY, p.m_Axis.y) || !number(PropAxisZ, p.m_Axis.z)) return false;
        if(!number(PropD, p.m_Diameter_m) || !number(PropHubD, p.m_HubDiameter_m) || !number(PropRot, rot)) return false;
        if(rot!=1.0 && rot!=-1.0)
        {
            error = tr("Propeller row %1: rotation %2; expected 1 or -1").arg(row+1).arg(rot);
            return false;
        }
        p.m_Rotation = rot<0.0 ? -1 : 1;
        bool const bCoefs = !text(PropCT).isEmpty() || !text(PropCP).isEmpty() || !text(PropRpm).isEmpty();
        if(bCoefs)
        {
            p.m_Mode = PropDef::Coefficients;
            if(!number(PropCT, p.m_CT) || !number(PropCP, p.m_CP) || !number(PropRpm, p.m_rpm)) return false;
        }
        else
        {
            p.m_Mode = PropDef::ThrustTorque;
            if(!number(PropT, p.m_Thrust_N)) return false;
            if(!text(PropQ).isEmpty() && !number(PropQ, p.m_Torque_Nm)) return false;
        }
        std::string err;
        if(!p.check(err))
        {
            error = tr("Propeller row %1: %2").arg(row+1).arg(QString::fromStdString(err));
            return false;
        }
        props.push_back(p);
    }
    return true;
}


void ViscExtDlg::onAddProp()
{
    std::vector<PropDef> props;
    QString err;
    if(!readProps(props, err))
    {
        QMessageBox::warning(this, tr("Propellers"), err);
        return;
    }
    // a tractor on the x axis, illustrative values to be edited
    PropDef p;
    p.m_Name = QString("prop %1").arg(m_ptwProps->rowCount()+1).toStdString();
    p.m_Diameter_m = 0.25;
    props.push_back(p);
    fillPropTable(props);
}


void ViscExtDlg::onRemoveProp()
{
    int const row = m_ptwProps->currentRow();
    if(row>=0) m_ptwProps->removeRow(row);
}


void ViscExtDlg::onElasticFile()
{
    QString const path = QFileDialog::getOpenFileName(this, tr("Structure file"), QFileInfo(m_pleElasticFile->text()).absolutePath(),
                                                      tr("JSON files (*.json);;All files (*)"));
    if(!path.isEmpty()) m_pleElasticFile->setText(path);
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
    else if (m_ppbLastUsed == pButton)                                           setOptions(currentOptions());
}


void ViscExtDlg::accept()
{
    std::vector<PropDef> props;
    QString err;
    if(!readProps(props, err))
    {
        QMessageBox::warning(this, tr("Propellers"), err);
        return;
    }
    if(m_pchProp->isChecked() && props.empty())
    {
        QMessageBox::warning(this, tr("Propellers"), tr("The propeller slipstream is on but no propeller is defined."));
        return;
    }
    if(m_pchElastic->isChecked())
    {
        // item 15: the structure is read now, so that a bad file is reported here and not at the analysis
        QString err;
        ElasticModel model;
        if(!io::readElasticModel(m_pleElasticFile->text().trimmed(), model, err))
        {
            QMessageBox::warning(this, tr("Static aeroelastic twist"),
                                 tr("The structure file cannot be used:\n%1\n\nGive a valid file or uncheck the option.").arg(err));
            return;
        }
        m_Elastic = model;
    }
    else
    {
        // keep the path for the next time, without the tables
        m_Elastic = ElasticModel();
        m_Elastic.m_FilePath = m_pleElasticFile->text().trimmed().toStdString();
    }
    applyOptions(options());
    QDialog::accept();
}


void ViscExtDlg::applyOptions(ViscExtOptions const &opts)
{
    s_LastOptions = opts;
}


ViscExtOptions const &ViscExtDlg::currentOptions()
{
    return s_LastOptions;
}


bool ViscExtDlg::applyDefaultsTo(PlanePolar *pPolar)
{
    if(!pPolar) return false;
    // always set: the polar definition dialogs copy their static polar, which may carry the options of the last edited polar.
    // All off rather than the last used options (A24): an option switched on once must not silently reach later polars.
    pPolar->setViscExt(ViscExtOptions());
    return s_LastOptions!=ViscExtOptions();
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

        // item 8: the propellers, as JSON text
        QString const props = settings.value("Propellers", QString()).toString();
        if(!props.isEmpty())
        {
            ViscExtOptions withProps = currentOptions();
            QString perr;
            if(propjson::fromJson(props.toUtf8(), withProps.m_Props, perr)) applyOptions(withProps);
            else qWarning() << "Propeller settings ignored:" << perr;
        }
        // item 15: the structure file, read again; the option is turned off if it cannot be read
        QString const elasticPath = settings.value("ElasticFile", QString()).toString();
        ViscExtOptions withElastic = currentOptions();
        withElastic.m_Elastic = ElasticModel();
        withElastic.m_Elastic.m_FilePath = elasticPath.toStdString();
        if(withElastic.m_bAeroelastic)
        {
            QString elasticErr;
            if(!io::readElasticModel(elasticPath, withElastic.m_Elastic, elasticErr))
            {
                qWarning() << "Static aeroelastic twist turned off:" << elasticErr;
                withElastic.m_bAeroelastic = false;
            }
        }
        applyOptions(withElastic);
    }
    settings.endGroup();
}


void ViscExtDlg::saveSettings(QSettings &settings)
{
    settings.beginGroup("ViscExtDlg");
    {
        settings.setValue("Options", QString::fromStdString(currentOptions().toString()));
        settings.setValue("Propellers", QString::fromUtf8(propjson::toJson(currentOptions().m_Props)));
        settings.setValue("ElasticFile", QString::fromStdString(currentOptions().m_Elastic.m_FilePath));
    }
    settings.endGroup();
}
