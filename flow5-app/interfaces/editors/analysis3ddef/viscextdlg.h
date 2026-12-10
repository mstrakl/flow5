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

#include <QDialog>
#include <QSettings>

#include <api/viscext.h>

class PlanePolar;
class QAbstractButton;
class QCheckBox;
class QComboBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QPushButton;
class QLabel;
class QTableWidget;
class QLineEdit;


/**
 * Settings of the opt-in viscous extensions (meta/doc/viscous_extensions.md).
 * The options belong to each plane polar (PlanePolar::viscExt(), stored in the .fl5 project). The dialog keeps the last
 * used options as an application setting; MainFrame::onViscExtSettings() applies them to the current plane polar.
 * New polars defined by the user start with all extensions off (applyDefaultsTo()); the dialog's "Last used" button loads
 * the last used options.
 */
class ViscExtDlg : public QDialog
{
    Q_OBJECT

    public:
        ViscExtDlg(QWidget *pParent);

        /** fills the widgets with the current default options of the analyses */
        void initDialog();

        /** the options shown in the widgets */
        ViscExtOptions options() const;
        void setOptions(ViscExtOptions const &opts);

        /** shows which polar the dialog edits, in the window title; empty plane name: no polar selected */
        void setPolarContext(QString const &planeName, QString const &polarName);

        /** sets the last used options, saved in the application settings */
        static void applyOptions(ViscExtOptions const &opts);
        static ViscExtOptions const &currentOptions();

        /** gives a newly defined polar all extensions off (owner decision 2026-12-10, A24); returns true if the last used
         *  options differ from all off, so that the caller can say how to load them */
        static bool applyDefaultsTo(PlanePolar *pPolar);

        static void loadSettings(QSettings &settings);
        static void saveSettings(QSettings &settings);

        /** the Ncrit band shown for the current turbulence level */
        QString bandText() const;

    public slots:
        void accept() override;

    private slots:
        void onButton(QAbstractButton *pButton);
        void onEnableControls();
        void onTuPreset();
        void onTuValue();
        void onAddProp();
        void onRemoveProp();
        void onElasticFile();

    private:
        void setupLayout();

        /** item 8: the propellers of the table; false with a message naming the row and the column if a cell is invalid */
        bool readProps(std::vector<PropDef> &props, QString &error) const;
        void fillPropTable(std::vector<PropDef> const &props);

    private:
        QCheckBox *m_pchSweep;
        QComboBox *m_pcbDecamber;
        QCheckBox *m_pchCaptureBL;
        QCheckBox *m_pchTailWake, *m_pchTailWakeApply;
        QCheckBox *m_pchStallDiag;
        QDoubleSpinBox *m_pdsbLESPCrit;
        QCheckBox *m_pchBodyBL;
        QCheckBox *m_pchSurrogate;
        QCheckBox *m_pchNcritBand;
        QComboBox *m_pcbTuPreset;
        QDoubleSpinBox *m_pdsbTu;
        QLabel *m_plabBand;
        QDoubleSpinBox *m_pdsbBodyXtr;
        QCheckBox *m_pchProp, *m_pchPropForces;
        QTableWidget *m_ptwProps;
        QCheckBox *m_pchElastic;
        QLineEdit *m_pleElasticFile;
        QPushButton *m_ppbElasticFile;

        ElasticModel m_Elastic;   /**< item 15: the structure read from the file at the last accept() or setOptions() */

        QDialogButtonBox *m_pButtonBox;
        QPushButton *m_ppbLastUsed;   /**< loads s_LastOptions into the widgets */

        static ViscExtOptions s_LastOptions; /**< the last used options; application setting */
};
