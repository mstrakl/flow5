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

#include <QBuffer>

#include <fl5forkblock.h>

#include <objects3d.h>
#include <planeopp.h>
#include <planepolar.h>
#include <viscext.h>


namespace
{
    constexpr char s_Magic[] = "FL5AXFK1";          /**< the block's tag; 8 bytes written without the terminating zero */
    constexpr int s_MagicSize = 8;
    constexpr qint32 s_BlockVersion = 1;            /**< the version of the block's layout */
    constexpr qint32 s_PolarRecordVersion = 1;      /**< the version of the polar options records */
    constexpr qint32 s_OppRecordVersion = 1;        /**< the version of the operating point records */

    enum SectionId : qint32 {EndSection=0, PolarOptionsSection=1, OppResultsSection=2};

    /** relative tolerance on alpha, ctrl, beta and QInf when matching a stored operating point; upstream stores them as
     *  doubles, so that they compare equal after a round trip; the tolerance only absorbs rounding */
    constexpr double s_KeyTolerance = 1.0e-9;

    /** the nested streams use the project stream's version and byte order; doubles are always 64-bit */
    void setupStream(QDataStream &ds, QDataStream const &outer)
    {
        ds.setVersion(outer.version());
        ds.setByteOrder(outer.byteOrder());
        ds.setFloatingPointPrecision(QDataStream::DoublePrecision);
    }

    bool sameKey(double stored, double loaded)
    {
        return std::abs(stored-loaded) <= s_KeyTolerance*(1.0+std::abs(stored));
    }

    QString qstr(std::string const &s) {return QString::fromStdString(s);}


    //---------------------------------------- writers -----------------------------------------------

    void write(QDataStream &ds, std::string const &s) {ds << QString::fromStdString(s);}
    void write(QDataStream &ds, Vector3d const &v)    {ds << v.x << v.y << v.z;}

    void write(QDataStream &ds, std::vector<double> const &values)
    {
        ds << qint32(values.size());
        for(double v : values) ds << v;
    }

    void write(QDataStream &ds, std::vector<int> const &values)
    {
        ds << qint32(values.size());
        for(int v : values) ds << qint32(v);
    }

    void write(QDataStream &ds, std::vector<Vector3d> const &values)
    {
        ds << qint32(values.size());
        for(Vector3d const &v : values) write(ds, v);
    }

    void write(QDataStream &ds, std::vector<std::string> const &values)
    {
        ds << qint32(values.size());
        for(std::string const &s : values) write(ds, s);
    }

    void write(QDataStream &ds, PropDef const &prop)
    {
        write(ds, prop.m_Name);
        write(ds, prop.m_Hub);
        write(ds, prop.m_Axis);
        ds << prop.m_Diameter_m << prop.m_HubDiameter_m;
        ds << qint32(prop.m_Rotation) << qint32(prop.m_Mode);
        ds << prop.m_Thrust_N << prop.m_Torque_Nm;
        ds << prop.m_CT << prop.m_CP << prop.m_rpm;
    }

    void write(QDataStream &ds, WingStiffness const &stiff)
    {
        write(ds, stiff.m_WingName);
        ds << stiff.m_xEA_c;
        write(ds, stiff.m_y_m);
        write(ds, stiff.m_GJ_Nm2);
        write(ds, stiff.m_EI_Nm2);
    }

    void write(QDataStream &ds, ViscExtOptions const &opts)
    {
        ds << opts.m_bSweepCorrection;
        ds << qint32(opts.m_DecamberMode) << opts.m_bHysteresis;
        ds << qint32(opts.m_NcritBand) << opts.m_Tu_pct;
        ds << opts.m_bCaptureBL;
        ds << opts.m_bTailWake << opts.m_bTailWakeApply;
        ds << opts.m_bStallDiagnostics << opts.m_LESPCrit;
        ds << opts.m_bPropSlipstream << opts.m_bPropForces;
        ds << qint32(opts.m_Props.size());
        for(PropDef const &prop : opts.m_Props) write(ds, prop);
        ds << opts.m_bBodyBL << opts.m_BodyBLXtr;
        ds << opts.m_bAeroelastic;
        write(ds, opts.m_Elastic.m_FilePath);
        ds << qint32(opts.m_Elastic.m_Wings.size());
        for(WingStiffness const &stiff : opts.m_Elastic.m_Wings) write(ds, stiff);
        ds << opts.m_bSurrogateFallback;
    }

    void write(QDataStream &ds, StripBL const &bl)
    {
        ds << bl.bCaptured;
        write(ds, bl.xTop); write(ds, bl.cfTop); write(ds, bl.hTop); write(ds, bl.dstarTop); write(ds, bl.thetaTop); write(ds, bl.ueTop);
        write(ds, bl.xBot); write(ds, bl.cfBot); write(ds, bl.hBot); write(ds, bl.dstarBot); write(ds, bl.thetaBot); write(ds, bl.ueBot);
        ds << bl.xTrTop << bl.xTrBot;
        ds << bl.xSepTop << bl.xReatTop << bl.xSepBot << bl.xReatBot;
        ds << bl.thetaTE << bl.hTE;
    }

    void write(QDataStream &ds, StripExt const &ext)
    {
        write(ds, ext.m_Sweep_deg);
        write(ds, ext.m_ReNormal);
        write(ds, ext.m_dClda2D);
        write(ds, ext.m_LESP);
        write(ds, ext.m_EtaT);
        write(ds, ext.m_ClMargin);
        write(ds, ext.m_VRatio);
        write(ds, ext.m_VSlip);
        write(ds, ext.m_SurrogateConfidence);
        write(ds, ext.m_Flags);
        write(ds, ext.m_Decamber1_deg);
        write(ds, ext.m_Decamber2_deg);
        write(ds, ext.m_PanelForce);
        write(ds, ext.m_PanelMoment);
        write(ds, ext.m_PanelM0);
        ds << qint32(ext.m_BL.size());
        for(StripBL const &bl : ext.m_BL) write(ds, bl);
        write(ds, ext.m_ElasticTwist_deg);
        write(ds, ext.m_BendDefl_m);
    }

    void write(QDataStream &ds, AeroelasticResult const &res)
    {
        ds << res.m_bValid << res.m_bConverged << qint32(res.m_nIter) << res.m_MaxDelta_deg;
        write(ds, res.m_WingNames);
        write(ds, res.m_TipTwist_deg);
        write(ds, res.m_TipDefl_m);
        write(ds, res.m_Log);
    }

    void write(QDataStream &ds, BodyBLResult const &res)
    {
        ds << res.m_bValid << res.m_bEdgeVelocityFromCp << res.m_bUeFallback << res.m_bTransition;
        ds << res.m_bLaminarSep << res.m_bForcedTransition << res.m_bTurbulentSep << res.m_bBluntBase;
        ds << res.m_Length_m << res.m_XTrOverL << res.m_XSepOverL;
        ds << res.m_DragOverQ_m2 << res.m_FrictionOverQ_m2 << res.m_BaseOverQ_m2 << res.m_WettedArea_m2 << res.m_FlatPlateOverQ_m2;
        ds << res.m_rTail_m << res.m_ThetaTail_m << res.m_HTail << res.m_UeTailOverV;
        write(ds, res.m_x_m);
        write(ds, res.m_r_m);
        write(ds, res.m_UeOverV);
        write(ds, res.m_Theta_m);
        write(ds, res.m_H);
        write(ds, res.m_Cf);
        write(ds, res.m_Log);
    }


    //---------------------------------------- readers -----------------------------------------------
    // Each reader returns false if the stream is not Ok after the read; the caller then skips the record.

    bool ok(QDataStream const &ds) {return ds.status()==QDataStream::Ok;}

    /** reads an array count; refuses a negative count or one larger than the bytes left could hold, so that a corrupt
     *  count does not allocate a huge array */
    bool readCount(QDataStream &ds, int minBytesPerItem, int &n)
    {
        qint32 count(0);
        ds >> count;
        if(!ok(ds)) return false;
        if(count<0 || qint64(count)*minBytesPerItem > ds.device()->bytesAvailable())
        {
            ds.setStatus(QDataStream::ReadCorruptData);
            return false;
        }
        n = count;
        return true;
    }

    bool read(QDataStream &ds, std::string &s)
    {
        QString str;
        ds >> str;
        s = str.toStdString();
        return ok(ds);
    }

    bool read(QDataStream &ds, Vector3d &v)
    {
        ds >> v.x >> v.y >> v.z;
        return ok(ds);
    }

    bool read(QDataStream &ds, int &i)
    {
        qint32 k(0);
        ds >> k;
        i = k;
        return ok(ds);
    }

    bool read(QDataStream &ds, std::vector<double> &values)
    {
        int n(0);
        if(!readCount(ds, int(sizeof(double)), n)) return false;
        values.resize(n);
        for(double &v : values) ds >> v;
        return ok(ds);
    }

    bool read(QDataStream &ds, std::vector<int> &values)
    {
        int n(0);
        if(!readCount(ds, int(sizeof(qint32)), n)) return false;
        values.resize(n);
        for(int &v : values) if(!read(ds, v)) return false;
        return ok(ds);
    }

    bool read(QDataStream &ds, std::vector<Vector3d> &values)
    {
        int n(0);
        if(!readCount(ds, 3*int(sizeof(double)), n)) return false;
        values.resize(n);
        for(Vector3d &v : values) if(!read(ds, v)) return false;
        return true;
    }

    bool read(QDataStream &ds, std::vector<std::string> &values)
    {
        int n(0);
        if(!readCount(ds, int(sizeof(quint32)), n)) return false; // a QString takes at least its 4-byte length
        values.resize(n);
        for(std::string &s : values) if(!read(ds, s)) return false;
        return true;
    }

    bool read(QDataStream &ds, PropDef &prop)
    {
        int mode(0);
        read(ds, prop.m_Name);
        read(ds, prop.m_Hub);
        read(ds, prop.m_Axis);
        ds >> prop.m_Diameter_m >> prop.m_HubDiameter_m;
        read(ds, prop.m_Rotation);
        read(ds, mode);
        ds >> prop.m_Thrust_N >> prop.m_Torque_Nm;
        ds >> prop.m_CT >> prop.m_CP >> prop.m_rpm;
        if(!ok(ds)) return false;
        if(mode!=PropDef::ThrustTorque && mode!=PropDef::Coefficients)
        {
            ds.setStatus(QDataStream::ReadCorruptData);
            return false;
        }
        prop.m_Mode = PropDef::OpMode(mode);
        return true;
    }

    bool read(QDataStream &ds, WingStiffness &stiff)
    {
        read(ds, stiff.m_WingName);
        ds >> stiff.m_xEA_c;
        return read(ds, stiff.m_y_m) && read(ds, stiff.m_GJ_Nm2) && read(ds, stiff.m_EI_Nm2);
    }

    /** reads the options; on failure opts is partially set and must not be used */
    bool read(QDataStream &ds, ViscExtOptions &opts, QString &error)
    {
        ds >> opts.m_bSweepCorrection;
        read(ds, opts.m_DecamberMode);
        ds >> opts.m_bHysteresis;
        read(ds, opts.m_NcritBand);
        ds >> opts.m_Tu_pct;
        ds >> opts.m_bCaptureBL;
        ds >> opts.m_bTailWake >> opts.m_bTailWakeApply;
        ds >> opts.m_bStallDiagnostics >> opts.m_LESPCrit;
        ds >> opts.m_bPropSlipstream >> opts.m_bPropForces;
        int n(0);
        if(!readCount(ds, 1, n)) {error = "truncated data"; return false;}
        opts.m_Props.resize(n);
        for(PropDef &prop : opts.m_Props)
            if(!read(ds, prop)) {error = "invalid propeller data"; return false;}
        ds >> opts.m_bBodyBL >> opts.m_BodyBLXtr;
        ds >> opts.m_bAeroelastic;
        read(ds, opts.m_Elastic.m_FilePath);
        if(!readCount(ds, 1, n)) {error = "truncated data"; return false;}
        opts.m_Elastic.m_Wings.resize(n);
        for(WingStiffness &stiff : opts.m_Elastic.m_Wings)
            if(!read(ds, stiff)) {error = "invalid elastic wing data"; return false;}
        ds >> opts.m_bSurrogateFallback;
        if(!ok(ds)) {error = "truncated data"; return false;}

        if(opts.m_DecamberMode<0 || opts.m_DecamberMode>ViscExtOptions::s_DecamberModeMax)
        {
            error = QString::asprintf("decambering mode %d, expected 0 to %d", opts.m_DecamberMode, ViscExtOptions::s_DecamberModeMax);
            return false;
        }
        if(opts.m_NcritBand!=ViscExtOptions::NcritBandOff && opts.m_NcritBand!=ViscExtOptions::NcritBandDLR)
        {
            error = QString::asprintf("Ncrit band mode %d, expected 0 or 1", opts.m_NcritBand);
            return false;
        }
        return true;
    }

    bool read(QDataStream &ds, StripBL &bl)
    {
        ds >> bl.bCaptured;
        bool bOk = read(ds, bl.xTop) && read(ds, bl.cfTop) && read(ds, bl.hTop) && read(ds, bl.dstarTop) && read(ds, bl.thetaTop) && read(ds, bl.ueTop)
                && read(ds, bl.xBot) && read(ds, bl.cfBot) && read(ds, bl.hBot) && read(ds, bl.dstarBot) && read(ds, bl.thetaBot) && read(ds, bl.ueBot);
        if(!bOk) return false;
        ds >> bl.xTrTop >> bl.xTrBot;
        ds >> bl.xSepTop >> bl.xReatTop >> bl.xSepBot >> bl.xReatBot;
        ds >> bl.thetaTE >> bl.hTE;
        return ok(ds);
    }

    bool read(QDataStream &ds, StripExt &ext)
    {
        bool bOk = read(ds, ext.m_Sweep_deg) && read(ds, ext.m_ReNormal) && read(ds, ext.m_dClda2D) && read(ds, ext.m_LESP)
                && read(ds, ext.m_EtaT) && read(ds, ext.m_ClMargin) && read(ds, ext.m_VRatio) && read(ds, ext.m_VSlip)
                && read(ds, ext.m_SurrogateConfidence) && read(ds, ext.m_Flags) && read(ds, ext.m_Decamber1_deg)
                && read(ds, ext.m_Decamber2_deg) && read(ds, ext.m_PanelForce) && read(ds, ext.m_PanelMoment) && read(ds, ext.m_PanelM0);
        if(!bOk) return false;
        int n(0);
        if(!readCount(ds, 1, n)) return false;
        ext.m_BL.resize(n);
        for(StripBL &bl : ext.m_BL) if(!read(ds, bl)) return false;
        return read(ds, ext.m_ElasticTwist_deg) && read(ds, ext.m_BendDefl_m);
    }

    bool read(QDataStream &ds, AeroelasticResult &res)
    {
        ds >> res.m_bValid >> res.m_bConverged;
        read(ds, res.m_nIter);
        ds >> res.m_MaxDelta_deg;
        return ok(ds) && read(ds, res.m_WingNames) && read(ds, res.m_TipTwist_deg) && read(ds, res.m_TipDefl_m) && read(ds, res.m_Log);
    }

    bool read(QDataStream &ds, BodyBLResult &res)
    {
        ds >> res.m_bValid >> res.m_bEdgeVelocityFromCp >> res.m_bUeFallback >> res.m_bTransition;
        ds >> res.m_bLaminarSep >> res.m_bForcedTransition >> res.m_bTurbulentSep >> res.m_bBluntBase;
        ds >> res.m_Length_m >> res.m_XTrOverL >> res.m_XSepOverL;
        ds >> res.m_DragOverQ_m2 >> res.m_FrictionOverQ_m2 >> res.m_BaseOverQ_m2 >> res.m_WettedArea_m2 >> res.m_FlatPlateOverQ_m2;
        ds >> res.m_rTail_m >> res.m_ThetaTail_m >> res.m_HTail >> res.m_UeTailOverV;
        return ok(ds) && read(ds, res.m_x_m) && read(ds, res.m_r_m) && read(ds, res.m_UeOverV) && read(ds, res.m_Theta_m)
                && read(ds, res.m_H) && read(ds, res.m_Cf) && read(ds, res.m_Log);
    }


    //---------------------------------------- objects -----------------------------------------------

    bool hasExtResults(PlaneOpp const *pPOpp)
    {
        if(pPOpp->m_Aeroelastic.m_bValid || pPOpp->m_BodyBL.m_bValid) return true;
        for(WingOpp const &wopp : pPOpp->m_WingOpp)
            if(!wopp.m_SpanDistrib.m_Ext.isEmpty()) return true;
        return false;
    }

    bool isPolarOf(PlaneOpp const *pPOpp, std::string const &planeName, std::string const &polarName)
    {
        return pPOpp->planeName()==planeName && pPOpp->polarName()==polarName;
    }

    /** the operating points of a polar, in the order of Objects3d */
    std::vector<PlaneOpp*> polarOpps(std::string const &planeName, std::string const &polarName)
    {
        std::vector<PlaneOpp*> opps;
        for(PlaneOpp *pPOpp : Objects3d::planeOpps())
            if(pPOpp && isPolarOf(pPOpp, planeName, polarName)) opps.push_back(pPOpp);
        return opps;
    }

    PlanePolar *findPolar(std::string const &planeName, std::string const &polarName)
    {
        for(PlanePolar *pPolar : Objects3d::planePolars())
            if(pPolar && pPolar->planeName()==planeName && pPolar->name()==polarName) return pPolar;
        return nullptr;
    }

    /** @returns true if all the arrays of a non-empty StripExt have n values */
    bool hasSize(StripExt const &ext, int n)
    {
        auto sized = [n](auto const &v) {return int(v.size())==n;};
        return sized(ext.m_Sweep_deg) && sized(ext.m_ReNormal) && sized(ext.m_dClda2D) && sized(ext.m_LESP) && sized(ext.m_EtaT)
            && sized(ext.m_ClMargin) && sized(ext.m_VRatio) && sized(ext.m_VSlip) && sized(ext.m_SurrogateConfidence)
            && sized(ext.m_Flags) && sized(ext.m_Decamber1_deg) && sized(ext.m_Decamber2_deg) && sized(ext.m_PanelForce)
            && sized(ext.m_PanelMoment) && sized(ext.m_PanelM0) && sized(ext.m_BL) && sized(ext.m_ElasticTwist_deg)
            && sized(ext.m_BendDefl_m);
    }

    QString oppLabel(std::string const &plane, std::string const &polar, int k, double alpha, double ctrl, double beta, double QInf)
    {
        return QString("operating point %1 of %2 / %3 (alpha=%4 deg, ctrl=%5, beta=%6 deg, QInf=%7 m/s)")
                .arg(k).arg(qstr(plane), qstr(polar)).arg(alpha, 0, 'g', 6).arg(ctrl, 0, 'g', 6).arg(beta, 0, 'g', 6).arg(QInf, 0, 'g', 6);
    }


    //---------------------------------------- sections ----------------------------------------------

    QByteArray polarSection(QDataStream const &ar, int &nRecords)
    {
        std::vector<QByteArray> records;
        for(PlanePolar const *pPolar : Objects3d::planePolars())
        {
            if(!pPolar || pPolar->viscExt()==ViscExtOptions()) continue;
            QByteArray record;
            QDataStream ds(&record, QIODevice::WriteOnly);
            setupStream(ds, ar);
            ds << s_PolarRecordVersion;
            write(ds, pPolar->planeName());
            write(ds, pPolar->name());
            write(ds, pPolar->viscExt());
            records.push_back(record);
        }
        nRecords = int(records.size());

        QByteArray payload;
        QDataStream ds(&payload, QIODevice::WriteOnly);
        setupStream(ds, ar);
        ds << qint32(records.size());
        for(QByteArray const &record : records) ds << record;
        return payload;
    }

    QByteArray oppSection(QDataStream const &ar, int &nRecords)
    {
        std::vector<QByteArray> records;
        for(PlaneOpp const *pPOpp : Objects3d::planeOpps())
        {
            if(!pPOpp || !hasExtResults(pPOpp)) continue;

            // the index of the point among the points of its polar
            int k = 0;
            for(PlaneOpp const *pOther : Objects3d::planeOpps())
            {
                if(pOther==pPOpp) break;
                if(pOther && isPolarOf(pOther, pPOpp->planeName(), pPOpp->polarName())) k++;
            }

            QByteArray record;
            QDataStream ds(&record, QIODevice::WriteOnly);
            setupStream(ds, ar);
            ds << s_OppRecordVersion;
            write(ds, pPOpp->planeName());
            write(ds, pPOpp->polarName());
            ds << qint32(k);
            ds << pPOpp->alpha() << pPOpp->ctrl() << pPOpp->beta() << pPOpp->QInf();
            ds << qint32(pPOpp->nWOpps());
            for(WingOpp const &wopp : pPOpp->m_WingOpp) write(ds, wopp.m_SpanDistrib.m_Ext);
            write(ds, pPOpp->m_Aeroelastic);
            write(ds, pPOpp->m_BodyBL);
            records.push_back(record);
        }
        nRecords = int(records.size());

        QByteArray payload;
        QDataStream ds(&payload, QIODevice::WriteOnly);
        setupStream(ds, ar);
        ds << qint32(records.size());
        for(QByteArray const &record : records) ds << record;
        return payload;
    }

    /** reads the records of a section; @returns false if the payload is corrupt */
    bool readRecords(QByteArray const &payload, QDataStream const &ar, std::vector<QByteArray> &records)
    {
        QDataStream ds(payload);
        setupStream(ds, ar);
        int n(0);
        if(!readCount(ds, int(sizeof(quint32)), n)) return false;
        records.resize(n);
        for(QByteArray &record : records) ds >> record;
        return ok(ds);
    }

    /** @returns the number of records skipped */
    int loadPolarSection(QByteArray const &payload, QDataStream const &ar, int &nLoaded, QString &log)
    {
        std::vector<QByteArray> records;
        if(!readRecords(payload, ar, records))
        {
            log += "      Warning: the polar options section is corrupt; the polars keep the default options\n";
            return 1;
        }

        int nSkipped = 0;
        for(int ir=0; ir<int(records.size()); ir++)
        {
            QDataStream ds(records.at(ir));
            setupStream(ds, ar);
            qint32 version(0);
            std::string planeName, polarName;
            ds >> version;
            read(ds, planeName);
            read(ds, polarName);
            if(!ok(ds) || version<1)
            {
                log += QString::asprintf("      Warning: polar options record %d is corrupt (record version %d); skipped\n", ir, version);
                nSkipped++;
                continue;
            }

            ViscExtOptions opts;
            QString error;
            if(!read(ds, opts, error))
            {
                log += QString("      Warning: the viscous extension options of the polar %1 / %2 are invalid (%3); the polar keeps the default options\n")
                        .arg(qstr(planeName), qstr(polarName), error);
                nSkipped++;
                continue;
            }

            PlanePolar *pPolar = findPolar(planeName, polarName);
            if(!pPolar)
            {
                log += QString("      Warning: the polar %1 / %2 of the viscous extension options was not loaded; options skipped\n")
                        .arg(qstr(planeName), qstr(polarName));
                nSkipped++;
                continue;
            }
            pPolar->setViscExt(opts);
            nLoaded++;
        }
        return nSkipped;
    }

    /** finds the loaded point of a stored record: the k-th point of its polar if its keys match, else the only point of the polar with these keys */
    PlaneOpp *findOpp(std::string const &planeName, std::string const &polarName, int k, double alpha, double ctrl, double beta, double QInf)
    {
        std::vector<PlaneOpp*> opps = polarOpps(planeName, polarName);
        auto matches = [&](PlaneOpp const *p)
        {
            return sameKey(alpha, p->alpha()) && sameKey(ctrl, p->ctrl()) && sameKey(beta, p->beta()) && sameKey(QInf, p->QInf());
        };
        if(k>=0 && k<int(opps.size()) && matches(opps.at(k))) return opps.at(k);

        PlaneOpp *pFound = nullptr;
        for(PlaneOpp *pPOpp : opps)
        {
            if(!matches(pPOpp)) continue;
            if(pFound) return nullptr; // not unique
            pFound = pPOpp;
        }
        return pFound;
    }

    /** @returns the number of records skipped */
    int loadOppSection(QByteArray const &payload, QDataStream const &ar, int &nLoaded, QString &log)
    {
        std::vector<QByteArray> records;
        if(!readRecords(payload, ar, records))
        {
            log += "      Warning: the operating point results section is corrupt; the extension results are not loaded\n";
            return 1;
        }

        int nSkipped = 0;
        for(int ir=0; ir<int(records.size()); ir++)
        {
            QDataStream ds(records.at(ir));
            setupStream(ds, ar);
            qint32 version(0), k(0);
            std::string planeName, polarName;
            double alpha(0), ctrl(0), beta(0), QInf(0);
            ds >> version;
            read(ds, planeName);
            read(ds, polarName);
            ds >> k >> alpha >> ctrl >> beta >> QInf;
            if(!ok(ds) || version<1)
            {
                log += QString::asprintf("      Warning: operating point record %d is corrupt (record version %d); skipped\n", ir, version);
                nSkipped++;
                continue;
            }
            QString const label = oppLabel(planeName, polarName, k, alpha, ctrl, beta, QInf);

            int nWings(0);
            bool bOk = readCount(ds, 1, nWings);
            std::vector<StripExt> exts(bOk ? nWings : 0);
            for(StripExt &ext : exts) bOk = bOk && read(ds, ext);
            AeroelasticResult aeroelastic;
            BodyBLResult bodybl;
            bOk = bOk && read(ds, aeroelastic) && read(ds, bodybl);
            if(!bOk)
            {
                log += "      Warning: the extension results of the " + label + " are corrupt; skipped\n";
                nSkipped++;
                continue;
            }

            PlaneOpp *pPOpp = findOpp(planeName, polarName, k, alpha, ctrl, beta, QInf);
            if(!pPOpp)
            {
                log += "      Warning: the " + label + " was not found among the loaded points; its extension results are skipped\n";
                nSkipped++;
                continue;
            }
            if(pPOpp->nWOpps()!=nWings)
            {
                log += QString("      Warning: the %1 has %2 wing results, the stored extension results have %3; skipped\n")
                        .arg(label).arg(pPOpp->nWOpps()).arg(nWings);
                nSkipped++;
                continue;
            }
            bool bSizes = true;
            for(int iw=0; iw<nWings; iw++)
            {
                StripExt const &ext = exts.at(iw);
                int nStrips = pPOpp->WOpp(iw).m_SpanDistrib.nStations();
                if(!ext.isEmpty() && !hasSize(ext, nStrips))
                {
                    log += QString("      Warning: the %1, wing %2: %3 strips, the stored extension results have %4; skipped\n")
                            .arg(label).arg(iw).arg(nStrips).arg(ext.size());
                    bSizes = false;
                    break;
                }
            }
            if(!bSizes)
            {
                nSkipped++;
                continue;
            }

            for(int iw=0; iw<nWings; iw++) pPOpp->WOpp(iw).m_SpanDistrib.m_Ext = exts.at(iw);
            pPOpp->m_Aeroelastic = aeroelastic;
            pPOpp->m_BodyBL = bodybl;
            nLoaded++;
        }
        return nSkipped;
    }
}


QByteArray fl5fork::magic()
{
    return QByteArray(s_Magic, s_MagicSize);
}


bool fl5fork::hasForkData(bool bWithOpps)
{
    for(PlanePolar const *pPolar : Objects3d::planePolars())
        if(pPolar && pPolar->viscExt()!=ViscExtOptions()) return true;
    if(bWithOpps)
    {
        for(PlaneOpp const *pPOpp : Objects3d::planeOpps())
            if(pPOpp && hasExtResults(pPOpp)) return true;
    }
    return false;
}


bool fl5fork::storeForkBlock(QDataStream &ar, bool bWithOpps, QString &log)
{
    if(!hasForkData(bWithOpps)) return true; // nothing to store: the file is that of upstream flow5

    int nPolars(0), nOpps(0);
    QByteArray const polars = polarSection(ar, nPolars);

    ar.writeRawData(s_Magic, s_MagicSize);
    ar << s_BlockVersion;
    ar << qint32(PolarOptionsSection) << polars;
    if(bWithOpps)
    {
        QByteArray const opps = oppSection(ar, nOpps);
        ar << qint32(OppResultsSection) << opps;
    }
    ar << qint32(EndSection);

    log += QString::asprintf("      Saving the viscous extension data: options of %d plane polar(s), results of %d operating point(s)\n", nPolars, nOpps);
    if(!ok(ar))
    {
        log += "      Error writing the viscous extension data\n";
        return false;
    }
    return true;
}


bool fl5fork::loadForkBlock(QDataStream &ar, QString &log)
{
    if(ar.atEnd()) return true; // a file of upstream flow5 or without extension data

    QByteArray tag(s_MagicSize, '\0');
    int nRead = ar.readRawData(tag.data(), s_MagicSize);
    if(nRead!=s_MagicSize || tag!=magic())
    {
        log += "      Warning: unknown trailing data at the end of the project file ignored\n";
        return false;
    }

    qint32 version(0);
    ar >> version;
    if(!ok(ar) || version<1)
    {
        log += "      Warning: the viscous extension data is corrupt; ignored\n";
        return false;
    }
    if(version>s_BlockVersion)
        log += QString::asprintf("      The viscous extension data is of a newer version (%d); reading the known parts\n", version);

    int nPolars(0), nOpps(0), nSkipped(0);
    bool bEnd = false;
    while(!bEnd)
    {
        qint32 id(-1);
        QByteArray payload;
        ar >> id;
        if(ok(ar) && id!=EndSection) ar >> payload;
        if(!ok(ar))
        {
            log += "      Warning: the viscous extension data is truncated; the remaining part is ignored\n";
            nSkipped++;
            break;
        }

        switch(id)
        {
            case EndSection:          bEnd = true;                                               break;
            case PolarOptionsSection: nSkipped += loadPolarSection(payload, ar, nPolars, log);   break;
            case OppResultsSection:   nSkipped += loadOppSection(payload, ar, nOpps, log);       break;
            default:
                log += QString::asprintf("      Unknown viscous extension data section %d skipped\n", id);
                break;
        }
    }

    log += QString::asprintf("      Viscous extension data: options of %d plane polar(s), results of %d operating point(s) loaded\n", nPolars, nOpps);
    if(nSkipped) log += QString::asprintf("      Warning: %d part(s) of the viscous extension data skipped\n", nSkipped);
    return nSkipped==0;
}
