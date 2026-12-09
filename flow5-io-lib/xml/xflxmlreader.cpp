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

#define _MATH_DEFINES_DEFINED


#include <QFileInfo>

#include <QDir>
#include <QRegularExpression>

#include <cmath>

#include <api/xflxmlreader.h>

#include <extradrag.h>
#include <foil.h>
#include <fusexfl.h>
#include <inertia.h>
#include <nurbssurface.h>
#include <objects2d.h>
#include <objects2d_globals.h>
#include <pointmass.h>
#include <polar3d.h>
#include <flow5-io.h>
#include <wingxfl.h>
#include <xml_globals.h>


XflXmlReader::XflXmlReader(QFile &file) : QXmlStreamReader()
{
    m_VMajor = 1;
    m_VMinor = 0;

    QFileInfo fi(file);
    m_FileName = fi.fileName();
    m_Path = fi.absolutePath();
    setDevice(&file);
}


XflXmlReader::~XflXmlReader()
{
}

bool XflXmlReader::parseNumber(QString const &tag, QString const &text, double &value)
{
    bool bOK = false;
    double v = text.toDouble(&bOK);
    if(!bOK || !std::isfinite(v))
    {
        raiseError(QString("Malformed number in element <%1>: \"%2\"").arg(tag, text));
        return false;
    }
    value = v;
    return true;
}


bool XflXmlReader::readDouble(double &value)
{
    QString tag = name().toString();
    QString text = readElementText().trimmed();
    if(text.isEmpty()) return false;
    return parseNumber(tag, text, value);
}


bool XflXmlReader::readInt(int &value)
{
    QString tag = name().toString();
    QString text = readElementText().trimmed();
    if(text.isEmpty()) return false;

    bool bOK = false;
    int v = text.toInt(&bOK);
    if(!bOK)
    {
        raiseError(QString("Malformed integer in element <%1>: \"%2\"").arg(tag, text));
        return false;
    }
    value = v;
    return true;
}


bool XflXmlReader::readDoubleList(std::vector<double> &list)
{
    QString tag = name().toString();
    list.clear();
    QStringList fields = readElementText().split(QRegularExpression("[\\s,]+"), Qt::SkipEmptyParts);
    for(QString const &field : fields)
    {
        double v = 0.0;
        if(!parseNumber(tag, field, v)) return false;
        list.push_back(v);
    }
    return true;
}


bool XflXmlReader::readPolarType(xfl::enumPolarType &type)
{
    QString text = readElementText();
    if(!xml::polarType(text, type))
    {
        raiseError(QString("Unknown polar type \"%1\"; the accepted types are: %2").arg(text.trimmed(), xml::polarTypeNames()));
        return false;
    }
    return true;
}


bool XflXmlReader::readTheStyle(LineStyle &theStyle)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if      (name().compare(QString("Width"), Qt::CaseInsensitive)==0)
        {
            theStyle.m_Width = 1;
            bool bOk = false;
            int w = readElementText().trimmed().toInt(&bOk);
            if(bOk) theStyle.m_Width = w;
        }
        else if (name().compare(QString("Stipple"), Qt::CaseInsensitive)==0)
        {
            theStyle.m_Stipple = Line::SOLID; // the default

            QString stipple = readElementText().trimmed();
            if     (stipple.compare("SOLID",      Qt::CaseInsensitive)==0) theStyle.m_Stipple = Line::SOLID;
            else if(stipple.compare("DASH",       Qt::CaseInsensitive)==0) theStyle.m_Stipple = Line::DASH;
            else if(stipple.compare("DOT",        Qt::CaseInsensitive)==0) theStyle.m_Stipple = Line::DOT;
            else if(stipple.compare("DASHDOT",    Qt::CaseInsensitive)==0) theStyle.m_Stipple = Line::DASHDOT;
            else if(stipple.compare("DASHDOTDOT", Qt::CaseInsensitive)==0) theStyle.m_Stipple = Line::DASHDOTDOT;
            else if(stipple.compare("NOLINE",     Qt::CaseInsensitive)==0) theStyle.m_Stipple = Line::NOLINE;
        }
        else if (name().compare(QString("PointStyle"), Qt::CaseInsensitive)==0)
        {
            theStyle.m_Symbol = Line::NOSYMBOL;

            QString ptstyle = readElementText().trimmed();
            if     (ptstyle.compare("NOSYMBOL",           Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::NOSYMBOL;
            else if(ptstyle.compare("LITTLECIRCLE",       Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::SMALLCIRCLE;
            else if(ptstyle.compare("BIGCIRCLE",          Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::BIGCIRCLE;
            else if(ptstyle.compare("LITTLESQUARE",       Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::SMALLSQUARE;
            else if(ptstyle.compare("BIGSQUARE",          Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::BIGSQUARE;
            else if(ptstyle.compare("TRIANGLE",           Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::TRIANGLE;
            else if(ptstyle.compare("TRIANGLE_INV",       Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::TRIANGLE_INV;
            else if(ptstyle.compare("LITTLECROSS",        Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::SMALLCROSS;
            else if(ptstyle.compare("BIGCROSS",           Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::BIGCROSS;
            else if(ptstyle.compare("LITTLECIRCLEFILLED", Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::SMALLCIRCLE_FILLED;
            else if(ptstyle.compare("BIGCIRCLEFILLED",    Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::BIGCIRCLE_FILLED;
            else if(ptstyle.compare("LITTLESQUAREFILLED", Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::SMALLSQUARE_FILLED;
            else if(ptstyle.compare("BIGSQUAREFILLED",    Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::BIGSQUARE_FILLED;
            else if(ptstyle.compare("TRIANGLEFILLED",     Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::TRIANGLE_FILLED;
            else if(ptstyle.compare("TRIANGLEFILLED_INV", Qt::CaseInsensitive)==0) theStyle.m_Symbol = Line::TRIANGLE_INV_FILLED;
        }
        else if (name().compare(QString("Color"), Qt::CaseInsensitive)==0) readColor(theStyle.m_Color);
        else skipCurrentElement();
    }
    return !hasError();
}


bool XflXmlReader::readColor(fl5Color &color)
{
    color.setRgba(0,0,0,255);
    int value = 0;
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if      (name().compare(QString("red"),   Qt::CaseInsensitive)==0)  {if(readInt(value)) color.setRed(value);}
        else if (name().compare(QString("green"), Qt::CaseInsensitive)==0)  {if(readInt(value)) color.setGreen(value);}
        else if (name().compare(QString("blue"),  Qt::CaseInsensitive)==0)  {if(readInt(value)) color.setBlue(value);}
        else if (name().compare(QString("alpha"), Qt::CaseInsensitive)==0)  {if(readInt(value)) color.setAlpha(value);}
        else skipCurrentElement();
    }
    return !hasError();
}


bool XflXmlReader::readPointMass(PointMass &pm, double massUnit, double lengthUnit)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if      (name().compare(QString("tag"), Qt::CaseInsensitive)==0)  pm.setTag(readElementText().trimmed().toStdString());
        else if (name().compare(QString("mass"), Qt::CaseInsensitive)==0) pm.setMass(readElementText().trimmed().toDouble()*massUnit);
        else if (name().compare(QString("coordinates"), Qt::CaseInsensitive)==0)
        {
            QStringList coordList = readElementText().simplified().split(",");
            if(coordList.length()>=3)
            {
                pm.setXPosition(coordList.at(0).toDouble()*lengthUnit);
                pm.setYPosition(coordList.at(1).toDouble()*lengthUnit);
                pm.setZPosition(coordList.at(2).toDouble()*lengthUnit);
            }
        }
        else skipCurrentElement();
    }
    return !hasError();
}


bool XflXmlReader::readNurbs(NURBSSurface &nurbs, std::vector<int> &xpanels, double lengthUnit)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if      (name().compare(QString("u_degree"),           Qt::CaseInsensitive)==0) nurbs.setuDegree(readElementText().toInt());
        else if (name().compare(QString("v_degree"),           Qt::CaseInsensitive)==0) nurbs.setvDegree(readElementText().toInt());
        else if (name().compare(QString("uAxis"),              Qt::CaseInsensitive)==0) nurbs.setUAxis(readElementText().toInt());
        else if (name().compare(QString("vAxis"),              Qt::CaseInsensitive)==0) nurbs.setVAxis(readElementText().toInt());
        else if (name().compare(QString("uEdgeWeight"),        Qt::CaseInsensitive)==0) nurbs.setuEdgeWeight(readElementText().toDouble());
        else if (name().compare(QString("vEdgeWeight"),        Qt::CaseInsensitive)==0) nurbs.setvEdgeWeight(readElementText().toDouble());
        else if (name().compare(QString("Bunch_amplitude"),    Qt::CaseInsensitive)==0) nurbs.setBunchAmplitude(readElementText().toDouble());
        else if (name().compare(QString("Bunch_distribution"), Qt::CaseInsensitive)==0) nurbs.setBunchDistribution(readElementText().toDouble());
        else if (name().compare(QString("Frame"),              Qt::CaseInsensitive)==0)
        {
            Frame &frame = nurbs.appendNewFrame();
            frame.clearCtrlPoints();
            xpanels.push_back(1);
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if (name().compare(QString("Angle"), Qt::CaseInsensitive)==0)
                {
                    frame.setAngle(readElementText().toDouble());
                }
                else if (name().compare(QString("x_panels"), Qt::CaseInsensitive)==0)
                {
                    xpanels.back() = readElementText().toInt();
                }
                else if (name().compare(QString("Position"), Qt::CaseInsensitive)==0)
                {
                    QStringList coordList = readElementText().simplified().split(",");
                    if(coordList.length()>=3)
                    {
                        double x = coordList.at(0).toDouble()*lengthUnit;
                        double y = coordList.at(1).toDouble()*lengthUnit;
                        double z = coordList.at(2).toDouble()*lengthUnit;
                        frame.setPosition(Vector3d(x,y,z));
                    }
                }
                else if (name().compare(QString("point"), Qt::CaseInsensitive)==0)
                {
                    Vector3d ctrlPt;
                    QStringList coordList = readElementText().simplified().split(",");
                    if(coordList.length()>=3)
                    {
                        ctrlPt.x = coordList.at(0).toDouble()*lengthUnit;
                        ctrlPt.y = coordList.at(1).toDouble()*lengthUnit;
                        ctrlPt.z = coordList.at(2).toDouble()*lengthUnit;
                        frame.appendPoint(ctrlPt);
                    }
                }
            }
        }
        else
            skipCurrentElement();
    }
    return !hasError();
}


bool XflXmlReader::readFluidData(double &viscosity, double &density)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Viscosity"), Qt::CaseInsensitive)==0)
        {
            readDouble(viscosity);
        }
        else if (name().compare(QString("Density"), Qt::CaseInsensitive)==0)
        {
            readDouble(density);
        }
        else
            skipCurrentElement();
    }
    return !hasError();
}


void XflXmlReader::readInertia(Inertia &inertia, double lengthunit, double massunit, double inertiaunit)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Mass"), Qt::CaseInsensitive)==0)
        {
            inertia.setStructuralMass(readElementText().toDouble()*massunit);
        }
        else if (name().compare(QString("CoG"), Qt::CaseInsensitive)==0)
        {
            QStringList coordList = readElementText().simplified().split(",");
            if(coordList.length()>=3)
            {
                double x = coordList.at(0).toDouble()*lengthunit;
                double z = coordList.at(2).toDouble()*lengthunit;
                inertia.setCoG_s(x,0.0,z);
            }
        }
        else if (name().compare(QString("CoG_Ixx"), Qt::CaseInsensitive)==0)
        {
            inertia.setIxx_s(readElementText().toDouble()*inertiaunit);
        }
        else if (name().compare(QString("CoG_Iyy"), Qt::CaseInsensitive)==0)
        {
            inertia.setIyy_s(readElementText().toDouble()*inertiaunit);
        }
        else if (name().compare(QString("CoG_Izz"), Qt::CaseInsensitive)==0)
        {
            inertia.setIzz_s(readElementText().toDouble()*inertiaunit);
        }
        else if (name().compare(QString("CoG_Izz"), Qt::CaseInsensitive)==0)
        {
            inertia.setIxz_s(readElementText().toDouble()*inertiaunit);
        }
        else if (name().compare(QString("Point_Mass"), Qt::CaseInsensitive)==0)
        {
            PointMass pm;
            readPointMass(pm, massunit, lengthunit);
            inertia.appendPointMass(pm);
        }
        else
            skipCurrentElement();
    }
}


bool XflXmlReader::readExtraDrag(std::vector<ExtraDrag> &extra, double areaunit)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Drag"), Qt::CaseInsensitive)==0)
        {
            QString tag = name().toString();
            QString text = readElementText();
            // "tag, area, coef"; the tag itself may contain commas, so the number fields are counted from the end
            QStringList fields = text.split(",");
            if(fields.size()<3)
            {
                raiseError(QString("Malformed element <%1>: expected \"tag, area, coef\", found \"%2\"").arg(tag, text));
                return false;
            }
            double area=0.0, coef=0.0;
            if(!parseNumber(tag, fields.at(fields.size()-2).trimmed(), area)) return false;
            if(!parseNumber(tag, fields.at(fields.size()-1).trimmed(), coef)) return false;
            fields.removeLast();
            fields.removeLast();

            ExtraDrag xd;
            xd.setTag(fields.join(",").trimmed().toStdString());
            xd.setArea(area * areaunit);
            xd.setCoef(coef);
            extra.push_back(xd);
        }
        else
            skipCurrentElement();
    }
    return !hasError();
}


bool XflXmlReader::readUnits(double &lengthunit, double &massunit, double &velocityunit, double &areaunit, double &inertiaunit)
{
    // changed tags in v7.50, kept legacy ones active
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("length_unit_to_meter"),      Qt::CaseInsensitive)==0)
        {
            readDouble(lengthunit);
        }
        else if (name().compare(QString("meter_to_length_unit"), Qt::CaseInsensitive)==0) // changed tag in v7.50
        {
            readDouble(lengthunit);
        }
        else if (name().compare(QString("mass_unit_to_kg"),      Qt::CaseInsensitive)==0)
        {
            readDouble(massunit);
        }
        else if (name().compare(QString("kg_to_mass_unit"),      Qt::CaseInsensitive)==0) // changed tag in v7.50
        {
            readDouble(massunit);
        }
        else if (name().compare(QString("speed_unit_to_ms"),      Qt::CaseInsensitive)==0)
        {
            readDouble(velocityunit);
        }
        else if (name().compare(QString("ms_to_speed_unit"),      Qt::CaseInsensitive)==0) // changed tag in v7.50
        {
            readDouble(velocityunit);
        }
        else if (name().compare(QString("area_unit_to_m2"),       Qt::CaseInsensitive)==0)
        {
            readDouble(areaunit);
        }
        else if (name().compare(QString("m2_to_area_unit"),       Qt::CaseInsensitive)==0) // changed tag in v7.50
        {
            readDouble(areaunit);
        }
        else if (name().compare(QString("inertia_unit_to_kgm2"),  Qt::CaseInsensitive)==0)
        {
            readDouble(inertiaunit);
        }
        else if (name().compare(QString("kgm2_to_inertia_unit"),  Qt::CaseInsensitive)==0) // changed tag in v7.50
        {
            readDouble(inertiaunit);
        }
       else
            skipCurrentElement();
    }
    return !hasError();
}


bool XflXmlReader::readWakeData(Polar3d &polar3d)
{
    double val = 0.0;
    int ival = 0;
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("FlatPanelWake"),                    Qt::CaseInsensitive)==0)
        {
            polar3d.setVortonWake(!xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("NX"),                          Qt::CaseInsensitive)==0)
        {
            if(readInt(ival)) polar3d.setNXWakePanel4(ival);
        }
        else if (name().compare(QString("ProgressionFactor"),           Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) polar3d.setWakePanelFactor(val);
        }
        else if (name().compare(QString("LengthFactor"),                Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) polar3d.setTotalWakeLengthFactor(val);
        }
        else if (name().compare(QString("VPW_BufferWakeLength"),        Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) polar3d.setBufferWakeFactor(val);
        }
        else if (name().compare(QString("VPW_FirstStep"),               Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) polar3d.setVortonL0(val);
        }
/*        else if (name().compare(QString("VPW_GeomFactor"),              Qt::CaseInsensitive)==0)
        {
            polar3d.setVortonXFactor(readElementText().toDouble());
        }*/
        else if (name().compare(QString("VPW_MaxLength"),               Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) polar3d.setVPWMaxLength(val);
        }
        else if (name().compare(QString("Vorton_Core_Size"),            Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) polar3d.setVortonCoreSize(val);
        }
        else if (name().compare(QString("VPW_Iterations"),              Qt::CaseInsensitive)==0)
        {
            if(readInt(ival)) polar3d.setVPWIterations(ival);
        }
        else
             skipCurrentElement();
    }
    return !hasError();

}


bool XflXmlReader::readFuseXfl(FuseXfl *pFuseXfl, double lengthUnit, double massUnit)
{
    pFuseXfl->nurbs().clearFrames();
    pFuseXfl->clearXPanels();
    pFuseXfl->clearHPanels();

    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().toString().compare(QString("name"),Qt::CaseInsensitive) ==0)
        {
            pFuseXfl->setName(readElementText().trimmed().toStdString());
        }
        else if (name().toString().compare(QString("color"), Qt::CaseInsensitive)==0)
        {
            fl5Color clr;
            readColor(clr);
            pFuseXfl->setColor(clr);
        }
        else if (name().toString().compare(QString("description"), Qt::CaseInsensitive)==0)
        {
            pFuseXfl->setDescription(readElementText().trimmed().toStdString());
        }
        else if (name().compare(QString("AutoInertia"), Qt::CaseInsensitive)==0)
        {
            pFuseXfl->setAutoInertia(readElementText().trimmed().compare(QString("true"), Qt::CaseInsensitive)==0);
        }
        else if (name().compare(QString("Inertia"), Qt::CaseInsensitive)==0)
        {
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if (name().compare(QString("volume_mass"), Qt::CaseInsensitive)==0)
                {
                    pFuseXfl->setStructuralMass(readElementText().toDouble());
                }
                else if (name().compare(QString("point_mass"), Qt::CaseInsensitive)==0)
                {
                    pFuseXfl->appendPointMass({});
                    readPointMass(pFuseXfl->inertia().lastPointMass(), massUnit, lengthUnit);
                }
                else
                    skipCurrentElement();
            }
        }
        else if (name().compare(QString("position"), Qt::CaseInsensitive)==0)
        {
            QStringList coordList = readElementText().simplified().split(",");
            if(coordList.length()>=3)
            {
                Vector3d position;
                position.x = coordList.at(0).toDouble()*lengthUnit;
                position.y = coordList.at(1).toDouble()*lengthUnit;
                position.z = coordList.at(2).toDouble()*lengthUnit;
                pFuseXfl->setPosition(position);
            }
        }
        else if (name().compare(QString("type"), Qt::CaseInsensitive)==0)
        {
            if(readElementText().trimmed().compare(QString("NURBS"), Qt::CaseInsensitive)==0) pFuseXfl->setFuseType(Fuse::NURBS);
            else                                                                              pFuseXfl->setFuseType(Fuse::FlatFace);
        }
        else if (name().compare(QString("x_panels"), Qt::CaseInsensitive)==0)
            pFuseXfl->setNxNurbsPanels(readElementText().toInt());
        else if (name().compare(QString("hoop_panels"), Qt::CaseInsensitive)==0)
            pFuseXfl->setNhNurbsPanels(readElementText().toInt());
        else if (name().compare(QString("Panel_Stripes"), Qt::CaseInsensitive)==0)
        {
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if (name().toString().contains("stripe", Qt::CaseInsensitive))
                {
                    pFuseXfl->appendHPanel(readElementText().trimmed().toInt());
                }
            }
        }
        else if (name().compare(QString("NURBS"), Qt::CaseInsensitive)==0)
        {
            std::vector<int> xPanels;
            readNurbs(pFuseXfl->nurbs(), xPanels, lengthUnit);
            pFuseXfl->setXPanels(xPanels);
        }
    }

    if(pFuseXfl->isSplineType())
    {
        pFuseXfl->resizeHPanels(pFuseXfl->sideLineCount());
        pFuseXfl->resizeXPanels(pFuseXfl->frameCount());

        pFuseXfl->setPanelPos();
    }
    else if(pFuseXfl->isFlatFaceType())
    {
        // clean up potential errors from redundant and missing fields.
        while(pFuseXfl->nxPanels()<pFuseXfl->frameCount())
        {
            pFuseXfl->appendXPanel(1);
        }
        while(pFuseXfl->nhPanels()<pFuseXfl->sideLineCount())
        {
            pFuseXfl->appendHPanel(1);
        }

        // clean potential excess
        pFuseXfl->resizeXPanels(pFuseXfl->frameCount());
        pFuseXfl->resizeHPanels(pFuseXfl->sideLineCount());
    }

    return !hasError();
}


bool XflXmlReader::readWing(WingXfl *pWing, Vector3d &WingLE, double &Rx, double &Ry, double lengthUnit, double massUnit, double inertiaUnit)
{
    pWing->setWingType(xfl::OtherWing);
    pWing->clearSections();

    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("name"),                 Qt::CaseInsensitive)==0)
        {
            pWing->setName(readElementText().trimmed().toStdString());
        }
        else if (name().compare(QString("type"),           Qt::CaseInsensitive)==0)
        {
            pWing->setWingType(xml::wingType(readElementText()));
            /** @todo improve */
            /**                        if(pWing->wingType()==xfl::Elevator)        pPlane->hasElevator() = true;
            else if(pWing->wingType()==WingXfl::SECONDWING) pPlane->hasSecondWing() = true;
            else if(pWing->wingType()==xfl::Fin)        pPlane->hasFin() = true;*/
        }
        else if (name().compare(QString("color"),           Qt::CaseInsensitive)==0)
        {
            fl5Color clr;
            readColor(clr);
            pWing->setColor(clr);
        }
        else if (name().compare(QString("description"),     Qt::CaseInsensitive)==0)
        {
            pWing->setDescription(readElementText().trimmed().toStdString());
        }
        else if (name().compare(QString("position"),        Qt::CaseInsensitive)==0)
        {
            QStringList coordList = readElementText().simplified().split(",");
            if(coordList.length()>=3)
            {
                WingLE.x = coordList.at(0).toDouble()*lengthUnit;
                WingLE.y = coordList.at(1).toDouble()*lengthUnit;
                WingLE.z = coordList.at(2).toDouble()*lengthUnit;
            }
        }
        else if (name().compare(QString("Tip_Strips"), Qt::CaseInsensitive)==0)
        {
            pWing->setNTipStrips(readElementText().trimmed().toInt());
        }
        else if (name().compare(QString("Rx_angle"), Qt::CaseInsensitive)==0)
        {
            Rx = readElementText().trimmed().toDouble();
        }
        else if (name().compare(QString("Ry_angle"),Qt::CaseInsensitive)==0)
        {
            Ry = readElementText().trimmed().toDouble();
        }
        else if (name().compare(QString("symmetric"), Qt::CaseInsensitive)==0)
        {
            pWing->setSymmetric(readElementText().trimmed().compare(QString("true"), Qt::CaseInsensitive)==0);
        }
        else if (name().compare(QString("Two_Sided"), Qt::CaseInsensitive)==0)
        {
            pWing->setTwoSided(readElementText().trimmed().compare(QString("true"), Qt::CaseInsensitive)==0);
        }
        else if (name().compare(QString("Closed_Inner_Side"), Qt::CaseInsensitive)==0)
        {
            pWing->setClosedInnerSide(readElementText().trimmed().compare(QString("true"), Qt::CaseInsensitive)==0);
        }
        else if (name().compare(QString("AutoInertia"), Qt::CaseInsensitive)==0)
        {
            pWing->setAutoInertia(readElementText().trimmed().compare(QString("true"), Qt::CaseInsensitive)==0);
        }
        else if (name().compare(QString("Inertia"), Qt::CaseInsensitive)==0)
        {
            readInertia(pWing->inertia(), lengthUnit, massUnit, inertiaUnit);
        }
        else if (name().compare(QString("Sections"), Qt::CaseInsensitive)==0)
        {
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if (name().compare(QString("Section"), Qt::CaseInsensitive)==0)
                {
                    pWing->appendSection({});
                    WingSection*pWingSec = &pWing->tipSection();
                    while(!atEnd() && !hasError() && readNextStartElement() )
                    {
                        if (name().compare(QString("x_number_of_panels"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_NXPanels = readElementText().trimmed().toInt();
                        }
                        else if (name().compare(QString("y_number_of_panels"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_NYPanels = readElementText().trimmed().toInt();
                        }
                        else if (name().compare(QString("x_panel_distribution"), Qt::CaseInsensitive)==0)
                        {
                            QString strPanelDist = readElementText().trimmed();
                            pWingSec->m_XPanelDist = xfl::distributionType(strPanelDist.toStdString());
                        }
                        else if (name().compare(QString("y_panel_distribution"), Qt::CaseInsensitive)==0)
                        {
                            QString strPanelDist = readElementText().trimmed();
                            pWingSec->m_YPanelDist = xfl::distributionType(strPanelDist.toStdString());
                        }
                        else if (name().compare(QString("Chord"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_Chord = readElementText().trimmed().toDouble()*lengthUnit;
                        }
                        else if (name().compare(QString("y_position"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_YPosition = readElementText().toDouble()*lengthUnit;
                        }
                        else if (name().compare(QString("xOffset"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_Offset = readElementText().trimmed().toDouble()*lengthUnit;
                        }
                        else if (name().compare(QString("Dihedral"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_Dihedral = readElementText().trimmed().toDouble();
                        }
                        else if (name().compare(QString("Twist"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_Twist = readElementText().trimmed().toDouble();
                        }
                        else if (name().compare(QString("Left_Side_FoilName"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_LeftFoilName = readElementText().trimmed().toStdString();
                        }
                        else if (name().compare(QString("Left_Side_Foil_File"), Qt::CaseInsensitive)==0)
                        {
                            QString filename = m_Path + QDir::separator() + readElementText().trimmed();

                            QFileInfo fi(filename);
                            if (fi.exists() && fi.isReadable())
                            {
                                Foil *pFoil = new Foil();
                                int iLineError(0);

                                if(foil::readFoilFile(filename.toStdString(), pFoil, iLineError))
                                {
                                    pWingSec->m_LeftFoilName = pFoil->name();
                                    Objects2d::insertThisFoil(pFoil);
                                }
                                else
                                {
                                    delete pFoil;
                                    pWingSec->m_LeftFoilName = readElementText().trimmed().toStdString();
                                }

                            }
                        }
                        else if (name().compare(QString("Right_Side_FoilName"), Qt::CaseInsensitive)==0)
                        {
                            pWingSec->m_RightFoilName = readElementText().trimmed().toStdString();
                        }
                        else if (name().compare(QString("Right_Side_Foil_File"), Qt::CaseInsensitive)==0)
                        {
                            QString filename = m_Path + QDir::separator() + readElementText().trimmed();

                            QFileInfo fi(filename);
                            if (fi.exists() && fi.isReadable())
                            {
                                int iLineError(0);

                                Foil *pFoil = new Foil();
                                if(foil::readFoilFile(filename.toStdString(), pFoil, iLineError))
                                {
                                    pWingSec->m_RightFoilName = pFoil->name();
                                    Objects2d::insertThisFoil(pFoil);
                                }
                                else
                                {
                                    delete pFoil;
                                    pWingSec->m_RightFoilName =readElementText().trimmed().toStdString();
                                }

                            }
                        }
                        else
                            skipCurrentElement();
                    }
                }
                else
                    skipCurrentElement();
            }
        }
        else
        {
            skipCurrentElement();
        }
    }

    return !hasError();
}

