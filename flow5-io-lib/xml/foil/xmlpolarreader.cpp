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



#include <xmlpolarreader.h>

#include <polar.h>
#include <objects_global.h>
#include <xml_globals.h>


XmlPolarReader::XmlPolarReader(QFile &file, Polar *pPolar) : XflXmlReader(file)
{
    m_pPolar = pPolar;
}


bool XmlPolarReader::readXMLPolarFile()
{
    if (readNextStartElement())
    {
        if (name().toString().compare("Foil_Polar", Qt::CaseInsensitive)==0 && attributes().value("version").toString().compare("1.0", Qt::CaseInsensitive)==0)
        {
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if (name().toString().compare(QString("Polar"), Qt::CaseInsensitive)==0)
                {
                    readPolar(m_pPolar);
                }
                else
                    skipCurrentElement();
            }
        }
        else
        {
            raiseError("      The file is not an xfl polar version 1.0 file.");
            return true;
        }
    }
    return(hasError());
}


bool XmlPolarReader::readPolar(Polar *pPolar)
{
    double val = 0.0;
    int ival = 0;

    // setType() resets the Reynolds and Mach input types, so the type is applied first, whatever the order of the elements
    bool bType = false;
    xfl::enumPolarType type = xfl::T1POLAR;
    bool bReType = false, bMaType = false;
    int reType = 0, maType = 0;

    while(!atEnd() && !hasError() && readNextStartElement())
    {
        if (name().toString().compare(QString("polar_name"),Qt::CaseInsensitive) ==0)
        {
            pPolar->setName(readElementText().toStdString());
        }
        else if (name().toString().compare(QString("foil_name"),Qt::CaseInsensitive) ==0)
        {
            pPolar->setFoilName(readElementText().toStdString());
        }
        else if (name().toString().compare(QString("type"),Qt::CaseInsensitive) ==0)
        {
            QString tag = name().toString();
            bType = readPolarType(type);
            if(bType && type!=xfl::T1POLAR && type!=xfl::T2POLAR && type!=xfl::T3POLAR && type!=xfl::T4POLAR)
            {
                bType = false;
                raiseError(QString("Polar type \"%1\" in element <%2> is not a foil polar type; "
                                   "the accepted types are: FIXEDSPEEDPOLAR, FIXEDLIFTPOLAR, GLIDEPOLAR, FIXEDAOAPOLAR").arg(xml::polarType(type), tag));
            }
        }
        else if (name().toString().compare(QString("method"),Qt::CaseInsensitive) ==0)
        {
            QString method = readElementText();
            if     (method.compare("XFoil", Qt::CaseInsensitive)==0)        pPolar->setBLMethod(BL::XFOIL);
            else pPolar->setBLMethod(BL::XFOIL);
        }
        else if (name().compare(QString("Fixed_Reynolds"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPolar->setReynolds(val);
        }
        else if (name().compare(QString("Fixed_AOA"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPolar->setAoaSpec(val);
        }
        else if (name().compare(QString("Mach"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPolar->setMach(val);
        }
        else if (name().toString().compare(QString("Forced_Top_Transition"),Qt::CaseInsensitive) ==0)
        {
            if(readDouble(val)) pPolar->setXTripTop(val);
        }
        else if (name().toString().compare(QString("Forced_Bottom_Transition"),Qt::CaseInsensitive) ==0)
        {
            if(readDouble(val)) pPolar->setXTripBot(val);
        }
        else if (name().toString().compare(QString("ReType"),Qt::CaseInsensitive) ==0 ||
                 name().toString().compare(QString("Reynolds_Type"),Qt::CaseInsensitive) ==0) // legacy tag
        {
            if(readInt(ival)) {reType = ival; bReType = true;}
        }
        else if (name().toString().compare(QString("MaType"),Qt::CaseInsensitive) ==0 ||
                 name().toString().compare(QString("Mach_Type"),Qt::CaseInsensitive) ==0) // legacy tag
        {
            if(readInt(ival)) {maType = ival; bMaType = true;}
        }
        else if (name().toString().compare(QString("NCrit"),Qt::CaseInsensitive) ==0)
        {
            if(readDouble(val)) pPolar->setNCrit(val);
        }
        else if (name().toString().compare(QString("Theta"),Qt::CaseInsensitive) ==0)
        {
            if(readDouble(val)) pPolar->setTEFlapAngle(val);
        }
        else
            skipCurrentElement();
    }

    if(hasError()) return false;

    if(bType)   pPolar->setType(type);
    if(bReType) pPolar->setReType(reType);
    if(bMaType) pPolar->setMaType(maType);
    return true;
}
