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

#include <xmlpolarwriter.h>

#include <polar.h>
#include <objects_global.h>
#include <xml_globals.h>


XmlPolarWriter::XmlPolarWriter(QFile &XFile) : XflXmlWriter(XFile)
{
}


void XmlPolarWriter::writeXMLPolar(Polar *pPolar)
{
    if(!pPolar) return;

    QString strange;

    writeHeader();
    writeStartElement("Polar");
    {
        writeTextElement("Foil_Name",  QString::fromStdString(pPolar->foilName()));
        writeTextElement("Polar_Name", QString::fromStdString(pPolar->name()));
        writeTextElement("Type",       xml::polarType(pPolar->type()));
        switch(pPolar->BLMethod())
        {
            default:
            case BL::XFOIL:        writeTextElement("Method", "XFoil");        break;
        }

        // full precision: a fixed number of decimals changed the analysis when the file was read back
        writeTextElement("Fixed_Reynolds",           fullPrecision(pPolar->Reynolds()));
        writeTextElement("Fixed_AOA",                fullPrecision(pPolar->aoaSpec()));
        writeTextElement("Mach",                     fullPrecision(pPolar->Mach()));
        writeTextElement("ReType",                   QString("%1").arg(pPolar->ReType()));
        writeTextElement("MaType",                   QString("%1").arg(pPolar->MaType()));
        writeTextElement("NCrit",                    fullPrecision(pPolar->NCrit()));
        writeTextElement("Theta",                    fullPrecision(pPolar->TEFlapAngle()));
        writeTextElement("Forced_Top_Transition",    fullPrecision(pPolar->XTripTop()));
        writeTextElement("Forced_Bottom_Transition", fullPrecision(pPolar->XTripBot()));

    }
    writeEndElement();
    writeEndDocument();
}


void XmlPolarWriter::writeHeader()
{
    setAutoFormatting(true);

    writeStartDocument();
    writeDTD("<!DOCTYPE flow5>");
    writeStartElement("Foil_Polar");
    writeAttribute("version", "1.0");
}




