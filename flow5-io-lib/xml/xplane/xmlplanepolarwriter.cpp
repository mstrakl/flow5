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



#include <xmlplanepolarwriter.h>


#include <objects3d.h>
#include <objects_global.h>
#include <planexfl.h>
#include <node2d.h>
#include <planepolar.h>
#include <units.h>
#include <viscext.h>
#include <propjson.h>
#include <elasticio.h>
#include <xml_globals.h>


XmlPlanePolarWriter::XmlPlanePolarWriter(QFile &XFile) : XflXmlWriter(XFile)
{
}


void XmlPlanePolarWriter::writeHeader()
{
}


void XmlPlanePolarWriter::writeXMLWPolar(const PlanePolar *pPlPolar)
{
    if(!pPlPolar) return;

    setAutoFormatting(true);

    writeStartDocument();
    {
        //    writeHeader();
        writeDTD("<!DOCTYPE flow5>");
        writeStartElement("xflPlanePolar");
        {
            writeAttribute("version", "1.0");
            writeComment("For convenience, all field names are case-insensitive, as an exception to the standard xml specification");
            writeComment("Where applicable, default values will be used for all undefined fields");
            writeUnits();
            writeWPolarData(pPlPolar);
        }
        writeEndElement();
    }
    writeEndDocument();
}


void XmlPlanePolarWriter::writeWPolarData(PlanePolar const *pPlPolar)
{
//    Plane const *pPlane = Objects3d::plane(pWPolar->planeName());
//    PlaneXfl const *pPlaneXfl = dynamic_cast<PlaneXfl const*>(pPlane);

    QString strange;

    // "min max" of a control range, at full precision
    auto rangeText = [](double min, double max) {return fullPrecision(min) + " " + fullPrecision(max);};

    writeStartElement("Polar");
    {
        writeTextElement("Polar_Name", QString::fromStdString(pPlPolar->name()));

        writeComment("For scripts and batch analyses: if the plane's name is left blank, the analysis will be associated to all available planes");
        writeTextElement("Plane_Name", QString::fromStdString(pPlPolar->planeName()));

        writeTheStyle(pPlPolar->theStyle());
        writeComment("Available analysis types are: FIXEDSPEEDPOLAR, FIXEDLIFTPOLAR, GLIDEPOLAR, FIXEDAOAPOLAR, BETAPOLAR, CONTROLPOLAR, STABILITYPOLAR, T8POLAR");
        writeTextElement("Type",                 xml::polarType(pPlPolar->type()));
        writeComment("Available methods are: LLT, VLM1, VLM2, QUADS, TRIUNIFORM, TRILINEAR");
        writeTextElement("Method",               xml::analysisMethod(pPlPolar->analysisMethod()));
        writeTextElement("Include_Fuse_Moments", pPlPolar->bFuseMi()            ? "true" : "false");
        writeTextElement("Include_WingTip_Moments", pPlPolar->bWingTipMi()      ? "true" : "false");
        writeTextElement("Thin_Surfaces",        pPlPolar->bThinSurfaces()      ? "true" : "false");
        writeTextElement("Ground_Effect",        pPlPolar->bGroundEffect()      ? "true" : "false");
        writeTextElement("Free_Surface",         pPlPolar->bFreeSurfaceEffect() ? "true" : "false");
        writeTextElement("Ground_Height",        fullPrecision(pPlPolar->groundHeight()*Units::mtoUnit()));
        writeTextElement("Trefftz_Plane",        pPlPolar->bTrefftz()           ? "true" : "false");
        writeTextElement("Ignore_Body_Panels",   pPlPolar->bIgnoreBodyPanels()  ? "true" : "false");
        writeComment("Available boundary conditions are: DIRICHLET, NEUMANN");
        writeTextElement("Boundary_Condition",   xml::boundaryCondition(pPlPolar->boundaryCondition()));

        writeWakeData(*pPlPolar);

        writeStartElement("Reference_Dimensions");
        {
            writeComment    ("Available options are PLANFORM, PROJECTED, CUSTOM");
            writeTextElement("Reference_Dimensions",    xml::referenceDimension(pPlPolar->referenceDim()));
            writeComment("The following fields are required only if dimensions are set to CUSTOM");
            writeTextElement("Reference_Area",          fullPrecision(pPlPolar->referenceArea()*Units::m2toUnit()));
            writeTextElement("Reference_Span_Length",   fullPrecision(pPlPolar->referenceSpanLength()*Units::mtoUnit()));
            writeTextElement("Reference_Chord_Length",  fullPrecision(pPlPolar->referenceChordLength()*Units::mtoUnit()));
            writeTextElement("Include_Other_Wing_Area", pPlPolar->bIncludeOtherWingAreas() ? "true" : "false");
        }
        writeEndElement();

        writeFluidProperties(pPlPolar->viscosity(), pPlPolar->density());

        writeStartElement("Viscous_Analysis");
        {
            writeTextElement("Is_Viscous_Analysis", pPlPolar->isViscous()?        "true" : "false");
            writeTextElement("XFoil_OnTheFly",    pPlPolar->isViscOnTheFly()?     "true" : "false");
            writeComment("Set the field From_CL to true if the viscous properties are interpolated using the local lift coefficient, i.e. the xflr5 method; "
                         "and to false if they are interpolated from the local apparent angle, e.g. the case of control polars and the viscous loop.");
            writeTextElement("From_CL",             pPlPolar->isViscFromCl() ?       "true" : "false");
            writeTextElement("NCrit",   fullPrecision(pPlPolar->NCrit()));
            writeTextElement("XTrTop",  fullPrecision(pPlPolar->XTrTop()));
            writeTextElement("XTrBot",  fullPrecision(pPlPolar->XTrBot()));
            writeTextElement("TransAtHinge", pPlPolar->bTransAtHinge() ? "true" : "false");
            writeTextElement("Viscous_Loop", pPlPolar->bViscousLoop() ? "true" : "false");
        }
        writeEndElement();

        // Axis fork: the viscous extension options; written only if they differ from the defaults, so that plain polars are unchanged
        if(pPlPolar->viscExt()!=ViscExtOptions())
        {
            ViscExtOptions const &ext = pPlPolar->viscExt();
            writeStartElement("Viscous_Extensions");
            {
                writeComment("Axis fork: viscous extension options as key=value pairs; the propellers and the elastic model are JSON text");
                writeTextElement("Options", QString::fromStdString(ext.toString()));
                if(!ext.m_Props.empty()) writeTextElement("Propellers", QString::fromUtf8(propjson::toJson(ext.m_Props)));
                if(!ext.m_Elastic.isEmpty()) writeTextElement("Elastic_Model", QString::fromUtf8(io::elasticModelToJson(ext.m_Elastic)));
            }
            writeEndElement();
        }

        writeStartElement("Fuselage_Drag");
        {
            writeTextElement("Friction_Drag", pPlPolar->hasFuseDrag()? "true" : "false");
            writeComment("Set the field Friction_drag_method to either KARMAN-SCHOENHERR, PRANDTL-SCHLICHTING or MANUAL; "
                         "Custom_Cf is the friction coefficient used with the MANUAL method");
            switch(pPlPolar->fuseDragMethod())
            {
                case PlanePolar::KARMANSCHOENHERR:  writeTextElement("Friction_Drag_Method", "Karman-Schoenherr");  break;
                case PlanePolar::PRANDTLSCHLICHTING:writeTextElement("Friction_Drag_Method", "Prandtl-Schlichting");break;
                case PlanePolar::MANUALFUSECF:      writeTextElement("Friction_Drag_Method", "Manual");             break;
            }
            writeTextElement("Custom_Cf", fullPrecision(pPlPolar->customFuseCf()));
        }
        writeEndElement();

        if(pPlPolar->extraDragCount()>0) writeExtraDrag(pPlPolar->extraDragList());

        writeStartElement("AVL_Drag");
        {
            writeComment("Parabolic drag polar defined by control points: each Point is listed as CD, CL");
            writeTextElement("Active", pPlPolar->bAVLDrag() ? "true" : "false");
            for(int ip=0; ip<pPlPolar->AVLSpline().ctrlPointCount(); ip++)
            {
                Node2d const &pt = pPlPolar->AVLSpline().controlPoint(ip);
                writeTextElement("Point", fullPrecision(pt.x) + ", " + fullPrecision(pt.y));
            }
        }
        writeEndElement();

        writeTextElement("Use_plane_inertia",  pPlPolar->bAutoInertia() ? "true" : "false");

        writeComment("The inertia fields are used only if Use_plane_inertia is set to false");
        writeWPolarInertia(pPlPolar);

        // the specified operating point; written for all the types, since they are all part of the analysis definition
        writeTextElement("Fixed_Velocity",     fullPrecision(pPlPolar->velocity()*Units::mstoUnit()));
        writeTextElement("Fixed_AOA",          fullPrecision(pPlPolar->alphaSpec()));
        writeTextElement("Fixed_Beta",         fullPrecision(pPlPolar->betaSpec()));
        writeTextElement("Fixed_Phi",          fullPrecision(pPlPolar->phi()));

        writeStartElement("T7_Options");
        {
            writeTextElement("Alpha_Dot_Derivatives", pPlPolar->bAlphaDotDerivatives() ? "true" : "false");
            writeComment("Available downwash methods are: PANEL, DATCOM");
            writeTextElement("Downwash_Method",       pPlPolar->downwashMethod()==PlanePolar::DATCOMDOWNWASH ? "DATCOM" : "PANEL");
            writeTextElement("Regularized_Wake",      pPlPolar->bRegularizedWake() ? "true" : "false");
        }
        writeEndElement();

        {
            if(pPlPolar->nAVLCtrls()>0)
            {
                writeStartElement("AVL_controls");
                {
                    strange = QString("For each AVL-type control, specify the name and the list of gains separatetd by spaces;"
                                      "the gain values should be listed in the same order as they appear in the GUI's editor. "
                                      "The optional attribute effectiveness of a Control multiplies its control derivatives; the default is 1");
                    writeComment(strange);
                    for(int ie=0; ie<pPlPolar->nAVLCtrls(); ie++)
                    {
                        AngleControl const &ctrl = pPlPolar->AVLCtrl(ie);
                        writeStartElement("Control");
                        {
                            // an attribute, not an element: readers of older versions skip the attributes they do not know,
                            // whereas they would stop reading the polar at an unknown element inside a Control
                            writeAttribute("effectiveness", fullPrecision(ctrl.effectiveness()));
                            writeTextElement("Name", QString::fromStdString(ctrl.name()));
                            strange.clear();
                            for(int ic=0; ic<ctrl.nValues(); ic++)
                            {
                                strange += "  " + fullPrecision(pPlPolar->AVLGain(ie, ic));
                            }
                            writeTextElement("gains", strange);
                        }
                        writeEndElement();
                    }
                }
                writeEndElement();
            }
        }


        if(pPlPolar->nFlapCtrls()>0)
        {
            writeStartElement("Flap_settings");
            {
                QString str;
                for(int iwing=0; iwing<pPlPolar->nFlapCtrls(); iwing++)
                {
                    AngleControl const &ac = pPlPolar->flapCtrls(iwing);
                    writeStartElement(QString::asprintf("Wing_%d", iwing+1));
                    {
                        if(ac.name().length()) writeTextElement("Name", QString::fromStdString(ac.name()));
                        for(int k=0; k<ac.nValues(); k++)
                        {
                            str = fullPrecision(ac.value(k));
                            writeTextElement(QString::asprintf("flap_%d", k+1), str);
                        }
                    }
                    writeEndElement();
                }
            }
            writeEndElement();
        }

        if(pPlPolar->isControlPolar())
        {
            writeStartElement("Operating_range");
            {
                QString str;
                writeTextElement("Adjusted_velocity", pPlPolar->isAdjustedVelocity() ? "true" : "false");

                str = rangeText(pPlPolar->m_OperatingRange.at(0).ctrlMin()*Units::mstoUnit(), pPlPolar->m_OperatingRange.at(0).ctrlMax()*Units::mstoUnit());
                writeTextElement("Velocity",  str);
                str = rangeText(pPlPolar->m_OperatingRange.at(1).ctrlMin(), pPlPolar->m_OperatingRange.at(1).ctrlMax());
                writeTextElement("Alpha",  str);
                str = rangeText(pPlPolar->m_OperatingRange.at(2).ctrlMin(), pPlPolar->m_OperatingRange.at(2).ctrlMax());
                writeTextElement("Beta",  str);
                str = rangeText(pPlPolar->m_OperatingRange.at(3).ctrlMin(), pPlPolar->m_OperatingRange.at(3).ctrlMax());
                writeTextElement("Phi",  str);
            }
            writeEndElement();

            writeStartElement("Inertia_range");
            {
                QString str;
                str = rangeText(pPlPolar->m_InertiaRange.at(0).ctrlMin()*Units::kgtoUnit(), pPlPolar->m_InertiaRange.at(0).ctrlMax()*Units::kgtoUnit());
                writeTextElement("Mass",  str);
                str = rangeText(pPlPolar->m_InertiaRange.at(1).ctrlMin()*Units::mtoUnit(), pPlPolar->m_InertiaRange.at(1).ctrlMax()*Units::mtoUnit());
                writeTextElement("CoG_x", str);
                str = rangeText(pPlPolar->m_InertiaRange.at(2).ctrlMin()*Units::mtoUnit(), pPlPolar->m_InertiaRange.at(2).ctrlMax()*Units::mtoUnit());
                writeTextElement("CoG_z", str);
            }
            writeEndElement();

            writeStartElement("Angle_range");
            {
                for(int iw=0; iw<int(pPlPolar->m_AngleRange.size()); iw++)
                {
                    QString strange;
                    strange = QString::asprintf("Wing_%d", iw);
                    writeStartElement(strange);
                    {
                        for(uint c=0; c<pPlPolar->m_AngleRange.at(iw).size(); c++)
                        {
                            QString str;
                            str = rangeText(pPlPolar->angleRange(iw, c).ctrlMin(), pPlPolar->angleRange(iw, c).ctrlMax());
                            writeStartElement(QString::fromUtf8("Range_%1").arg(c));
                            writeAttribute("name", QString::fromStdString(pPlPolar->angleRange(iw, c).name()));
                            writeCharacters(str);
                            writeEndElement();
                        }
                    }
                    writeEndElement();
                }
            }
            writeEndElement();
        }
    }
    writeEndElement();
}


void XmlPlanePolarWriter::writeWPolarInertia(PlanePolar const*pPlPolar)
{
    QString strange;
    writeStartElement("Inertia");
    {
        writeTextElement("Mass", fullPrecision(pPlPolar->mass()*Units::kgtoUnit()));
        strange = fullPrecision(pPlPolar->CoG().x*Units::mtoUnit()) + ", " + fullPrecision(pPlPolar->CoG().y*Units::mtoUnit())
                + ", " + fullPrecision(pPlPolar->CoG().z*Units::mtoUnit());
        writeTextElement("CoG", strange);
        writeTextElement("CoG_Ixx", fullPrecision(pPlPolar->Ixx()*Units::kgm2toUnit()));
        writeTextElement("CoG_Iyy", fullPrecision(pPlPolar->Iyy()*Units::kgm2toUnit()));
        writeTextElement("CoG_Izz", fullPrecision(pPlPolar->Izz()*Units::kgm2toUnit()));
        writeTextElement("CoG_Ixz", fullPrecision(pPlPolar->Ixz()*Units::kgm2toUnit()));
    }
    writeEndElement();
}



