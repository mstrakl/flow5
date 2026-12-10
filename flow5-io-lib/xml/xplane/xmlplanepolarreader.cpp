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

#include <QStringList>
#include <string>

#define _MATH_DEFINES_DEFINED




#include <bspline.h>
#include <objects_global.h>
#include <planepolar.h>
#include <xmlplanepolarreader.h>
#include <flow5-io.h>
#include <xml_globals.h>
#include <viscext.h>
#include <propjson.h>
#include <elasticio.h>


XmlPlanePolarReader::XmlPlanePolarReader(QFile &file) : XflXmlReader(file)
{
    m_pPlPolar = nullptr;
}


bool XmlPlanePolarReader::readXMLPolarFile()
{
    double lengthunit   = 1.0;
    double areaunit     = 1.0;
    double massunit     = 1.0;
    double velocityunit = 1.0;
    double inertiaunit  = 1.0;

    if (readNextStartElement())
    {
        if (name().toString() == "xflPlanePolar")
        {
            // get version
            QString strange = attributes().value("version").toString();
            if(strange.length())
            {
                int pos = strange.indexOf('.');
                if(pos<0)
                {
                    raiseError("Unrecognized file version: "+strange);
                    return true;
                }
                QString strMajor = strange.left(pos);
                QString strMinor = strange.right(pos);
                m_VMajor = strMajor.toInt();
                m_VMinor = strMinor.toInt();
            }

            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if (name().toString().compare(QString("units"), Qt::CaseInsensitive)==0)
                {
                    readUnits(lengthunit, massunit, velocityunit, areaunit, inertiaunit);
                }
                else if (name().toString().compare(QString("Polar"), Qt::CaseInsensitive)==0)
                {
                    m_pPlPolar = new PlanePolar;
                    readWPolar(m_pPlPolar, lengthunit, areaunit, massunit, velocityunit, inertiaunit);
                }
                else
                    skipCurrentElement();
            }
        }
        else
        {
            raiseError("      The file is not an xfl plane polar version 1.0 file.");
            return true;
        }
    }

    if(!m_pPlPolar) return false;

    if(hasError())
    {
        if(m_pPlPolar)
        {
            delete m_pPlPolar;
            m_pPlPolar = nullptr;
        }
    }

    return !hasError();
}


void XmlPlanePolarReader::readWPolar(PlanePolar *pPlPolar, double lengthunit, double areaunit, double massunit, double velocityunit, double inertiaunit)
{
    double val = 0.0;
    while(!atEnd() && !hasError() && readNextStartElement())
    {
        if (name().toString().compare(QString("polar_name"), Qt::CaseInsensitive) ==0)
        {
            pPlPolar->setName(readElementText().trimmed().toStdString());
        }
        else if (name().toString().compare(QString("the_style"), Qt::CaseInsensitive) ==0)
        {
            LineStyle ls;
            readTheStyle(ls);
            pPlPolar->setTheStyle(ls);
        }
        else if (name().toString().compare(QString("plane_name"), Qt::CaseInsensitive) ==0)
        {
            pPlPolar->setPlaneName(readElementText().toStdString());
        }
        else if (name().toString().compare(QString("type"), Qt::CaseInsensitive) ==0)
        {
            xfl::enumPolarType polarType = xfl::T1POLAR;
            if(readPolarType(polarType)) pPlPolar->setType(polarType);
        }
        else if (name().toString().compare(QString("method"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setAnalysisMethod(xml::analysisMethod(readElementText()));
        }
        else if (name().compare(QString("Include_Fuse_Moments"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setIncludeFuseMi(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Include_WingTip_Moments"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setIncludeWingTipMi(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Thin_Surfaces"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setThinSurfaces(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Ground_Effect"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setGroundEffect(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Free_Surface"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setFreeSurfaceEffect(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Ground_Height"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setGroundHeight(val*lengthunit); /** @todo min and max */
        }
        else if (name().compare(QString("Trefftz_Plane"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setTrefftz(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Ignore_Body_Panels"), Qt::CaseInsensitive)==0)
        {
            pPlPolar->setIgnoreBodyPanels(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Boundary_Condition"), Qt::CaseInsensitive)==0)
        {
            QString tag = name().toString();
            QString strange = readElementText().trimmed();
            if     (strange.compare("DIRICHLET", Qt::CaseInsensitive)==0) pPlPolar->setBoundaryCondition(xfl::DIRICHLET);
            else if(strange.compare("NEUMANN",   Qt::CaseInsensitive)==0) pPlPolar->setBoundaryCondition(xfl::NEUMANN);
            else if(strange.length()) raiseError(QString("Unknown boundary condition \"%1\" in element <%2>; the accepted values are: DIRICHLET, NEUMANN").arg(strange, tag));
        }
        else if (name().compare(QString("Fluid"), Qt::CaseInsensitive)==0)
        {
            double nu = pPlPolar->viscosity();
            double rho = pPlPolar->density();
            readFluidData(nu, rho);
            pPlPolar->setViscosity(nu);
            pPlPolar->setDensity(rho);
        }
        else if (name().compare(QString("Fixed_Velocity"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setVelocity(val*velocityunit);
        }
        else if (name().compare(QString("Fixed_AOA"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setAlphaSpec(val);
        }
        else if (name().compare(QString("Fixed_Beta"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setBetaSpec(val);
        }
        else if (name().compare(QString("Fixed_Phi"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setPhiSpec(val);
        }
        else if (name().compare(QString("T7_Options"), Qt::CaseInsensitive)==0)
        {
            readT7Options();
        }
        else if (name().compare(QString("Wake"), Qt::CaseInsensitive)==0)
        {
            readWakeData(*pPlPolar);
        }
        else if (name().compare(QString("Reference_Dimensions"), Qt::CaseInsensitive)==0)
        {
            readReferenceDimensions(lengthunit, areaunit);
        }
        else if (name().compare(QString("Viscous_Analysis"), Qt::CaseInsensitive)==0)
        {
            readViscosity();
        }
        else if (name().compare(QString("Viscous_Extensions"), Qt::CaseInsensitive)==0)
        {
            readViscousExtensions();
        }
        else if (name().compare(QString("ExtraDrag"), Qt::CaseInsensitive)==0)
        {
            std::vector<ExtraDrag> extra;
            readExtraDrag(extra, areaunit);
            pPlPolar->setExtraDrag(extra);
        }
        else if (name().compare(QString("AVL_Drag"), Qt::CaseInsensitive)==0)
        {
            readAVLDrag();
        }
        else if (name().compare(QString("Use_plane_inertia"), Qt::CaseInsensitive)==0)
        {
            bool bInertia = xml::stringToBool(readElementText());
            pPlPolar->setAutoInertia(bInertia);
        }
        else if (name().compare(QString("Inertia"), Qt::CaseInsensitive)==0)
        {
            readWPolarInertia(pPlPolar, lengthunit, massunit, inertiaunit);
        }
        else if (name().compare(QString("Inertia_gains"), Qt::CaseInsensitive)==0)
        {
//            readInertiaGains(lengthunit, massunit, inertiaunit); // deprecated in beta 18
        }
        else if (name().compare(QString("Surface_angles"), Qt::CaseInsensitive)==0)
        {
//            readAngleCoeffs(); // deprecated in v713
        }
        else if (name().compare(QString("Flap_settings"), Qt::CaseInsensitive)==0)
        {
            readFlapSettings();
        }
        else if (name().compare(QString("AVL_controls"), Qt::CaseInsensitive)==0)
        {
            readAVLControls();
        }
        else if (name().compare(QString("Operating_range"), Qt::CaseInsensitive)==0)
        {
            readOperatingRange(velocityunit);
        }
        else if (name().compare(QString("Inertia_range"), Qt::CaseInsensitive)==0)
        {
            readInertiaRange(lengthunit, massunit);
        }
        else if (name().compare(QString("Angle_range"), Qt::CaseInsensitive)==0)
        {
            readAngleRange();
        }
        else if (name().compare(QString("Fuselage_Drag"), Qt::CaseInsensitive)==0)
        {
            readFuselageDrag();
        }
        else
            skipCurrentElement();
    }
}


void XmlPlanePolarReader::readReferenceDimensions(double lengthunit, double areaunit)
{
    double val = 0.0;
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Reference_Dimensions"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setReferenceDim(xml::referenceDimension(readElementText()));
        }
        else if (name().compare(QString("Reference_Area"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) m_pPlPolar->setReferenceArea(val*areaunit);
        }
        else if (name().compare(QString("Reference_Span_Length"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) m_pPlPolar->setReferenceSpanLength(val*lengthunit);
        }
        else if (name().compare(QString("Reference_Chord_Length"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) m_pPlPolar->setReferenceChordLength(val*lengthunit);
        }
        else if (name().compare(QString("Include_Other_Wing_Area"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setIncludeOtherWingAreas(xml::stringToBool(readElementText()));
        }
        else
            skipCurrentElement();
    }
}


void XmlPlanePolarReader::readT7Options()
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Alpha_Dot_Derivatives"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setAlphaDotDerivatives(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Downwash_Method"), Qt::CaseInsensitive)==0)
        {
            QString tag = name().toString();
            QString strange = readElementText().trimmed();
            if     (strange.compare("PANEL",  Qt::CaseInsensitive)==0) m_pPlPolar->setDownwashMethod(PlanePolar::PANELDOWNWASH);
            else if(strange.compare("DATCOM", Qt::CaseInsensitive)==0) m_pPlPolar->setDownwashMethod(PlanePolar::DATCOMDOWNWASH);
            else if(strange.length()) raiseError(QString("Unknown downwash method \"%1\" in element <%2>; the accepted values are: PANEL, DATCOM").arg(strange, tag));
        }
        else if (name().compare(QString("Regularized_Wake"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setRegularizedWake(xml::stringToBool(readElementText()));
        }
        else
            skipCurrentElement();
    }
}


void XmlPlanePolarReader::readAVLDrag()
{
    bool bActive = m_pPlPolar->bAVLDrag();
    std::vector<Vector2d> points; // CD, CL
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Active"), Qt::CaseInsensitive)==0)
        {
            bActive = xml::stringToBool(readElementText());
        }
        else if (name().compare(QString("Point"), Qt::CaseInsensitive)==0)
        {
            QString tag = name().toString();
            std::vector<double> coords;
            if(!readDoubleList(coords)) return;
            if(coords.size()!=2)
            {
                raiseError(QString("Malformed element <%1>: expected \"CD, CL\", found %2 numbers").arg(tag).arg(coords.size()));
                return;
            }
            points.push_back(Vector2d(coords.at(0), coords.at(1)));
        }
        else
            skipCurrentElement();
    }
    if(hasError()) return;

    BSpline spline;
    spline.duplicate(m_pPlPolar->AVLSpline());
    if(points.size())
    {
        spline.clearControlPoints();
        for(Vector2d const &pt : points) spline.appendControlPoint(pt.x, pt.y);
    }
    m_pPlPolar->setAVLDrag(bActive, spline);
}


void XmlPlanePolarReader::readFlapSettings()
{
    m_pPlPolar->clearFlapCtrls();
    double theta = 0.0;
    while(!atEnd() && !hasError() && readNextStartElement())
    {
        QString tag = name().toString();
        if(tag.contains("wing", Qt::CaseInsensitive))
        {
            AngleControl &ac = m_pPlPolar->addFlapCtrl();
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                QString strange = name().toString();
                if(strange.compare("name", Qt::CaseInsensitive)==0)
                {
                    ac.setName(readElementText().toStdString());
                }
                else if(strange.contains("flap", Qt::CaseInsensitive))
                {
                    if(readDouble(theta)) ac.addValue(theta);
                }
                else
                    skipCurrentElement();
            }
        }
        else
            skipCurrentElement();
    }
}


void XmlPlanePolarReader::readAVLControls()
{
    m_pPlPolar->clearAVLCtrls();
    while(!atEnd() && !hasError() && readNextStartElement())
    {
        if(name().toString().compare("control", Qt::CaseInsensitive)==0)
        {
            AngleControl avlc;
            QString strEta = attributes().value("effectiveness").toString().trimmed();
            if(strEta.length())
            {
                double eta = 1.0;
                if(!parseNumber("Control effectiveness", strEta, eta)) return;
                avlc.setEffectiveness(eta);
            }
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if(name().toString().compare("name", Qt::CaseInsensitive)==0)
                {
                    avlc.setName(readElementText().toStdString());
                }
                else if(name().toString().compare("gains", Qt::CaseInsensitive)==0)
                {
                    std::vector<double> gains;
                    if(readDoubleList(gains))
                    {
                        avlc.resizeValues(int(gains.size()));
                        for(int ic=0; ic<int(gains.size()); ic++) avlc.setValue(ic, gains.at(ic));
                    }
                }
                else
                    skipCurrentElement();
            }
            m_pPlPolar->addAVLControl(avlc);
        }
        else
            skipCurrentElement();
    }
}


/** Reads a "min max" range; an empty element keeps the default range. A single value is the minimum. */
bool XmlPlanePolarReader::readCtrlRange(std::string const &ctrlname, double unit, CtrlRange &range)
{
    std::vector<double> list;
    if(!readDoubleList(list)) return false;
    if(list.empty()) return false;

    double cmin = list.at(0)*unit;
    double cmax = list.size()>=2 ? list.at(1)*unit : 0.0;
    range = CtrlRange(ctrlname, cmin, cmax);
    return true;
}


void XmlPlanePolarReader::readInertiaRange(double lengthunit, double massunit)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if(name().toString().compare("Mass", Qt::CaseInsensitive)==0)
        {
            readCtrlRange("Mass", massunit, m_pPlPolar->m_InertiaRange[0]);
        }
        else if(name().toString().compare("CoG_x", Qt::CaseInsensitive)==0)
        {
            readCtrlRange("CoG_x", lengthunit, m_pPlPolar->m_InertiaRange[1]);
        }
        else if(name().toString().compare("CoG_z", Qt::CaseInsensitive)==0)
        {
            readCtrlRange("CoG_z", lengthunit, m_pPlPolar->m_InertiaRange[2]);
        }
        else
            skipCurrentElement();
    }
}


void XmlPlanePolarReader::readAngleRange()
{
    m_pPlPolar->clearAngleRangeList();
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if(name().left(5).toString().compare("wing_", Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->m_AngleRange.push_back({});
            std::vector<CtrlRange> &wingRanges = m_pPlPolar->m_AngleRange.back();
            while(!atEnd() && !hasError() && readNextStartElement() )
            {
                if(name().left(6).toString().compare("Range_", Qt::CaseInsensitive)==0)
                {
                    // the name written in the attribute is the control's label; the element's name is the fallback of older files
                    std::string ctrlname = name().toString().toStdString();
                    QString label = attributes().value("name").toString();
                    if(label.length()) ctrlname = label.toStdString();

                    CtrlRange range(ctrlname, 0.0, 0.0);
                    readCtrlRange(ctrlname, 1.0, range);
                    wingRanges.push_back(range);
                }
                else
                    skipCurrentElement();
            }
        }
        else
            skipCurrentElement();
    }
}


void XmlPlanePolarReader::readOperatingRange(double velocityunit)
{
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if(name().toString().compare("Adjusted_velocity", Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setAdjustedVelocity(xml::stringToBool(readElementText()));
        }
        else if (name().toString().compare("Velocity", Qt::CaseInsensitive)==0)
        {
            readCtrlRange("Velocity", velocityunit, m_pPlPolar->m_OperatingRange[0]);
        }
        else if(name().toString().compare("alpha", Qt::CaseInsensitive)==0)
        {
            readCtrlRange("Alpha", 1.0, m_pPlPolar->m_OperatingRange[1]);
        }
        else if(name().toString().compare("Beta", Qt::CaseInsensitive)==0)
        {
            readCtrlRange("Beta", 1.0, m_pPlPolar->m_OperatingRange[2]);
        }
        else if(name().toString().compare("Phi", Qt::CaseInsensitive)==0)
        {
            readCtrlRange("Phi", 1.0, m_pPlPolar->m_OperatingRange[3]);
        }
        else
            skipCurrentElement();
    }
}


// Axis fork: <Viscous_Extensions> with <Options> (key=value text), <Propellers> and <Elastic_Model> (JSON text)
void XmlPlanePolarReader::readViscousExtensions()
{
    ViscExtOptions ext;
    QString optionsText, propText, elasticText;
    bool bOptions=false, bProps=false, bElastic=false;
    while(!atEnd() && !hasError() && readNextStartElement())
    {
        if(name().compare(QString("Options"), Qt::CaseInsensitive)==0)
        {
            optionsText = readElementText().trimmed();
            bOptions = true;
        }
        else if(name().compare(QString("Propellers"), Qt::CaseInsensitive)==0)
        {
            propText = readElementText();
            bProps = true;
        }
        else if(name().compare(QString("Elastic_Model"), Qt::CaseInsensitive)==0)
        {
            elasticText = readElementText();
            bElastic = true;
        }
        else skipCurrentElement();
    }
    if(hasError()) return;

    std::string err;
    if(bOptions && !ext.fromKeyValues(optionsText.toStdString(), err))
    {
        raiseError(QString("Invalid element <Viscous_Extensions>/<Options>: %1").arg(QString::fromStdString(err)));
        return;
    }
    QString qerr;
    if(bProps && !propjson::fromJson(propText.toUtf8(), ext.m_Props, qerr))
    {
        raiseError(QString("Invalid element <Viscous_Extensions>/<Propellers>: %1").arg(qerr));
        return;
    }
    if(bElastic && !io::parseElasticModel(elasticText.toUtf8(), "<Elastic_Model> of the polar xml", ext.m_Elastic, qerr))
    {
        raiseError(QString("Invalid element <Viscous_Extensions>/<Elastic_Model>: %1").arg(qerr));
        return;
    }
    m_pPlPolar->setViscExt(ext);
}


void XmlPlanePolarReader::readViscosity()
{
    double val = 0.0;
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Is_Viscous_Analysis"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setViscous(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("From_CL"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setViscFromCl(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("XFoil_OnTheFly"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setViscOnTheFly(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("NCrit"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) m_pPlPolar->setNCrit(val);
        }
        else if (name().compare(QString("XTrTop"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) m_pPlPolar->setXTrTop(val);
        }
        else if (name().compare(QString("XTrBot"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) m_pPlPolar->setXTrBot(val);
        }
        else if (name().compare(QString("TransAtHinge"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setTransAtHinge(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Viscous_Loop"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setViscousLoop(xml::stringToBool(readElementText()));
        }
        else
            skipCurrentElement();
    }
}


void XmlPlanePolarReader::readFuselageDrag()
{
    double val = 0.0;
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Friction_Drag"), Qt::CaseInsensitive)==0)
        {
            m_pPlPolar->setIncludeFuseDrag(xml::stringToBool(readElementText()));
        }
        else if (name().compare(QString("Friction_Drag_Method"), Qt::CaseInsensitive)==0)
        {
            QString tag = name().toString();
            QString strange = readElementText().trimmed();
            if     (strange.contains("Karman",  Qt::CaseInsensitive)) m_pPlPolar->setFuseDragMethod(PlanePolar::KARMANSCHOENHERR);
            else if(strange.contains("Prandtl", Qt::CaseInsensitive)) m_pPlPolar->setFuseDragMethod(PlanePolar::PRANDTLSCHLICHTING);
            else if(strange.contains("Manual",  Qt::CaseInsensitive)) m_pPlPolar->setFuseDragMethod(PlanePolar::MANUALFUSECF);
            else if(strange.length())
                raiseError(QString("Unknown fuselage drag method \"%1\" in element <%2>; the accepted values are: Karman-Schoenherr, Prandtl-Schlichting, Manual").arg(strange, tag));
        }
        else if (name().compare(QString("Custom_Cf"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) m_pPlPolar->setCustomFuseCf(val);
        }
        else
            skipCurrentElement();
    }
}


/** @todo CoG or body axis */
bool XmlPlanePolarReader::readWPolarInertia(PlanePolar *pPlPolar, double lengthunit, double massunit, double inertiaunit)
{
    double val = 0.0;
    while(!atEnd() && !hasError() && readNextStartElement() )
    {
        if (name().compare(QString("Mass"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setMass(val*massunit);
        }
        else if (name().compare(QString("CoG"), Qt::CaseInsensitive)==0)
        {
            std::vector<double> coords;
            if(readDoubleList(coords))
            {
                if(coords.size()>=3)
                {
                    pPlPolar->setCoGx(coords.at(0)*lengthunit);
                    pPlPolar->setCoGy(coords.at(1)*lengthunit);
                    pPlPolar->setCoGz(coords.at(2)*lengthunit);
                }
                else if(coords.size()>0)
                    raiseError(QString("Malformed element <CoG>: expected three coordinates \"x, y, z\", found %1 numbers").arg(coords.size()));
            }
        }
        else if (name().compare(QString("CoG_Ixx"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setIxx(val*inertiaunit);
        }
        else if (name().compare(QString("CoG_Iyy"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setIyy(val*inertiaunit);
        }
        else if (name().compare(QString("CoG_Izz"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setIzz(val*inertiaunit);
        }
        else if (name().compare(QString("CoG_Ixz"), Qt::CaseInsensitive)==0)
        {
            if(readDouble(val)) pPlPolar->setIxz(val*inertiaunit);
        }
        else
            skipCurrentElement();
    }
    return hasError();
}
