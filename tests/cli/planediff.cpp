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


#include <cmath>

#include <api/fuse.h>
#include <api/planexfl.h>
#include <api/pointmass.h>
#include <api/wingxfl.h>

#include "planediff.h"

namespace
{
    struct Differ
    {
        double tol;
        QStringList out;

        void d(QString const &field, double a, double b)
        {
            if(std::fabs(a-b)>tol) out.append(QString("%1: %2 vs %3 (diff %4)").arg(field).arg(a, 0, 'g', 10).arg(b, 0, 'g', 10).arg(b-a, 0, 'g', 3));
        }
        void i(QString const &field, long long a, long long b)
        {
            if(a!=b) out.append(QString("%1: %2 vs %3").arg(field).arg(a).arg(b));
        }
        void s(QString const &field, std::string const &a, std::string const &b)
        {
            if(a!=b) out.append(QString("%1: '%2' vs '%3'").arg(field, QString::fromStdString(a), QString::fromStdString(b)));
        }
        void v(QString const &field, Vector3d const &a, Vector3d const &b)
        {
            d(field+".x", a.x, b.x);
            d(field+".y", a.y, b.y);
            d(field+".z", a.z, b.z);
        }

        void inertia(QString const &p, Inertia const &a, Inertia const &b)
        {
            d(p+".mass_s", a.structuralMass(), b.structuralMass());
            v(p+".CoG_s", a.CoG_s(), b.CoG_s());
            d(p+".Ixx_s", a.Ixx_s(), b.Ixx_s());
            d(p+".Iyy_s", a.Iyy_s(), b.Iyy_s());
            d(p+".Izz_s", a.Izz_s(), b.Izz_s());
            d(p+".Ixz_s", a.Ixz_s(), b.Ixz_s());
            d(p+".Ixy_s", a.Ixy_s(), b.Ixy_s());
            d(p+".Iyz_s", a.Iyz_s(), b.Iyz_s());
            i(p+".pointMasses", a.pointMassCount(), b.pointMassCount());
            for(int k=0; k<std::min(a.pointMassCount(), b.pointMassCount()); k++)
            {
                QString q = QString("%1.pointMass[%2]").arg(p).arg(k);
                d(q+".mass", a.pointMassAt(k).mass(), b.pointMassAt(k).mass());
                v(q+".position", a.pointMassAt(k).position(), b.pointMassAt(k).position());
                s(q+".tag", a.pointMassAt(k).tag(), b.pointMassAt(k).tag());
            }
        }

        void style(QString const &p, LineStyle const &a, LineStyle const &b)
        {
            i(p+".style.stipple", a.m_Stipple, b.m_Stipple);
            i(p+".style.width", a.m_Width, b.m_Width);
            i(p+".style.symbol", a.m_Symbol, b.m_Symbol);
            i(p+".style.visible", a.m_bIsVisible, b.m_bIsVisible);
            i(p+".style.red", a.m_Color.red(), b.m_Color.red());
            i(p+".style.green", a.m_Color.green(), b.m_Color.green());
            i(p+".style.blue", a.m_Color.blue(), b.m_Color.blue());
            i(p+".style.alpha", a.m_Color.alpha(), b.m_Color.alpha());
        }

        void section(QString const &p, WingSection const &a, WingSection const &b)
        {
            i(p+".nXPanels", a.nXPanels(), b.nXPanels());
            i(p+".nYPanels", a.nYPanels(), b.nYPanels());
            i(p+".xDistType", a.xDistType(), b.xDistType());
            i(p+".yDistType", a.yDistType(), b.yDistType());
            d(p+".chord", a.chord(), b.chord());
            d(p+".length", a.length(), b.length());
            d(p+".yPosition", a.yPosition(), b.yPosition());
            d(p+".yProj", a.yProj(), b.yProj());
            d(p+".offset", a.offset(), b.offset());
            d(p+".dihedral", a.dihedral(), b.dihedral());
            d(p+".zPos", a.zPos(), b.zPos());
            d(p+".twist", a.twist(), b.twist());
            s(p+".leftFoil", a.leftFoilName(), b.leftFoilName());
            s(p+".rightFoil", a.rightFoilName(), b.rightFoilName());
        }

        void wing(QString const &p, WingXfl const &a, WingXfl const &b)
        {
            s(p+".name", a.name(), b.name());
            s(p+".description", a.description(), b.description());
            i(p+".type", a.wingType(), b.wingType());
            v(p+".position", a.position(), b.position());
            d(p+".rx", a.rx(), b.rx());
            d(p+".ry", a.ry(), b.ry());
            i(p+".twoSided", a.isTwoSided(), b.isTwoSided());
            i(p+".closedInnerSide", a.isClosedInnerSide(), b.isClosedInnerSide());
            i(p+".autoInertia", a.bAutoInertia(), b.bAutoInertia());
            i(p+".nTipStrips", a.nTipStrips(), b.nTipStrips());
            style(p, a.theStyle(), b.theStyle());
            inertia(p+".inertia", a.inertia(), b.inertia());
            i(p+".nSections", a.nSections(), b.nSections());
            for(int k=0; k<std::min(a.nSections(), b.nSections()); k++)
                section(QString("%1.section[%2]").arg(p).arg(k), a.section(k), b.section(k));
            d(p+".planformSpan", a.planformSpan(), b.planformSpan());
            d(p+".planformArea", a.planformArea(), b.planformArea());
            d(p+".MAC", a.MAC(), b.MAC());
        }
    };
}


QStringList planediff::differences(PlaneXfl const &a, PlaneXfl const &b, double tolerance)
{
    Differ df{tolerance, {}};
    df.s("plane.name", a.name(), b.name());
    df.s("plane.description", a.description(), b.description());
    df.i("plane.autoInertia", a.bAutoInertia(), b.bAutoInertia());
    df.style("plane", a.theStyle(), b.theStyle());
    df.inertia("plane.inertia", a.inertia(), b.inertia());

    df.i("plane.nWings", a.nWings(), b.nWings());
    for(int k=0; k<std::min(a.nWings(), b.nWings()); k++)
        df.wing(QString("wing[%1]").arg(k), *a.wingAt(k), *b.wingAt(k));

    df.i("plane.nFuse", a.nFuse(), b.nFuse());
    for(int k=0; k<std::min(a.nFuse(), b.nFuse()); k++)
    {
        QString p = QString("fuse[%1]").arg(k);
        Fuse const *fa = a.fuseAt(k);
        Fuse const *fb = b.fuseAt(k);
        df.s(p+".name", fa->name(), fb->name());
        df.i(p+".type", fa->fuseType(), fb->fuseType());
        df.v(p+".position", fa->position(), fb->position());
        df.i(p+".autoInertia", fa->bAutoInertia(), fb->bAutoInertia());
        df.inertia(p+".inertia", fa->inertia(), fb->inertia());
    }
    return df.out;
}
