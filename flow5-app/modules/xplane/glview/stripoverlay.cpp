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
#include <limits>

#include <QCoreApplication>

#include "stripoverlay.h"

#include <interfaces/opengl/controls/colourlegend.h>

#include <api/constants.h>
#include <api/planeopp.h>
#include <api/planexfl.h>
#include <api/spandistribs.h>
#include <api/surface.h>
#include <api/viscext.h>
#include <api/wingopp.h>
#include <api/wingxfl.h>


namespace
{
    constexpr double NOVALUE = std::numeric_limits<double>::quiet_NaN();

    /** number of chordwise intervals of the colour map on each side of a strip; cosine spacing */
    constexpr int CHORDWISE_INTERVALS = 16;

    /** offset of the colour map and of the lines from the wing's surface, as a fraction of the local chord,
     *  so that they are not hidden by the surface in the depth test; small enough not to be visible as a gap */
    constexpr double SURFACE_OFFSET_REL = 0.002;

    /** the largest StripExt flag bitmask: all bits set, BLCaptured being the last bit */
    constexpr double FLAGS_MAX = 2.0*double(int(StripExt::BLCaptured)) - 1.0;

    QString tr(char const *text) {return QCoreApplication::translate("StripOverlay", text);}

    template<typename T>
    double extValue(std::vector<T> const &array, int m)
    {
        if(m<0 || m>=int(array.size())) return NOVALUE;
        return double(array.at(m));
    }

    /** a scalar of the captured BL; positions of -1 (no separation...) have no value */
    double blValue(SpanDistribs const &sd, int m, std::function<double(StripBL const&)> const &f)
    {
        if(m<0 || m>=sd.m_Ext.size() || m>=int(sd.m_Ext.m_BL.size())) return NOVALUE;
        if(!sd.m_Ext.hasFlag(m, StripExt::BLCaptured)) return NOVALUE;
        double const v = f(sd.m_Ext.m_BL.at(m));
        return v<0.0 ? NOVALUE : v;
    }

    void appendVertex(QVector<float> &v, Vector3d const &pt, QColor const &clr)
    {
        v << pt.xf() << pt.yf() << pt.zf() << float(clr.redF()) << float(clr.greenF()) << float(clr.blueF());
    }

    /** the point at chord fraction xrel and relative span position yrel of a surface, moved outwards from the
     *  surface by SURFACE_OFFSET_REL of the chord, rotated as the operating point */
    Vector3d surfacePoint(Surface const &surf, double xrel, double yrel, bool bTop, double alpha_deg)
    {
        Vector3d pt, N, Nsurf;
        surf.getSurfacePoint(xrel, xrel, yrel, bTop ? xfl::TOPSURFACE : xfl::BOTSURFACE, pt, N);
        surf.getNormal(yrel, Nsurf);  // the surface's upper normal
        double const chord = surf.chord(yrel);
        pt += Nsurf * (bTop ? 1.0 : -1.0) * SURFACE_OFFSET_REL * chord;
        pt.rotateY(alpha_deg);
        return pt;
    }

    /** calls f(surface, k, m) for each strip k of each surface of each visible wing, m being the wing's strip index */
    void forEachStrip(PlaneXfl const *pPlane, PlaneOpp const *pPOpp,
                      std::function<void(Surface const &, int, SpanDistribs const &, int)> const &f)
    {
        for(int iw=0; iw<pPlane->nWings() && iw<pPOpp->nWOpps(); iw++)
        {
            WingXfl const *pWing = pPlane->wingAt(iw);
            if(!pWing || !pWing->isVisible()) continue;
            SpanDistribs const &sd = pPOpp->WOpp(iw).spanResults();
            int m = 0;
            for(int j=0; j<pWing->nSurfaces(); j++)
            {
                Surface const &surf = pWing->surfaceAt(j);
                for(int k=0; k<surf.NYPanels(); k++)
                {
                    if(m<sd.nStations()) f(surf, k, sd, m);
                    m++;
                }
            }
        }
    }
}


std::vector<StripOverlayVariable> const &stripoverlay::variables()
{
    // one entry per quantity; other viscous extension items add theirs here (e.g. a Cl margin to stall)
    static std::vector<StripOverlayVariable> const list =
    {
        {tr("Local sweep"),      tr("deg"),   tr("Local quarter-chord sweep angle (sweep correction)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return extValue(sd.m_Ext.m_Sweep_deg, m);}},
        {tr("Re normal to c/4"), QString(),   tr("Reynolds number normal to the quarter-chord line (sweep correction)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return extValue(sd.m_Ext.m_ReNormal, m);}},
        {tr("2D dCl/dalpha"),    tr("1/deg"), tr("Local slope of the 2D polar"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return extValue(sd.m_Ext.m_dClda2D, m);}},
        {tr("LESP"),             QString(),   tr("Leading edge suction parameter (stall diagnostics)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return extValue(sd.m_Ext.m_LESP, m);}},
        {tr("eta_t"),            QString(),   tr("Tail dynamic pressure ratio q_local/q_inf (wing wake at the tail)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return extValue(sd.m_Ext.m_EtaT, m);}},
        {tr("Flags"),            QString(),   tr("Bitmask of the strip flags: 1 clamped polar lookup, 2 stall cell, "
                                                 "4 leading edge stall, 8 sweep corrected, 16 BL captured"), true, FLAGS_MAX,
            [](SpanDistribs const &sd, int m) {return extValue(sd.m_Ext.m_Flags, m);}},
        // item 4, BL capture: positions as fractions of the chord
        {tr("x_tr top"),         tr("x/c"),   tr("Top side transition position (BL capture)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return blValue(sd, m, [](StripBL const &bl) {return bl.xTrTop;});}},
        {tr("x_tr bottom"),      tr("x/c"),   tr("Bottom side transition position (BL capture)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return blValue(sd, m, [](StripBL const &bl) {return bl.xTrBot;});}},
        {tr("Laminar sep. top"), tr("x/c"),   tr("Top side laminar separation position; strips without separation are not coloured (BL capture)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return blValue(sd, m, [](StripBL const &bl) {return bl.xSepTop;});}},
        {tr("Bubble length top"),    tr("x/c"), tr("Top side laminar separation bubble length; strips without a closed bubble are not coloured (BL capture)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return blValue(sd, m, [](StripBL const &bl) {return bl.bubbleLengthTop();});}},
        {tr("Bubble length bottom"), tr("x/c"), tr("Bottom side laminar separation bubble length (BL capture)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return blValue(sd, m, [](StripBL const &bl) {return bl.bubbleLengthBot();});}},
        {tr("theta_TE/c"),       QString(),   tr("Momentum thickness at the trailing edge, top + bottom, divided by the chord (BL capture)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return blValue(sd, m, [](StripBL const &bl) {return bl.thetaTE;});}},
        {tr("H_TE"),             QString(),   tr("Shape factor at the trailing edge (BL capture)"), false, 0.0,
            [](SpanDistribs const &sd, int m) {return blValue(sd, m, [](StripBL const &bl) {return bl.hTE;});}},
    };
    return list;
}


QString stripoverlay::legendTitle(StripOverlayVariable const &var)
{
    if(var.unit.isEmpty()) return var.name;
    return var.name + " (" + var.unit + ")";
}


int stripoverlay::makeColourMap(PlaneXfl const *pPlane, PlaneOpp const *pPOpp, StripOverlayVariable const &var,
                                QVector<float> &vertices, double &lmin, double &lmax)
{
    vertices.clear();
    lmin = lmax = 0.0;
    if(!pPlane || !pPOpp) return 0;

    // the range of the values
    bool bFirst = true;
    forEachStrip(pPlane, pPOpp, [&](Surface const &, int, SpanDistribs const &sd, int m)
    {
        double const v = var.value(sd, m);
        if(!std::isfinite(v)) return;
        if(bFirst) {lmin = lmax = v; bFirst = false;}
        lmin = std::min(lmin, v);
        lmax = std::max(lmax, v);
    });
    if(bFirst) return 0; // no strip has a value

    if(var.bCategorical)
    {
        lmin = 0.0;
        lmax = var.categoricalMax;
    }
    double const range = lmax-lmin;

    double const alpha_deg = pPOpp->alpha();
    int nStrips = 0;
    forEachStrip(pPlane, pPOpp, [&](Surface const &surf, int k, SpanDistribs const &sd, int m)
    {
        double const v = var.value(sd, m);
        if(!std::isfinite(v)) return;
        // a single value: the middle of the colour scale
        float const tau = range>0.0 ? float((v-lmin)/range) : 0.5f;
        QColor const clr = ColourLegend::colour(tau);

        double y1=0, y2=0;
        surf.getYDist(k, y1, y2);
        for(int iside=0; iside<2; iside++)
        {
            bool const bTop = iside==0;
            for(int i=0; i<CHORDWISE_INTERVALS; i++)
            {
                double const x1 = 0.5*(1.0-cos(PI*double(i)  /double(CHORDWISE_INTERVALS)));
                double const x2 = 0.5*(1.0-cos(PI*double(i+1)/double(CHORDWISE_INTERVALS)));
                Vector3d const A1 = surfacePoint(surf, x1, y1, bTop, alpha_deg);
                Vector3d const A2 = surfacePoint(surf, x2, y1, bTop, alpha_deg);
                Vector3d const B1 = surfacePoint(surf, x1, y2, bTop, alpha_deg);
                Vector3d const B2 = surfacePoint(surf, x2, y2, bTop, alpha_deg);
                appendVertex(vertices, A1, clr);
                appendVertex(vertices, A2, clr);
                appendVertex(vertices, B2, clr);
                appendVertex(vertices, A1, clr);
                appendVertex(vertices, B2, clr);
                appendVertex(vertices, B1, clr);
            }
        }
        nStrips++;
    });
    return nStrips;
}


int stripoverlay::makeBubbleLines(PlaneXfl const *pPlane, PlaneOpp const *pPOpp, bool bSeparation, QVector<float> &vertices)
{
    vertices.clear();
    if(!pPlane || !pPOpp) return 0;

    double const alpha_deg = pPOpp->alpha();
    int nSegments = 0;
    forEachStrip(pPlane, pPOpp, [&](Surface const &surf, int k, SpanDistribs const &sd, int m)
    {
        if(m>=sd.m_Ext.size() || m>=int(sd.m_Ext.m_BL.size()) || !sd.m_Ext.hasFlag(m, StripExt::BLCaptured)) return;
        StripBL const &bl = sd.m_Ext.m_BL.at(m);
        double y1=0, y2=0;
        surf.getYDist(k, y1, y2);
        for(int iside=0; iside<2; iside++)
        {
            bool const bTop = iside==0;
            double const x = bSeparation ? (bTop ? bl.xSepTop  : bl.xSepBot)
                                         : (bTop ? bl.xReatTop : bl.xReatBot);
            if(x<0.0 || x>1.0) continue;
            Vector3d const A = surfacePoint(surf, x, y1, bTop, alpha_deg);
            Vector3d const B = surfacePoint(surf, x, y2, bTop, alpha_deg);
            vertices << A.xf() << A.yf() << A.zf() << B.xf() << B.yf() << B.zf();
            nSegments++;
        }
    });
    return nSegments;
}
