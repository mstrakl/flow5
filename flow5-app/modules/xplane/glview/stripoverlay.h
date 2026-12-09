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


/**
 * Strip overlay of the 3D view (viscous extensions): colours each strip of the wings by a per-strip scalar of
 * SpanDistribs::m_Ext, and draws the laminar separation and reattachment lines of the captured boundary layer.
 * See meta/doc/viscous_extensions.md.
 */

#pragma once

#include <functional>
#include <vector>

#include <QColor>
#include <QString>
#include <QVector>

class QPixmap;

class PlaneXfl;
class PlaneOpp;
class SpanDistribs;


/**
 * A per-strip quantity which can colour the strips.
 * To add a quantity, append an entry to stripoverlay::variables() in stripoverlay.cpp: the combo box of the
 * 3D controls, the legend and the colour map follow.
 */
struct StripOverlayCategory
{
    QString name;           /**< shown in the legend */
    QColor colour;          /**< the colour of the strips of this category */
};


struct StripOverlayVariable
{
    QString name;           /**< shown in the combo box and in the legend */
    QString unit;           /**< shown in the legend; empty for dimensionless quantities */
    QString toolTip;        /**< what the quantity is; for categorical quantities, the meaning of the values */
    std::vector<StripOverlayCategory> categories; /**< empty for continuous quantities; otherwise value() is the
                                                       index in this list and the legend lists the categories */
    std::function<double(SpanDistribs const &sd, int m)> value; /**< the value at strip m; NaN if not computed for this strip */

    bool isCategorical() const {return !categories.empty();}
};


namespace stripoverlay
{
    /** the quantities of the overlay; index 0 of the combo box is "none", entry i of this list is index i+1 */
    std::vector<StripOverlayVariable> const &variables();

    /** the legend title of a quantity: name and unit */
    QString legendTitle(StripOverlayVariable const &var);

    /**
     * Makes the triangles of the colour map, 6 floats per vertex (x, y, z, r, g, b) as gl3dView::paintColourMap expects,
     * on the top and bottom surfaces of every strip that has a value. Strips without a value are not drawn.
     * The geometry is rotated by the operating point's alpha, as the transition lines.
     * @param lmin, lmax set to the range of the colour scale
     * @returns the number of strips drawn; 0 if no strip has a value
     */
    int makeColourMap(PlaneXfl const *pPlane, PlaneOpp const *pPOpp, StripOverlayVariable const &var,
                      QVector<float> &vertices, double &lmin, double &lmax);

    /**
     * Makes the segments (6 floats each) across the strips at the laminar separation (separation=true) or
     * reattachment positions, top and bottom, of the strips with a captured boundary layer.
     * @returns the number of segments
     */
    int makeBubbleLines(PlaneXfl const *pPlane, PlaneOpp const *pPOpp, bool bSeparation, QVector<float> &vertices);

    /**
     * Paints the legend of a categorical quantity into pix, in place of the colour gradient: the title and one
     * colour box per category, right-aligned as ColourLegend::makeLegend() does.
     * @param dpr the device pixel ratio of the view
     */
    void paintCategoricalLegend(StripOverlayVariable const &var, QPixmap &pix, double dpr);
}
