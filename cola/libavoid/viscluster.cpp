/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libavoid - Fast, Incremental, Object-avoiding Line Router
 *
 * Copyright (C) 2004-2008  Monash University
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 * See the file LICENSE.LGPL distributed with the library.
 *
 * Licensees holding a valid commercial license may use this file in
 * accordance with the commercial license agreement provided with the 
 * library.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  
 *
 * Author(s):  Michael Wybrow
*/

#include <cstdlib>
#include <utility>
#include <vector>

#include "libavoid/viscluster.h"
#include "libavoid/router.h"
#include "libavoid/obstacle.h"
#include "libavoid/assertions.h"
#include "libavoid/debug.h"


namespace Avoid {


ClusterRef::ClusterRef(Router *router, const Polygon& polygon, const unsigned int id)
    : m_router(router),
      m_polygon(polygon, router),
      m_rectangular_polygon(m_polygon.boundingRectPolygon()),
      m_active(false)
{
    COLA_ASSERT(m_router != nullptr);
    m_id = m_router->assignId(id);

    m_router->addCluster(this);
}


ClusterRef::~ClusterRef()
{
    if (m_router->m_currently_calling_destructors == false)
    {
        err_printf("ERROR: ClusterRef::~ClusterRef() shouldn't be called directly.\n");
        err_printf("       It is owned by the router.  Call Router::deleteCluster() instead.\n");
        abort();
    }
}


void ClusterRef::makeActive(void)
{
    COLA_ASSERT(!m_active);
    
    // Add to clusterRefs list.
    m_clusterrefs_pos = m_router->clusterRefs.insert(
            m_router->clusterRefs.begin(), this);

    m_active = true;
}


void ClusterRef::makeInactive(void)
{
    COLA_ASSERT(m_active);
    
    // Remove from clusterRefs list.
    m_router->clusterRefs.erase(m_clusterrefs_pos);

    m_active = false;
}
    

void ClusterRef::setNewPoly(const Polygon& poly)
{
    m_polygon = ReferencingPolygon(poly, m_router);
    m_rectangular_polygon = m_polygon.boundingRectPolygon();
}


void ClusterRef::dropPointsOf(const Obstacle *obstacle)
{
    // The cluster refers to a point of an obstacle by the address of the
    // obstacle's polygon (ReferencingPolygon::psRef).  Points copied at
    // construction have a null address, so they never match.
    const Polygon *freed = &obstacle->polygon();
    std::vector<std::pair<const Polygon *, unsigned short> >& refs =
            m_polygon.psRef;
    std::vector<Point>& points = m_polygon.psPoints;
    size_t kept = 0;
    for (size_t i = 0; i < refs.size(); ++i)
    {
        if (refs[i].first != freed)
        {
            refs[kept] = refs[i];
            points[kept] = points[i];
            ++kept;
        }
    }
    if (kept == refs.size())
    {
        return;
    }
    refs.resize(kept);
    points.resize(kept);

    // cost() in makepath.cpp skips a boundary of 2 points or fewer.  It
    // reads the polygon for polyline connectors and the rectangular
    // boundary for orthogonal ones, and boundingRectPolygon() always gives
    // 4 points, so the bounding box of fewer than 3 points would not be
    // skipped: from 0 points, a box with its corners at +-DBL_MAX that
    // orthogonal connectors would still read; from 1 point, 4 equal points
    // that fail cost()'s assertion; from 2 points, a box that only
    // orthogonal connectors avoid.  Emptying both boundaries makes every
    // connector ignore the cluster alike.
    if (kept < 3)
    {
        m_polygon.clear();
        m_rectangular_polygon.clear();
    }
    else
    {
        m_rectangular_polygon = m_polygon.boundingRectPolygon();
    }
}


unsigned int ClusterRef::id(void) const
{
    return m_id;
}


const ReferencingPolygon& ClusterRef::polygon(void) const
{
    return m_polygon;
}


const Polygon& ClusterRef::rectangularPolygon(void) const
{
    return m_rectangular_polygon;
}


Router *ClusterRef::router(void) const
{
    return m_router;
}


}


