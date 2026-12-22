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
 * Author(s):   Michael Wybrow
*/

//! @file    viscluster.h
//! @brief   Contains the interface for the ClusterRef class.

#ifndef AVOID_CLUSTER_H
#define AVOID_CLUSTER_H

#include <list>

#include "libavoid/geometry.h"
#include "libavoid/dllexport.h"

namespace Avoid {

class Router;
class Obstacle;
class ClusterRef;
typedef std::list<ClusterRef *> ClusterRefList;


//! @brief   The ClusterRef class represents a cluster object.
//!
//! Cluster are boundaries around groups of shape objects.  Ideally, only
//! connectors with one endpoint inside the cluster and one endpoint outside
//! the cluster will cross the cluster boundary. Connectors that begin and 
//! end inside a cluster will not route outside it, and connectors that begin 
//! and end outside the cluster will not enter the cluster.
//! 
//! @note   While the functionality of this class works, it is currently 
//!         experimental you will likely suffer a large performance hit
//!         when using it.
//!
//! @note   Clusters work only for polyline routes, orthogonal routes are not
//!         supported yet!
//!
class AVOID_EXPORT ClusterRef
{
    public:
        //! @brief  Cluster reference constructor.
        //!
        //! Creates a cluster object reference and places it into the router
        //! scene at once.  The router owns the cluster: remove and free it
        //! with Router::deleteCluster(), or leave it to be freed when the
        //! router is destroyed.  The cluster can effectively be moved with
        //! ClusterRef::setNewPoly().  Connectors already routed are not
        //! rerouted because of the new cluster: they keep their routes until
        //! something else makes the router reroute them
        //! (https://github.com/Aksem/adaptagrams/issues/135).
        //!
        //! The poly argument should be used to specify a polygon boundary.
        //! The rectangular boundary will be automatically generated from this.
        //! The polygon boundary could be a convex hull consisting of points
        //! from the boundaries of shapes.
        //!
        //! The cluster doesn't keep poly.  It copies each point whose id is
        //! 0.  A point with any other id stands for point vn of the shape
        //! or junction with that id (both are called shapes here), and
        //! polygon() reads that point from the shape each time.  The bend
        //! points of a polyline connector's route carry such ids.  The
        //! shape must already be in the router: with transactions, a new
        //! shape enters it at the next Router::processTransaction().  The
        //! rectangular boundary is computed here and in setNewPoly(), and
        //! doesn't follow the shape when it moves.
        //!
        //! The cluster may outlive the shapes its points refer to.  When
        //! the router frees a deleted shape (see Router::deleteShape() and
        //! Router::deleteJunction()), the cluster drops the points that
        //! refer to it and keeps its other points in their order.  If it
        //! dropped any, and 3 or more points are left, the rectangular
        //! boundary is computed again from their positions at that moment.
        //! If fewer are left, the polygon and the rectangular boundary are
        //! both emptied, and routing ignores the cluster until setNewPoly()
        //! gives it a new boundary.  As for a new cluster (see above), the
        //! router doesn't reroute connectors because the cluster changed.
        //!
        //! @note Regarding IDs:
        //!       You can let libavoid manually handle IDs by not specifying
        //!       them.  Alternatively, you can specify all IDs yourself, but 
        //!       you must be careful to makes sure that each object in the 
        //!       scene (shape, connector, cluster, etc) is given a unique, 
        //!       positive ID.  This uniqueness is checked if assertions are
        //!       enabled, but if not and there are clashes then strange 
        //!       things can happen.
        //!
        //! @param[in]  router  The router scene to place the cluster into.
        //! @param[in]  poly    A Polygon representing the boundary of the 
        //!                     cluster.
        //! @param[in]  id      Optionally, a positive integer ID unique
        //!                     among all objects.
        //!
        ClusterRef(Router *router, const Polygon& poly, const unsigned int id = 0);

// To prevent C++ objects from being destroyed in garbage collected languages
// when the libraries are called from SWIG, we hide the declarations of the
// destructors and prevent generation of default destructors.
#ifndef SWIG
        //! @brief  Cluster reference destructor.
        //!
        //! Do not call this yourself, instead call Router::deleteCluster().
        //! Ownership of this object belongs to the router scene.
        ~ClusterRef();
#endif
        //! @brief   Update the polygon boundary for this cluster.
        //!
        //! You should specify a polygon boundary.  The rectangular one will
        //! be generated automatically from this.  The cluster takes its
        //! points from poly as the constructor does.
        //!
        //! @param[in]  poly    A Polygon representing the boundary of the 
        //!                     cluster.
        void setNewPoly(const Polygon& poly);
        //! @brief   Returns the ID of this cluster.
        //! @returns The ID of the cluster. 
        unsigned int id(void) const;
        //! @brief   Returns a reference to the polygon boundary of this 
        //!          cluster.
        //!
        //! See the constructor for when its points change.
        //!
        //! @returns A reference to the polygon boundary of the cluster.
        const ReferencingPolygon& polygon(void) const;
        //! @brief   Returns a reference to the rectangular boundary of this 
        //!          cluster.
        //!
        //! See the constructor for when it is computed.
        //!
        //! @returns A reference to the rectangular boundary of the cluster.
        const Polygon& rectangularPolygon(void) const;
        //! @brief   Returns a pointer to the router scene this cluster is in.
        //! @returns A pointer to the router scene for this cluster.
        Router *router(void) const;
        
        void makeActive(void);
        void makeInactive(void);

    private:
        friend class Router;

        // Drops the points that refer to obstacle, with the result the
        // constructor's comment describes.  obstacle must not be freed
        // yet.
        void dropPointsOf(const Obstacle *obstacle);

        Router *m_router;
        unsigned int m_id;
        ReferencingPolygon m_polygon;
        Polygon m_rectangular_polygon;
        bool m_active;
        ClusterRefList::iterator m_clusterrefs_pos;
};


}


#endif


