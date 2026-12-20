// Copyright (C) 2026 Giulio Cocconi.
// SPDX-License-Identifier: LGPL-2.1-or-later
#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * The functions that copy a polygon take it as a const reference: the
 * constructors of ShapeRef and ClusterRef, and ClusterRef::setNewPoly(),
 * accept a const polygon or a temporary, and a const ClusterRef gives access
 * to its geometry. That part is checked by compiling: against headers where
 * these functions take a Polygon&, or the accessors aren't const, this file
 * doesn't compile. The assertions check that
 * the objects keep the polygon they were given: a const argument is still
 * alive when it is compared, a temporary one is gone.
 * The polygons' points have no shape id, so ClusterRef copies all of them
 * (ReferencingPolygon refers to a shape only for points that name one).
 */

using namespace Avoid;

namespace {

// A triangle, so that a cluster's rectangular boundary differs from its
// polygon.
Polygon triangle(double x)
{
    Polygon poly(3);
    poly.ps[0] = Point(x, 0);
    poly.ps[1] = Point(x + 100, 50);
    poly.ps[2] = Point(x, 100);
    return poly;
}

// The polygon of a cluster, copied into a Polygon.
Polygon polygonOf(const ClusterRef& cluster)
{
    return Polygon(cluster.polygon());
}

// The rectangular boundary of a cluster.
Polygon rectangleOf(const ClusterRef& cluster)
{
    return cluster.rectangularPolygon();
}

}

// A shape keeps the polygon it is given, as a const polygon or as a temporary,
// before and after the router processes the shape. The temporary is destroyed
// at the end of its statement, so the shape must keep a copy of it: one that
// kept a reference would read the temporary after its end, which
// AddressSanitizer reports (-DADAPTAGRAMS_SANITIZE=ON).
TEST(PolygonConstAccess, ShapeCopiesItsPolygon) {
    Router router(OrthogonalRouting);
    const Rectangle constPoly(Point(0, 0), Point(100, 100));
    ShapeRef *fromConst = new ShapeRef(&router, constPoly);
    ShapeRef *fromTemporary =
            new ShapeRef(&router, Rectangle(Point(200, 0), Point(300, 100)));

    const Rectangle expected(Point(200, 0), Point(300, 100));
    EXPECT_TRUE(routesEqual(fromConst->polygon(), constPoly));
    EXPECT_TRUE(routesEqual(fromTemporary->polygon(), expected))
            << routeToString(fromTemporary->polygon());

    router.processTransaction();
    EXPECT_TRUE(routesEqual(fromConst->polygon(), constPoly));
    EXPECT_TRUE(routesEqual(fromTemporary->polygon(), expected))
            << routeToString(fromTemporary->polygon());
}

// A cluster keeps the polygon it is created or updated with, given as a const
// polygon or as a temporary, and its rectangular boundary is that polygon's
// bounding box. Both are read through a const ClusterRef.
TEST(PolygonConstAccess, ClusterCopiesItsPolygon) {
    Router router(OrthogonalRouting);
    const Polygon constPoly = triangle(0);
    ClusterRef *fromConst = new ClusterRef(&router, constPoly);
    ClusterRef *fromTemporary = new ClusterRef(&router, triangle(200));

    EXPECT_TRUE(routesEqual(polygonOf(*fromConst), constPoly));
    EXPECT_TRUE(routesEqual(rectangleOf(*fromConst),
            Rectangle(Point(0, 0), Point(100, 100))));
    EXPECT_TRUE(routesEqual(polygonOf(*fromTemporary), triangle(200)))
            << routeToString(polygonOf(*fromTemporary));
    EXPECT_TRUE(routesEqual(rectangleOf(*fromTemporary),
            Rectangle(Point(200, 0), Point(300, 100))));

    const Polygon movedPoly = triangle(400);
    fromConst->setNewPoly(movedPoly);
    fromTemporary->setNewPoly(triangle(600));

    EXPECT_TRUE(routesEqual(polygonOf(*fromConst), movedPoly));
    EXPECT_TRUE(routesEqual(rectangleOf(*fromConst),
            Rectangle(Point(400, 0), Point(500, 100))));
    EXPECT_TRUE(routesEqual(polygonOf(*fromTemporary), triangle(600)))
            << routeToString(polygonOf(*fromTemporary));
    EXPECT_TRUE(routesEqual(rectangleOf(*fromTemporary),
            Rectangle(Point(600, 0), Point(700, 100))));
}
