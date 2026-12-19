// Copyright (C) 2026 Giulio Cocconi.
// SPDX-License-Identifier: LGPL-2.1-or-later
#include "libavoid/libavoid.h"
#include <gtest/gtest.h>
using namespace Avoid;

TEST(Polygons, AcceptsConstGeometryAndTemporaryShapes) {
    Router router(OrthogonalRouting);
    const Rectangle polygon(Point(0, 0), Point(100, 100));
    new ShapeRef(&router, polygon);
    const auto *cluster = new ClusterRef(&router, polygon);
    EXPECT_EQ(cluster->polygon().size(), 4u);
    EXPECT_EQ(cluster->rectangularPolygon().size(), 4u);
    new ShapeRef(&router, Rectangle(Point(200, 0), Point(300, 100)));
}
