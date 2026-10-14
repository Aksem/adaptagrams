// Copyright (C) 2026 Giulio Cocconi.
// SPDX-License-Identifier: LGPL-2.1-or-later
#include "libavoid/libavoid.h"
#include <gtest/gtest.h>
using namespace Avoid;

TEST(Clusters, DeletionRemovesSceneMembership) {
    Router router(PolyLineRouting);
    Rectangle polygon(Point(0, 0), Point(100, 100));
    auto *c = new ClusterRef(&router, polygon);
    EXPECT_EQ(router.clusterRefs.size(), 1u);
    router.deleteCluster(c);
    EXPECT_TRUE(router.clusterRefs.empty());
    new ClusterRef(&router,
                   polygon); // Also exercise ownership at router destruction.
}
