// Copyright (C) 2026 Giulio Cocconi.
// SPDX-License-Identifier: LGPL-2.1-or-later
#include "libavoid/libavoid.h"
#include <gtest/gtest.h>
using namespace Avoid;

TEST(WeightedSearch, OptInPreservesTerminals) {
    for (bool weighted : {false, true}) {
        Router router(OrthogonalRouting);
        EXPECT_FALSE(router.routingOption(useWeightedAStar));
        router.setRoutingOption(useWeightedAStar, weighted);
        auto *c = new ConnRef(&router, ConnEnd(Point(0, 0), ConnDirRight),
                              ConnEnd(Point(200, 100), ConnDirLeft));
        router.processTransaction();
        EXPECT_TRUE(c->hasValidRoute());
        EXPECT_EQ(c->displayRoute().ps.front(), Point(0, 0));
        EXPECT_EQ(c->displayRoute().ps.back(), Point(200, 100));
    }
}
