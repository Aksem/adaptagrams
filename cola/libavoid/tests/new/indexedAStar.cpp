#include "libavoid/vertices.h"
// Copyright (C) 2026 Giulio Cocconi.
// SPDX-License-Identifier: LGPL-2.1-or-later
#include "libavoid/libavoid.h"
#include <gtest/gtest.h>
using namespace Avoid;

TEST(SearchHeap, RepeatedRetargetingLeavesNoSearchState) {
    Router router(OrthogonalRouting);
    std::vector<ConnRef *> connectors;
    for (int i = 0; i < 50; ++i)
        connectors.push_back(new ConnRef(&router, ConnEnd(Point(0, i * 10)),
                                         ConnEnd(Point(1000, (49 - i) * 10))));
    for (int pass = 0; pass < 4; ++pass) {
        for (int i = 0; i < 50; ++i)
            connectors[i]->setDestEndpoint(
                ConnEnd(Point(1000, ((i + pass) % 50) * 10)));
        router.processTransaction();
        for (auto *c : connectors) {
            EXPECT_TRUE(c->hasValidRoute());
            EXPECT_GE(c->displayRoute().size(), 2u);
        }
        for (auto *v = router.vertices.connsBegin(); v != router.vertices.end();
             v = v->lstNext) {
            EXPECT_TRUE(v->aStarPendingNodes.empty());
            EXPECT_TRUE(v->aStarDoneNodes.empty());
        }
    }
}
