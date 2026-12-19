// Copyright (C) 2026 Giulio Cocconi.
// SPDX-License-Identifier: LGPL-2.1-or-later
#include "libavoid/libavoid.h"
#include <gtest/gtest.h>
using namespace Avoid;

class CancellingRouter : public Router {
  public:
    CancellingRouter() : Router(OrthogonalRouting) {}
    unsigned checks = 0, limit = 2, callbacks = 0, completions = 0;
    unsigned cancelPhase = TransactionPhaseRouteSearch;
    bool shouldContinueTransactionWithProgress(unsigned, unsigned phase,
                                               unsigned, double) override {
        if (phase == TransactionPhaseCompleted)
            ++completions;
        return phase != cancelPhase || ++checks < limit;
    }
};
TEST(Cancellation, SearchCanRetryWithoutSceneEdits) {
    CancellingRouter router;
    auto *c =
        new ConnRef(&router, ConnEnd(Point(0, 0)), ConnEnd(Point(100, 100)));
    c->setCallback([](void *count) { ++*static_cast<unsigned *>(count); },
                   &router.callbacks);
    EXPECT_FALSE(router.transactionAborted());
    router.processTransaction();
    EXPECT_TRUE(router.transactionAborted());
    EXPECT_TRUE(c->displayRoute().empty());
    EXPECT_EQ(router.callbacks, 0u);
    EXPECT_EQ(router.completions, 1u);
    router.limit = 100000;
    EXPECT_TRUE(router.processTransaction());
    EXPECT_FALSE(router.transactionAborted());
    EXPECT_GE(c->displayRoute().size(), 2u);
    EXPECT_EQ(router.callbacks, 1u);
}

TEST(Cancellation, EveryCancellableRoutingPhaseDiscardsPublicationAndRetries) {
    for (unsigned phase :
         {TransactionPhaseOrthogonalVisibilityGraphScanX,
          TransactionPhaseOrthogonalVisibilityGraphScanY,
          TransactionPhaseRouteSearch, TransactionPhaseOrthogonalNudgingX,
          TransactionPhaseOrthogonalNudgingY, TransactionPhaseCompleted}) {
        SCOPED_TRACE(phase);
        CancellingRouter router;
        router.cancelPhase = phase;
        router.limit = 1;
        router.setRoutingParameter(segmentPenalty, 50);
        auto *a = new ConnRef(&router, ConnEnd(Point(0, 0)),
                              ConnEnd(Point(200, 100)));
        auto *b = new ConnRef(&router, ConnEnd(Point(0, 10)),
                              ConnEnd(Point(200, 110)));
        for (auto *c : {a, b})
            c->setCallback(
                [](void *count) { ++*static_cast<unsigned *>(count); },
                &router.callbacks);
        router.processTransaction();
        EXPECT_TRUE(router.transactionAborted());
        EXPECT_TRUE(a->displayRoute().empty());
        EXPECT_TRUE(b->displayRoute().empty());
        EXPECT_EQ(router.callbacks, 0u);
        EXPECT_EQ(router.completions, 1u);
        router.limit = 100000;
        EXPECT_TRUE(router.processTransaction());
        EXPECT_FALSE(router.transactionAborted());
        EXPECT_GE(a->displayRoute().size(), 2u);
        EXPECT_GE(b->displayRoute().size(), 2u);
        EXPECT_EQ(router.callbacks, 2u);
        EXPECT_EQ(router.completions, 2u);
    }
}
