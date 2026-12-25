#include <cmath>
#include <ostream>
#include <string>
#include <vector>
#include "libavoid/libavoid.h"
#include "libavoid/orthogonal.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Nudging alone, on routes that the tests give it: the path search decides
 * nothing here, so a failure is one of nudging. The rules are those of
 * collinearFixedSegments.cpp, which checks them on the routes that the search
 * finds.
 */

namespace {

struct GivenRoutesCase {
    std::string name;
    // x and y are swapped, so that the order is needed in the other dimension.
    bool swapped;
    // The connectors are created in the reverse of the order in which the
    // test lists them.
    bool reversedCreation;
};

void PrintTo(const GivenRoutesCase& param, std::ostream *os) {
    *os << param.name;
}

} // namespace

class NudgingGivenRoutes : public ::testing::TestWithParam<GivenRoutesCase> {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
        router->setRoutingParameter(shapeBufferDistance, 0);
        router->setRoutingParameter(segmentPenalty, 10);
        router->setRoutingParameter(fixedSharedPathPenalty, 0);
        router->setRoutingParameter(idealNudgingDistance, 12);
        // It would move the segments before they are nudged.
        router->setRoutingOption(performUnifyingNudgingPreprocessingStep, false);
        router->setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
        router->setRoutingOption(nudgeOrthogonalTouchingColinearSegments, false);
        router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, true);
    }

    void TearDown() override {
        delete router;
    }

    // Nudges connectors that have the given routes, and writes the SVG.
    // Routes and `note` are in the coordinates of the drawing. With
    // `firstIsFixed`, the first route is given with ConnRef::setFixedRoute().
    void nudge(const std::vector<std::vector<Point>>& routes,
            const std::string& note, bool firstIsFixed = false) {
        conns.assign(routes.size(), nullptr);
        for (size_t n = 0; n < routes.size(); ++n) {
            const size_t i = GetParam().reversedCreation ?
                    routes.size() - 1 - n : n;
            conns[i] = new ConnRef(router, ConnEnd(swap(routes[i].front())),
                    ConnEnd(swap(routes[i].back())));
        }
        // Adds the connectors to the router. The routes it finds are replaced.
        router->processTransaction();
        for (size_t i = 0; i < routes.size(); ++i) {
            PolyLine given;
            for (const Point& p : routes[i]) {
                given.ps.push_back(swap(p));
            }
            if (firstIsFixed && (i == 0)) {
                conns[i]->setFixedRoute(given);
            } else {
                conns[i]->set_route(given);
            }
        }
        improveOrthogonalRoutes(router);

        const std::string test =
                ::testing::UnitTest::GetInstance()->current_test_info()->name();
        writeDiagramSvg(router,
                IMAGE_OUTPUT_PATH "output/NudgingGivenRoutes_" +
                        test.substr(0, test.find('/')) + "_" + GetParam().name,
                (GetParam().swapped ? "x and y are swapped: read left as up, "
                                      "right as down, and x as y.\n" : "") + note,
                connEndLabels(conns));
    }

    // The nudged route of the connector `index`, in the drawing.
    std::string nudged(size_t index) const {
        Polygon route = conns[index]->displayRoute();
        for (Point& p : route.ps) {
            p = swap(p);
        }
        return routeToString(route);
    }

    static Point swap(const Point& p) {
        return GetParam().swapped ? Point(p.y, p.x) : p;
    }

    Router *router = nullptr;
    // In the order of the routes given to nudge().
    std::vector<ConnRef *> conns;
};

// Vertical segments that only touch, at x = 100 on the line y = 100, are put
// in the order that separates the end segments on that line: c2's, which leads
// to the left end segment, first. They are idealNudgingDistance apart.
TEST_P(NudgingGivenRoutes, TouchingSegmentsAreOrdered) {
    nudge({{{0, 0}, {100, 0}, {100, 100}, {200, 100}},
           {{0, 100}, {100, 100}, {100, 200}, {200, 200}}},
          "Expected: at y = 100, c2 turns off at x = 94 and c1 joins at "
          "x = 106; they share no segment.");

    EXPECT_EQ(nudged(0), "(0, 0) (106, 0) (106, 100) (200, 100)");
    EXPECT_EQ(nudged(1), "(0, 100) (94, 100) (94, 200) (200, 200)");
}

// Vertical segments whose positions are in the wrong order change places: the
// end segments overlap from x = 80 to 130 in the given routes.
TEST_P(NudgingGivenRoutes, SegmentsInWrongOrderChangePlaces) {
    nudge({{{0, 0}, {80, 0}, {80, 100}, {200, 100}},
           {{0, 100}, {130, 100}, {130, 200}, {200, 200}}},
          "Expected: at y = 100, c2 turns off at x = 94 and c1 joins at "
          "x = 106; they share no segment.");

    EXPECT_EQ(nudged(0), "(0, 0) (106, 0) (106, 100) (200, 100)");
    EXPECT_EQ(nudged(1), "(0, 100) (94, 100) (94, 200) (200, 200)");
}

// Where the order would need a segment beyond the end point of its own
// connector, the overlap stays: c2 would have to turn off left of x = 50, where
// c1's vertical segment is fixed, but starts at x = 60, to the right. That
// doesn't keep c2 and c3 from their order, at y = 200.
TEST_P(NudgingGivenRoutes, OrderBeyondAnEndIsNotTaken) {
    nudge({{{50, 0}, {50, 100}, {200, 100}},
           {{60, 100}, {150, 100}, {150, 200}, {20, 200}},
           {{60, 300}, {130, 300}, {130, 200}, {200, 200}}},
          "Expected: c2 leaves its start to the right, and overlaps c1 at "
          "y = 100. At y = 200, c3's vertical segment is 12 right of c2's; "
          "they share no segment.");

    const std::vector<Point>& r2 = conns[1]->displayRoute().ps;
    const std::vector<Point>& r3 = conns[2]->displayRoute().ps;
    ASSERT_EQ(r2.size(), 4u) << nudged(1);
    ASSERT_EQ(r3.size(), 4u) << nudged(2);
    EXPECT_EQ(nudged(0), "(50, 0) (50, 100) (200, 100)");
    EXPECT_GT(swap(r2[1]).x, 60) << nudged(1);
    EXPECT_GT(sharedLength(conns[0], conns[1]), 0);
    EXPECT_NEAR(swap(r3[1]).x - swap(r2[1]).x, 12, 0.001);
    EXPECT_EQ(sharedLength(conns[1], conns[2]), 0);
}

// Where the order fits only with less than idealNudgingDistance between the
// segments, the distance shrinks, in steps of a tenth of it, and each connector
// keeps at least a tenth of it of its end segment. Between c2's start at x = 80
// and c1's end at x = 90 that leaves 7.6, so the segments are 7.2 apart.
TEST_P(NudgingGivenRoutes, SeparationShrinksToFit) {
    nudge({{{0, 0}, {80, 0}, {80, 100}, {90, 100}},
           {{80, 100}, {90, 100}, {90, 200}, {200, 200}}},
          "Expected: between x = 80 and 90, c2 turns off 7.2 left of where c1 "
          "joins; each keeps at least 1.2 of its end segment.");

    const std::vector<Point>& r1 = conns[0]->displayRoute().ps;
    const std::vector<Point>& r2 = conns[1]->displayRoute().ps;
    ASSERT_EQ(r1.size(), 4u) << nudged(0);
    ASSERT_EQ(r2.size(), 4u) << nudged(1);
    const double x1 = swap(r1[2]).x;
    const double x2 = swap(r2[1]).x;
    EXPECT_NEAR(x1 - x2, 7.2, 0.001);
    EXPECT_GE(x2, 81.2 - 0.001);
    EXPECT_LE(x1, 88.8 + 0.001);
}

// The distance also shrinks for C-bends, whose channels are open on the side
// where they would leave their end segments: c1 starts at x = 100 to the right
// and c2 at x = 120 to the left, and both have to turn between their starts.
TEST_P(NudgingGivenRoutes, SeparationOfCBendsShrinksToFit) {
    router->setRoutingParameter(idealNudgingDistance, 20);
    nudge({{{100, 180}, {160, 180}, {160, 160}, {60, 160}},
           {{120, 180}, {60, 180}, {60, 220}, {160, 220}}},
          "Expected: c1 leaves its start to the right and c2 to the left; they "
          "turn at x = 102 and 118 and share no segment.");

    EXPECT_EQ(nudged(0), "(100, 180) (102, 180) (102, 160) (60, 160)");
    EXPECT_EQ(nudged(1), "(120, 180) (118, 180) (118, 220) (160, 220)");
}

// Only the distances that push a segment beyond its limits shrink. c1 and c2
// have to turn between their starts, 10 apart. c3, c4 and c5 overlap c2, so they
// are nudged with it, but have room, so they stay 20 apart.
TEST_P(NudgingGivenRoutes, SeparationOfOthersDoesNotShrink) {
    router->setRoutingParameter(idealNudgingDistance, 20);
    nudge({{{100, 180}, {160, 180}, {160, 160}, {60, 160}},
           {{110, 180}, {60, 180}, {60, 300}, {500, 300}},
           {{0, 200}, {60, 200}, {60, 290}, {400, 290}},
           {{0, 210}, {60, 210}, {60, 280}, {400, 280}},
           {{0, 220}, {60, 220}, {60, 270}, {400, 270}}},
          "Expected: c1 and c2 share no segment; c3, c4 and c5 turn at "
          "x = 180, 200 and 220.");

    EXPECT_EQ(nudged(0), "(100, 180) (102, 180) (102, 160) (60, 160)");
    EXPECT_EQ(nudged(1), "(110, 180) (108, 180) (108, 300) (500, 300)");
    EXPECT_EQ(nudged(2), "(0, 200) (180, 200) (180, 290) (400, 290)");
    EXPECT_EQ(nudged(3), "(0, 210) (200, 210) (200, 280) (400, 280)");
    EXPECT_EQ(nudged(4), "(0, 220) (220, 220) (220, 270) (400, 270)");
}

// All distances that push a segment beyond its limits shrink, also those that
// push it through another one: c3's vertical segment, fixed at x = 50, pushes
// c2's, which pushes c1's towards c1's end at x = 30.
TEST_P(NudgingGivenRoutes, SeparationShrinksThroughOtherSegments) {
    router->setRoutingParameter(idealNudgingDistance, 20);
    nudge({{{0, 0}, {110, 0}, {110, 60}, {30, 60}},
           {{110, 140}, {0, 140}, {0, 60}, {60, 60}},
           {{50, 60}, {50, 100}, {40, 100}}},
          "Expected: the vertical segments of c1, c2 and c3 are 8 apart, at "
          "x = 34, 42 and 50; c1 and c2 share no segment.");

    EXPECT_EQ(nudged(0), "(0, 0) (34, 0) (34, 60) (30, 60)");
    EXPECT_EQ(nudged(1), "(110, 140) (42, 140) (42, 60) (60, 60)");
    EXPECT_EQ(nudged(2), "(50, 60) (50, 100) (40, 100)");
}

// A fixed route isn't changed to separate end segments: c1 keeps its route, and
// the overlap with c2 stays, from x = 100 to 120.
TEST_P(NudgingGivenRoutes, FixedRouteHasNoOrder) {
    router->setRoutingParameter(idealNudgingDistance, 20);
    nudge({{{100, 180}, {160, 180}, {160, 160}, {60, 160}},
           {{120, 180}, {60, 180}, {60, 220}, {160, 220}}},
          "Expected: c1, whose route is fixed, turns at x = 160. c1 and c2 "
          "overlap at y = 180, from x = 100 to 120.", true);

    EXPECT_EQ(nudged(0), "(100, 180) (160, 180) (160, 160) (60, 160)");
    EXPECT_EQ(nudged(1), "(120, 180) (60, 180) (60, 220) (160, 220)");
}

// When the orders of a region fit one by one but not together, its segments
// are nudged without them. c1 has to be left of c2 at y = 200, and c2 left of
// c3 at y = 100, but c1 starts at x = 80 and c3 ends at x = 84.2. c4 needs no
// order: its vertical segment overlaps c2's, and is still nudged off it.
TEST_P(NudgingGivenRoutes, RegionIsNudgedWithoutOrdersThatDoNotFit) {
    nudge({{{80, 200}, {100, 200}, {100, 300}, {200, 300}},
           {{0, 100}, {100, 100}, {100, 200}, {200, 200}},
           {{0, 0}, {40, 0}, {40, 100}, {84.2, 100}},
           {{0, 140}, {100, 140}, {100, 160}, {200, 160}}},
          "Expected: the vertical segments of c2 and c4 are 12 apart; c1 "
          "leaves its start to the right and c3 arrives from the left. c1 and "
          "c2 overlap at y = 200, c2 and c3 at y = 100.");

    const std::vector<Point>& r2 = conns[1]->displayRoute().ps;
    const std::vector<Point>& r4 = conns[3]->displayRoute().ps;
    ASSERT_EQ(r2.size(), 4u) << nudged(1);
    ASSERT_EQ(r4.size(), 4u) << nudged(3);
    EXPECT_NEAR(std::abs(swap(r2[1]).x - swap(r4[1]).x), 12, 0.001);
    EXPECT_GT(swap(conns[0]->displayRoute().ps[1]).x, 80) << nudged(0);
    EXPECT_LT(swap(conns[2]->displayRoute().ps[2]).x, 84.2) << nudged(2);
    EXPECT_GT(sharedLength(conns[0], conns[1]), 0);
    EXPECT_GT(sharedLength(conns[1], conns[2]), 0);
}

INSTANTIATE_TEST_SUITE_P(
    OrthogonalNudging,
    NudgingGivenRoutes,
    ::testing::Values(
        GivenRoutesCase{"AsDrawn", false, false},
        GivenRoutesCase{"ReversedCreation", false, true},
        GivenRoutesCase{"Swapped", true, false}
    ),
    [](const ::testing::TestParamInfo<GivenRoutesCase>& info) {
        return info.param.name;
    });

// As NudgingGivenRoutes, without the case that swaps x and y: the dimensions
// are then nudged in the other order, and c1's segment below the shape is moved
// onto its first one, whether or not segments have a required order.
using NudgingGivenRoutesAsDrawn = NudgingGivenRoutes;

// Where the required order doesn't fit, segments that only it connects are
// nudged independently: ones that can't be nudged don't keep c1 from its place,
// 8 left of the shape and 8 below it.
TEST_P(NudgingGivenRoutesAsDrawn, RegionsAreSeparateWithoutTheOrder) {
    router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, false);
    router->setRoutingParameter(shapeBufferDistance, 8);
    router->setRoutingParameter(idealNudgingDistance, 20);
    new ShapeRef(router, Rectangle(swap(Point(60, 80)), swap(Point(140, 120))));
    nudge({{{20, 40}, {52, 40}, {52, 128}, {20, 128}, {20, 80}},
           {{40, 20}, {120, 20}, {120, 40}, {140, 40}},
           {{0, 60}, {0, 40}, {120, 40}, {120, 60}}},
          "Expected: c1 goes round its end, 8 left of the shape and 8 below "
          "it.");

    EXPECT_EQ(nudged(0), "(20, 40) (52, 40) (52, 128) (20, 128) (20, 80)");
}

INSTANTIATE_TEST_SUITE_P(
    OrthogonalNudging,
    NudgingGivenRoutesAsDrawn,
    ::testing::Values(
        GivenRoutesCase{"AsDrawn", false, false},
        GivenRoutesCase{"ReversedCreation", false, true}
    ),
    [](const ::testing::TestParamInfo<GivenRoutesCase>& info) {
        return info.param.name;
    });
