#include <algorithm>
#include <iostream>
#include <limits>
#include <ostream>
#include <string>
#include <utility>
#include <vector>
#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * The first and last segments of a connector are fixed during nudging (unless
 * nudgeOrthogonalSegmentsConnectedToShapes is set). When such segments of two
 * connectors lie on one line, e.g. for ports at the same height, they can overlap
 * unless the segments they lead to are nudged into the right order:
 *
 *    X---+                 X-------+
 *        |                         |
 *    X---+---+---X   ==>   X---+   +---X
 *            |                 |
 *            +---X             +---X
 *
 * The tests check that nudging picks that order where it can, and what it
 * must not give up for it: how connectors leave their ends, and the
 * separation of the other segments. They route each scene with the path
 * search. Where a scene needs end segments that overlap or touch before
 * nudging, the test checks that the search gave them. nudgingGivenRoutes.cpp
 * checks nudging without the search.
 */

namespace {

// The side on which `conn` leaves its source point.
ConnDirFlags sourceSide(ConnRef *conn) {
    const std::vector<Point>& route = conn->displayRoute().ps;
    return sideOf(route[1], route[0]);
}

// The side on which `conn` arrives at its target point.
ConnDirFlags targetSide(ConnRef *conn) {
    const std::vector<Point>& route = conn->displayRoute().ps;
    return sideOf(route[route.size() - 2], route[route.size() - 1]);
}

// The first and the last segment of the route that the search found for
// `conn`, before nudging, each from its corner to the connector's end point.
std::vector<std::pair<Point, Point>> searchedEndSegments(ConnRef *conn) {
    // The search can repeat an end point.
    std::vector<Point> route;
    for (const Point& p : conn->route().simplify().ps) {
        if (route.empty() || (euclideanDist(route.back(), p) > 1e-6)) {
            route.push_back(p);
        }
    }
    if (route.size() < 3) {
        return {};
    }
    return {{route[1], route[0]},
            {route[route.size() - 2], route[route.size() - 1]}};
}

// The length that an end segment of `a` and one of `b` share before nudging,
// if they lead to their end points in opposite directions: only then can an
// order keep them apart. The longest of such pairs counts. Zero if they only
// touch, negative if no such pair overlaps or touches.
double searchedEndOverlap(ConnRef *a, ConnRef *b) {
    double longest = -std::numeric_limits<double>::infinity();
    for (const std::pair<Point, Point>& s : searchedEndSegments(a)) {
        for (const std::pair<Point, Point>& t : searchedEndSegments(b)) {
            if (sideOf(s.second, s.first) ==
                    oppositeDirs(sideOf(t.second, t.first))) {
                longest = std::max(longest,
                        sharedLength(s.first, s.second, t.first, t.second));
            }
        }
    }
    return longest;
}

// Prints the routes of `conns` before nudging, so that a failure shows whether
// the search or nudging gave the wrong route.
void printSearchedRoutes(const std::vector<ConnRef *>& conns) {
    for (size_t i = 0; i < conns.size(); ++i) {
        std::cout << "c" << (i + 1) << " before nudging: "
                  << routeToString(conns[i]->route().simplify()) << std::endl;
    }
}

} // namespace

// ---- Connectors between pins on shapes -----------------------------------
//
// Connector c1 runs from the upper shape to the first input of the right
// shape, which is level with the output of the lower shape. Connector c2 runs
// from that output to the second input of the right shape. The vertical
// segments of c1 and c2 only touch at that height, unless c1 is routed clear
// of c2's line before nudging. c2 then turns off right of the obstacle's left
// side, and the obstacle keeps c1's vertical segment left of it, so that takes
// two more bends, which cost 20: only a larger fixedSharedPathPenalty does it.

struct CollinearFixedSegmentsCase {
    std::string name;
    bool mirrored;
    bool reversedOrder;
    double sharedPathPenalty;
    bool unifying;
};

void PrintTo(const CollinearFixedSegmentsCase& param, std::ostream *os) {
    *os << param.name;
}

class CollinearFixedSegments : public ::testing::TestWithParam<CollinearFixedSegmentsCase> {
protected:
    // Builds the scene in a new router.
    void build() {
        const CollinearFixedSegmentsCase& param = GetParam();
        delete router;
        router = new Router(OrthogonalRouting);
        router->setRoutingParameter(shapeBufferDistance, 8);
        router->setRoutingParameter(idealNudgingDistance, 12);
        router->setRoutingParameter(portDirectionPenalty, 300);
        router->setRoutingParameter(segmentPenalty, 10);
        router->setRoutingParameter(fixedSharedPathPenalty, param.sharedPathPenalty);
        router->setRoutingOption(performUnifyingNudgingPreprocessingStep, param.unifying);
        router->setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
        router->setRoutingOption(nudgeOrthogonalTouchingColinearSegments, false);
        router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, true);

        upper = addShape(39, 110, 207, 115);
        obstacle = addShape(433, 226, 207, 137);
        lower = addShape(108, 435, 208, 114);
        target = addShape(479, 481, 134, 138);
        addPin(upper, 1, 207, 80, 115, ConnDirRight);
        addPin(lower, 1, 208, 80, 114, ConnDirRight);
        addPin(target, 1, 0, 34, 138, ConnDirLeft);
        addPin(target, 2, 0, 57, 138, ConnDirLeft);

        if (param.reversedOrder) {
            c2 = new ConnRef(router, ConnEnd(lower, 1), ConnEnd(target, 2));
            c1 = new ConnRef(router, ConnEnd(upper, 1), ConnEnd(target, 1));
        } else {
            c1 = new ConnRef(router, ConnEnd(upper, 1), ConnEnd(target, 1));
            c2 = new ConnRef(router, ConnEnd(lower, 1), ConnEnd(target, 2));
        }
    }

    void TearDown() override {
        if (HasFailure()) {
            printSearchedRoutes({c1, c2});
        }
        delete router;
    }

    // The y of the scene's drawing in the mirrored scene, which is upside
    // down.
    double y(double drawn) const {
        return GetParam().mirrored ? 1000 - drawn : drawn;
    }

    ShapeRef *addShape(double left, double top, double width, double height) {
        return new ShapeRef(router,
                Rectangle(Point(left, y(top)), Point(left + width, y(top + height))));
    }

    void addPin(ShapeRef *shape, unsigned int pinClass, double fromLeft,
            double fromTop, double height, ConnDirFlags dirs) {
        addPinAt(shape, pinClass, fromLeft,
                GetParam().mirrored ? height - fromTop : fromTop, dirs)
                ->setExclusive(false);
    }

    // Whether the penalty is worth the two bends that keep c1 clear of c2.
    bool routedClear() const {
        return GetParam().sharedPathPenalty > 20;
    }

    // Checks that c1 ends and c2 starts at y = 515, and that they don't
    // overlap there. If c1 isn't routed clear of c2, they overlap before
    // nudging, which puts their vertical segments 12 apart.
    void expectSeparated() {
        const std::vector<Point>& r1 = c1->displayRoute().ps;
        const std::vector<Point>& r2 = c2->displayRoute().ps;
        EXPECT_EQ(sharedLength(c1, c2), 0);
        if (routedClear()) {
            EXPECT_LE(searchedEndOverlap(c1, c2), 0)
                    << "The search didn't route c1 clear of c2.";
            ASSERT_EQ(r1.size(), 6u) << routeToString(c1->displayRoute());
            ASSERT_EQ(r2.size(), 4u) << routeToString(c2->displayRoute());
            EXPECT_NEAR(r1[4].y, y(515), 0.001);
            EXPECT_NEAR(r1[5].y, y(515), 0.001);
            EXPECT_NEAR(r2[0].y, y(515), 0.001);
            EXPECT_NEAR(r2[1].y, y(515), 0.001);
            EXPECT_GT(r1[4].x, r2[1].x);
            EXPECT_FALSE(router->existsOrthogonalFixedSegmentOverlap());
            return;
        }
        EXPECT_GT(searchedEndOverlap(c1, c2), 0)
                << "The search routed c1 clear of c2, so the scene doesn't "
                   "test nudging.";
        ASSERT_EQ(r1.size(), 4u) << routeToString(c1->displayRoute());
        ASSERT_EQ(r2.size(), 4u) << routeToString(c2->displayRoute());
        EXPECT_NEAR(r1[2].y, y(515), 0.001);
        EXPECT_NEAR(r1[3].y, y(515), 0.001);
        EXPECT_NEAR(r2[0].y, y(515), 0.001);
        EXPECT_NEAR(r2[1].y, y(515), 0.001);
        EXPECT_NEAR(r1[2].x - r2[1].x, 12, 0.001);
        EXPECT_FALSE(router->existsOrthogonalFixedSegmentOverlap());
    }

    void writeSvg(const std::string& suffix) {
        writeDiagramSvg(router,
                IMAGE_OUTPUT_PATH "output/CollinearFixedSegments_" + GetParam().name + suffix,
                routedClear() ?
                "Expected: on the line of lower's output and target's first input, "
                "c2 turns off before c1 joins it from a second vertical segment; "
                "they share no segment." :
                "Expected: on the line of lower's output and target's first input, "
                "c2 turns off 12 before c1 joins it; they share no segment.",
                labels());
    }

    std::vector<SvgLabel> labels() const {
        return {{upper, "upper"}, {obstacle, "obstacle"}, {lower, "lower"},
                {target, "target"}, {c1->displayRoute().ps.front(), "c1"},
                {c2->displayRoute().ps.back(), "c2"}};
    }

    Router *router = nullptr;
    ShapeRef *upper = nullptr, *obstacle = nullptr, *lower = nullptr, *target = nullptr;
    ConnRef *c1 = nullptr, *c2 = nullptr;
};

// The fixed segments of c1 and c2 at y = 515 don't overlap: c2's vertical
// segment is the idealNudgingDistance left of c1's, or, with a
// fixedSharedPathPenalty that is worth it, c1 is routed clear of c2. The cases
// vary the side that c1 comes from, the order in which the connectors are
// created, the penalty, and the options that change which segments are nudged
// together.
TEST_P(CollinearFixedSegments, FixedEndSegmentsDoNotOverlap) {
    build();
    router->processTransaction();
    writeSvg("");
    expectSeparated();
}

// The order holds in a router that is edited over several transactions: the
// lower shape moves away, so that no ends are level, and back. The routes are
// then those of the first transaction.
TEST_P(CollinearFixedSegments, SameRoutesAfterMovingAwayAndBack) {
    build();
    router->processTransaction();
    const std::string route1 = routeToString(c1->displayRoute());
    const std::string route2 = routeToString(c2->displayRoute());

    router->moveShape(lower, 0, y(40) - y(0));
    router->processTransaction();
    writeDiagramSvg(router,
            IMAGE_OUTPUT_PATH "output/CollinearFixedSegments_" + GetParam().name + "_Moved-1",
            "Expected: no two ends of c1 and c2 are level; they share no segment.",
            labels());
    EXPECT_NEAR(c2->displayRoute().ps[0].y, y(555), 0.001);
    EXPECT_EQ(sharedLength(c1, c2), 0);

    router->moveShape(lower, 0, y(0) - y(40));
    router->processTransaction();
    writeSvg("_Moved-2");
    expectSeparated();
    EXPECT_EQ(routeToString(c1->displayRoute()), route1);
    EXPECT_EQ(routeToString(c2->displayRoute()), route2);
}

INSTANTIATE_TEST_SUITE_P(
    OrthogonalNudging,
    CollinearFixedSegments,
    ::testing::Values(
        CollinearFixedSegmentsCase{"NoUnifying", false, false, 0, false},
        CollinearFixedSegmentsCase{"Unifying", false, false, 0, true},
        CollinearFixedSegmentsCase{"ReversedOrder", false, true, 0, false},
        CollinearFixedSegmentsCase{"Mirrored", true, false, 0, false},
        CollinearFixedSegmentsCase{"MirroredReversedOrder", true, true, 0, false},
        CollinearFixedSegmentsCase{"SmallSharedPathPenalty", false, false, 15, false},
        CollinearFixedSegmentsCase{"SharedPathPenalty", false, false, 1000, false}
    ),
    [](const ::testing::TestParamInfo<CollinearFixedSegmentsCase>& info) {
        return info.param.name;
    });

// ---- Connectors between free points --------------------------------------
//
// Free points with a requested direction, and hardly any shapes: often nothing
// but the connector's own end limits how far a segment can move. The tests of
// CollinearFixedFreeEnds run as drawn, with and without the unifying step, and
// with x and y swapped, so that the order is needed in the other dimension.

struct FreeEndsCase {
    std::string name;
    bool swapped;
    bool unifying;
};

void PrintTo(const FreeEndsCase& param, std::ostream *os) {
    *os << param.name;
}

class CollinearFixedFreeEnds : public ::testing::TestWithParam<FreeEndsCase> {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
        router->setRoutingParameter(shapeBufferDistance, 0);
        router->setRoutingParameter(segmentPenalty, 10);
        router->setRoutingParameter(crossingPenalty, 0);
        router->setRoutingParameter(fixedSharedPathPenalty, 0);
        router->setRoutingParameter(portDirectionPenalty, 0);
        router->setRoutingOption(performUnifyingNudgingPreprocessingStep, GetParam().unifying);
        router->setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
        router->setRoutingOption(nudgeOrthogonalTouchingColinearSegments, false);
        router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, true);
    }

    void TearDown() override {
        if (HasFailure()) {
            printSearchedRoutes(conns);
        }
        delete router;
    }

    // Checks the input of nudging: an end segment of `a` and one of `b`
    // overlap, and lead to their end points in opposite directions.
    static void expectOverlapBeforeNudging(ConnRef *a, ConnRef *b) {
        EXPECT_GT(searchedEndOverlap(a, b), 0)
                << "The search found routes whose end segments don't overlap, "
                   "so the scene doesn't test nudging.";
    }

    // As expectOverlapBeforeNudging(), for end segments that only touch.
    static void expectTouchBeforeNudging(ConnRef *a, ConnRef *b) {
        EXPECT_EQ(searchedEndOverlap(a, b), 0)
                << "The search found routes whose end segments don't just "
                   "touch, so the scene doesn't test nudging of such segments.";
    }

    Point at(double x, double y) const {
        return GetParam().swapped ? Point(y, x) : Point(x, y);
    }

    // The direction in the routed scene that is `drawn` in the drawing.
    ConnDirFlags dir(ConnDirFlags drawn) const {
        if (!GetParam().swapped) {
            return drawn;
        }
        switch (drawn) {
            case ConnDirUp: return ConnDirLeft;
            case ConnDirLeft: return ConnDirUp;
            case ConnDirDown: return ConnDirRight;
            case ConnDirRight: return ConnDirDown;
            default: return drawn;
        }
    }

    ShapeRef *addShape(double left, double top, double right, double bottom) {
        return new ShapeRef(router, Rectangle(at(left, top), at(right, bottom)));
    }

    ConnRef *connect(double x1, double y1, ConnDirFlags dir1,
            double x2, double y2, ConnDirFlags dir2) {
        ConnRef *conn = new ConnRef(router, ConnEnd(at(x1, y1), dir(dir1)),
                ConnEnd(at(x2, y2), dir(dir2)));
        conns.push_back(conn);
        return conn;
    }

    // Point `index` of the route of `conn`, in the drawing.
    Point drawnPoint(ConnRef *conn, size_t index) const {
        const std::vector<Point>& route = conn->displayRoute().ps;
        if (index >= route.size()) {
            ADD_FAILURE() << "no point " << index << " in "
                          << routeToString(conn->displayRoute());
            return Point();
        }
        return at(route[index].x, route[index].y);
    }

    // The x, in the drawing, of the only vertical segment of a route that
    // starts and ends horizontally.
    double middleX(ConnRef *conn) const {
        EXPECT_EQ(conn->displayRoute().size(), 4u)
                << routeToString(conn->displayRoute());
        return drawnPoint(conn, 1).x;
    }

    // Routes the scene and writes its SVG. Directions and coordinates in
    // `note` are those of the drawing.
    void route(const std::string& note) {
        router->processTransaction();
        // "OrthogonalNudging/<suite>" and "<test>/<case>".
        const ::testing::TestInfo *info =
                ::testing::UnitTest::GetInstance()->current_test_info();
        const std::string suite = info->test_suite_name();
        const std::string test = info->name();
        writeDiagramSvg(router,
                IMAGE_OUTPUT_PATH "output/" + suite.substr(suite.find('/') + 1) + "_" +
                        test.substr(0, test.find('/')) + "_" + GetParam().name,
                (GetParam().swapped ? "x and y are swapped: read left as up, "
                                      "right as down, and x as y.\n" : "") + note,
                connEndLabels(conns));
    }

    Router *router = nullptr;
    std::vector<ConnRef *> conns;
};

// Where the order would need a segment beyond the end point of its own
// connector, the connector keeps leaving that point on the requested side, and
// the overlap stays. c2 would have to turn below c1's horizontal segment, which
// is c1's last one, at y = 320, and so below its own start.
TEST_P(CollinearFixedFreeEnds, OrderDoesNotReverseAnEnd) {
    router->setRoutingParameter(idealNudgingDistance, 12);
    ConnRef *c1 = connect(20, 180, ConnDirDown, 340, 320, ConnDirRight);
    ConnRef *c2 = connect(20, 220, ConnDirUp, 300, 200, ConnDirUp);
    route("Expected: c1 and c2 leave their starts towards each other; they "
          "overlap between the starts only.");
    expectOverlapBeforeNudging(c1, c2);

    EXPECT_EQ(sourceSide(c1), dir(ConnDirDown));
    EXPECT_EQ(sourceSide(c2), dir(ConnDirUp));
    EXPECT_EQ(targetSide(c2), dir(ConnDirUp));
    EXPECT_NEAR(sharedLength(c1, c2), 40, 0.001);
}

// Where the order fits between the end points, the segments take it, and each
// connector keeps a piece of its end segment, a tenth of idealNudgingDistance
// if there is no room for more, so that it still leaves its end point on the
// requested side. At y = 100, c3 has to turn right of c2, but left of x = 120,
// where it starts.
TEST_P(CollinearFixedFreeEnds, SeparatedSegmentsKeepTheirEnds) {
    router->setRoutingParameter(idealNudgingDistance, 12);
    connect(120, 140, ConnDirLeft, 0, 60, ConnDirAll);
    ConnRef *c2 = connect(20, 100, ConnDirRight, 40, 80, ConnDirRight);
    ConnRef *c3 = connect(120, 120, ConnDirLeft, 240, 100, ConnDirLeft);
    route("Expected: c2 and c3 share no segment; c3 leaves its start to the "
          "left, by a segment 1.2 long.");
    expectOverlapBeforeNudging(c2, c3);

    EXPECT_EQ(sharedLength(c2, c3), 0);
    EXPECT_EQ(sourceSide(c2), dir(ConnDirRight));
    EXPECT_EQ(targetSide(c2), dir(ConnDirRight));
    EXPECT_EQ(sourceSide(c3), dir(ConnDirLeft));
    EXPECT_EQ(targetSide(c3), dir(ConnDirLeft));
    EXPECT_NEAR(middleX(c3), 118.8, 0.001);
    EXPECT_NEAR(middleX(c3) - middleX(c2), 12, 0.001);
}

// A pair whose channels don't allow the order leaves the other pairs of the
// region theirs. c1 and c4 can't be separated at y = 0: c1's vertical segment
// is its last one, fixed at x = 20. c2 and c3 can, at y = 240.
TEST_P(CollinearFixedFreeEnds, UnreachableOrderDoesNotAffectOtherPairs) {
    router->setRoutingParameter(idealNudgingDistance, 12);
    router->setRoutingParameter(portDirectionPenalty, 300);
    ConnRef *c1 = connect(120, 0, ConnDirAll, 20, 40, ConnDirUp);
    ConnRef *c2 = connect(0, 240, ConnDirRight, 40, 120, ConnDirRight);
    ConnRef *c3 = connect(120, 80, ConnDirLeft, 160, 240, ConnDirLeft);
    ConnRef *c4 = connect(100, 0, ConnDirRight, 40, 200, ConnDirRight);
    route("Expected: c2 and c3 share no segment; c1 and c4 overlap at y = 0, "
          "from x = 100 to 120; c2, c3 and c4 leave both ends horizontally "
          "(vertically if swapped).");
    expectOverlapBeforeNudging(c2, c3);
    expectOverlapBeforeNudging(c1, c4);

    EXPECT_EQ(sharedLength(c2, c3), 0);
    EXPECT_NEAR(middleX(c3) - middleX(c2), 12, 0.001);
    EXPECT_NEAR(sharedLength(c1, c4), 20, 0.001);
    EXPECT_EQ(sourceSide(c2), dir(ConnDirRight));
    EXPECT_EQ(targetSide(c2), dir(ConnDirRight));
    EXPECT_EQ(sourceSide(c3), dir(ConnDirLeft));
    EXPECT_EQ(targetSide(c3), dir(ConnDirLeft));
    EXPECT_EQ(sourceSide(c4), dir(ConnDirRight));
    EXPECT_EQ(targetSide(c4), dir(ConnDirRight));
}

// The same holds when the end that keeps a pair from its order isn't the one
// on the common line. At y = 180, c3 and c4 stay on top of each other: c3 would
// have to turn left of c4, but its other end, at x = 60, is to the right. c1
// and c3 can be separated there.
TEST_P(CollinearFixedFreeEnds, BothEndsLimitTheOrder) {
    router->setRoutingParameter(idealNudgingDistance, 12);
    router->setRoutingParameter(portDirectionPenalty, 300);
    ConnRef *c1 = connect(160, 120, ConnDirDown, 180, 180, ConnDirUp);
    connect(120, 20, ConnDirRight, 160, 40, ConnDirUp);
    ConnRef *c3 = connect(30, 180, ConnDirLeft, 60, 60, ConnDirRight);
    ConnRef *c4 = connect(40, 40, ConnDirDown, 80, 180, ConnDirDown);
    route("Expected: c1 and c3 share no segment: c3 turns 12 left of c1. c3 and "
          "c4 overlap at y = 180, over a length of 40.");
    expectOverlapBeforeNudging(c1, c3);
    expectOverlapBeforeNudging(c3, c4);

    EXPECT_EQ(sharedLength(c1, c3), 0);
    EXPECT_NEAR(middleX(c3), 148, 0.001);
    EXPECT_NEAR(sharedLength(c3, c4), 40, 0.001);
}

// Without nudgeSharedPathsWithCommonEndPoint, two connectors whose shared path
// stops at the end of one of them are kept together, but not segments that only
// touch and need an order: c1 and c3 are separated at y = 220.
// With x and y swapped, nudging separates them without a required order too.
TEST_P(CollinearFixedFreeEnds, SegmentsThatOnlyTouchAreNotKeptTogether) {
    router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, false);
    router->setRoutingParameter(shapeBufferDistance, 8);
    router->setRoutingParameter(idealNudgingDistance, 20);
    router->setRoutingParameter(portDirectionPenalty, 300);
    ConnRef *c1 = connect(80, 20, ConnDirLeft, 80, 220, ConnDirRight);
    connect(160, 240, ConnDirLeft, 180, 200, ConnDirDown);
    ConnRef *c3 = connect(220, 220, ConnDirLeft, 40, 240, ConnDirLeft);
    connect(240, 20, ConnDirLeft, 20, 120, ConnDirDown);
    route("Expected: at y = 220, c1 turns 20 left of c3; they share no segment.");
    // The end segments overlap; with x and y swapped, they only touch.
    if (GetParam().swapped) {
        expectTouchBeforeNudging(c1, c3);
    } else {
        expectOverlapBeforeNudging(c1, c3);
    }

    EXPECT_EQ(sharedLength(c1, c3), 0);
    EXPECT_NEAR(middleX(c3) - middleX(c1), 20, 0.001);
}

INSTANTIATE_TEST_SUITE_P(
    OrthogonalNudging,
    CollinearFixedFreeEnds,
    ::testing::Values(
        FreeEndsCase{"AsDrawn", false, true},
        FreeEndsCase{"AsDrawnNoUnifying", false, false},
        FreeEndsCase{"Swapped", true, true}
    ),
    [](const ::testing::TestParamInfo<FreeEndsCase>& info) {
        return info.param.name;
    });

// As CollinearFixedFreeEnds, without the case that swaps x and y: most of these
// scenes then get other routes, which don't show what the test checks.
using CollinearFixedFreeEndsAsDrawn = CollinearFixedFreeEnds;

// Connectors keep their end segments also where the segments are in the
// required order before nudging: c1's vertical segment, right of c2's at
// x = 80, stays left of x = 100, where c1 ends.
TEST_P(CollinearFixedFreeEndsAsDrawn, SegmentsInOrderKeepTheirEnds) {
    router->setRoutingParameter(shapeBufferDistance, 8);
    router->setRoutingParameter(idealNudgingDistance, 20);
    router->setRoutingParameter(portDirectionPenalty, 300);
    ConnRef *c1 = connect(120, 60, ConnDirLeft, 100, 140, ConnDirLeft);
    ConnRef *c2 = connect(80, 160, ConnDirUp, 40, 60, ConnDirAll);
    route("Expected: c1 arrives at its end from the left, by a segment 2 long; "
          "c1 and c2 share no segment.");
    expectTouchBeforeNudging(c1, c2);

    EXPECT_EQ(sourceSide(c1), ConnDirLeft);
    EXPECT_EQ(targetSide(c1), ConnDirLeft);
    EXPECT_NEAR(middleX(c1), 98, 0.001);
    EXPECT_EQ(sharedLength(c1, c2), 0);
}

// Several segments can have to be placed before the same one: on the line
// y = 80, c2 ends and c3 starts at x = 60, and c4 starts at x = 200, so the
// vertical segments of c2 and c3 both have to be left of c4's. With the
// unifying step, that takes more than one move.
TEST_P(CollinearFixedFreeEndsAsDrawn, SeveralSegmentsMove) {
    router->setRoutingParameter(shapeBufferDistance, 8);
    router->setRoutingParameter(idealNudgingDistance, 12);
    router->setRoutingParameter(portDirectionPenalty, 300);
    connect(20, 160, ConnDirRight, 80, 20, ConnDirDown);
    ConnRef *c2 = connect(160, 60, ConnDirRight, 60, 80, ConnDirDown);
    ConnRef *c3 = connect(60, 80, ConnDirRight, 180, 120, ConnDirLeft);
    ConnRef *c4 = connect(200, 80, ConnDirLeft, 220, 180, ConnDirRight);
    route("Expected: at y = 80, c4 shares no segment with c2 or c3, and turns "
          "off right of both.");
    expectOverlapBeforeNudging(c4, c2);
    expectTouchBeforeNudging(c4, c3);

    EXPECT_EQ(sharedLength(c4, c2), 0);
    EXPECT_EQ(sharedLength(c4, c3), 0);
    EXPECT_GT(middleX(c4), middleX(c2));
    EXPECT_GT(middleX(c4), middleX(c3));
}

// Segments whose channels don't meet can't change places, so they have no
// required order that could fail and keep c2 and c4 from theirs, at x = 220.
// Only the case with the unifying step fails if such segments get an order: the
// search gives routes in which c2 and c4 are apart.
TEST_P(CollinearFixedFreeEndsAsDrawn, SegmentsInSeparateChannelsHaveNoOrder) {
    router->setRoutingParameter(shapeBufferDistance, 8);
    router->setRoutingParameter(idealNudgingDistance, 20);
    router->setRoutingParameter(portDirectionPenalty, 300);
    addShape(140, 60, 160, 120);
    connect(160, 220, ConnDirRight, 60, 0, ConnDirLeft);
    ConnRef *c2 = connect(140, 140, ConnDirRight, 220, 160, ConnDirUp);
    connect(80, 100, ConnDirLeft, 220, 40, ConnDirUp);
    ConnRef *c4 = connect(140, 240, ConnDirUp, 220, 120, ConnDirRight);
    route("Expected: c2 and c4 share no segment at x = 220.");
    EXPECT_LT(searchedEndOverlap(c2, c4), 0);

    EXPECT_EQ(sharedLength(c2, c4), 0);
}

// Where the required order doesn't fit, segments that only it connects are
// nudged independently: ones that can't be nudged don't keep c1, which leaves
// its start to the right, from its place.
TEST_P(CollinearFixedFreeEndsAsDrawn, RegionsAreSeparateWithoutTheOrder) {
    router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, false);
    router->setRoutingParameter(shapeBufferDistance, 8);
    router->setRoutingParameter(idealNudgingDistance, 20);
    router->setRoutingParameter(portDirectionPenalty, 300);
    addShape(60, 80, 140, 120);
    ConnRef *c1 = connect(20, 40, ConnDirRight, 20, 80, ConnDirDown);
    connect(40, 20, ConnDirRight, 140, 40, ConnDirLeft);
    connect(0, 60, ConnDirDown, 120, 60, ConnDirUp);
    route("Expected: c1 goes round its end, 8 left of the shape and 8 below it.");

    EXPECT_EQ(sourceSide(c1), ConnDirRight);
    EXPECT_EQ(targetSide(c1), ConnDirDown);
    EXPECT_EQ(routeToString(c1->displayRoute()),
            "(20, 40) (52, 40) (52, 128) (20, 128) (20, 80)");
}

// If the order doesn't fit with the idealNudgingDistance between the segments,
// a smaller distance is used, so that both connectors still leave their starts
// as requested: they have to turn between the starts, which are 20 apart.
TEST_P(CollinearFixedFreeEndsAsDrawn, SeparationShrinksToFit) {
    router->setRoutingParameter(idealNudgingDistance, 20);
    router->setRoutingParameter(portDirectionPenalty, 300);
    ConnRef *c1 = connect(180, 100, ConnDirDown, 160, 60, ConnDirUp);
    ConnRef *c2 = connect(180, 120, ConnDirUp, 220, 160, ConnDirRight);
    route("Expected: c1 leaves its start downwards and c2 upwards; they turn "
          "at y = 102 and 118 and share no segment.");
    expectOverlapBeforeNudging(c1, c2);

    EXPECT_EQ(sourceSide(c1), ConnDirDown);
    EXPECT_EQ(sourceSide(c2), ConnDirUp);
    EXPECT_NEAR(drawnPoint(c1, 1).y, 102, 0.001);
    EXPECT_NEAR(drawnPoint(c2, 1).y, 118, 0.001);
    EXPECT_EQ(sharedLength(c1, c2), 0);
}

// When the required orders of a region don't fit together, its segments are
// still nudged apart, without them: the horizontal segments of c1 and c3 at
// the top are 20 apart. c1 and c3 keep their overlap at x = 140.
TEST_P(CollinearFixedFreeEndsAsDrawn, RegionIsNudgedWithoutTheOrderIfItDoesNotFit) {
    router->setRoutingParameter(idealNudgingDistance, 20);
    ConnRef *c1 = connect(140, 40, ConnDirLeft, 140, 100, ConnDirDown);
    connect(180, 60, ConnDirDown, 60, 0, ConnDirLeft);
    ConnRef *c3 = connect(0, 140, ConnDirRight, 140, 120, ConnDirUp);
    route("Expected: c3 crosses the top at y = 20, 20 above c1's start; c1 and "
          "c3 overlap at x = 140, from y = 100 to 120, and nowhere else.");
    expectOverlapBeforeNudging(c1, c3);

    EXPECT_NEAR(drawnPoint(c3, 1).y, 20, 0.001);
    EXPECT_NEAR(drawnPoint(c3, 2).y, 20, 0.001);
    EXPECT_NEAR(drawnPoint(c1, 1).y, 40, 0.001);
    EXPECT_NEAR(sharedLength(c1, c3), 20, 0.001);
    EXPECT_EQ(innerSegmentOverlaps(conns), "");
}

// With an idealNudgingDistance of 0 nothing is separated, and no end segment
// is given up either: both connectors leave their starts as requested, towards
// each other.
TEST_P(CollinearFixedFreeEndsAsDrawn, NoOrderWithoutNudgingDistance) {
    router->setRoutingParameter(idealNudgingDistance, 0);
    ConnRef *c1 = connect(120, 20, ConnDirDown, 200, 0, ConnDirRight);
    ConnRef *c2 = connect(120, 60, ConnDirUp, 0, 140, ConnDirAll);
    route("Expected: c1 leaves its start downwards and c2 upwards; they "
          "overlap at x = 120, from y = 20 to 60.");
    expectOverlapBeforeNudging(c1, c2);

    EXPECT_EQ(sourceSide(c1), ConnDirDown);
    EXPECT_EQ(sourceSide(c2), ConnDirUp);
    EXPECT_NEAR(sharedLength(c1, c2), 40, 0.001);
}

// Without the required order, the segments are nudged in the order that they
// have if none of them needs one, so c5's horizontal segment goes above c3's
// last one, at y = 20.
TEST_P(CollinearFixedFreeEndsAsDrawn, OrderByPositionIsRestored) {
    router->setRoutingParameter(idealNudgingDistance, 4);
    router->setRoutingParameter(portDirectionPenalty, 300);
    connect(80, 120, ConnDirRight, 180, 200, ConnDirAll);
    connect(240, 20, ConnDirAll, 220, 80, ConnDirLeft);
    ConnRef *c3 = connect(240, 0, ConnDirAll, 100, 20, ConnDirRight);
    connect(0, 120, ConnDirDown, 220, 220, ConnDirLeft);
    ConnRef *c5 = connect(240, 240, ConnDirLeft, 80, 40, ConnDirUp);
    route("Expected: c5 runs at y = 16, 4 above c3's last segment.");
    expectTouchBeforeNudging(c3, c5);

    EXPECT_NEAR(drawnPoint(c3, 1).y, 20, 0.001);
    EXPECT_NEAR(drawnPoint(c5, 1).y, 16, 0.001);
    EXPECT_NEAR(drawnPoint(c5, 2).y, 16, 0.001);
    EXPECT_EQ(innerSegmentOverlaps(conns), "");
}

// The separation also shrinks where a segment that can't move is in the way:
// c1 can turn right of its ends, at x = 140, only by moving next to c2's
// first segment, fixed at x = 160.
TEST_P(CollinearFixedFreeEndsAsDrawn, SeparationShrinksNextToFixedSegment) {
    router->setRoutingParameter(idealNudgingDistance, 20);
    addShape(180, 40, 220, 80);
    addShape(0, 140, 80, 220);
    ConnRef *c1 = connect(140, 100, ConnDirRight, 140, 80, ConnDirAll);
    ConnRef *c2 = connect(160, 140, ConnDirDown, 180, 100, ConnDirLeft);
    route("Expected: c1 and c2 share no segment at y = 100; c1 leaves its "
          "start to the right.");
    expectOverlapBeforeNudging(c1, c2);

    EXPECT_EQ(sourceSide(c1), ConnDirRight);
    EXPECT_NEAR(drawnPoint(c1, 1).x, 142, 0.001);
    EXPECT_EQ(sharedLength(c1, c2), 0);
}

// A pair with less room than the smallest separation needs, a tenth of
// idealNudgingDistance, leaves the other pairs of the region their order. c1
// and c2 start 3 apart, towards each other; c2 and c3 can be separated.
TEST_P(CollinearFixedFreeEndsAsDrawn, TooLittleRoomDoesNotAffectOtherPairs) {
    router->setRoutingParameter(idealNudgingDistance, 12);
    router->setRoutingParameter(portDirectionPenalty, 300);
    ConnRef *c1 = connect(140, 60, ConnDirDown, 160, 20, ConnDirAll);
    ConnRef *c2 = connect(140, 63, ConnDirUp, 140, 200, ConnDirDown);
    ConnRef *c3 = connect(140, 40, ConnDirDown, 100, 20, ConnDirDown);
    route("Expected: c2 and c3 share no segment at x = 140; c2 leaves its start "
          "upwards and c3 downwards. c1 and c2 overlap at x = 140, over less "
          "than 3.");
    expectOverlapBeforeNudging(c1, c2);
    expectOverlapBeforeNudging(c2, c3);

    EXPECT_EQ(sourceSide(c2), ConnDirUp);
    EXPECT_EQ(sourceSide(c3), ConnDirDown);
    EXPECT_EQ(sharedLength(c2, c3), 0);
    EXPECT_GT(sharedLength(c1, c2), 0);
    EXPECT_LT(sharedLength(c1, c2), 3);
}

// Without nudgeSharedPathsWithCommonEndPoint, two connectors whose shared path
// stops at the end of one of them are kept together, so their segments aren't
// reordered for the fixed ones: c3, which passes through c1's end, leaves its
// start upwards.
TEST_P(CollinearFixedFreeEndsAsDrawn, SegmentsKeptTogetherHaveNoOrder) {
    router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, false);
    router->setRoutingParameter(idealNudgingDistance, 12);
    router->setRoutingParameter(portDirectionPenalty, 300);
    ConnRef *c1 = connect(140, 180, ConnDirDown, 220, 240, ConnDirLeft);
    connect(240, 120, ConnDirAll, 220, 160, ConnDirRight);
    ConnRef *c3 = connect(220, 180, ConnDirUp, 120, 240, ConnDirRight);
    route("Expected: c3 leaves its start upwards, and passes right of it.");
    expectOverlapBeforeNudging(c1, c3);

    EXPECT_EQ(sourceSide(c3), ConnDirUp);
    EXPECT_NEAR(drawnPoint(c3, 2).x, 240, 0.001);
}

// A segment is nudged together with every segment it overlaps, whichever of
// the others in the region it is compared with first: c1's vertical segment
// is kept clear of c2's, at x = 0, although it overlaps no other.
TEST_P(CollinearFixedFreeEndsAsDrawn, RegionHasAllOverlappingSegments) {
    router->setRoutingParameter(shapeBufferDistance, 8);
    router->setRoutingParameter(idealNudgingDistance, 12);
    ConnRef *c1 = connect(60, 60, ConnDirLeft, 240, 100, ConnDirDown);
    connect(140, 100, ConnDirUp, 0, 240, ConnDirRight);
    connect(140, 160, ConnDirUp, 160, 0, ConnDirRight);
    route("Expected: left of its start, c1 runs at x = 12, 12 right of c2.");

    EXPECT_NEAR(drawnPoint(c1, 1).x, 12, 0.001);
    EXPECT_EQ(innerSegmentOverlaps(conns), "");
}

INSTANTIATE_TEST_SUITE_P(
    OrthogonalNudging,
    CollinearFixedFreeEndsAsDrawn,
    ::testing::Values(
        FreeEndsCase{"AsDrawn", false, true},
        FreeEndsCase{"AsDrawnNoUnifying", false, false}
    ),
    [](const ::testing::TestParamInfo<FreeEndsCase>& info) {
        return info.param.name;
    });
