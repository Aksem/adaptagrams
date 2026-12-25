#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * fixedSharedPathPenalty and crossingPenalty also count at the last step of a
 * route, to the end of the connector or to its pin: where two routes part or
 * cross there, or, with penaliseOrthogonalSharedPathsAtConnEnds, share the path
 * to a common pin.
 */

using namespace Avoid;

namespace {

double routeLength(const Polygon& route) {
    double length = 0;
    for (size_t i = 1; i < route.size(); ++i) {
        length += manhattanDist(route.at(i - 1), route.at(i));
    }
    return length;
}

}

// What the connectors of LevelEnds end at.
enum class Ends { Pins, Points };

struct LevelEndsCase {
    std::string name;
    Ends ends;
    bool swapXY;       // x and y exchanged: the shared line is vertical
    bool c1Reversed;   // c1 runs from c to a
    bool c1Checkpoint; // c1 passes through (200, 100)
};

void PrintTo(const LevelEndsCase& c, std::ostream *os) {
    *os << c.name;
}

// c1 connects a (right side) to c (left side), and c2 connects b (right side)
// to d (left side). The right side of b is level with the left side of c, at
// y = 300, so both connectors have an end on that line. Two obstacles lie
// above and below the line.
//
// The connectors must not share a part of the line: a route for c1 without
// that is as short as the shortest one with it, and costs less than the
// penalty more.
class LevelEnds : public ::testing::TestWithParam<LevelEndsCase> {
protected:
    Point at(double x, double y) const {
        return GetParam().swapXY ? Point(y, x) : Point(x, y);
    }

    ShapeRef *addShape(Router& router, double x1, double y1, double x2,
            double y2) const {
        Rectangle rect(at(x1, y1), at(x2, y2));
        return new ShapeRef(&router, rect);
    }

    // The end of a connector at the middle of the right side, or the left
    // side, of the box (x, y)-(x + 60, y + 40).
    ConnEnd addEnd(Router& router, double x, double y, bool rightSide) const {
        const bool swapXY = GetParam().swapXY;
        const ConnDirFlags dir = rightSide ?
                (swapXY ? ConnDirDown : ConnDirRight) :
                (swapXY ? ConnDirUp : ConnDirLeft);
        const Point end = at(rightSide ? x + 60 : x, y + 20);
        ShapeRef *shape = addShape(router, x, y, x + 60, y + 40);
        if (GetParam().ends == Ends::Points) {
            return ConnEnd(end, dir);
        }
        const Point side = at(rightSide ? 1 : 0, 0.5);
        new ShapeConnectionPin(shape, 1, side.x, side.y, true, 0.0, dir);
        return ConnEnd(shape, 1);
    }
};

// The search itself has to find routes that share nothing: nudging can separate
// overlapping ones, as it can in step 2. If the last step isn't charged, the
// search gives overlapping routes, whatever the penalty, in all cases but
// PinsReversed, where the routes part at an inner step of c1.
TEST_P(LevelEnds, DoNotShareTheLine) {
    const LevelEndsCase& c = GetParam();
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 8);
    router.setRoutingParameter(idealNudgingDistance, 4);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 0);
    router.setRoutingParameter(fixedSharedPathPenalty, 100);
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);

    ConnEnd a = addEnd(router, 60, 40, true);
    ConnEnd b = addEnd(router, 100, 280, true);
    ConnEnd cEnd = addEnd(router, 500, 280, false);
    ConnEnd d = addEnd(router, 500, 380, false);
    addShape(router, 380, 170, 500, 210);
    ShapeRef *below = addShape(router, 340, 360, 460, 400);

    ConnRef *c1 = c.c1Reversed ? new ConnRef(&router, cEnd, a) :
            new ConnRef(&router, a, cEnd);
    if (c.c1Checkpoint) {
        c1->setRoutingCheckpoints({ Checkpoint(at(200, 100)) });
    }
    ConnRef *c2 = new ConnRef(&router, b, d);

    // Also after the obstacle below the line moved away, and back.
    const double moves[] = { 0, 200, -200 };
    for (int step = 0; step < 3; ++step) {
        SCOPED_TRACE("step " + std::to_string(step + 1));
        if (moves[step] != 0) {
            const Point move = at(0, moves[step]);
            router.moveShape(below, move.x, move.y);
        }
        router.processTransaction();
        writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
                "output/LevelEnds_DoNotShareTheLine_" + c.name + "-" +
                std::to_string(step + 1),
                std::string("Expected: c1 (between a and c) and c2 (between "
                    "b and d) run on top of each other nowhere, in "
                    "particular not on the line ") +
                (c.swapXY ? "x" : "y") + " = 300 between b and c." +
                (c.c1Checkpoint ? " c1 passes through its checkpoint." : ""),
                { SvgLabel(at(120, 60), "a"), SvgLabel(at(160, 300), "b"),
                  SvgLabel(at(500, 300), "c"), SvgLabel(at(500, 400), "d") });

        const Polygon& r1 = c1->displayRoute();
        const Polygon& r2 = c2->displayRoute();
        EXPECT_EQ(sharedLength(c1, c2), 0)
                << routeToString(r1) << "\n" << routeToString(r2);
        const std::vector<Point>& s1 = c1->route().ps;
        const std::vector<Point>& s2 = c2->route().ps;
        for (size_t i = 1; i < s1.size(); ++i) {
            for (size_t j = 1; j < s2.size(); ++j) {
                EXPECT_LE(sharedLength(s1[i - 1], s1[i], s2[j - 1], s2[j]), 0)
                        << "Before nudging: " << routeToString(c1->route())
                        << "\n" << routeToString(c2->route());
            }
        }
        if (c.c1Checkpoint) {
            Point before;
            EXPECT_TRUE(routePointBefore(r1, at(200, 100), before))
                    << routeToString(r1);
        }
        ASSERT_GE(r1.size(), 2u);
        ASSERT_GE(r2.size(), 2u);
        const Point first = at(120, 60), last = at(500, 300);
        EXPECT_EQ(r1.at(0), c.c1Reversed ? last : first);
        EXPECT_EQ(r1.at(r1.size() - 1), c.c1Reversed ? first : last);
        EXPECT_EQ(r2.at(0), at(160, 300));
        EXPECT_EQ(r2.at(r2.size() - 1), at(500, 400));
        // As short as the distance between the ends.
        EXPECT_DOUBLE_EQ(routeLength(r1), 380 + 240) << routeToString(r1);
        EXPECT_DOUBLE_EQ(routeLength(r2), 340 + 100) << routeToString(r2);
    }
}

INSTANTIATE_TEST_SUITE_P(LastStepPenalties, LevelEnds, ::testing::Values(
        LevelEndsCase{ "Pins", Ends::Pins, false, false, false },
        LevelEndsCase{ "PinsSwapped", Ends::Pins, true, false, false },
        LevelEndsCase{ "PinsReversed", Ends::Pins, false, true, false },
        LevelEndsCase{ "PinsCheckpoint", Ends::Pins, false, false, true },
        LevelEndsCase{ "Points", Ends::Points, false, false, false },
        LevelEndsCase{ "PointsSwapped", Ends::Points, true, false, false }),
        [](const ::testing::TestParamInfo<LevelEndsCase>& info) {
            return info.param.name;
        });

namespace {

// A connector between two free points, with ConnDirRight requested at `from` and
// ConnDirLeft at `to`. Its route can still leave or arrive on another side.
ConnRef *connect(Router& router, const Point& from, const Point& to) {
    return new ConnRef(&router, ConnEnd(from, ConnDirRight),
            ConnEnd(to, ConnDirLeft));
}

}

// The length of the last step counts when the penalty is charged there.
// c1 has two routes with one bend, equally long: one turns at its start, one at
// its end. The shape is in the way of c2's route that turns at its start, so c2
// turns at its end. If c1 does too, they share a part of the line x = 300. So
// even a penalty that is much smaller than c1's last step, 140 long, must keep
// them apart.
TEST(LastStepPenalties, SmallPenaltyKeepsEquallyLongRoutesApart) {
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 20);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 0);
    router.setRoutingParameter(fixedSharedPathPenalty, 10);
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
    Rectangle rect(Point(100, 0), Point(140, 40));
    new ShapeRef(&router, rect);
    ConnRef *c1 = connect(router, Point(0, 100), Point(300, 300));
    ConnRef *c2 = connect(router, Point(20, 160), Point(300, 20));

    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/LastStepPenalties_SmallPenaltyKeepsEquallyLongRoutesApart",
            "Expected: c1 and c2 don't share a part of the line x = 300.",
            { SvgLabel(Point(0, 100), "c1"), SvgLabel(Point(20, 160), "c2") });

    EXPECT_EQ(sharedLength(c1, c2), 0)
            << routeToString(c1->displayRoute()) << "\n"
            << routeToString(c2->displayRoute());
    EXPECT_DOUBLE_EQ(routeLength(c1->displayRoute()), 300 + 200);
    EXPECT_THAT(c2, IsEqualToRoute(std::vector<Point>{
            Point(20, 160), Point(300, 160), Point(300, 20) }));
}

// crossingPenalty: c1 runs from (300, 140) to (20, 40), and c2 from (340, 20)
// to (0, 60). They have routes that don't cross and are as short as those
// that do, so they must not cross.
TEST(LastStepPenalties, CrossingAtTheLastStepIsAvoided) {
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 8);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 100);
    router.setRoutingParameter(fixedSharedPathPenalty, 0);
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
    Rectangle rect(Point(80, 160), Point(160, 240));
    new ShapeRef(&router, rect);
    ConnRef *c1 = new ConnRef(&router, ConnEnd(Point(300, 140), ConnDirLeft),
            ConnEnd(Point(20, 40), ConnDirRight));
    ConnRef *c2 = new ConnRef(&router, ConnEnd(Point(340, 20), ConnDirLeft),
            ConnEnd(Point(0, 60), ConnDirRight));

    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/LastStepPenalties_CrossingAtTheLastStepIsAvoided",
            "Expected: c1 and c2 don't cross.",
            { SvgLabel(Point(300, 140), "c1"), SvgLabel(Point(340, 20), "c2") });

    EXPECT_EQ(properCrossings({ c1, c2 }), 0)
            << routeToString(c1->displayRoute()) << "\n"
            << routeToString(c2->displayRoute());
    EXPECT_DOUBLE_EQ(routeLength(c1->displayRoute()), 280 + 100);
    EXPECT_DOUBLE_EQ(routeLength(c2->displayRoute()), 340 + 40);
}

// The step from a pin to the connector's own vertex at the centre of the shape
// is free, also if another pin of the class sees the pin. c1 ends at a class
// with two pins above each other. Its shortest route goes to the lower one and
// crosses c2; the route to the upper one is 40 longer, less than the penalty of
// 50, and doesn't cross. If the free step is charged, c1 crosses c2.
TEST(LastStepPenalties, PinsThatSeeEachOther) {
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 8);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 50);
    router.setRoutingParameter(fixedSharedPathPenalty, 100);
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
    Rectangle rect(Point(300, 100), Point(400, 180));
    ShapeRef *shape = new ShapeRef(&router, rect);
    addPinAt(shape, 1, 50, 20, ConnDirAll);
    addPinAt(shape, 1, 50, 60, ConnDirAll);
    ConnRef *c1 = new ConnRef(&router, ConnEnd(Point(0, 300), ConnDirAll),
            ConnEnd(shape, 1));
    ConnRef *c2 = new ConnRef(&router, ConnEnd(Point(60, 140), ConnDirAll),
            ConnEnd(Point(440, 160), ConnDirAll));

    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/LastStepPenalties_PinsThatSeeEachOther",
            "Expected: c1 ends at the upper pin, (350, 120), and doesn't "
            "cross c2.",
            { SvgLabel(Point(0, 300), "c1"), SvgLabel(Point(60, 140), "c2") });

    const Polygon& r1 = c1->displayRoute();
    ASSERT_GE(r1.size(), 2u);
    EXPECT_EQ(r1.at(r1.size() - 1), Point(350, 120));
    EXPECT_EQ(properCrossings({ c1, c2 }), 0) << routeToString(r1) << "\n"
            << routeToString(c2->displayRoute());
    EXPECT_DOUBLE_EQ(routeLength(r1), 350 + 180);
}

// With both penalties off, the last step isn't charged. c1 has two routes of
// equal cost, which turn at its start and at its end, and charging the step
// would make the search find the other one.
TEST(LastStepPenalties, WithoutPenaltiesTheRouteTurnsAtItsEnd) {
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 8);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 0);
    router.setRoutingParameter(fixedSharedPathPenalty, 0);
    ConnRef *c1 = connect(router, Point(0, 20), Point(340, 60));
    ConnRef *c2 = connect(router, Point(0, 80), Point(340, 80));

    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/LastStepPenalties_WithoutPenaltiesTheRouteTurnsAtItsEnd",
            "Expected: c1 turns at x = 340; c2 is straight.",
            { SvgLabel(Point(0, 20), "c1"), SvgLabel(Point(0, 80), "c2") });

    EXPECT_THAT(c1, IsEqualToRoute(std::vector<Point>{
            Point(0, 20), Point(340, 20), Point(340, 60) }));
    EXPECT_THAT(c2, IsEqualToRoute(std::vector<Point>{
            Point(0, 80), Point(340, 80) }));
}

// Two connectors that end at one pin. penaliseOrthogonalSharedPathsAtConnEnds
// decides whether they may share the path to it.
class SharedEnd : public ::testing::Test {
protected:
    // Routes c1 from s1 and c2 from s2, on the left and below, to a pin of s3
    // that is `pinAt` from the top left corner of s3 and visible in `dirs`.
    void route(bool penaliseSharedEnds, const Point& pinAt, ConnDirFlags dirs,
            const std::string& name, const std::string& note) {
        router.setRoutingParameter(shapeBufferDistance, 8);
        router.setRoutingParameter(segmentPenalty, 10);
        router.setRoutingParameter(crossingPenalty, 0);
        router.setRoutingParameter(fixedSharedPathPenalty, 100);
        router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes,
                false);
        router.setRoutingOption(penaliseOrthogonalSharedPathsAtConnEnds,
                penaliseSharedEnds);
        Rectangle r1(Point(0, 120), Point(60, 160));
        Rectangle r2(Point(0, 220), Point(60, 260));
        Rectangle r3(Point(400, 50), Point(460, 90));
        ShapeRef *s1 = new ShapeRef(&router, r1);
        ShapeRef *s2 = new ShapeRef(&router, r2);
        ShapeRef *s3 = new ShapeRef(&router, r3);
        addPinAt(s1, 1, 60, 20, ConnDirRight);
        addPinAt(s2, 1, 60, 20, ConnDirRight);
        addPinAt(s3, 1, pinAt.x, pinAt.y, dirs)->setExclusive(false);
        c1 = new ConnRef(&router, ConnEnd(s1, 1), ConnEnd(s3, 1));
        c2 = new ConnRef(&router, ConnEnd(s2, 1), ConnEnd(s3, 1));
        router.processTransaction();
        writeDiagramSvg(&router, IMAGE_OUTPUT_PATH "output/" + name,
                note, { SvgLabel(s1, "s1"), SvgLabel(s2, "s2"),
                    SvgLabel(s3, "s3") });
        const Point pin(400 + pinAt.x, 50 + pinAt.y);
        for (ConnRef *conn : { c1, c2 }) {
            const Polygon& r = conn->displayRoute();
            ASSERT_GE(r.size(), 2u);
            EXPECT_EQ(r.at(r.size() - 1), pin) << routeToString(r);
        }
    }

    // Whether both connectors reach their end from below.
    bool fromBelow() const {
        for (ConnRef *conn : { c1, c2 }) {
            const Polygon& r = conn->displayRoute();
            if (r.size() < 2 || sideOf(r.at(r.size() - 2), r.at(r.size() - 1))
                    != ConnDirDown) {
                return false;
            }
        }
        return true;
    }

    Router router{ OrthogonalRouting };
    ConnRef *c1 = nullptr;
    ConnRef *c2 = nullptr;
};

struct SharedPin {
    std::string name;
    Point at; // from the top left corner of s3
    ConnDirFlags dirs;
};

void PrintTo(const SharedPin& pin, std::ostream *os) {
    *os << pin.name;
}

class SharedPinEnd : public SharedEnd,
        public ::testing::WithParamInterface<SharedPin> {
};

// With the option on, the routes reach the pin from different sides, wherever
// it is on the shape. dst() of a connector has the pin's position only in the
// case Centre; the others also fail if cost() looks for the end there.
TEST_P(SharedPinEnd, PenalisedUsesAnotherSide) {
    const SharedPin& pin = GetParam();
    route(true, pin.at, pin.dirs,
            "SharedPinEnd_PenalisedUsesAnotherSide_" + pin.name,
            "Expected: the routes reach the pin of s3 from two sides.");
    EXPECT_EQ(sharedLength(c1, c2), 0)
            << routeToString(c1->displayRoute()) << "\n"
            << routeToString(c2->displayRoute());
}

INSTANTIATE_TEST_SUITE_P(LastStepPenalties, SharedPinEnd, ::testing::Values(
        SharedPin{ "Centre", Point(30, 20), ConnDirAll },
        SharedPin{ "Inside", Point(15, 20), ConnDirAll },
        SharedPin{ "Corner", Point(0, 40),
            (ConnDirFlags) (ConnDirLeft | ConnDirDown) }),
        [](const ::testing::TestParamInfo<SharedPin>& info) {
            return info.param.name;
        });

// With the option on, but only one side to reach the pin from, the routes
// share the path to it: the penalty doesn't leave a connector without a route.
TEST_F(SharedEnd, PenalisedWithOneSideIsShared) {
    route(true, Point(30, 20), ConnDirDown,
            "SharedEnd_PenalisedWithOneSideIsShared",
            "Expected: both routes reach the centre of s3, from below.");
    EXPECT_GT(sharedLength(c1, c2), 0);
    EXPECT_TRUE(fromBelow());
}

// With the option off, the routes share the path to the pin, as the shortest
// routes with one bend do.
TEST_F(SharedEnd, NotPenalisedIsShared) {
    route(false, Point(30, 20), ConnDirAll, "SharedEnd_NotPenalisedIsShared",
            "Expected: both routes have one bend and reach the centre of s3 "
            "from below.");
    EXPECT_EQ(c1->displayRoute().size(), 3u);
    EXPECT_EQ(c2->displayRoute().size(), 3u);
    EXPECT_GT(sharedLength(c1, c2), 0);
    EXPECT_TRUE(fromBelow());
}

// With penaliseOrthogonalSharedPathsAtConnEnds on: c2 passes through (440, 20)
// first, on the other side of the pin that both connectors end at. The
// shortest way there runs through the pin on top of c1. The path that they
// share counts at the pin on the way to the checkpoint too, so c2 takes the
// way that shares none.
TEST(LastStepPenalties, WayToACheckpointDoesNotShareThePathToThePin) {
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 0);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 0);
    router.setRoutingParameter(fixedSharedPathPenalty, 100);
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
    router.setRoutingOption(penaliseOrthogonalSharedPathsAtConnEnds, true);
    Rectangle rect(Point(200, 180), Point(280, 240));
    ShapeRef *shape = new ShapeRef(&router, rect);
    addPinAt(shape, 1, 40, 0, ConnDirAll)->setExclusive(false);
    ConnRef *c1 = new ConnRef(&router, ConnEnd(Point(120, 240)),
            ConnEnd(shape, 1));
    ConnRef *c2 = new ConnRef(&router, ConnEnd(Point(140, 180)),
            ConnEnd(shape, 1));
    c2->setRoutingCheckpoints({ Checkpoint(Point(440, 20)) });

    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH "output/LastStepPenalties_"
            "WayToACheckpointDoesNotShareThePathToThePin",
            "Expected: c1 and c2 share no part of the line y = 180. c2 passes "
            "through its checkpoint, (440, 20).",
            { SvgLabel(Point(120, 240), "c1"), SvgLabel(Point(140, 180), "c2") });

    EXPECT_THAT(c1, IsEqualToRoute(std::vector<Point>{
            Point(120, 240), Point(120, 180), Point(240, 180) }));
    EXPECT_THAT(c2, IsEqualToRoute(std::vector<Point>{
            Point(140, 180), Point(140, 20), Point(440, 20), Point(440, 180),
            Point(240, 180) }));
    EXPECT_EQ(sharedLength(c1, c2), 0);
}

// Connectors that end at a common junction may share the path to it, even with
// the option on: they are parts of one hyperedge.
TEST(LastStepPenalties, PathToACommonJunctionIsShared) {
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 8);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 0);
    router.setRoutingParameter(fixedSharedPathPenalty, 100);
    router.setRoutingOption(penaliseOrthogonalSharedPathsAtConnEnds, true);
    router.setRoutingOption(improveHyperedgeRoutesMovingJunctions, false);
    router.setRoutingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions, false);
    JunctionRef *junction = new JunctionRef(&router, Point(400, 80));
    ConnRef *c1 = new ConnRef(&router, ConnEnd(Point(60, 140), ConnDirRight),
            ConnEnd(junction));
    ConnRef *c2 = new ConnRef(&router, ConnEnd(Point(60, 240), ConnDirRight),
            ConnEnd(junction));

    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/LastStepPenalties_PathToACommonJunctionIsShared",
            "Expected: both routes have one bend and reach the junction at "
            "(400, 80) from below.",
            { SvgLabel(Point(60, 140), "c1"), SvgLabel(Point(60, 240), "c2") });

    EXPECT_THAT(c1, IsEqualToRoute(std::vector<Point>{
            Point(60, 140), Point(400, 140), Point(400, 80) }));
    EXPECT_THAT(c2, IsEqualToRoute(std::vector<Point>{
            Point(60, 240), Point(400, 240), Point(400, 80) }));
}
