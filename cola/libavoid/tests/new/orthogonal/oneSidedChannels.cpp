#include <utility>
#include <vector>
#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Orthogonal nudging of segments whose channel is bounded on one side only.
 *
 * Nudging keeps each segment between the obstacles on either side of it, its
 * channel. A channel bounded on one side only has a solver variable for that
 * side alone. When the solver can't keep the segments in their channels, it
 * moves channel sides, and nudgeOrthogonalRoutes() looks at the moved sides
 * to decide which separations to reduce. The scenes below move such a lone
 * side. They are random scenes reduced to the shapes, pins and connectors
 * that still move it. See also nudgeSharedPaths.cpp, whose scene moves a
 * lone left side after the last segment's variable
 * (https://github.com/Aksem/adaptagrams/issues/64).
 *
 * These tests check the routes only, so a failure can come from any stage of
 * routing, and nothing checks that a scene still moves the side it was
 * reduced for. unsatisfiedRanges.cpp tests the recording of ranges on its
 * own: when both fail, look there first.
 */

using namespace Avoid;

class OneSidedChannels : public testing::Test {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
        router->setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
    }

    void TearDown() override {
        delete router;
    }

    ShapeRef *addShape(double x, double y, double width, double height) {
        Rectangle rect(Point(x, y), Point(x + width, y + height));
        ShapeRef *shape = new ShapeRef(router, rect);
        shapes.push_back(shape);
        return shape;
    }

    // A non-exclusive pin, so that several connectors can share it.
    void addPin(ShapeRef *shape, unsigned int pinClass, double x, double y,
            ConnDirFlags dirs) {
        addPinAt(shape, pinClass, x, y, dirs)->setExclusive(false);
    }

    ConnRef *connect(ShapeRef *src, unsigned int srcPin, ShapeRef *dst,
            unsigned int dstPin) {
        ConnRef *conn = new ConnRef(router, ConnEnd(src, srcPin), ConnEnd(dst, dstPin));
        conns.push_back(conn);
        return conn;
    }

    // Every connector has a valid orthogonal route that passes through no
    // shape but the ones it connects.
    void expectRoutesAvoidShapes() {
        for (ConnRef *conn : conns) {
            EXPECT_TRUE(conn->hasValidRoute()) << "connector " << conn->id();
            const PolyLine& route = conn->displayRoute();
            EXPECT_TRUE(isOrthogonalRoute(route)) << "connector " << conn->id();
            std::pair<ConnEnd, ConnEnd> ends = conn->endpointConnEnds();
            for (ShapeRef *shape : shapes) {
                if (shape == ends.first.shape() || shape == ends.second.shape()) {
                    continue;
                }
                EXPECT_FALSE(routeEntersBox(route, shape->polygon().offsetBoundingBox(0)))
                        << "connector " << conn->id() << " enters shape " << shape->id();
            }
        }
    }

    // A scene in which the solver moves a left side whose channel has no right
    // side, followed by the next segment's variable. Shared paths are nudged
    // apart (the default): such a side moves without the option's equality
    // constraints. Three connectors share the pin of s0 and turn at
    // horizontals below it. Their channels are bounded above by s0; only the
    // longest, which passes over the shape at (220, 668), is bounded below as
    // well.
    void buildLeftSideWithoutRightSide() {
        router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, true);
        router->setRoutingParameter(shapeBufferDistance, 20);
        router->setRoutingParameter(idealNudgingDistance, 4);
        ShapeRef *s0 = addShape(1588, 500, 88, 124);
        addPin(s0, 1, 35.2, 124, ConnDirDown);
        ShapeRef *s1 = addShape(112, 12, 84, 120);
        addPin(s1, 1, 75.6, 120, ConnDirDown);
        ShapeRef *s2 = addShape(1156, 20, 136, 108);
        addPin(s2, 1, 95.2, 108, ConnDirDown);
        addPin(s2, 2, 13.6, 108, ConnDirDown);
        addShape(220, 668, 116, 44);
        connect(s1, 1, s0, 1);
        connect(s0, 1, s2, 2);
        connect(s2, 1, s0, 1);
        router->processTransaction();
    }

    Router *router;
    std::vector<ShapeRef *> shapes;
    std::vector<ConnRef *> conns;
};

// In the scene above, every route is valid, orthogonal and out of the shapes
// it doesn't connect.
TEST_F(OneSidedChannels, LeftSideWithoutRightSide) {
    buildLeftSideWithoutRightSide();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/OneSidedChannels_LeftSideWithoutRightSide");
    expectRoutesAvoidShapes();
}

// In the same scene, the connectors' inner segments are nudged apart: where
// they don't fit their channels at idealNudgingDistance, the separation
// shrinks until they do, rather than leaving them on one line.
//
// Reproduces https://github.com/Aksem/adaptagrams/issues/39: the
// horizontals of all three connectors stay on one line at y = 644. Disabled
// until it is fixed.
TEST_F(OneSidedChannels, DISABLED_InnerSegmentsDontOverlap) {
    buildLeftSideWithoutRightSide();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/OneSidedChannels_InnerSegmentsDontOverlap");
    EXPECT_EQ(innerSegmentOverlaps(conns), "");
}

// A moved right side whose channel has no left side, both when it would
// start a range of unsatisfied variables and when it extends one. Shared
// paths with a common end point aren't nudged apart.
TEST_F(OneSidedChannels, RightSideWithoutLeftSide) {
    router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, false);
    router->setRoutingParameter(shapeBufferDistance, 30);
    router->setRoutingParameter(idealNudgingDistance, 10);
    ShapeRef *s0 = addShape(572, 816, 76, 68);
    addPin(s0, 1, 30.4, 68, ConnDirDown);
    ShapeRef *s1 = addShape(392, 204, 132, 60);
    addPin(s1, 1, 132, 48, ConnDirRight);
    addPin(s1, 2, 92.4, 60, ConnDirDown);
    ShapeRef *s2 = addShape(108, 408, 112, 200);
    addPin(s2, 1, 0, 100, ConnDirLeft);
    connect(s1, 1, s0, 1);
    connect(s2, 1, s0, 1);
    connect(s0, 1, s1, 2);

    router->processTransaction();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/OneSidedChannels_RightSideWithoutLeftSide");
    expectRoutesAvoidShapes();
}

// A moved right side whose channel has no left side, extending a range of
// unsatisfied variables. Shared paths are nudged apart (the default).
TEST_F(OneSidedChannels, RightSideWithoutLeftSideInRange) {
    router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, true);
    router->setRoutingParameter(shapeBufferDistance, 30);
    router->setRoutingParameter(idealNudgingDistance, 10);
    ShapeRef *s0 = addShape(1308, 460, 144, 108);
    addPin(s0, 1, 43.2, 0, ConnDirUp);
    ShapeRef *s1 = addShape(536, 384, 88, 208);
    addPin(s1, 1, 88, 20.8, ConnDirRight);
    ShapeRef *s2 = addShape(1544, 844, 136, 120);
    addPin(s2, 1, 108.8, 0, ConnDirUp);
    connect(s0, 1, s2, 1);
    connect(s0, 1, s2, 1);
    connect(s2, 1, s0, 1);
    connect(s1, 1, s2, 1);

    router->processTransaction();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/OneSidedChannels_RightSideWithoutLeftSideInRange");
    expectRoutesAvoidShapes();
}
