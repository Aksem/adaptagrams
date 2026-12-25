#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "gmock/gmock.h"
#include "helpers.h"

/*
 * Test nudging of many routes at once. It checks following issue https://github.com/Aksem/adaptagrams/issues/24 .
 * Reproducible example from https://github.com/Aksem/libavoid-js/issues/23
 * */


class NudgingOrthogonalRouter : public ::testing::Test {
protected:
    void SetUp() override {
        router = new Avoid::Router(Avoid::OrthogonalRouting);
        router->setRoutingParameter(Avoid::RoutingParameter::shapeBufferDistance, 30);
        router->setRoutingParameter(Avoid::RoutingParameter::idealNudgingDistance, 10);
        router->setRoutingOption(Avoid::RoutingOption::nudgeOrthogonalSegmentsConnectedToShapes, true);
        router->setRoutingOption(Avoid::RoutingOption::nudgeOrthogonalTouchingColinearSegments, false);
        router->setRoutingOption(Avoid::RoutingOption::performUnifyingNudgingPreprocessingStep, true);
        router->setRoutingOption(Avoid::RoutingOption::nudgeSharedPathsWithCommonEndPoint, true);
    }

    void TearDown() override {
        delete router;
    }

    // , unsigned int shapeId, unsigned int connectionId, unsigned int connectionId2 = 0
    Avoid::ShapeRef* addChild(Avoid::Point topLeft, Avoid::Point bottomRight) {
        Avoid::Rectangle childRectangle(topLeft, bottomRight);
        Avoid::ShapeRef *childShape = new Avoid::ShapeRef(router, childRectangle);
        return childShape;
    }

    Avoid::ConnRef*  connectShapes(Avoid::ShapeRef *shape1, Avoid::ShapeRef *shape2) {
        Avoid::ShapeConnectionPin *shapeConnectionPinSrc1 = new Avoid::ShapeConnectionPin(shape1, 1,
                               0.5, 0.5, true, 0.0, Avoid::ConnDirAll);
        shapeConnectionPinSrc1->setExclusive(false);
        Avoid::ConnEnd connRefSrcConnEnd(shape1, 1);

        Avoid::ShapeConnectionPin *shapeConnectionPinDest1 = new Avoid::ShapeConnectionPin(shape2, 1,
                               0.5, 0.5, true, 0.0, Avoid::ConnDirAll);
        shapeConnectionPinDest1->setExclusive(false);
        Avoid::ConnEnd connRefDestConnEnd(shape2, 1);

        Avoid::ConnRef *connection = new Avoid::ConnRef(router, connRefSrcConnEnd, connRefDestConnEnd);
        return connection;
    }

    Avoid::Router *router;
};

TEST_F(NudgingOrthogonalRouter, Multiple) {
    // currently this test also checks whether routing with nudging doesn't crash in this particular case.
    // (reproduces https://github.com/Aksem/adaptagrams/issues/24 )
    int w = 120;
    int h = 120;

    Avoid::ShapeRef *shapeRef1 = addChild({ 0, 680 }, { 0.0 + w, 700.0 + h });
    Avoid::ShapeRef *shapeRef2 = addChild({ 320, 1055 }, { 320.0 + w, 1055.0 + h });
    Avoid::ShapeRef *shapeRef3 = addChild({ 320, 1255 }, { 320.0 + w, 1255.0 + h });
    Avoid::ShapeRef *shapeRef4 = addChild({ 320, 1255 }, { 320.0 + w, 1255.0 + h });
    Avoid::ShapeRef *shapeRef5 = addChild({ 320, 1565 }, { 320.0 + w, 1565.0 + h });
    Avoid::ShapeRef *shapeRef6 = addChild({ 320, 1735 }, { 320.0 + w, 1735.0 + h });
    Avoid::ShapeRef *shapeRef7 = addChild({ 320, 1905 }, { 320.0 + w, 1905.0 + h });
    Avoid::ShapeRef *shapeRef8 = addChild({ 320, 2075 }, { 320.0 + w, 2075.0 + h });
    Avoid::ShapeRef *shapeRef9 = addChild({ 640, 1605 }, { 640.0 + w, 1605.0 + h });
    Avoid::ShapeRef *shapeRef10 = addChild({ 320, 2245 }, { 320.0 + w, 2245.0 + h });
    Avoid::ShapeRef *shapeRef11 = addChild({ 640, 25 }, { 640.0 + w, 25.0 + h });
    Avoid::ShapeRef *shapeRef12 = addChild({ 320, 25 }, { 320.0 + w, 25.0 + h });

    std::vector<Avoid::ShapeRef *> shapes = { shapeRef1, shapeRef2, shapeRef3, shapeRef4, shapeRef5, shapeRef6, shapeRef7, shapeRef8, shapeRef9, shapeRef10, shapeRef11, shapeRef12 };

    int numConnections = 2;
    std::vector<Avoid::ConnRef *> connections;
    for (int i = 0; i < shapes.size(); i++)
    {
        // create two way connections between shapes
        for (int j = 0; j < shapes.size(); j++)
        {
            // Create multiple connections between shape[i] and shape[j]
            for (int k = 0; k < numConnections; k++)
            {
                connections.push_back(connectShapes(shapes[i], shapes[j]));
            }
        }
    }

    router->processTransaction();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/NudgingOrthogonalRouter_Multiple");

    for (Avoid::ConnRef *conn : connections)
    {
        router->deleteConnector(conn);
    }

    for (Avoid::ShapeRef *shapeRef : shapes)
    {
        router->deleteShape(shapeRef);
    }
}

// ---- Pairs of connectors that share a path ---------------------------------
// With nudgeSharedPathsWithCommonEndPoint off, nudging keeps the segments of
// two connectors that share a path with a common end point together. Which
// connectors form such a pair must not depend on their ids beyond telling
// them apart: a connector that shares no path with another must route the
// same whatever its id.

namespace {

// The routes of three connectors: 1 and 3 join the same two pins in opposite
// directions, so they share a path with a common end point; the third,
// `unrelatedId`, shares nothing with them.
std::string routesWithUnrelatedConnector(unsigned int unrelatedId) {
    Avoid::Router router(Avoid::OrthogonalRouting);
    router.setRoutingOption(Avoid::nudgeSharedPathsWithCommonEndPoint, false);
    router.setRoutingParameter(Avoid::shapeBufferDistance, 10);
    router.setRoutingParameter(Avoid::idealNudgingDistance, 5);
    auto addShape = [&](double x, double y, double w, double h) {
        Avoid::Rectangle rect(Avoid::Point(x, y), Avoid::Point(x + w, y + h));
        return new Avoid::ShapeRef(&router, rect);
    };
    // A non-exclusive pin at (x, y) from the shape's top left corner.
    auto addPin = [](Avoid::ShapeRef *shape, unsigned int pinClass, double x,
            double y, Avoid::ConnDirFlags dir) {
        auto *pin = new Avoid::ShapeConnectionPin(shape, pinClass, x, y,
                false, 0, dir);
        pin->setExclusive(false);
    };
    Avoid::ShapeRef *s0 = addShape(176, 552, 136, 144);
    addPin(s0, 1, 0, 57.6, Avoid::ConnDirLeft);
    Avoid::ShapeRef *s1 = addShape(228, 44, 84, 112);
    addPin(s1, 1, 0, 33.6, Avoid::ConnDirLeft);
    addPin(s1, 2, 0, 100.8, Avoid::ConnDirLeft);
    Avoid::ShapeRef *s2 = addShape(1160, 820, 48, 92);
    addPin(s2, 1, 9.6, 92, Avoid::ConnDirDown);
    addShape(1152, 456, 160, 192);
    addShape(1580, 640, 76, 212);

    Avoid::ConnRef *c1 = new Avoid::ConnRef(&router, Avoid::ConnEnd(s1, 2),
            Avoid::ConnEnd(s2, 1), 1);
    Avoid::ConnRef *c3 = new Avoid::ConnRef(&router, Avoid::ConnEnd(s2, 1),
            Avoid::ConnEnd(s1, 2), 3);
    Avoid::ConnRef *unrelated = new Avoid::ConnRef(&router,
            Avoid::ConnEnd(s1, 1), Avoid::ConnEnd(s0, 1), unrelatedId);
    router.processTransaction();
    router.outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/SharedPathPairs_UnrelatedConnectorIgnoresIdModulo65536-" +
            std::to_string(unrelatedId));
    return "connector 1: " + routeToString(c1->displayRoute()) +
            "\nconnector 3: " + routeToString(c3->displayRoute()) +
            "\nunrelated: " + routeToString(unrelated->displayRoute());
}

}  // namespace

// The unrelated connector gets the id 65539, which equals 3 modulo 65536, and
// then 85539, which doesn't; both are larger than the other two ids, so their
// order is the same. The routes must be the same.
//
// Reproduces https://github.com/Aksem/adaptagrams/issues/91: with 65539
// nudging treats the unrelated connector as if it were connector 3, and pulls
// connector 1's vertical segment from x = 218 onto the unrelated connector's
// at x = 166. Disabled until it is fixed.
TEST(SharedPathPairs, DISABLED_UnrelatedConnectorIgnoresIdModulo65536) {
    EXPECT_EQ(routesWithUnrelatedConnector(65539),
            routesWithUnrelatedConnector(85539));
}

// ---- Segments between fixed segments ---------------------------------------
// When the segments of a region don't fit their channel at
// idealNudgingDistance, nudging reduces the separation until they do. Here
// nine connectors start at one point, with the default options. A shape to
// the right of the start makes them all leave it downward. The last segments
// of five of them are horizontals at y = 149 and y = 159, which nudging keeps
// in place. The other four turn at horizontals between those, below one
// shape and above another, so they fit only at a separation of at most 2.

// The four horizontals between y = 149 and y = 159 are nudged apart.
//
// Reproduces https://github.com/Aksem/adaptagrams/issues/121: they stay on
// one line at y = 154. Disabled until it is fixed.
TEST(SegmentsBetweenFixedSegments, DISABLED_InnerSegmentsDontOverlap) {
    Avoid::Router router(Avoid::OrthogonalRouting);
    auto addShape = [&](double x, double y, double w, double h) {
        Avoid::Rectangle rect(Avoid::Point(x, y), Avoid::Point(x + w, y + h));
        new Avoid::ShapeRef(&router, rect);
    };
    addShape(143, 128, 20, 20);
    addShape(3, 160, 20, 20);
    addShape(77, 10, 56, 40);

    const Avoid::Point start(17, 20);
    const Avoid::Point ends[] = {
        Avoid::Point(742, 187), Avoid::Point(1019, 159), Avoid::Point(792, 159),
        Avoid::Point(600, 168), Avoid::Point(600, 149), Avoid::Point(509, 159),
        Avoid::Point(459, 168), Avoid::Point(317, 168), Avoid::Point(317, 149)
    };
    std::vector<Avoid::ConnRef *> conns;
    for (const Avoid::Point& end : ends) {
        conns.push_back(new Avoid::ConnRef(&router, Avoid::ConnEnd(start),
                Avoid::ConnEnd(end)));
    }
    router.processTransaction();
    router.outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/SegmentsBetweenFixedSegments_InnerSegmentsDontOverlap");
    EXPECT_EQ(innerSegmentOverlaps(conns), "");
}

// ---- U-turns ---------------------------------------------------------------

// Nudging moves a connector away from another one without laying two of its
// own segments on top of each other. c1 leaves its start rightward along
// y = 12 and turns round, because its end is further left. The search leads it
// back along y = 16: on the shape's top side, then, left of the shape, on the
// last segment of c2. Nudging has to separate c1's segment at y = 16 from c2,
// and must keep it apart from c1's segment at y = 12. c1's two segments are
// routed 4 apart, which is idealNudgingDistance, so the one that moves can't
// keep the full distance from both y = 12 and y = 16.
//
// c2 starts above c1, so that c1's start isn't on the edge of the scene: the
// router lets a connector leave a free end there in more directions than its
// ConnEnd gives, and c1 would run straight to the left.
//
// Reproduces https://github.com/Aksem/adaptagrams/issues/153: c1's segment at
// y = 16 is moved to y = 12. Disabled until it is fixed.
TEST(UTurn, DISABLED_SidesAreNotNudgedTogether) {
    Avoid::Router router(Avoid::OrthogonalRouting);
    // The defaults.
    router.setRoutingParameter(Avoid::idealNudgingDistance, 4);
    router.setRoutingOption(Avoid::nudgeOrthogonalSegmentsConnectedToShapes,
            false);
    Avoid::Rectangle rect(Avoid::Point(28, 16), Avoid::Point(40, 32));
    new Avoid::ShapeRef(&router, rect);
    Avoid::ConnRef *c1 = new Avoid::ConnRef(&router,
            Avoid::ConnEnd(Avoid::Point(28, 12), Avoid::ConnDirRight),
            Avoid::ConnEnd(Avoid::Point(0, 28), Avoid::ConnDirLeft));
    Avoid::ConnRef *c2 = new Avoid::ConnRef(&router,
            Avoid::ConnEnd(Avoid::Point(20, 4), Avoid::ConnDirUp),
            Avoid::ConnEnd(Avoid::Point(20, 16), Avoid::ConnDirLeft));
    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/UTurn_SidesAreNotNudgedTogether",
            "Expected: c1 leaves its start rightward at y = 12, turns round, "
            "and runs back to the left between y = 13 and y = 15, on top of "
            "neither its own first segment nor c2's last one (y = 16). It may "
            "cross c2's vertical segment.",
            { SvgLabel(Avoid::Point(28, 12), "c1"),
              SvgLabel(Avoid::Point(20, 4), "c2") });

    // The input of nudging.
    ASSERT_EQ(routeToString(c1->route()), "(28, 12) (40, 12) (40, 16) "
            "(28, 16) (20, 16) (0, 16) (0, 28)");
    ASSERT_EQ(routeToString(c2->route()), "(20, 4) (0, 4) (0, 16) (20, 16)");

    const std::vector<Avoid::Point>& drawn = c1->displayRoute().ps;
    ASSERT_EQ(drawn.size(), 5u) << routeToString(c1->displayRoute());
    EXPECT_NEAR(drawn[0].y, 12, 0.001);
    EXPECT_EQ(sideOf(drawn[1], drawn[0]), Avoid::ConnDirRight)
            << routeToString(c1->displayRoute());
    EXPECT_EQ(sideOf(drawn[3], drawn[2]), Avoid::ConnDirLeft)
            << routeToString(c1->displayRoute());
    EXPECT_GE(drawn[3].y, 13) << routeToString(c1->displayRoute());
    EXPECT_LE(drawn[3].y, 15) << routeToString(c1->displayRoute());
    const std::vector<Avoid::Point>& drawn2 = c2->displayRoute().ps;
    ASSERT_GE(drawn2.size(), 2u);
    EXPECT_NEAR(drawn2[drawn2.size() - 2].y, 16, 0.001);
    EXPECT_NEAR(drawn2.back().y, 16, 0.001);
}
