#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Test routing of mixed connections: router is configured as orthogonal and there are both orthogonal and polyline
 * connections.
 * */

using namespace Avoid;

class MixedConnTypes : public ::testing::Test {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting | PolyLineRouting);
        router->setRoutingParameter(RoutingParameter::shapeBufferDistance, 16);
        router->setRoutingParameter(RoutingParameter::segmentPenalty, 50);
        router->setRoutingParameter(RoutingParameter::idealNudgingDistance, 16);
        router->setRoutingOption(RoutingOption::nudgeOrthogonalSegmentsConnectedToShapes, true);
        router->setRoutingOption(RoutingOption::nudgeOrthogonalTouchingColinearSegments, false);
    }

    void TearDown() override {
        delete router;
    }

    ShapeRef* addShape(Point topLeft, Point bottomRight, unsigned int shapeId) {
        Rectangle shapeRectangle(topLeft, bottomRight);
        ShapeRef *shape = new ShapeRef(router, shapeRectangle, shapeId);
        addCentrePin(shape, 100)->setExclusive(false);
        return shape;
    }

    ConnRef*  connectShapes(ShapeRef *shape1, unsigned int shape1ConnId, ShapeRef *shape2, ConnType connType) {
        ConnEnd srcPtEnd(shape1, shape1ConnId);
        ConnEnd dstPtEnd(shape2, 100);
        ConnRef *connection = new ConnRef(router, srcPtEnd, dstPtEnd);
        connection->setRoutingType(connType);
        return connection;
    }

    Router *router;
};

TEST_F(MixedConnTypes, RoutesAreCorrectForPolylineInOrthogonal) {
    // add two edges between shapes, remove one and another one should be exactly at the center between shapes
    ShapeRef *leftShape = addShape({ 100, 100 }, { 300, 300 }, 2);
    ShapeRef *rightShape = addShape({ 400, 400 }, { 600, 600 }, 9);

    ConnRef *leftToRightConn = connectShapes(leftShape, 100, rightShape, ConnType::ConnType_Orthogonal);
    ConnRef *rightToLeftConn = connectShapes(rightShape, 100, leftShape, ConnType::ConnType_PolyLine);

    router->processTransaction();
    router->deleteConnector(rightToLeftConn);
    router->processTransaction();

    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/MixedConnTypes_RoutesAreCorrectForPolylineInOrthogonal");

    std::vector<Point> expectedleftToRight = { {200, 200}, {200, 500}, {500, 500} };
    EXPECT_THAT(leftToRightConn, IsEqualToRoute(expectedleftToRight));
}
