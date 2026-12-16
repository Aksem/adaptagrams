#include <string>
#include <tuple>
#include <vector>
#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Orthogonal nudging of shared paths with a common end point, with the
 * routing option nudgeSharedPathsWithCommonEndPoint on and off.
 */

using namespace Avoid;

namespace {

// shapeBufferDistance and idealNudgingDistance.
struct Spacing {
    double buffer;
    double nudging;
};

// nudgeSharedPathsWithCommonEndPoint,
// nudgeOrthogonalSegmentsConnectedToShapes, spacing.
using NudgeParams = std::tuple<bool, bool, Spacing>;

std::string nudgeParamsName(const NudgeParams& params) {
    return std::string(std::get<0>(params) ? "SharedOn" : "SharedOff")
            + (std::get<1>(params) ? "_EndsOn" : "_EndsOff")
            + "_Spacing" + std::to_string((int) std::get<2>(params).buffer)
            + "_" + std::to_string((int) std::get<2>(params).nudging);
}

std::string nudgeParamsTestName(const testing::TestParamInfo<NudgeParams>& info) {
    return nudgeParamsName(info.param);
}

const Spacing kSpacings[] = { { 24, 8 }, { 10, 5 } };

}  // namespace

class NudgeSharedPaths : public testing::TestWithParam<NudgeParams> {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
        router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, std::get<0>(GetParam()));
        router->setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, std::get<1>(GetParam()));
        router->setRoutingParameter(shapeBufferDistance, std::get<2>(GetParam()).buffer);
        router->setRoutingParameter(idealNudgingDistance, std::get<2>(GetParam()).nudging);
    }

    void TearDown() override {
        delete router;
    }

    ShapeRef *addShape(double x, double y, double width, double height) {
        Rectangle rect(Point(x, y), Point(x + width, y + height));
        return new ShapeRef(router, rect);
    }

    // A non-exclusive pin of class `pinClass` at (x, y) from the shape's
    // top left corner. It is non-exclusive so that two connectors can share
    // it: with exclusive pins the scene below routes.
    void addPin(ShapeRef *shape, unsigned int pinClass, double x, double y,
            ConnDirFlags dirs) {
        Box box = shape->polygon().offsetBoundingBox(0);
        (new ShapeConnectionPin(shape, pinClass, x / box.width(),
                y / box.height(), true, 0, dirs))->setExclusive(false);
    }

    Router *router;
};

// Connectors that share a pin (a, b and e are each used by two connectors)
// form shared paths with a common end point. Every connector must get a valid
// orthogonal route whether or not the router nudges such paths apart, with
// nudgeOrthogonalSegmentsConnectedToShapes on and off and at two spacings.
//
// The scene is the one of https://github.com/Aksem/libavoid-js/issues/54,
// reduced to the shapes, pins and connectors the bug needs. All four
// SharedOff cases crash in processTransaction():
// https://github.com/Aksem/adaptagrams/issues/64.
TEST_P(NudgeSharedPaths, RoutesConnectorsSharingPins) {
    const unsigned int a = 1, b = 2, d = 3, e = 4, f = 5;
    ShapeRef *shapeA = addShape(664, 372, 104, 72);
    addPin(shapeA, a, 52, 72, ConnDirDown);
    ShapeRef *shapeB = addShape(920, 220, 148, 220);
    addPin(shapeB, b, 74, 220, ConnDirDown);
    ShapeRef *shapeD = addShape(424, 672, 116, 132);
    addPin(shapeD, d, 58, 132, ConnDirDown);
    ShapeRef *shapeE = addShape(1252, 336, 64, 124);
    addPin(shapeE, e, 0, 100, ConnDirLeft);
    ShapeRef *shapeF = addShape(1448, 336, 108, 112);
    addPin(shapeF, f, 54, 112, ConnDirDown);
    addShape(1220, 556, 40, 64);  // G

    std::vector<ConnRef *> conns = {
        new ConnRef(router, ConnEnd(shapeA, a), ConnEnd(shapeB, b)),
        new ConnRef(router, ConnEnd(shapeB, b), ConnEnd(shapeD, d)),
        new ConnRef(router, ConnEnd(shapeA, a), ConnEnd(shapeE, e)),
        new ConnRef(router, ConnEnd(shapeE, e), ConnEnd(shapeF, f)),
    };

    router->processTransaction();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/NudgeSharedPaths_RoutesConnectorsSharingPins_"
            + nudgeParamsName(GetParam()));

    for (ConnRef *conn : conns) {
        EXPECT_TRUE(conn->hasValidRoute()) << "connector " << conn->id();
        EXPECT_TRUE(isOrthogonalRoute(conn->displayRoute())) << "connector " << conn->id();
    }
}

INSTANTIATE_TEST_SUITE_P(SharedOn, NudgeSharedPaths,
        testing::Combine(testing::Values(true), testing::Bool(),
                testing::ValuesIn(kSpacings)),
        nudgeParamsTestName);

// Disabled until https://github.com/Aksem/adaptagrams/issues/64 is fixed.
INSTANTIATE_TEST_SUITE_P(DISABLED_SharedOff, NudgeSharedPaths,
        testing::Combine(testing::Values(false), testing::Bool(),
                testing::ValuesIn(kSpacings)),
        nudgeParamsTestName);
