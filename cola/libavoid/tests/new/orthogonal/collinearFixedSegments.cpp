#include <ostream>
#include <string>
#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Two connectors whose first and last segments lie on a common line, e.g.,
 * for ports at the same height, must not be nudged so that these fixed
 * segments overlap. Connector 1 runs from the upper shape to the first input
 * of the right shape, which is level with the output of the lower shape.
 * Connector 2 runs from that output to the second input of the right shape.
 * The vertical segments of the two connectors only touch at that height, so
 * they used to be ordered by their positions alone, which made the fixed
 * segments at that height overlap.
 *
 * The layout is also tested mirrored vertically, in both connector
 * registration orders and with a fixedSharedPathPenalty.
 */

struct CollinearFixedSegmentsCase {
    std::string name;
    bool mirrored;
    bool reversedOrder;
    double sharedPathPenalty;
};

void PrintTo(const CollinearFixedSegmentsCase& param, std::ostream *os) {
    *os << param.name;
}

class CollinearFixedSegments : public ::testing::TestWithParam<CollinearFixedSegmentsCase> {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
        router->setRoutingParameter(shapeBufferDistance, 8);
        router->setRoutingParameter(idealNudgingDistance, 12);
        router->setRoutingParameter(portDirectionPenalty, 300);
        router->setRoutingParameter(fixedSharedPathPenalty, GetParam().sharedPathPenalty);
        router->setRoutingOption(performUnifyingNudgingPreprocessingStep, false);
    }

    void TearDown() override {
        delete router;
    }

    ShapeRef *addShape(double x, double y, double w, double h) {
        Rectangle rectangle(Point(x, y), Point(x + w, y + h));
        return new ShapeRef(router, rectangle);
    }

    void addPin(ShapeRef *shape, unsigned int id, double y, double h, ConnDirFlag direction) {
        double x = (direction == ConnDirLeft) ? ATTACH_POS_LEFT : ATTACH_POS_RIGHT;
        ShapeConnectionPin *pin = new ShapeConnectionPin(shape, id, x, y / h, true, 0, direction);
        pin->setExclusive(false);
    }

    Router *router;
};

TEST_P(CollinearFixedSegments, FixedEndSegmentsDoNotOverlap) {
    const CollinearFixedSegmentsCase& param = GetParam();
    const bool mirrored = param.mirrored;

    // Shapes as {x, y, width, height}, pins at a height within the shape.
    const double height = 1000;
    const double shapes[4][4] = {
        {39, 110, 207, 115},  // upper source
        {433, 226, 207, 137}, // obstacle between the sources and the target
        {108, 435, 208, 114}, // lower source
        {479, 481, 134, 138}  // target
    };
    ShapeRef *shapeRefs[4];
    for (int i = 0; i < 4; ++i) {
        double y = shapes[i][1];
        if (mirrored) {
            y = height - y - shapes[i][3];
        }
        shapeRefs[i] = addShape(shapes[i][0], y, shapes[i][2], shapes[i][3]);
    }
    const double upperOut = 80, lowerOut = 80, firstIn = 34, secondIn = 57;
    addPin(shapeRefs[0], 1, mirrored ? 115 - upperOut : upperOut, 115, ConnDirRight);
    addPin(shapeRefs[2], 1, mirrored ? 114 - lowerOut : lowerOut, 114, ConnDirRight);
    addPin(shapeRefs[3], 1, mirrored ? 138 - firstIn : firstIn, 138, ConnDirLeft);
    addPin(shapeRefs[3], 2, mirrored ? 138 - secondIn : secondIn, 138, ConnDirLeft);

    ConnEnd upperSource(shapeRefs[0], 1);
    ConnEnd lowerSource(shapeRefs[2], 1);
    ConnEnd firstInput(shapeRefs[3], 1);
    ConnEnd secondInput(shapeRefs[3], 2);
    if (param.reversedOrder) {
        new ConnRef(router, lowerSource, secondInput);
        new ConnRef(router, upperSource, firstInput);
    } else {
        new ConnRef(router, upperSource, firstInput);
        new ConnRef(router, lowerSource, secondInput);
    }

    router->processTransaction();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/CollinearFixedSegments_" + param.name);

    EXPECT_FALSE(router->existsOrthogonalFixedSegmentOverlap());
}

INSTANTIATE_TEST_SUITE_P(
    OrthogonalNudging,
    CollinearFixedSegments,
    ::testing::Values(
        CollinearFixedSegmentsCase{"Default", false, false, 0},
        CollinearFixedSegmentsCase{"ReversedOrder", false, true, 0},
        CollinearFixedSegmentsCase{"Mirrored", true, false, 0},
        CollinearFixedSegmentsCase{"MirroredReversedOrder", true, true, 0},
        CollinearFixedSegmentsCase{"SharedPathPenalty", false, false, 1000}
    ),
    [](const ::testing::TestParamInfo<CollinearFixedSegmentsCase>& info) {
        return info.param.name;
    });
