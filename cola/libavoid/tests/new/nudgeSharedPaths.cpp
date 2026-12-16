#include <random>
#include <string>
#include <tuple>
#include <utility>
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
        ShapeRef *shape = new ShapeRef(router, rect);
        shapes.push_back(shape);
        return shape;
    }

    // A non-exclusive pin of class `pinClass` at (x, y) from the shape's
    // top left corner. It is non-exclusive so that two connectors can share
    // it: with exclusive pins the scene below doesn't need the fix.
    void addPin(ShapeRef *shape, unsigned int pinClass, double x, double y,
            ConnDirFlags dirs) {
        addPinAt(shape, pinClass, x, y, dirs)->setExclusive(false);
    }

    // Checks that `conn` has a valid orthogonal route that passes through no
    // shape but the ones it connects.
    void expectRouteAvoidsShapes(ConnRef *conn) {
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

    Router *router;
    std::vector<ShapeRef *> shapes;
};

// Connectors that share a pin (a, b and e are each used by two connectors)
// form shared paths with a common end point. Every connector must get a valid
// orthogonal route whether or not the router nudges such paths apart, with
// nudgeOrthogonalSegmentsConnectedToShapes on and off and at two spacings.
//
// The scene is the one of https://github.com/Aksem/libavoid-js/issues/54,
// reduced to the shapes, pins and connectors the bug needs. It reproduces
// https://github.com/Aksem/adaptagrams/issues/64: all four SharedOff cases
// showed it.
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
        expectRouteAvoidsShapes(conn);
    }
}

INSTANTIATE_TEST_SUITE_P(SharedOn, NudgeSharedPaths,
        testing::Combine(testing::Values(true), testing::Bool(),
                testing::ValuesIn(kSpacings)),
        nudgeParamsTestName);

INSTANTIATE_TEST_SUITE_P(SharedOff, NudgeSharedPaths,
        testing::Combine(testing::Values(false), testing::Bool(),
                testing::ValuesIn(kSpacings)),
        nudgeParamsTestName);

// ---- Random scenes -----------------------------------------------------

namespace {

// nudgeSharedPathsWithCommonEndPoint, seed.
using RandomParams = std::tuple<bool, unsigned int>;

std::string randomParamsName(const testing::TestParamInfo<RandomParams>& info) {
    return std::string(std::get<0>(info.param) ? "SharedOn" : "SharedOff")
            + "_Seed" + std::to_string(std::get<1>(info.param));
}

}  // namespace

class NudgeSharedPathsRandom : public testing::TestWithParam<RandomParams> {};

// processTransaction() must finish for scenes where connectors share pins,
// whether or not shared paths are nudged apart. Each seed builds 4 to 11
// shapes, apart from each other, with 1 to 4 non-exclusive pins on their
// sides, and between n and 2n connectors for n shapes, half of whose ends
// reuse a pin already used. Spacing and
// nudgeOrthogonalSegmentsConnectedToShapes vary with the seed. Routes aren't
// checked: some scenes leave a connector no valid route. The scenes depend
// on the standard library's random distributions.
//
// With nudgeSharedPathsWithCommonEndPoint off, some seeds reproduce
// https://github.com/Aksem/adaptagrams/issues/64.
TEST_P(NudgeSharedPathsRandom, Routes) {
    std::mt19937 rng(std::get<1>(GetParam()));
    auto uniform = [&](int lo, int hi) {
        return std::uniform_int_distribution<int>(lo, hi)(rng);
    };
    const double spacings[][2] = { { 10, 5 }, { 24, 8 }, { 20, 4 }, { 30, 10 } };

    Router router(OrthogonalRouting);
    router.setRoutingOption(nudgeSharedPathsWithCommonEndPoint, std::get<0>(GetParam()));
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, uniform(0, 1) == 1);
    int spacing = uniform(0, 3);
    router.setRoutingParameter(shapeBufferDistance, spacings[spacing][0]);
    router.setRoutingParameter(idealNudgingDistance, spacings[spacing][1]);

    struct Placed { ShapeRef *shape; Box box; int pins; };
    std::vector<Placed> placed;
    int wanted = uniform(4, 11);
    for (int tries = 0; ((int) placed.size() < wanted) && (tries < 1000); ++tries) {
        double w = 4 * uniform(10, 40), h = 4 * uniform(10, 55);
        double x = 4 * uniform(0, 400), y = 4 * uniform(0, 250);
        bool tooClose = false;
        for (const Placed& other : placed) {
            const double margin = 40;
            if ((x < other.box.max.x + margin) && (other.box.min.x < x + w + margin) &&
                    (y < other.box.max.y + margin) && (other.box.min.y < y + h + margin)) {
                tooClose = true;
                break;
            }
        }
        if (tooClose) {
            continue;
        }
        Rectangle rect(Point(x, y), Point(x + w, y + h));
        Placed p = { new ShapeRef(&router, rect), rect.offsetBoundingBox(0), uniform(1, 4) };
        for (int pin = 0; pin < p.pins; ++pin) {
            int side = uniform(0, 3);
            double f = 0.1 * uniform(1, 9);
            ShapeConnectionPin *created = nullptr;
            switch (side) {
                case 0: created = addPinAt(p.shape, 1 + pin, f * w, 0, ConnDirUp); break;
                case 1: created = addPinAt(p.shape, 1 + pin, f * w, h, ConnDirDown); break;
                case 2: created = addPinAt(p.shape, 1 + pin, 0, f * h, ConnDirLeft); break;
                default: created = addPinAt(p.shape, 1 + pin, w, f * h, ConnDirRight); break;
            }
            created->setExclusive(false);
        }
        placed.push_back(p);
    }

    // Each end is a (shape, pin class); half of them reuse an end already used.
    std::vector<std::pair<int, int>> used;
    auto pickEnd = [&](int notShape) {
        for (int tries = 0; tries < 100; ++tries) {
            std::pair<int, int> end;
            if (!used.empty() && (uniform(0, 1) == 1)) {
                end = used[uniform(0, (int) used.size() - 1)];
            } else {
                end.first = uniform(0, (int) placed.size() - 1);
                end.second = 1 + uniform(0, placed[end.first].pins - 1);
            }
            if (end.first != notShape) {
                used.push_back(end);
                return end;
            }
        }
        return std::make_pair(-1, -1);
    };
    int connectors = uniform((int) placed.size(), 2 * (int) placed.size());
    for (int c = 0; c < connectors; ++c) {
        std::pair<int, int> src = pickEnd(-1);
        std::pair<int, int> dst = pickEnd(src.first);
        if ((src.first < 0) || (dst.first < 0)) {
            continue;
        }
        new ConnRef(&router, ConnEnd(placed[src.first].shape, src.second),
                ConnEnd(placed[dst.first].shape, dst.second));
    }

    router.processTransaction();
}

INSTANTIATE_TEST_SUITE_P(Seeds, NudgeSharedPathsRandom,
        testing::Combine(testing::Bool(), testing::Range(0u, 300u)),
        randomParamsName);
