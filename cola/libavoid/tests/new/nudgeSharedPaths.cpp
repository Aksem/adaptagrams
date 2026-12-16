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

// Scenes of shapes with non-exclusive pins, routed orthogonally.
template <typename Param>
class SharedPathsTest : public testing::TestWithParam<Param> {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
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

    ConnRef *connect(ShapeRef *src, unsigned int srcPin, ShapeRef *dst,
            unsigned int dstPin) {
        return new ConnRef(router, ConnEnd(src, srcPin), ConnEnd(dst, dstPin));
    }

    // The scene of https://github.com/Aksem/libavoid-js/issues/54, reduced to
    // the shapes, pins and connectors that https://github.com/Aksem/adaptagrams/issues/64
    // needs. Shapes A, B and E each have a pin shared by two connectors.
    std::vector<ConnRef *> addIssue64Scene() {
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
        return {
            connect(shapeA, a, shapeB, b),
            connect(shapeB, b, shapeD, d),
            connect(shapeA, a, shapeE, e),
            connect(shapeE, e, shapeF, f),
        };
    }

    Router *router;
    std::vector<ShapeRef *> shapes;
};

class NudgeSharedPaths : public SharedPathsTest<NudgeParams> {
protected:
    void SetUp() override {
        SharedPathsTest::SetUp();
        router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, std::get<0>(GetParam()));
        router->setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, std::get<1>(GetParam()));
        router->setRoutingParameter(shapeBufferDistance, std::get<2>(GetParam()).buffer);
        router->setRoutingParameter(idealNudgingDistance, std::get<2>(GetParam()).nudging);
    }
};

// Connectors that share a pin (a, b and e are each used by two connectors)
// form shared paths with a common end point. Every connector must get a valid
// orthogonal route whether or not the router nudges such paths apart, with
// nudgeOrthogonalSegmentsConnectedToShapes on and off and at two spacings.
//
// The scene (see addIssue64Scene()) reproduces
// https://github.com/Aksem/adaptagrams/issues/64: all four SharedOff cases
// showed it.
TEST_P(NudgeSharedPaths, RoutesConnectorsSharingPins) {
    std::vector<ConnRef *> conns = addIssue64Scene();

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

// ---- Shared paths with nudgeSharedPathsWithCommonEndPoint off -------------
//
// With the option off, "entire shared paths terminating at a common end
// point should overlap" (router.h), and nothing else: segments of the same
// connectors that aren't on such a path are nudged as with the option on.
// Each scene is routed with nudgeOrthogonalSegmentsConnectedToShapes on and
// off; its documentation says it has no effect with the option off. The
// expected routes are those of the option on, except where a shared path
// reaching a common end point overlaps.

class NudgeSharedPathsOff : public SharedPathsTest<bool> {
protected:
    void SetUp() override {
        SharedPathsTest::SetUp();
        router->setRoutingOption(nudgeSharedPathsWithCommonEndPoint, false);
        router->setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, GetParam());
    }

    std::string svgName(const std::string& test) const {
        return IMAGE_OUTPUT_PATH "output/NudgeSharedPathsOff_" + test
                + (GetParam() ? "_EndsOn" : "_EndsOff");
    }

    void expectRoute(ConnRef *conn, const std::vector<Point>& points) {
        Polygon expected;
        expected.ps = points;
        EXPECT_TRUE(routesEqual(conn->displayRoute(), expected))
                << "connector " << conn->id() << ": " << routeToString(conn->displayRoute())
                << "\n  expected: " << routeToString(expected);
    }
};

std::string endsTestName(const testing::TestParamInfo<bool>& info) {
    return info.param ? "EndsOn" : "EndsOff";
}

// c0 and c1 share the pin of s2; their shared path is the vertical above it,
// up to y = 464, where c1 turns right. c1's horizontal must stay there:
// overlapping c0's horizontal at y = 164 in x doesn't put it on the shared
// path. Disabled until https://github.com/Aksem/adaptagrams/issues/TBD is fixed.
TEST_P(NudgeSharedPathsOff, DISABLED_SegmentOffTheSharedPathKeepsItsPosition) {
    router->setRoutingParameter(shapeBufferDistance, 24);
    router->setRoutingParameter(idealNudgingDistance, 8);
    ShapeRef *s0 = addShape(392, 632, 48, 216);
    addPin(s0, 1, 33.6, 216, ConnDirDown);
    ShapeRef *s1 = addShape(1396, 188, 132, 116);
    addPin(s1, 1, 118.8, 0, ConnDirUp);
    ShapeRef *s2 = addShape(72, 488, 156, 76);
    addPin(s2, 1, 93.6, 0, ConnDirUp);
    ConnRef *c0 = connect(s1, 1, s2, 1);
    ConnRef *c1 = connect(s2, 1, s0, 1);

    router->processTransaction();
    router->outputDiagramSVG(svgName("SegmentOffTheSharedPathKeepsItsPosition"));

    expectRoute(c0, { Point(1514.8, 188), Point(1514.8, 164), Point(165.6, 164),
            Point(165.6, 488) });
    expectRoute(c1, { Point(165.6, 488), Point(165.6, 464), Point(310, 464),
            Point(310, 872), Point(425.6, 872), Point(425.6, 848) });
}

// The scene of https://github.com/Aksem/adaptagrams/issues/64 (spacing 24/8).
// c0 and c1 share pin b, but their horizontals at y = 468 and y = 828 aren't
// on their shared path, and c2's vertical at x = 1160 isn't on the path it
// shares with c3 at pin e. They must keep their own positions, and the
// region must be nudged: c0 and c2 overlap on their shared path from pin a,
// and every other segment is where the option on puts it.
// Disabled until https://github.com/Aksem/adaptagrams/issues/TBD is fixed.
TEST_P(NudgeSharedPathsOff, DISABLED_TiesOnlyTheSharedPathsOfIssue64) {
    router->setRoutingParameter(shapeBufferDistance, 24);
    router->setRoutingParameter(idealNudgingDistance, 8);
    std::vector<ConnRef *> conns = addIssue64Scene();

    router->processTransaction();
    router->outputDiagramSVG(svgName("TiesOnlyTheSharedPathsOfIssue64"));

    expectRoute(conns[0], { Point(716, 444), Point(716, 468), Point(994, 468),
            Point(994, 440) });
    expectRoute(conns[1], { Point(994, 440), Point(994, 828), Point(482, 828),
            Point(482, 804) });
    expectRoute(conns[2], { Point(716, 444), Point(716, 468), Point(1160, 468),
            Point(1160, 436), Point(1252, 436) });
    expectRoute(conns[3], { Point(1252, 436), Point(1228, 436), Point(1228, 484),
            Point(1502, 484), Point(1502, 448) });
}

// c0 and c1 share the pin of s1; their shared path runs up from it, left
// along y = 164 and down x = 916 to y = 192, where c0 turns left. Both
// verticals on it are zigzags, whose desired position is the middle of their
// channel, and the channels differ. The whole shared path must still
// overlap, verticals included.
TEST_P(NudgeSharedPathsOff, ZigzagsOfASharedPathOverlap) {
    router->setRoutingParameter(shapeBufferDistance, 24);
    router->setRoutingParameter(idealNudgingDistance, 8);
    ShapeRef *s0 = addShape(392, 632, 48, 216);
    addPin(s0, 1, 48, 21.6, ConnDirRight);
    ShapeRef *s1 = addShape(1396, 188, 132, 116);
    addPin(s1, 1, 118.8, 0, ConnDirUp);
    ShapeRef *s2 = addShape(340, 28, 92, 140);
    addPin(s2, 1, 0, 112, ConnDirLeft);
    ConnRef *c0 = connect(s1, 1, s2, 1);
    ConnRef *c1 = connect(s0, 1, s1, 1);

    router->processTransaction();
    router->outputDiagramSVG(svgName("ZigzagsOfASharedPathOverlap"));

    expectRoute(c0, { Point(1514.8, 188), Point(1514.8, 164), Point(916, 164),
            Point(916, 192), Point(316, 192), Point(316, 140), Point(340, 140) });
    expectRoute(c1, { Point(440, 653.6), Point(916, 653.6), Point(916, 164),
            Point(1514.8, 164), Point(1514.8, 188) });
}

// c0 and c1 share the pin of s2, and end at different pins of s1. Their
// horizontals near s1 coincide at y = 1174 between x = 938.4 and 1092, but
// that stretch doesn't lead to the common end point, so it must be nudged
// apart as with the option on. Each connector must also end at its own pin
// with nudgeOrthogonalSegmentsConnectedToShapes on.
// Disabled until https://github.com/Aksem/adaptagrams/issues/TBD is fixed.
TEST_P(NudgeSharedPathsOff, DISABLED_SegmentsCoincidingAwayFromTheCommonEndAreNudgedApart) {
    router->setRoutingParameter(shapeBufferDistance, 30);
    router->setRoutingParameter(idealNudgingDistance, 10);
    addShape(1156, 252, 104, 88);
    ShapeRef *s1 = addShape(916, 944, 112, 200);
    addPin(s1, 1, 11.2, 200, ConnDirDown);
    addPin(s1, 2, 22.4, 200, ConnDirDown);
    ShapeRef *s2 = addShape(1552, 120, 92, 60);
    addPin(s2, 1, 0, 18, ConnDirLeft);
    ConnRef *c0 = connect(s1, 1, s2, 1);
    ConnRef *c1 = connect(s2, 1, s1, 2);

    router->processTransaction();
    router->outputDiagramSVG(svgName("SegmentsCoincidingAwayFromTheCommonEndAreNudgedApart"));

    expectRoute(c0, { Point(927.2, 1144), Point(927.2, 1184), Point(1406, 1184),
            Point(1406, 138), Point(1552, 138) });
    expectRoute(c1, { Point(1552, 138), Point(1092, 138), Point(1092, 1174),
            Point(938.4, 1174), Point(938.4, 1144) });
}

INSTANTIATE_TEST_SUITE_P(Ends, NudgeSharedPathsOff, testing::Bool(), endsTestName);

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
