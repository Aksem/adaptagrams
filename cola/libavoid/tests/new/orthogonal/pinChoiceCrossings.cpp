#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Choosing among the pins of a class: with a crossing penalty, connectors
 * that end at the pins of one class take the pins that give fewer
 * crossings.
 */

using namespace Avoid;

namespace {

// The number of points where a segment of one route crosses a segment of
// another, both passing through: shared end points, touching and
// overlapping segments don't count.
int properCrossings(const std::vector<ConnRef *>& conns)
{
    auto orient = [](const Point& a, const Point& b, const Point& c) {
        const double v = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        return (v > 1e-9) - (v < -1e-9);
    };
    int count = 0;
    for (size_t i = 0; i < conns.size(); ++i)
    {
        for (size_t j = i + 1; j < conns.size(); ++j)
        {
            const PolyLine& r = conns[i]->displayRoute();
            const PolyLine& s = conns[j]->displayRoute();
            for (size_t m = 1; m < r.size(); ++m)
            {
                for (size_t n = 1; n < s.size(); ++n)
                {
                    const Point& p = r.ps[m - 1];
                    const Point& q = r.ps[m];
                    const Point& u = s.ps[n - 1];
                    const Point& v = s.ps[n];
                    if ((orient(p, q, u) * orient(p, q, v) < 0) &&
                            (orient(u, v, p) * orient(u, v, q) < 0))
                    {
                        ++count;
                    }
                }
            }
        }
    }
    return count;
}

}  // namespace

// The scene of https://github.com/mjwybrow/adaptagrams/issues/70. On the
// left, s1 (0, 0)-(100, 50) and s2 (0, 100)-(100, 150), each with one
// non-exclusive pin of class 1 in the middle of its right side. On the
// right, s3 (200, 0)-(300, 50) with two pins of class 1 and s6
// (200, 100)-(300, 150) with two pins of class 2, at y offsets 15 and 35 of
// their left sides, visible to the left, so exclusive. Connectors s1-s3,
// s2-s3, s1-s6, s2-s6. Giving the two connectors to s6 each other's pins
// leaves 1 crossing, with no detour; the routes must have no more, and no
// route may go round the left of s1 and s2.
// The parameter is the crossing penalty; with 1000, a detour can cost less
// than a crossing, so it isn't tested.
class PinChoiceCrossings : public ::testing::TestWithParam<double> {
};

TEST_P(PinChoiceCrossings, FewestCrossings) {
    const double penalty = GetParam();
    Router router(OrthogonalRouting);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(anglePenalty, 0);
    router.setRoutingParameter(crossingPenalty, penalty);
    router.setRoutingParameter(clusterCrossingPenalty, 4000);
    router.setRoutingParameter(fixedSharedPathPenalty, 10);
    router.setRoutingParameter(portDirectionPenalty, 100);
    router.setRoutingParameter(shapeBufferDistance, 10);
    router.setRoutingParameter(idealNudgingDistance, 20);
    router.setRoutingParameter(reverseDirectionPenalty, 1);
    // The parameters and options of the issue's scene, all of them.
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
    router.setRoutingOption(improveHyperedgeRoutesMovingJunctions, true);
    router.setRoutingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions, true);
    router.setRoutingOption(penaliseOrthogonalSharedPathsAtConnEnds, false);
    router.setRoutingOption(nudgeOrthogonalTouchingColinearSegments, false);
    router.setRoutingOption(performUnifyingNudgingPreprocessingStep, true);
    router.setRoutingOption(nudgeSharedPathsWithCommonEndPoint, true);

    Rectangle r1(Point(0, 0), Point(100, 50));
    Rectangle r2(Point(0, 100), Point(100, 150));
    Rectangle r3(Point(200, 0), Point(300, 50));
    Rectangle r6(Point(200, 100), Point(300, 150));
    ShapeRef *s1 = new ShapeRef(&router, r1);
    ShapeRef *s2 = new ShapeRef(&router, r2);
    ShapeRef *s3 = new ShapeRef(&router, r3);
    ShapeRef *s6 = new ShapeRef(&router, r6);
    (new ShapeConnectionPin(s1, 1, 100, 25, false, 0, ConnDirRight))
            ->setExclusive(false);
    (new ShapeConnectionPin(s2, 1, 100, 25, false, 0, ConnDirRight))
            ->setExclusive(false);
    new ShapeConnectionPin(s3, 1, 0, 15, false, 0, ConnDirLeft);
    new ShapeConnectionPin(s3, 1, 0, 35, false, 0, ConnDirLeft);
    new ShapeConnectionPin(s6, 2, 0, 15, false, 0, ConnDirLeft);
    new ShapeConnectionPin(s6, 2, 0, 35, false, 0, ConnDirLeft);
    std::vector<ConnRef *> conns = {
            new ConnRef(&router, ConnEnd(s1, 1), ConnEnd(s3, 1)),
            new ConnRef(&router, ConnEnd(s2, 1), ConnEnd(s3, 1)),
            new ConnRef(&router, ConnEnd(s1, 1), ConnEnd(s6, 2)),
            new ConnRef(&router, ConnEnd(s2, 1), ConnEnd(s6, 2)) };
    for (ConnRef *conn : conns)
    {
        conn->setRoutingType(ConnType_Orthogonal);
    }
    router.processTransaction();
    router.outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/PinChoiceCrossings_FewestCrossings_" +
            std::to_string(static_cast<int>(penalty)));

    std::string routes;
    for (ConnRef *conn : conns)
    {
        routes += routeToString(conn->displayRoute()) + "\n";
        EXPECT_TRUE(conn->hasValidRoute());
        for (const Point& p : conn->displayRoute().ps)
        {
            EXPECT_GE(p.x, 0) << "route goes round the left of s1 and s2";
        }
    }
    EXPECT_LE(properCrossings(conns), 1) << routes;
}

// Reproduces https://github.com/Aksem/adaptagrams/issues/108: today the
// connectors to s6 keep the pins they were given first, and the routes cross
// twice. Whether the router chooses pins this way always, or
// behind an option, is still to decide; with an option, this test sets it.
// Disabled until it is done.
INSTANTIATE_TEST_SUITE_P(DISABLED_Penalties, PinChoiceCrossings,
        ::testing::Values(10.0, 100.0),
        [](const ::testing::TestParamInfo<double>& info) {
            return "Penalty" + std::to_string(static_cast<int>(info.param));
        });
