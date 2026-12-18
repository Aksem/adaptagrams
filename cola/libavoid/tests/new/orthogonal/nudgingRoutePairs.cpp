#include <string>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Nudging works out the order of routes from every pair of routes that meet:
 * where they share a point, which one passes on which side. The scenes here
 * vary where on a route the other route meets it, and check that nudging
 * still separates the two routes without making them cross.
 */

using namespace Avoid;

// Which segment of the long route the other route shares a channel with: its
// last segment, or its first (the same route, reversed).
enum class SharedSegment { Last, First };

class NudgingRoutePairs : public ::testing::TestWithParam<SharedSegment> {};

// A route (`other`) runs up beside a shape and shares the channel x = 120
// with one end segment of `longRoute`, which comes from the right and turns
// up along x = 120. The rest of `longRoute` stays far below and right of
// `other`. Nudging must move `other` to the left of the shared segment, where
// it doesn't cross `longRoute`: moved right, it would cross it twice.
TEST_P(NudgingRoutePairs, ChannelSharedWithAnEndSegment) {
    Router *router = new Router(OrthogonalRouting);
    router->setRoutingParameter(segmentPenalty, 10);
    router->setRoutingParameter(idealNudgingDistance, 4);

    Rectangle rect(Point(200, 70), Point(240, 130));
    new ShapeRef(router, rect);
    ConnRef *other = new ConnRef(router, ConnEnd(Point(110, 170), ConnDirRight),
            ConnEnd(Point(90, 50), ConnDirAll));
    const ConnEnd farEnd(Point(280, 220), ConnDirAll);
    const ConnEnd channelEnd(Point(120, 70), ConnDirUp | ConnDirDown);
    ConnRef *longRoute = (GetParam() == SharedSegment::Last) ?
            new ConnRef(router, farEnd, channelEnd) :
            new ConnRef(router, channelEnd, farEnd);
    router->processTransaction();
    const std::string name =
            (GetParam() == SharedSegment::Last) ? "Last" : "First";
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/NudgingRoutePairs_ChannelSharedWithAnEndSegment_" + name);

    const Polygon& longPath = longRoute->displayRoute();
    // The scene is the one described: the long route's segment along the
    // channel is at the end the parameter names.
    const size_t n = longPath.size();
    ASSERT_GE(n, 3u);
    const Point& channelStart = (GetParam() == SharedSegment::Last) ?
            longPath.ps[n - 2] : longPath.ps[1];
    const Point& channelFinish = (GetParam() == SharedSegment::Last) ?
            longPath.ps[n - 1] : longPath.ps[0];
    EXPECT_EQ(channelStart, Point(120, 220));
    EXPECT_EQ(channelFinish, Point(120, 70));

    EXPECT_EQ(properCrossings({other, longRoute}), 0)
            << "other: " << routeToString(other->displayRoute())
            << "\nlong route: " << routeToString(longPath);
    delete router;
}

INSTANTIATE_TEST_SUITE_P(EndSegments, NudgingRoutePairs,
        ::testing::Values(SharedSegment::Last, SharedSegment::First),
        [](const ::testing::TestParamInfo<SharedSegment>& info) {
            return std::string(
                    (info.param == SharedSegment::Last) ? "Last" : "First");
        });
