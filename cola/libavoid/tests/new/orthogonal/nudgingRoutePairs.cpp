#include <string>

#include "libavoid/libavoid.h"
#include "libavoid/nudging.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Nudging works out the order of routes from every pair of routes that meet:
 * where they share a point, which one passes on which side. It examines only
 * the pairs whose bounding boxes meet (boxesOverlap(), nudging.h).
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

// ---- boxesOverlap() ---------------------------------------------------------
// The boxes are closed: boxes that only touch along an edge or at a corner
// meet, since routes that only touch can share a point. Each case is checked
// both ways round. The degenerate boxes are those of straight routes: a
// horizontal or vertical segment, or a single point.

namespace {

Box makeBox(double x1, double y1, double x2, double y2)
{
    Box box;
    box.min = Point(x1, y1);
    box.max = Point(x2, y2);
    return box;
}

struct BoxPair {
    const char *name;
    Box a;
    Box b;
    bool meet;
};

}  // namespace

TEST(BoxesOverlap, ClosedBoxesMeetWhenTheyShareAPoint) {
    const BoxPair cases[] = {
        {"equal", makeBox(0, 0, 10, 10), makeBox(0, 0, 10, 10), true},
        {"one inside the other", makeBox(0, 0, 10, 10), makeBox(2, 3, 4, 5), true},
        {"overlapping", makeBox(0, 0, 10, 10), makeBox(5, 5, 15, 15), true},
        {"touching along a vertical edge", makeBox(0, 0, 10, 10), makeBox(10, 5, 20, 15), true},
        {"touching along a horizontal edge", makeBox(0, 0, 10, 10), makeBox(5, 10, 15, 20), true},
        {"touching at the bottom-right corner", makeBox(0, 0, 10, 10), makeBox(10, 10, 20, 20), true},
        {"touching at the top-right corner", makeBox(0, 10, 10, 20), makeBox(10, 0, 20, 10), true},
        {"apart in x only", makeBox(0, 0, 10, 100), makeBox(50, 0, 60, 10), false},
        {"apart in y only", makeBox(0, 0, 100, 10), makeBox(0, 50, 10, 60), false},
        {"apart in x and y", makeBox(0, 0, 10, 10), makeBox(11, 11, 20, 20), false},
        {"horizontal and vertical segments crossing", makeBox(0, 5, 10, 5), makeBox(5, 0, 5, 10), true},
        {"vertical segment ending on a horizontal one", makeBox(0, 5, 10, 5), makeBox(5, 5, 5, 10), true},
        {"collinear segments overlapping", makeBox(0, 5, 10, 5), makeBox(5, 5, 15, 5), true},
        {"collinear segments end to end", makeBox(0, 5, 10, 5), makeBox(10, 5, 20, 5), true},
        {"collinear segments apart", makeBox(0, 5, 10, 5), makeBox(11, 5, 20, 5), false},
        {"parallel segments", makeBox(0, 5, 10, 5), makeBox(0, 6, 10, 6), false},
        {"point on an edge", makeBox(0, 0, 10, 10), makeBox(10, 5, 10, 5), true},
        {"point outside", makeBox(0, 0, 10, 10), makeBox(11, 5, 11, 5), false},
    };
    for (const BoxPair& c : cases) {
        SCOPED_TRACE(c.name);
        EXPECT_EQ(boxesOverlap(c.a, c.b), c.meet);
        EXPECT_EQ(boxesOverlap(c.b, c.a), c.meet);
    }
}
