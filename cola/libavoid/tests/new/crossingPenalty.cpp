#include <cmath>
#include <vector>

#include "libavoid/libavoid.h"
#include "libavoid/geometry.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * crossingPenalty with polyline routing, and the check that decides which
 * routes are compared with a new segment when a penalty is set.
 */

using namespace Avoid;

// c1 runs from (0, 20) to (240, 260) and c2 from (60, 0) to (20, 130). Their
// straight routes cross at inner points of two diagonal segments. The way for
// c1 round the left and the bottom of the shape doesn't cross c2, and costs
// less than the penalty more, so the routes must not cross.
TEST(CrossingPenaltyPolyline, DiagonalSegmentsDoNotCross) {
    Router router(PolyLineRouting);
    router.setRoutingParameter(shapeBufferDistance, 0);
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(crossingPenalty, 200);
    router.setRoutingParameter(fixedSharedPathPenalty, 0);
    Rectangle rect(Point(0, 140), Point(40, 200));
    new ShapeRef(&router, rect);
    ConnRef *c1 = new ConnRef(&router, ConnEnd(Point(0, 20)),
            ConnEnd(Point(240, 260)));
    ConnRef *c2 = new ConnRef(&router, ConnEnd(Point(60, 0)),
            ConnEnd(Point(20, 130)));

    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/CrossingPenaltyPolyline_DiagonalSegmentsDoNotCross",
            "Expected: c1 and c2 don't cross.",
            { SvgLabel(Point(0, 20), "c1"), SvgLabel(Point(60, 0), "c2") });

    EXPECT_EQ(properCrossings({ c1, c2 }), 0)
            << routeToString(c1->displayRoute()) << "\n"
            << routeToString(c2->displayRoute());
    EXPECT_THAT(c1, IsEqualToRoute(std::vector<Point>{
            Point(0, 20), Point(0, 200), Point(240, 260) }));
    EXPECT_THAT(c2, IsEqualToRoute(std::vector<Point>{
            Point(60, 0), Point(20, 130) }));
}

// The check has a margin for rounding: it also returns true for a segment that
// starts one rounding step outside the bounding box of the route's segment,
// here below y = 0.1, and leads away from it.
TEST(SegmentMayMeetRoute, OneRoundingStepOutsideTheBox) {
    const double justOver = std::nextafter(0.1, 1.0);
    PolyLine route(2);
    route.ps[0] = Point(-1000, -1000);
    route.ps[1] = Point(justOver, 0.1);

    EXPECT_TRUE(segmentMayMeetRoute(Point(0.1, justOver), Point(-50, 100),
            route));
}
