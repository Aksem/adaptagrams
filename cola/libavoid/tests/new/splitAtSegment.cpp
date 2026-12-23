#include <ostream>
#include <string>
#include <utility>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * ConnRef::splitAtSegment(): splits a connector in the middle of one of its
 * segments, with a new junction there and a new connector from the junction
 * to the original destination.
 */

using namespace Avoid;

static Point middleOf(const Point& a, const Point& b) {
    return Point((a.x + b.x) / 2, (a.y + b.y) / 2);
}

// ---- The new connector takes the original destination ---------------------

enum class EndKind { Point, Pin, Junction };

struct SplitEndsCase {
    std::string name;
    EndKind src;
    EndKind dst;
};

void PrintTo(const SplitEndsCase& c, std::ostream *os) {
    *os << c.name;
}

static std::string splitEndsCaseName(
        const ::testing::TestParamInfo<SplitEndsCase>& info) {
    return info.param.name;
}

// An orthogonal connector from (0, 0) to (200, 200), each end a free point,
// the centre pin (class 1) of a 20 x 20 shape, or a junction, is split at its
// first segment. After the split:
//  - the original connector still starts at (0, 0), and ends at the new
//    junction, where the new connector starts;
//  - the new connector ends where the original one ended, at the same kind of
//    end: the same point, the same shape's pin of class 1, or the same
//    junction, and its route ends at (200, 200);
//  - both connectors have a valid route.
// Hyperedge improvement is off, so that nothing moves the junctions and the
// routes' ends can be compared with the positions above.
class SplitAtSegmentEnds : public ::testing::TestWithParam<SplitEndsCase> {
};

TEST_P(SplitAtSegmentEnds, NewConnectorTakesTheDestination) {
    const SplitEndsCase& c = GetParam();
    Router router(OrthogonalRouting);
    router.setRoutingOption(improveHyperedgeRoutesMovingJunctions, false);

    auto makeEnd = [&router](EndKind kind, const Point& at,
            ShapeRef *& shape, JunctionRef *& junction) {
        shape = nullptr;
        junction = nullptr;
        if (kind == EndKind::Pin) {
            Rectangle rect(Point(at.x - 10, at.y - 10),
                    Point(at.x + 10, at.y + 10));
            shape = new ShapeRef(&router, rect);
            addCentrePin(shape, 1, ConnDirAll);
            return ConnEnd(shape, 1);
        }
        if (kind == EndKind::Junction) {
            junction = new JunctionRef(&router, at);
            return ConnEnd(junction);
        }
        return ConnEnd(at);
    };
    const Point srcPoint(0, 0);
    const Point dstPoint(200, 200);
    ShapeRef *srcShape, *dstShape;
    JunctionRef *srcJunction, *dstJunction;
    ConnEnd srcEnd = makeEnd(c.src, srcPoint, srcShape, srcJunction);
    ConnEnd dstEnd = makeEnd(c.dst, dstPoint, dstShape, dstJunction);
    ConnRef *conn = new ConnRef(&router, srcEnd, dstEnd);
    conn->setRoutingType(ConnType_Orthogonal);
    router.processTransaction();
    ASSERT_EQ(conn->displayRoute().size(), 3u)
            << routeToString(conn->displayRoute());

    std::pair<JunctionRef *, ConnRef *> split = conn->splitAtSegment(1);
    router.processTransaction();

    ASSERT_NE(split.first, nullptr);
    ASSERT_NE(split.second, nullptr);
    ConnRef *newConn = split.second;
    const Point junction = split.first->position();
    std::pair<ConnEnd, ConnEnd> origEnds = conn->endpointConnEnds();
    std::pair<ConnEnd, ConnEnd> newEnds = newConn->endpointConnEnds();
    EXPECT_EQ(origEnds.second.junction(), split.first);
    EXPECT_EQ(newEnds.first.junction(), split.first);

    const ConnEnd& newDst = newEnds.second;
    switch (c.dst) {
    case EndKind::Point:
        EXPECT_EQ(newDst.type(), ConnEndPoint);
        EXPECT_EQ(newDst.position(), dstPoint)
                << pointToString(newDst.position());
        break;
    case EndKind::Pin:
        EXPECT_EQ(newDst.type(), ConnEndShapePin);
        EXPECT_EQ(newDst.shape(), dstShape);
        EXPECT_EQ(newDst.pinClassId(), 1u);
        break;
    case EndKind::Junction:
        EXPECT_EQ(newDst.type(), ConnEndJunction);
        EXPECT_EQ(newDst.junction(), dstJunction);
        break;
    }

    const Polygon& origRoute = conn->displayRoute();
    const Polygon& newRoute = newConn->displayRoute();
    EXPECT_TRUE(conn->hasValidRoute()) << routeToString(origRoute);
    EXPECT_TRUE(newConn->hasValidRoute()) << routeToString(newRoute);
    ASSERT_FALSE(origRoute.empty());
    ASSERT_FALSE(newRoute.empty());
    EXPECT_EQ(origRoute.ps.front(), srcPoint) << routeToString(origRoute);
    EXPECT_EQ(origRoute.ps.back(), junction) << routeToString(origRoute);
    EXPECT_EQ(newRoute.ps.front(), junction) << routeToString(newRoute);
    EXPECT_EQ(newRoute.ps.back(), dstPoint) << routeToString(newRoute);
}

// The destination is a shape's pin or a junction.
INSTANTIATE_TEST_SUITE_P(AttachedDestination, SplitAtSegmentEnds,
        ::testing::Values(
            SplitEndsCase{ "PointToPin", EndKind::Point, EndKind::Pin },
            SplitEndsCase{ "PointToJunction", EndKind::Point,
                    EndKind::Junction },
            SplitEndsCase{ "PinToPin", EndKind::Pin, EndKind::Pin },
            SplitEndsCase{ "JunctionToJunction", EndKind::Junction,
                    EndKind::Junction }),
        splitEndsCaseName);

// The destination is a free point. splitAtSegment() crashes today, in Debug
// and Release builds, whatever the source. Disabled until
// https://github.com/Aksem/adaptagrams/issues/142 is fixed.
INSTANTIATE_TEST_SUITE_P(DISABLED_PointDestination, SplitAtSegmentEnds,
        ::testing::Values(
            SplitEndsCase{ "PointToPoint", EndKind::Point, EndKind::Point },
            SplitEndsCase{ "PinToPoint", EndKind::Pin, EndKind::Point },
            SplitEndsCase{ "JunctionToPoint", EndKind::Junction,
                    EndKind::Point }),
        splitEndsCaseName);

// ---- The new connector keeps the routing type -----------------------------

// In namespace Avoid, where gtest looks for the printer of an Avoid enum.
namespace Avoid {
    void PrintTo(ConnType type, std::ostream *os) {
        *os << ((type == ConnType_Orthogonal) ? "Orthogonal" : "PolyLine");
    }
}

// In a router that allows both orthogonal and polyline routing, a connector
// from (0, 0) to the centre pin of a 20 x 20 shape at (200, 200), of the
// routing type the parameter gives, is split at its first segment. The new
// connector has the original's routing type, and when that is orthogonal,
// its route has only horizontal and vertical segments.
class SplitAtSegmentRoutingType : public ::testing::TestWithParam<ConnType> {
};

TEST_P(SplitAtSegmentRoutingType, NewConnectorKeepsTheType) {
    const ConnType type = GetParam();
    const std::string name = (type == ConnType_Orthogonal) ?
            "Orthogonal" : "PolyLine";
    Router router(OrthogonalRouting | PolyLineRouting);
    Rectangle rect(Point(190, 190), Point(210, 210));
    ShapeRef *shape = new ShapeRef(&router, rect);
    addCentrePin(shape, 1, ConnDirAll);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(shape, 1));
    conn->setRoutingType(type);
    router.processTransaction();

    std::pair<JunctionRef *, ConnRef *> split = conn->splitAtSegment(1);
    router.processTransaction();
    ASSERT_NE(split.first, nullptr);
    ASSERT_NE(split.second, nullptr);
    ConnRef *newConn = split.second;
    const Polygon& newRoute = newConn->displayRoute();
    ASSERT_GE(newRoute.size(), 2u);

    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/SplitAtSegmentRoutingType_NewConnectorKeepsTheType_"
            + name,
            "Expected: newConn, from the junction to the shape, is routed "
            + std::string((type == ConnType_Orthogonal) ?
                "orthogonally, like conn: no diagonal segment." :
                "as a polyline, like conn."),
            { { split.first->position(), "junction" },
              { Point(0, 0), "conn" },
              { middleOf(newRoute.ps[0], newRoute.ps[1]), "newConn" } });

    EXPECT_EQ(conn->routingType(), type);
    EXPECT_EQ(newConn->routingType(), type);
    if (type == ConnType_Orthogonal) {
        EXPECT_TRUE(isOrthogonalRoute(newRoute)) << routeToString(newRoute);
    }
}

INSTANTIATE_TEST_SUITE_P(PolyLine, SplitAtSegmentRoutingType,
        ::testing::Values(ConnType_PolyLine),
        [](const ::testing::TestParamInfo<ConnType>&) {
            return std::string("PolyLine");
        });

// An orthogonal connector: the new connector is a polyline one, and its
// route is a diagonal line. Disabled until
// https://github.com/Aksem/adaptagrams/issues/143 is fixed.
INSTANTIATE_TEST_SUITE_P(DISABLED_Orthogonal, SplitAtSegmentRoutingType,
        ::testing::Values(ConnType_Orthogonal),
        [](const ::testing::TestParamInfo<ConnType>&) {
            return std::string("Orthogonal");
        });

// ---- The junction keeps the segment's orientation -------------------------

struct SplitOrientationCase {
    std::string name;
    // The centre of the destination shape; the connector starts at (0, 0).
    Point dst;
    size_t segment;
    // Whether that segment of the route before the split is horizontal.
    bool horizontal;
    bool improveHyperedges;
};

void PrintTo(const SplitOrientationCase& c, std::ostream *os) {
    *os << c.name;
}

static std::string splitOrientationCaseName(
        const ::testing::TestParamInfo<SplitOrientationCase>& info) {
    return info.param.name;
}

// The header of splitAtSegment() promises "a slight preference ... to the
// connectors connecting to the junction in the same orientation the line
// segment already existed in". An orthogonal connector from (0, 0) to the
// centre pin of a 20 x 20 shape at (±200, ±200) has a route with one bend.
// It is split in the middle of one of its two segments, which is horizontal
// or vertical as the case says. The original route, through the junction,
// stays a shortest route for both connectors, so each of them can keep the
// orientation:
//  - the junction is in the middle of the split segment;
//  - the original connector ends at the junction, the new connector starts
//    there, and the original connector's last segment and the new
//    connector's first segment have the split segment's orientation.
// With hyperedge improvement on and off (it is on by default): it can move
// the new junction, which isn't fixed.
class SplitAtSegmentOrientation
        : public ::testing::TestWithParam<SplitOrientationCase> {
};

TEST_P(SplitAtSegmentOrientation, JunctionKeepsTheSegmentOrientation) {
    const SplitOrientationCase& c = GetParam();
    Router router(OrthogonalRouting);
    router.setRoutingOption(improveHyperedgeRoutesMovingJunctions,
            c.improveHyperedges);
    Rectangle rect(Point(c.dst.x - 10, c.dst.y - 10),
            Point(c.dst.x + 10, c.dst.y + 10));
    ShapeRef *shape = new ShapeRef(&router, rect);
    addCentrePin(shape, 1, ConnDirAll);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(shape, 1));
    conn->setRoutingType(ConnType_Orthogonal);
    router.processTransaction();

    const Polygon before = conn->displayRoute();
    ASSERT_EQ(before.size(), 3u) << routeToString(before);
    const Point segStart = before.ps[c.segment - 1];
    const Point segEnd = before.ps[c.segment];
    ASSERT_EQ(segStart.y == segEnd.y, c.horizontal) << routeToString(before);
    const Point middle = middleOf(segStart, segEnd);

    std::pair<JunctionRef *, ConnRef *> split = conn->splitAtSegment(c.segment);
    router.processTransaction();
    ASSERT_NE(split.first, nullptr);
    ASSERT_NE(split.second, nullptr);
    ConnRef *newConn = split.second;
    const Point junction = split.first->position();
    const Polygon& into = conn->displayRoute();
    const Polygon& out = newConn->displayRoute();
    ASSERT_GE(into.size(), 2u);
    ASSERT_GE(out.size(), 2u);

    LineReps markers;
    markers.push_back(LineRep{ segStart, segEnd });
    const std::string orientation = c.horizontal ? "horizontal" : "vertical";
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/SplitAtSegmentOrientation_JunctionKeepsTheSegmentOrientation_"
            + c.name,
            "Expected: the junction is in the middle of the split segment "
            "(red marker, segment " + std::to_string(c.segment) + " of the "
            "route before the split), and conn ends with, and newConn starts "
            "with, a " + orientation + " segment at the junction.",
            { { junction, "junction" },
              { Point(0, 0), "conn" },
              { middleOf(out.ps[0], out.ps[1]), "newConn" } },
            &markers);

    EXPECT_EQ(junction, middle) << pointToString(junction);
    EXPECT_EQ(into.ps.back(), junction) << routeToString(into);
    EXPECT_EQ(out.ps.front(), junction) << routeToString(out);
    const Point intoFrom = into.ps[into.size() - 2];
    const Point outTo = out.ps[1];
    EXPECT_NE(intoFrom, junction) << routeToString(into);
    EXPECT_NE(outTo, junction) << routeToString(out);
    if (c.horizontal) {
        EXPECT_EQ(intoFrom.y, junction.y) << routeToString(into);
        EXPECT_EQ(outTo.y, junction.y) << routeToString(out);
    } else {
        EXPECT_EQ(intoFrom.x, junction.x) << routeToString(into);
        EXPECT_EQ(outTo.x, junction.x) << routeToString(out);
    }
}

static SplitOrientationCase orientationCase(const std::string& place,
        Point dst, size_t segment, bool horizontal, bool improve) {
    return { place + "_Segment" + std::to_string(segment)
            + (improve ? "_Improve" : "_NoImprove"), dst, segment, horizontal,
            improve };
}

// Split on the first segment with the shape at (-200, ±200), where that
// segment is vertical, and on the second segment with every shape.
INSTANTIATE_TEST_SUITE_P(Kept, SplitAtSegmentOrientation,
        ::testing::Values(
            orientationCase("LeftBelow", Point(-200, 200), 1, false, false),
            orientationCase("LeftBelow", Point(-200, 200), 1, false, true),
            orientationCase("LeftAbove", Point(-200, -200), 1, false, false),
            orientationCase("LeftAbove", Point(-200, -200), 1, false, true),
            orientationCase("RightBelow", Point(200, 200), 2, false, false),
            orientationCase("RightBelow", Point(200, 200), 2, false, true),
            orientationCase("RightAbove", Point(200, -200), 2, false, false),
            orientationCase("RightAbove", Point(200, -200), 2, false, true),
            orientationCase("LeftBelow", Point(-200, 200), 2, true, false),
            orientationCase("LeftBelow", Point(-200, 200), 2, true, true),
            orientationCase("LeftAbove", Point(-200, -200), 2, true, false),
            orientationCase("LeftAbove", Point(-200, -200), 2, true, true)),
        splitOrientationCaseName);

// Split on the first segment with the shape at (200, ±200), where that
// segment is horizontal: the new connector leaves the junction vertically.
// Disabled until https://github.com/Aksem/adaptagrams/issues/144 is fixed.
INSTANTIATE_TEST_SUITE_P(DISABLED_Lost, SplitAtSegmentOrientation,
        ::testing::Values(
            orientationCase("RightBelow", Point(200, 200), 1, true, false),
            orientationCase("RightBelow", Point(200, 200), 1, true, true),
            orientationCase("RightAbove", Point(200, -200), 1, true, false),
            orientationCase("RightAbove", Point(200, -200), 1, true, true)),
        splitOrientationCaseName);
