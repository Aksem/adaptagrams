#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * The polygon a shape is given with: a connector must keep the shape buffer
 * distance from the shape whatever the order of the polygon's points, and
 * when the polygon repeats a point.
 */

using namespace Avoid;

namespace {

struct PolygonCase
{
    std::string name;
    // The corners of the square (100, 100)-(200, 200), in order.
    std::vector<Point> points;
    ConnType routingType;
};

void PrintTo(const PolygonCase& p, std::ostream *os)
{
    *os << p.name;
}

std::string polygonCaseName(const ::testing::TestParamInfo<PolygonCase>& info)
{
    return info.param.name;
}

// Rectangle's order: (maxX, minY), (maxX, maxY), (minX, maxY), (minX, minY).
const std::vector<Point> kRectangleOrder = { Point(200, 100), Point(200, 200),
        Point(100, 200), Point(100, 100) };

std::vector<Point> repeatedFirst()
{
    std::vector<Point> p = kRectangleOrder;
    p.insert(p.begin(), p.front());
    return p;
}

std::vector<Point> repeatedLast()
{
    std::vector<Point> p = kRectangleOrder;
    p.push_back(p.front());
    return p;
}

std::vector<Point> reversed()
{
    return std::vector<Point>(kRectangleOrder.rbegin(),
            kRectangleOrder.rend());
}

}  // namespace

// A square (100, 100)-(200, 200) between the free ends (0, 150) and
// (300, 150) of one connector, shapeBufferDistance 10. No point of the route
// may lie inside the square grown by the buffer, (90, 90)-(210, 210).
// This takes such polygons as valid input; whether they are is one of the
// questions of the issue.
class ShapePolygon : public ::testing::TestWithParam<PolygonCase> {
};

TEST_P(ShapePolygon, RouteKeepsTheBuffer) {
    const PolygonCase& p = GetParam();
    Router router(OrthogonalRouting | PolyLineRouting);
    router.setRoutingParameter(shapeBufferDistance, 10);
    Polygon poly(p.points.size());
    for (size_t i = 0; i < p.points.size(); ++i)
    {
        poly.ps[i] = p.points[i];
    }
    new ShapeRef(&router, poly);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 150)),
            ConnEnd(Point(300, 150)));
    conn->setRoutingType(p.routingType);
    router.processTransaction();
    router.outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/ShapePolygon_RouteKeepsTheBuffer_" + p.name);

    const PolyLine& route = conn->displayRoute();
    EXPECT_TRUE(conn->hasValidRoute()) << routeToString(route);
    for (size_t i = 1; i < route.size(); ++i)
    {
        EXPECT_FALSE(segmentEntersBox(route.ps[i - 1], route.ps[i],
                90, 90, 210, 210))
                << "segment " << i << " of " << routeToString(route);
    }
}

// Cases that keep the buffer today: Rectangle's order, and every polygon
// with orthogonal routing.
INSTANTIATE_TEST_SUITE_P(Polygons, ShapePolygon,
        ::testing::Values(
            PolygonCase{ "RectangleOrder_PolyLine", kRectangleOrder,
                    ConnType_PolyLine },
            PolygonCase{ "RectangleOrder_Orthogonal", kRectangleOrder,
                    ConnType_Orthogonal },
            PolygonCase{ "RepeatedFirst_Orthogonal", repeatedFirst(),
                    ConnType_Orthogonal },
            PolygonCase{ "RepeatedLast_Orthogonal", repeatedLast(),
                    ConnType_Orthogonal },
            PolygonCase{ "Reversed_Orthogonal", reversed(),
                    ConnType_Orthogonal }),
        polygonCaseName);

// Polyline routing with a repeated point, which cuts the buffer's corner at
// (210, 90), or with the points in the opposite order, which runs along the
// shape's edge. Reproduces https://github.com/Aksem/adaptagrams/issues/109.
// Disabled until it is fixed.
INSTANTIATE_TEST_SUITE_P(DISABLED_PolyLine, ShapePolygon,
        ::testing::Values(
            PolygonCase{ "RepeatedFirst", repeatedFirst(),
                    ConnType_PolyLine },
            PolygonCase{ "RepeatedLast", repeatedLast(),
                    ConnType_PolyLine },
            PolygonCase{ "Reversed", reversed(), ConnType_PolyLine }),
        polygonCaseName);
