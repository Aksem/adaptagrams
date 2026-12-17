#include <string>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Two connection pins of one shape at the same position: a connector that
 * ends at either of them must be routed as it is when the shape has only
 * that pin.
 */

using namespace Avoid;

namespace {

struct CoincidentPins
{
    std::string name;
    // Proportional position of both pins on the shape.
    double x, y;
    // Distance of both pins inside the shape's boundary.
    double insideOffset;
    ConnDirFlags visDirs;
    // Both pins in class 1, or the first in class 1 and the second in
    // class 2.
    bool sameClass;
    // The connector ends at the pin created second, or at the first.
    bool useSecondPin;
    ConnType routingType;
};

void PrintTo(const CoincidentPins& p, std::ostream *os)
{
    *os << p.name;
}

std::string coincidentPinsName(
        const ::testing::TestParamInfo<CoincidentPins>& info)
{
    return info.param.name;
}

}  // namespace

// Shape `b`, (0, 300) to (100, 400), has two pins at one position; shape
// `c`, (400, 100) to (500, 200), has a pin of class 3 at its centre. One
// connector goes from one of `b`'s pins to `c`'s pin. There is room around
// both shapes, so the route must be valid, and orthogonal for an orthogonal
// connector.
class CoincidentPinsTest : public ::testing::TestWithParam<CoincidentPins> {
};

TEST_P(CoincidentPinsTest, EitherPinIsReachable) {
    const CoincidentPins& p = GetParam();
    Router router(OrthogonalRouting | PolyLineRouting);
    Rectangle rb(Point(0, 300), Point(100, 400));
    Rectangle rc(Point(400, 100), Point(500, 200));
    ShapeRef *b = new ShapeRef(&router, rb);
    ShapeRef *c = new ShapeRef(&router, rc);
    const unsigned int firstClass = 1;
    const unsigned int secondClass = p.sameClass ? 1 : 2;
    new ShapeConnectionPin(b, firstClass, p.x, p.y, true, p.insideOffset,
            p.visDirs);
    new ShapeConnectionPin(b, secondClass, p.x, p.y, true, p.insideOffset,
            p.visDirs);
    new ShapeConnectionPin(c, 3, 0.5, 0.5, true, 0.0, ConnDirAll);
    ConnRef *conn = new ConnRef(&router,
            ConnEnd(b, p.useSecondPin ? secondClass : firstClass),
            ConnEnd(c, 3));
    conn->setRoutingType(p.routingType);
    router.processTransaction();
    router.outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/CoincidentPinsTest_EitherPinIsReachable_" + p.name);

    const PolyLine& route = conn->displayRoute();
    EXPECT_TRUE(conn->hasValidRoute()) << routeToString(route);
    if (p.routingType == ConnType_Orthogonal)
    {
        EXPECT_TRUE(isOrthogonalRoute(route)) << routeToString(route);
    }
}

// Cases that route today: the connector ends at the pin created first, both
// pins are in one class, or the connector is a polyline one.
INSTANTIATE_TEST_SUITE_P(Pins, CoincidentPinsTest,
        ::testing::Values(
            CoincidentPins{ "Centre_FirstPin",
                    0.5, 0.5, 0.0, ConnDirAll, false, false,
                    ConnType_Orthogonal },
            CoincidentPins{ "Centre_SameClass_SecondPin",
                    0.5, 0.5, 0.0, ConnDirAll, true, true,
                    ConnType_Orthogonal },
            CoincidentPins{ "Centre_SecondPin_PolyLine",
                    0.5, 0.5, 0.0, ConnDirAll, false, true,
                    ConnType_PolyLine }),
        coincidentPinsName);

// The connector ends at the pin created second, in its own class, with
// orthogonal routing. Reproduces
// https://github.com/Aksem/adaptagrams/issues/107: A* finds no path, and the
// route is the straight line from `b`'s centre to `c`'s.
// Disabled until it is fixed.
INSTANTIATE_TEST_SUITE_P(DISABLED_SecondPin, CoincidentPinsTest,
        ::testing::Values(
            CoincidentPins{ "Centre",
                    0.5, 0.5, 0.0, ConnDirAll, false, true,
                    ConnType_Orthogonal },
            CoincidentPins{ "Centre_VisibleUp",
                    0.5, 0.5, 0.0, ConnDirUp, false, true,
                    ConnType_Orthogonal },
            CoincidentPins{ "TopSide",
                    0.5, 0.0, 0.0, ConnDirAll, false, true,
                    ConnType_Orthogonal },
            CoincidentPins{ "TopSide_VisibleUp",
                    0.5, 0.0, 0.0, ConnDirUp, false, true,
                    ConnType_Orthogonal },
            CoincidentPins{ "TopSide_Inside",
                    0.5, 0.0, 10.0, ConnDirUp, false, true,
                    ConnType_Orthogonal }),
        coincidentPinsName);
