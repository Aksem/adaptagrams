#include <algorithm>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Routes that HyperedgeRerouter writes for the connectors it creates
 * (https://github.com/Aksem/adaptagrams/issues/51).
 * */

using namespace Avoid;

// Each test runs with both ways of registering a hyperedge: through a
// junction of existing connectors, and as a list of terminals.
enum class Registration { Junction, Terminals };

class HyperedgeRerouterRoutes : public ::testing::TestWithParam<Registration> {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
    }

    void TearDown() override {
        delete router;
    }

    ShapeRef *addShape(double x, double y, double size = 40) {
        Rectangle rect(Point(x, y), Point(x + size, y + size));
        ShapeRef *shape = new ShapeRef(router, rect);
        addCentrePin(shape, 1, ConnDirAll);
        shapes.push_back(shape);
        pinPositions[shape] = Point(x + size / 2, y + size / 2);
        return shape;
    }

    // A 40x40 shape with one pin of class 1, half way up its left
    // (ATTACH_POS_LEFT) or right (ATTACH_POS_RIGHT) side, visible in `dirs`.
    ShapeRef *addShapeWithSidePin(double x, double y, double side,
            ConnDirFlags dirs) {
        Rectangle rect(Point(x, y), Point(x + 40, y + 40));
        ShapeRef *shape = new ShapeRef(router, rect);
        new ShapeConnectionPin(shape, 1, side, ATTACH_POS_CENTRE, true, 0,
                dirs);
        shapes.push_back(shape);
        pinPositions[shape] = Point(x + 40 * side, y + 20);
        return shape;
    }

    // Registers one hyperedge for each list of terminals, in the way the
    // test parameter names, and returns their indexes. For junctions, first
    // joins each list through a junction at its position in `junctionPos`
    // and processes one transaction to route them all: a transaction between
    // two registrations would reroute the first hyperedge and end its
    // registration.
    std::vector<size_t> registerHyperedges(
            const std::vector<std::vector<ShapeRef *>>& terminalLists,
            const std::vector<Point>& junctionPos) {
        HyperedgeRerouter *rerouter = router->hyperedgeRerouter();
        std::vector<size_t> indexes;
        if (GetParam() == Registration::Junction) {
            std::vector<JunctionRef *> junctions;
            for (size_t i = 0; i < terminalLists.size(); ++i) {
                JunctionRef *junction =
                        new JunctionRef(router, junctionPos[i]);
                for (ShapeRef *shape : terminalLists[i]) {
                    new ConnRef(router, ConnEnd(junction), ConnEnd(shape, 1));
                }
                junctions.push_back(junction);
            }
            router->processTransaction();
            for (JunctionRef *junction : junctions) {
                indexes.push_back(
                        rerouter->registerHyperedgeForRerouting(junction));
            }
        } else {
            for (const std::vector<ShapeRef *>& terminals : terminalLists) {
                ConnEndList ends;
                for (ShapeRef *shape : terminals) {
                    ends.push_back(ConnEnd(shape, 1));
                }
                indexes.push_back(
                        rerouter->registerHyperedgeForRerouting(ends));
            }
        }
        // Each registration has its own results.
        EXPECT_EQ(std::set<size_t>(indexes.begin(), indexes.end()).size(),
                indexes.size());
        return indexes;
    }

    // `count` hyperedges, each over three shapes to the left of and above
    // and below a junction position, 400 apart vertically. The first
    // shape's centre pin is entered horizontally.
    std::vector<size_t> registerStars(int count) {
        std::vector<std::vector<ShapeRef *>> stars;
        std::vector<Point> junctionPos;
        for (int i = 0; i < count; ++i) {
            double y = 400 * i;
            stars.push_back({addShape(0, y + 80), addShape(300, y),
                    addShape(300, y + 160)});
            junctionPos.push_back(Point(150, y + 100));
        }
        router->processTransaction();
        return registerHyperedges(stars, junctionPos);
    }

    HyperedgeNewAndDeletedObjectLists lists(size_t index) {
        return router->hyperedgeRerouter()->newAndDeletedObjectLists(index);
    }

    static bool samePoint(const Point& a, const Point& b) {
        return compare_float(a.x, b.x) && compare_float(a.y, b.y);
    }

    // Checks the routes of the hyperedge's new connectors: each has at least
    // two points and a length, and ends at the pin of its shape or at its
    // junction. With `mayBeZeroLength`, a route may have no length: a
    // junction on the shape side at a pin.
    void expectRoutesEndAtTheirEnds(size_t index,
            bool mayBeZeroLength = false) {
        HyperedgeNewAndDeletedObjectLists objects = lists(index);
        ASSERT_FALSE(objects.newConnectorList.empty());
        for (ConnRef *conn : objects.newConnectorList) {
            const std::vector<Point>& ps = conn->displayRoute().ps;
            ASSERT_GE(ps.size(), 2u) << conn;
            double length = 0;
            for (size_t i = 1; i < ps.size(); ++i) {
                length += manhattanDist(ps[i - 1], ps[i]);
            }
            if (!mayBeZeroLength) {
                EXPECT_GT(length, 0) << conn;
            }

            std::pair<ConnEnd, ConnEnd> ends = conn->endpointConnEnds();
            const std::pair<const ConnEnd *, Point> endPoints[2] = {
                    {&ends.first, ps.front()}, {&ends.second, ps.back()}};
            for (const auto& endPoint : endPoints) {
                const ConnEnd& end = *endPoint.first;
                Point expected;
                if (end.type() == ConnEndShapePin) {
                    expected = pinPositions.at(end.shape());
                } else {
                    ASSERT_EQ(end.type(), ConnEndJunction) << conn;
                    expected = end.junction()->recommendedPosition();
                }
                EXPECT_TRUE(samePoint(endPoint.second, expected))
                        << conn << " ends at "
                        << pointToString(endPoint.second) << ", expected "
                        << pointToString(expected);
            }
        }
    }

    // Checks that no new junction of the hyperedge lies inside one of the
    // shapes.
    void expectNoJunctionInAShape(size_t index) {
        for (JunctionRef *junction : lists(index).newJunctionList) {
            Point p = junction->recommendedPosition();
            for (ShapeRef *shape : shapes) {
                Box box = shape->polygon().offsetBoundingBox(0);
                bool inside = (p.x > box.min.x) && (p.x < box.max.x) &&
                        (p.y > box.min.y) && (p.y < box.max.y);
                EXPECT_FALSE(inside) << "junction at " << pointToString(p);
            }
        }
    }

    // Checks that each shape is the end of exactly one new connector of the
    // hyperedge.
    void expectEachShapeAttachedOnce(size_t index) {
        std::vector<ShapeRef *> attached;
        for (ConnRef *conn : lists(index).newConnectorList) {
            std::pair<ConnEnd, ConnEnd> ends = conn->endpointConnEnds();
            for (const ConnEnd *end : {&ends.first, &ends.second}) {
                if (end->type() == ConnEndShapePin) {
                    attached.push_back(end->shape());
                }
            }
        }
        std::sort(attached.begin(), attached.end());
        std::vector<ShapeRef *> expected = shapes;
        std::sort(expected.begin(), expected.end());
        EXPECT_EQ(attached, expected);
    }

    void expectNewConnectorsHaveValidRoutes(size_t index) {
        HyperedgeNewAndDeletedObjectLists objects = lists(index);
        ASSERT_FALSE(objects.newConnectorList.empty());
        for (ConnRef *conn : objects.newConnectorList) {
            EXPECT_TRUE(conn->hasValidRoute()) << conn;
        }
    }

    std::string svgName(const std::string& test,
            const std::string& suite = "HyperedgeRerouterRoutes") const {
        return IMAGE_OUTPUT_PATH "output/" + suite + "_" + test + "-" +
                (GetParam() == Registration::Junction
                        ? "Junction" : "Terminals");
    }

    Router *router;
    std::vector<ShapeRef *> shapes;
    // The position of each shape's pin.
    std::map<ShapeRef *, Point> pinPositions;
};

// ---- Routes end at their pins and junctions -------------------------------
// Bug (#51): a route that enters a centre pin horizontally ended on the
// shape's edge, (40,100) instead of the pin at (20,100). Seen with the
// hyperedge registered through its junction.

TEST_P(HyperedgeRerouterRoutes, RoutesEndAtPinsAndJunction) {
    std::vector<size_t> indexes = registerStars(1);
    router->processTransaction();
    router->outputDiagramSVG(svgName("RoutesEndAtPinsAndJunction"));

    expectRoutesEndAtTheirEnds(indexes[0]);
    expectNoJunctionInAShape(indexes[0]);
}

// Reproduces #51: with a second hyperedge registered through its junction,
// the spanning tree put the junction on the centre pin of a terminal, inside
// the terminal's shape, and the connector from the junction to that pin got
// a route of one point. Only the Junction case showed it, in the second
// hyperedge.

TEST_P(HyperedgeRerouterRoutes, NoJunctionOnATerminalPin) {
    std::vector<size_t> indexes = registerStars(2);
    router->processTransaction();
    router->outputDiagramSVG(svgName("NoJunctionOnATerminalPin"));

    for (size_t index : indexes) {
        SCOPED_TRACE("hyperedge " + std::to_string(index));
        expectRoutesEndAtTheirEnds(index);
        expectNoJunctionInAShape(index);
    }
}

// A terminal inside another terminal's shape: the hyperedge still connects
// it. The spanning tree can't grow through a joined terminal's pin, so the
// path to the inner terminal must enter the outer shape another way.

TEST_P(HyperedgeRerouterRoutes, NestedTerminalIsConnected) {
    ShapeRef *outer = addShape(0, 0, 200);
    ShapeRef *inner = addShape(20, 20);
    ShapeRef *right = addShape(400, 0);
    ShapeRef *below = addShape(400, 300);
    router->processTransaction();
    size_t index = registerHyperedges({{inner, outer, right, below}},
            {Point(300, 100)})[0];
    router->processTransaction();
    router->outputDiagramSVG(svgName("NestedTerminalIsConnected"));

    expectRoutesEndAtTheirEnds(index);
    expectEachShapeAttachedOnce(index);
}

// ---- Pins on the facing sides of two shapes -------------------------------
// A's pin, on its right side, and B's, on its left, face each other 60
// apart, with no vertex of the visibility graph between them. A third shape
// C has a centre pin. Each test checks that the hyperedge joins all three:
// every shape has one connector, which ends at its pin and at the junction,
// and every route is valid. With no vertex between the pins, the junction
// can lie on B's side at B's pin, so a connector may have zero length.
//
// Junction moving is off: in the Junction case the hyperedge improver moves
// the junction onto B's pin and leaves B's connector where it was, a known
// improver problem (analysis/improver-zero-length-detach).

class HyperedgeRerouterFacingPins : public HyperedgeRerouterRoutes {
protected:
    void SetUp() override {
        HyperedgeRerouterRoutes::SetUp();
        router->setRoutingOption(improveHyperedgeRoutesMovingJunctions,
                false);
    }

    // Reroutes A, B and C, with C's top left corner at `c`, and checks the
    // result.
    void expectAllJoined(const Point& c, const std::string& test) {
        ShapeRef *a = addShapeWithSidePin(0, 0, ATTACH_POS_RIGHT,
                ConnDirRight);
        ShapeRef *b = addShapeWithSidePin(100, 0, ATTACH_POS_LEFT,
                ConnDirLeft);
        ShapeRef *third = addShape(c.x, c.y);
        router->processTransaction();
        size_t index = registerHyperedges({{a, b, third}},
                {Point(70, 100)})[0];
        router->processTransaction();
        router->outputDiagramSVG(svgName(test,
                "HyperedgeRerouterFacingPins"));

        expectEachShapeAttachedOnce(index);
        expectRoutesEndAtTheirEnds(index, true);
        expectNoJunctionInAShape(index);
        expectNewConnectorsHaveValidRoutes(index);
    }
};

// Bug (#51): the spanning tree joined A's and B's pins by the edge between
// them. No other terminal can join a path of two pins, so C was never
// joined, and release builds crashed. Debug builds failed an assertion
// before that, in MinimumTerminalSpanningTree::buildHyperedgeTreeToRoot():
// the edge ended at the two pins, the roots of their trees (see
// ThirdTerminalAboveAPin). Only the Terminals case showed it: there the
// terminals are the pins, in the Junction case they are dummy vertices
// joined to the pins.

TEST_P(HyperedgeRerouterFacingPins, ThirdTerminalBesideThem) {
    expectAllJoined(Point(240, 0), "ThirdTerminalBesideThem");
}

// Bug (#51): C's shape gives the visibility graph a vertex at (60,20),
// between the pins. A's tree reached it before B's tree did, so the
// bridging edge to B ended at B's pin, the root of B's tree, which
// MinimumTerminalSpanningTree::buildHyperedgeTreeToRoot() didn't handle.
// Only the Terminals case showed it: debug builds failed an assertion
// there, and in release builds B's connector had an empty end, so B wasn't
// attached.

TEST_P(HyperedgeRerouterFacingPins, ThirdTerminalAboveAPin) {
    expectAllJoined(Point(20, -160), "ThirdTerminalAboveAPin");
}

// ---- Validity: the new connectors have valid routes -----------------------
// Bug (#51): hasValidRoute() was false for every connector the rerouter
// created, because only normal routing set it.

TEST_P(HyperedgeRerouterRoutes, NewConnectorsHaveValidRoutes) {
    std::vector<size_t> indexes = registerStars(1);
    router->processTransaction();

    expectNewConnectorsHaveValidRoutes(indexes[0]);
}

TEST_P(HyperedgeRerouterRoutes, NewConnectorsOfTwoHyperedgesHaveValidRoutes) {
    std::vector<size_t> indexes = registerStars(2);
    router->processTransaction();

    for (size_t index : indexes) {
        SCOPED_TRACE("hyperedge " + std::to_string(index));
        expectNewConnectorsHaveValidRoutes(index);
    }
}

// A terminal the spanning tree can't reach: its only pin is visible only
// toward a wall. The tree joins the other three terminals, and its
// connectors don't connect the hyperedge, so none of them may report a valid
// route. Release builds only: debug builds fail an assertion in
// MinimumTerminalSpanningTree::constructInterleaved() for this scene, a
// known problem.

TEST_P(HyperedgeRerouterRoutes, NoValidRoutesWhenATerminalCantBeReached) {
#ifndef NDEBUG
    GTEST_SKIP() << "debug builds fail an assertion for this scene";
#else
    router->setRoutingParameter(shapeBufferDistance, 16);
    Rectangle enclosedRect(Point(100, 100), Point(200, 200));
    ShapeRef *enclosed = new ShapeRef(router, enclosedRect);
    addCentrePin(enclosed, 1, ConnDirLeft);
    // Walls on all four sides of the enclosed shape.
    const std::pair<Point, Point> walls[] = {{Point(0, 50), Point(84, 250)},
            {Point(0, 0), Point(300, 84)}, {Point(0, 216), Point(300, 300)},
            {Point(216, 50), Point(300, 250)}};
    for (const std::pair<Point, Point>& wall : walls) {
        Rectangle wallRect(wall.first, wall.second);
        new ShapeRef(router, wallRect);
    }
    std::vector<ShapeRef *> terminals = {enclosed, addShape(100, 400),
            addShape(300, 500), addShape(500, 400)};
    router->processTransaction();
    size_t index = registerHyperedges({terminals}, {Point(320, 420)})[0];
    router->processTransaction();

    for (ConnRef *conn : lists(index).newConnectorList) {
        EXPECT_FALSE(conn->hasValidRoute()) << conn;
    }
#endif
}

static std::string registrationName(
        const ::testing::TestParamInfo<Registration>& info) {
    return info.param == Registration::Junction
            ? std::string("Junction") : std::string("Terminals");
}

INSTANTIATE_TEST_SUITE_P(Registrations, HyperedgeRerouterRoutes,
        ::testing::Values(Registration::Junction, Registration::Terminals),
        registrationName);

INSTANTIATE_TEST_SUITE_P(Registrations, HyperedgeRerouterFacingPins,
        ::testing::Values(Registration::Junction, Registration::Terminals),
        registrationName);
