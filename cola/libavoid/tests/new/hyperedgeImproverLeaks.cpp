#include <string>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Hyperedge improvement frees every hyperedge tree it builds
 * (https://github.com/Aksem/adaptagrams/issues/50).
 * Leaks are only caught when built with AddressSanitizer
 * (-DADAPTAGRAMS_SANITIZE=ON, as in CI): LeakSanitizer checks them when the
 * test binary exits.
 * */

using namespace Avoid;

// Each test runs with both kinds of hyperedge improvement: moving junctions
// only (the default), and also adding and deleting junctions.
enum class Improvement { MovingJunctions, AddingAndDeletingJunctions };

class HyperedgeImproverLeaks : public ::testing::TestWithParam<Improvement> {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
        if (GetParam() == Improvement::AddingAndDeletingJunctions) {
            router->setRoutingOption(
                    improveHyperedgeRoutesMovingAddingAndDeletingJunctions,
                    true);
        }
    }

    void TearDown() override {
        delete router;
    }

    ShapeRef *addShape(double x, double y) {
        Rectangle rect(Point(x, y), Point(x + 40, y + 40));
        ShapeRef *shape = new ShapeRef(router, rect);
        addCentrePin(shape, 1, ConnDirAll);
        return shape;
    }

    // Three shapes joined through a junction at (150, 100). Returns the
    // connector from the first shape to the junction.
    ConnRef *addStar() {
        ShapeRef *s0 = addShape(0, 80);
        ShapeRef *s1 = addShape(300, 0);
        ShapeRef *s2 = addShape(300, 160);
        JunctionRef *junction = new JunctionRef(router, Point(150, 100));
        ConnRef *conn = new ConnRef(router, ConnEnd(s0, 1), ConnEnd(junction));
        new ConnRef(router, ConnEnd(junction), ConnEnd(s1, 1));
        new ConnRef(router, ConnEnd(junction), ConnEnd(s2, 1));
        return conn;
    }

    Router *router;
};

// A hyperedge with a cycle: two junctions joined by two connectors. The
// improver skips it, and used to leak its tree.
TEST_P(HyperedgeImproverLeaks, FreesTreeOfCyclicHyperedge) {
    ShapeRef *left = addShape(0, 80);
    ShapeRef *top = addShape(400, 0);
    ShapeRef *bottom = addShape(400, 160);
    JunctionRef *first = new JunctionRef(router, Point(150, 100));
    JunctionRef *second = new JunctionRef(router, Point(250, 100));
    new ConnRef(router, ConnEnd(left, 1), ConnEnd(first));
    new ConnRef(router, ConnEnd(first), ConnEnd(second));
    new ConnRef(router, ConnEnd(first), ConnEnd(second));
    new ConnRef(router, ConnEnd(second), ConnEnd(top, 1));
    new ConnRef(router, ConnEnd(second), ConnEnd(bottom, 1));

    testing::internal::CaptureStderr();
    EXPECT_TRUE(router->processTransaction());
    std::string err = testing::internal::GetCapturedStderr();
    // The scene must take the cyclic path through the improver.
    EXPECT_NE(err.find("Skipping cyclic hyperedge"), std::string::npos)
            << err;
}

// A connector attached to a junction whose route has fewer than two points.
// Such a route adds no edge to the tree, and the improver used to allocate a
// tree node for the connector's other end that it never linked or freed.
// setFixedRoute() gives a connector such a route and, unlike a longer one,
// keeps it attached to the junction.
TEST_P(HyperedgeImproverLeaks, FreesNodesOfConnectorWithOnePointRoute) {
    ConnRef *conn = addStar();
    PolyLine route;
    route.ps.push_back(Point(150, 100));
    conn->setFixedRoute(route);
    EXPECT_TRUE(router->processTransaction());

    // The improver must have seen the short route.
    EXPECT_EQ(conn->displayRoute().size(), 1u);
}

// The same, with a route of no points.
TEST_P(HyperedgeImproverLeaks, FreesNodesOfConnectorWithEmptyRoute) {
    ConnRef *conn = addStar();
    conn->setFixedRoute(PolyLine());
    EXPECT_TRUE(router->processTransaction());

    // The improver must have seen the empty route.
    EXPECT_EQ(conn->displayRoute().size(), 0u);
}

INSTANTIATE_TEST_SUITE_P(Improvements, HyperedgeImproverLeaks,
        ::testing::Values(Improvement::MovingJunctions,
                Improvement::AddingAndDeletingJunctions),
        [](const ::testing::TestParamInfo<Improvement>& info) {
            return info.param == Improvement::MovingJunctions
                    ? std::string("MovingJunctions")
                    : std::string("AddingAndDeletingJunctions");
        });
