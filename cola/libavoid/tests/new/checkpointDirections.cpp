#include <algorithm>
#include <memory>
#include <ostream>
#include <string>
#include <vector>
#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Test that checkpoint arrival/departure directions follow the same
 * convention as the rest of libavoid (e.g. ShapeConnectionPin visibility
 * directions), where x grows to the right and y grows downward:
 *
 *   ConnDirUp    - smaller y (the top of the screen)    ConnDirLeft  - smaller x
 *   ConnDirDown  - larger y  (the bottom of the screen) ConnDirRight - larger x
 *
 * - arrivalDirections:   the side of the checkpoint the route comes in from.
 * - departureDirections: the side of the checkpoint the route leaves towards.
 *
 * All four directions are covered, singly and combined, in orthogonal and
 * polyline routing. Regression test for Up/Down being swapped:
 * https://github.com/Aksem/adaptagrams/issues/36
 */

using namespace Avoid;

namespace {

enum class DirKind { Arrival, Departure };

const Point kCheckpoint(200, 200);

// True if `p` lies on the side of `cp` opposite to every flag in `dir`.
bool onOppositeSide(const Point& p, const Point& cp, ConnDirFlags dir)
{
    ConnDirFlags wanted = oppositeDirs(dir);
    return (sideOf(p, cp) & wanted) == wanted;
}

std::string kindName(DirKind kind)
{
    return kind == DirKind::Arrival ? "Arrival" : "Departure";
}

std::string pointToTestName(const Point& p)
{
    return std::to_string((int) p.x) + "x" + std::to_string((int) p.y);
}

// Fails the current test if the route's neighbour of `cp` on the `kind` side
// is not on one of the sides in `dir`.
void expectNeighbourOnSide(const Polygon& route, const Point& cp, DirKind kind,
        ConnDirFlags dir)
{
    Point neighbour;
    bool found = (kind == DirKind::Arrival) ?
            routePointBefore(route, cp, neighbour) :
            routePointAfter(route, cp, neighbour);
    if (!found)
    {
        ADD_FAILURE() << "Checkpoint not found on route: " << routeToString(route);
        return;
    }
    ConnDirFlags side = sideOf(neighbour, cp);
    EXPECT_TRUE(side & dir)
        << kindName(kind) << " side is " << dirsToString(side) << ", expected "
        << dirsToString(dir) << ". Route: " << routeToString(route);
}

// Fails the current test unless the router found a route for `conn` and, in
// orthogonal mode, that route only has horizontal and vertical segments.
// Without a route, the router falls back to a straight line between the
// points it could not connect, which can still touch the checkpoint.
void expectValidRoute(ConnRef *conn)
{
    EXPECT_TRUE(conn->hasValidRoute())
        << "No valid route: " << routeToString(conn->displayRoute());
    if (conn->routingType() == ConnType_Orthogonal)
    {
        EXPECT_TRUE(isOrthogonalRoute(conn->displayRoute()))
            << "Route has a diagonal segment: " << routeToString(conn->displayRoute());
    }
}

// One checkpoint with either the arrival or the departure direction
// restricted to `dir`; the other one is ConnDirAll.
struct CheckpointDirParam
{
    DirKind kind;
    ConnDirFlags dir;
    Point src;
    Point dst;
};

void PrintTo(const CheckpointDirParam& p, std::ostream *os)
{
    *os << kindName(p.kind) << " " << dirsToString(p.dir) << ", src "
        << pointToString(p.src) << ", dst " << pointToString(p.dst);
}

// One checkpoint with both the arrival and the departure direction restricted.
struct CheckpointBothDirsParam
{
    ConnDirFlags arrival;
    ConnDirFlags departure;
    Point src;
    Point dst;
};

void PrintTo(const CheckpointBothDirsParam& p, std::ostream *os)
{
    *os << "arrival " << dirsToString(p.arrival) << ", departure "
        << dirsToString(p.departure) << ", src " << pointToString(p.src)
        << ", dst " << pointToString(p.dst);
}

}  // namespace

class CheckpointDirections : public ::testing::TestWithParam<CheckpointDirParam> {
};

TEST_P(CheckpointDirections, RouteUsesRequestedSideOfCheckpoint) {
    const CheckpointDirParam& p = GetParam();

    auto router = std::unique_ptr<Router>(new Router(OrthogonalRouting));
    ConnRef *conn = new ConnRef(router.get(), ConnEnd(p.src), ConnEnd(p.dst));

    std::vector<Checkpoint> checkpoints;
    if (p.kind == DirKind::Arrival)
    {
        checkpoints.push_back(Checkpoint(kCheckpoint, p.dir, ConnDirAll));
    }
    else
    {
        checkpoints.push_back(Checkpoint(kCheckpoint, ConnDirAll, p.dir));
    }
    conn->setRoutingCheckpoints(checkpoints);
    router->processTransaction();

    expectValidRoute(conn);
    expectNeighbourOnSide(conn->displayRoute(), kCheckpoint, p.kind, p.dir);
}

// Source and target on opposite corners around the checkpoint (200, 200).
// The first pair is the scenario from the issue #36.
static std::vector<CheckpointDirParam> checkpointDirCases()
{
    const std::vector<std::pair<Point, Point>> endpoints = {
        { Point(400, 400), Point(0, 0) },
        { Point(0, 0), Point(400, 400) },
        { Point(400, 0), Point(0, 400) },
        { Point(0, 400), Point(400, 0) },
    };
    const ConnDirFlags dirs[] = {
        ConnDirUp, ConnDirDown, ConnDirLeft, ConnDirRight,
        // Combined flags: the route may use either side.
        ConnDirUp | ConnDirLeft, ConnDirUp | ConnDirRight,
        ConnDirDown | ConnDirLeft, ConnDirDown | ConnDirRight,
    };

    // Only one direction of the checkpoint is restricted; the other leg of
    // the route may leave or arrive from any side, including the restricted
    // one. E.g. with arrival Up and the target above the checkpoint, the
    // route comes down into the checkpoint and goes straight back up. The
    // checkpoint is then a point in the middle of a straight segment, and
    // route simplification removes it, which is a separate limitation. So
    // the free end must lie on the side opposite to `dir`: the target for
    // arrival, the source for departure.
    std::vector<CheckpointDirParam> cases;
    for (ConnDirFlags dir : dirs)
    {
        for (const auto& e : endpoints)
        {
            if (onOppositeSide(e.second, kCheckpoint, dir))
            {
                cases.push_back({ DirKind::Arrival, dir, e.first, e.second });
            }
            if (onOppositeSide(e.first, kCheckpoint, dir))
            {
                cases.push_back({ DirKind::Departure, dir, e.first, e.second });
            }
        }
    }
    return cases;
}

INSTANTIATE_TEST_SUITE_P(
    CheckpointDirectionsTests,
    CheckpointDirections,
    ::testing::ValuesIn(checkpointDirCases()),
    [](const ::testing::TestParamInfo<CheckpointDirParam>& info) {
        const CheckpointDirParam& p = info.param;
        return kindName(p.kind) + dirsToString(p.dir, "") +
                "_src" + pointToTestName(p.src) + "_dst" + pointToTestName(p.dst);
    }
);

// Arrival and departure both restricted on the same checkpoint. Each pair of
// directions turns at the checkpoint or goes straight through it, never back.
class CheckpointBothDirections
    : public ::testing::TestWithParam<CheckpointBothDirsParam> {
};

TEST_P(CheckpointBothDirections, RouteUsesRequestedSidesOfCheckpoint) {
    const CheckpointBothDirsParam& p = GetParam();

    auto router = std::unique_ptr<Router>(new Router(OrthogonalRouting));
    ConnRef *conn = new ConnRef(router.get(), ConnEnd(p.src), ConnEnd(p.dst));
    std::vector<Checkpoint> checkpoints = {
        Checkpoint(kCheckpoint, p.arrival, p.departure)
    };
    conn->setRoutingCheckpoints(checkpoints);
    router->processTransaction();

    expectValidRoute(conn);
    Polygon route = conn->displayRoute();
    expectNeighbourOnSide(route, kCheckpoint, DirKind::Arrival, p.arrival);
    expectNeighbourOnSide(route, kCheckpoint, DirKind::Departure, p.departure);
}

INSTANTIATE_TEST_SUITE_P(
    CheckpointBothDirectionsTests,
    CheckpointBothDirections,
    ::testing::Values(
        CheckpointBothDirsParam{ ConnDirRight, ConnDirLeft, Point(400, 400), Point(0, 0) },
        CheckpointBothDirsParam{ ConnDirDown, ConnDirUp, Point(400, 400), Point(0, 0) },
        CheckpointBothDirsParam{ ConnDirLeft, ConnDirUp, Point(400, 400), Point(0, 0) },
        CheckpointBothDirsParam{ ConnDirUp, ConnDirLeft, Point(400, 400), Point(0, 0) },
        CheckpointBothDirsParam{ ConnDirLeft, ConnDirRight, Point(0, 400), Point(400, 0) },
        CheckpointBothDirsParam{ ConnDirDown, ConnDirUp, Point(0, 400), Point(400, 0) },
        CheckpointBothDirsParam{ ConnDirRight, ConnDirUp, Point(0, 400), Point(400, 0) },
        CheckpointBothDirsParam{ ConnDirUp, ConnDirRight, Point(0, 400), Point(400, 0) }),
    [](const ::testing::TestParamInfo<CheckpointBothDirsParam>& info) {
        const CheckpointBothDirsParam& p = info.param;
        return "Arrival" + dirsToString(p.arrival, "") + "Departure" + dirsToString(p.departure, "") +
                "_src" + pointToTestName(p.src) + "_dst" + pointToTestName(p.dst);
    }
);

// Polyline routing applies checkpoint directions the same way, by disabling
// visibility edges of the checkpoint vertex. Both endpoints are on the side
// opposite to the requested direction, so the route has to use a corner of
// the shape placed on the requested side of the checkpoint.
class CheckpointDirectionsPolyLine
    : public ::testing::TestWithParam<CheckpointDirParam> {
};

// The geometry is described for ConnDirUp and rotated around the checkpoint
// (200, 200) so that "up" points towards `dir`.
static Point rotateFromUp(const Point& p, ConnDirFlags dir)
{
    switch (dir)
    {
        case ConnDirUp: return p;
        case ConnDirDown: return Point(p.x, 400 - p.y);
        case ConnDirLeft: return Point(p.y, p.x);
        case ConnDirRight: return Point(400 - p.y, p.x);
        default:
            ADD_FAILURE() << "Unsupported direction " << dirsToString(dir);
            return p;
    }
}

TEST_P(CheckpointDirectionsPolyLine, RouteUsesRequestedSideOfCheckpoint) {
    const CheckpointDirParam& p = GetParam();

    Point c1 = rotateFromUp(Point(150, 50), p.dir);
    Point c2 = rotateFromUp(Point(250, 100), p.dir);

    auto router = std::unique_ptr<Router>(new Router(PolyLineRouting));
    Rectangle rect(Point(std::min(c1.x, c2.x), std::min(c1.y, c2.y)),
            Point(std::max(c1.x, c2.x), std::max(c1.y, c2.y)));
    new ShapeRef(router.get(), rect, 1);
    ConnRef *conn = new ConnRef(router.get(), ConnEnd(p.src), ConnEnd(p.dst));

    std::vector<Checkpoint> checkpoints;
    if (p.kind == DirKind::Arrival)
    {
        checkpoints.push_back(Checkpoint(kCheckpoint, p.dir, ConnDirAll));
    }
    else
    {
        checkpoints.push_back(Checkpoint(kCheckpoint, ConnDirAll, p.dir));
    }
    conn->setRoutingCheckpoints(checkpoints);
    router->processTransaction();

    expectValidRoute(conn);
    expectNeighbourOnSide(conn->displayRoute(), kCheckpoint, p.kind, p.dir);
}

static std::vector<CheckpointDirParam> polyLineCases()
{
    std::vector<CheckpointDirParam> cases;
    for (DirKind kind : { DirKind::Arrival, DirKind::Departure })
    {
        for (ConnDirFlags dir : { ConnDirUp, ConnDirDown, ConnDirLeft, ConnDirRight })
        {
            cases.push_back({ kind, dir, rotateFromUp(Point(400, 400), dir),
                    rotateFromUp(Point(0, 400), dir) });
        }
    }
    return cases;
}

INSTANTIATE_TEST_SUITE_P(
    CheckpointDirectionsPolyLineTests,
    CheckpointDirectionsPolyLine,
    ::testing::ValuesIn(polyLineCases()),
    [](const ::testing::TestParamInfo<CheckpointDirParam>& info) {
        return kindName(info.param.kind) + dirsToString(info.param.dir, "");
    }
);

// Control: a ShapeConnectionPin with ConnDirUp makes the route leave the
// shape towards smaller y. Checkpoints should follow the same convention.
TEST(CheckpointDirectionsControl, PinConnDirUpLeavesTowardsSmallerY) {
    auto router = std::unique_ptr<Router>(new Router(OrthogonalRouting));
    Rectangle rect(Point(150, 150), Point(250, 250));
    ShapeRef *shape = new ShapeRef(router.get(), rect, 1);
    new ShapeConnectionPin(shape, 1, ATTACH_POS_CENTRE, ATTACH_POS_CENTRE, true, 0.0, ConnDirUp);
    ConnRef *conn = new ConnRef(router.get(), ConnEnd(shape, 1), ConnEnd(Point(400, 400)));
    router->processTransaction();

    Polygon route = conn->displayRoute();
    ASSERT_GE(route.size(), 2u);
    EXPECT_LT(route.ps[1].y, route.ps[0].y) << routeToString(route);
}
