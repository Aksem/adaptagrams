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

// The unit vector from a point towards its side `dir`, one of ConnDirUp,
// ConnDirDown, ConnDirLeft and ConnDirRight.
Point unitTowards(ConnDirFlags dir)
{
    switch (dir)
    {
        case ConnDirUp: return Point(0, -1);
        case ConnDirDown: return Point(0, 1);
        case ConnDirLeft: return Point(-1, 0);
        case ConnDirRight: return Point(1, 0);
        default:
            ADD_FAILURE() << "Not a single side: " << dirsToString(dir);
            return Point(0, 0);
    }
}

// Adds to `markers` an arrow for each side in `dirs`, pointing the way the
// route has to go: for arrival, from that side into `cp`; for departure, from
// `cp` out towards that side. With several sides in `dirs`, the route has to
// use only one of them, so the other arrows can lie off the route.
// outputDiagramSVG() doesn't draw checkpoints, so without the arrows the SVG
// shows neither where the checkpoint is nor which sides were requested.
void addDirectionMarkers(LineReps& markers, const Point& cp, DirKind kind,
        ConnDirFlags dirs)
{
    const double length = 40;
    const double head = 8;
    for (ConnDirFlags side : { ConnDirUp, ConnDirDown, ConnDirLeft, ConnDirRight })
    {
        if (!(dirs & side))
        {
            continue;
        }
        Point u = unitTowards(side);
        Point outer(cp.x + length * u.x, cp.y + length * u.y);
        bool arrival = (kind == DirKind::Arrival);
        Point from = arrival ? outer : cp;
        Point to = arrival ? cp : outer;
        // The direction of travel, and the two strokes of the arrowhead at
        // `to`, each 45 degrees off the shaft.
        double dx = arrival ? -u.x : u.x;
        double dy = arrival ? -u.y : u.y;
        markers.push_back({ from, to });
        markers.push_back({ to, Point(to.x - head * (dx + dy), to.y - head * (dy - dx)) });
        markers.push_back({ to, Point(to.x - head * (dx - dy), to.y - head * (dy + dx)) });
    }
}

// Writes the diagram of `router`, with `markers`, to an SVG file named after
// the running test: its full gtest name with each '/' replaced by '_', e.g.
// CheckpointDirectionsTests_CheckpointDirections_RouteUsesRequestedSideOfCheckpoint_ArrivalUp_src0x0_dst400x400.
// The full name keeps the instantiation prefix and the parameter name, so
// every case gets its own file and the file name is what --gtest_filter
// matches. A '/' left in it would put the file in a directory that doesn't
// exist, and outputDiagramSVG() skips a file it can't open without an error.
// The rest of the test names in this file are letters, digits and '_'.
// A test that writes several diagrams gives each a `suffix` ("-1", "-2", ...).
void writeSvg(Router *router, LineReps *markers = nullptr,
        const std::string& suffix = "")
{
    const ::testing::TestInfo *info =
            ::testing::UnitTest::GetInstance()->current_test_info();
    std::string name = std::string(info->test_suite_name()) + "_" + info->name()
            + suffix;
    std::replace(name.begin(), name.end(), '/', '_');
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH "output/" + name, markers);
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
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, p.kind, p.dir);
    writeSvg(router.get(), &markers);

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
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, DirKind::Arrival, p.arrival);
    addDirectionMarkers(markers, kCheckpoint, DirKind::Departure, p.departure);
    writeSvg(router.get(), &markers);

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
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, p.kind, p.dir);
    writeSvg(router.get(), &markers);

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
    addCentrePin(shape, 1, ConnDirUp);
    ConnRef *conn = new ConnRef(router.get(), ConnEnd(shape, 1), ConnEnd(Point(400, 400)));
    router->processTransaction();
    writeSvg(router.get());

    Polygon route = conn->displayRoute();
    ASSERT_GE(route.size(), 2u);
    EXPECT_LT(route.ps[1].y, route.ps[0].y) << routeToString(route);
}

// ---- Nothing beyond the checkpoint -----------------------------------------
// A checkpoint direction that points to a side where no shape or connector
// point lies beyond the checkpoint: the source and the target both lie on
// the opposite side. The route must still leave (or arrive) on the requested
// side, turning beyond the checkpoint. Each direction is tested for arrival
// and departure, with nothing beyond the checkpoint and, as a control, with
// a small shape beyond it, 100 away, which gives the route a place to turn.

namespace {

struct BeyondParam
{
    DirKind kind;
    ConnDirFlags dir;
    bool shapeBeyond;
};

void PrintTo(const BeyondParam& p, std::ostream *os)
{
    *os << kindName(p.kind) << dirsToString(p.dir)
        << (p.shapeBeyond ? " with a shape beyond" : "");
}

std::vector<BeyondParam> beyondCases(bool shapeBeyond)
{
    std::vector<BeyondParam> cases;
    for (DirKind kind : { DirKind::Arrival, DirKind::Departure })
    {
        for (ConnDirFlags dir : { ConnDirUp, ConnDirDown, ConnDirLeft, ConnDirRight })
        {
            cases.push_back({ kind, dir, shapeBeyond });
        }
    }
    return cases;
}

std::string beyondName(const ::testing::TestParamInfo<BeyondParam>& info)
{
    return kindName(info.param.kind) + dirsToString(info.param.dir, "");
}

}  // namespace

class CheckpointDirectionBeyondOutermostPoint
    : public ::testing::TestWithParam<BeyondParam> {
};

TEST_P(CheckpointDirectionBeyondOutermostPoint, RouteUsesRequestedSideOfCheckpoint) {
    const BeyondParam& p = GetParam();
    // The source and the target lie 200 from the checkpoint on the side
    // opposite to `dir`, 200 to either side of the line through it.
    Point u = unitTowards(p.dir);
    Point back(kCheckpoint.x - 200 * u.x, kCheckpoint.y - 200 * u.y);
    Point across(u.y, u.x);
    Point src(back.x - 200 * across.x, back.y - 200 * across.y);
    Point dst(back.x + 200 * across.x, back.y + 200 * across.y);

    auto router = std::unique_ptr<Router>(new Router(OrthogonalRouting));
    if (p.shapeBeyond)
    {
        Point c(kCheckpoint.x + 100 * u.x, kCheckpoint.y + 100 * u.y);
        Rectangle rect(Point(c.x - 10, c.y - 10), Point(c.x + 10, c.y + 10));
        new ShapeRef(router.get(), rect);
    }
    ConnRef *conn = new ConnRef(router.get(), ConnEnd(src), ConnEnd(dst));
    if (p.kind == DirKind::Arrival)
    {
        conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, p.dir, ConnDirAll) });
    }
    else
    {
        conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirAll, p.dir) });
    }
    router->processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, p.kind, p.dir);
    writeSvg(router.get(), &markers);

    expectValidRoute(conn);
    expectNeighbourOnSide(conn->displayRoute(), kCheckpoint, p.kind, p.dir);
}

INSTANTIATE_TEST_SUITE_P(ShapeBeyond, CheckpointDirectionBeyondOutermostPoint,
        ::testing::ValuesIn(beyondCases(true)), beyondName);

// With nothing beyond the checkpoint, the router adds the room to turn
// beyond it. Reproduces https://github.com/Aksem/adaptagrams/issues/75: every
// case failed, departures with an invalid route that ended in a diagonal
// segment, arrivals with the checkpoint skipped while the route reported
// valid.
INSTANTIATE_TEST_SUITE_P(NothingBeyond, CheckpointDirectionBeyondOutermostPoint,
        ::testing::ValuesIn(beyondCases(false)), beyondName);

// ---- Room beyond the scene ---------------------------------------------------
// With nothing beyond a checkpoint on a side its route must use, the router
// adds a line beyond the scene on that side, at idealNudgingDistance (1 when
// that is 0) from the scene's outermost line
// (https://github.com/Aksem/adaptagrams/issues/75). These tests vary what the
// NothingBeyond cases keep fixed: both kinds of direction on one checkpoint,
// ties on the outermost line, several checkpoints and connectors, the
// spacing, other connectors in the scene, and edits over transactions.

namespace {

// Fails the current test unless `conn` has a valid route that arrives at
// (`kind` Arrival) or departs from `cp` on one of the sides in `dir`.
void expectRouteUsesSide(ConnRef *conn, const Point& cp, DirKind kind,
        ConnDirFlags dir)
{
    expectValidRoute(conn);
    expectNeighbourOnSide(conn->displayRoute(), cp, kind, dir);
}

Checkpoint checkpointWith(const Point& cp, DirKind kind, ConnDirFlags dir)
{
    return (kind == DirKind::Arrival) ? Checkpoint(cp, dir, ConnDirAll) :
            Checkpoint(cp, ConnDirAll, dir);
}

std::string kindParamName(const ::testing::TestParamInfo<DirKind>& info)
{
    return kindName(info.param);
}

}  // namespace

// A checkpoint at the bottom left corner of the scene that must be entered
// from the left and left downwards: the route needs room on two sides, for
// one checkpoint, one from its arrival and one from its departure.
TEST(CheckpointRoomBeyondScene, ArrivalAndDepartureAtACorner) {
    Router router(OrthogonalRouting);
    const Point cp(0, 400);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(200, 0)),
            ConnEnd(Point(400, 0)));
    conn->setRoutingCheckpoints({ Checkpoint(cp, ConnDirLeft, ConnDirDown) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, cp, DirKind::Arrival, ConnDirLeft);
    addDirectionMarkers(markers, cp, DirKind::Departure, ConnDirDown);
    writeSvg(&router, &markers);

    expectRouteUsesSide(conn, cp, DirKind::Arrival, ConnDirLeft);
    expectRouteUsesSide(conn, cp, DirKind::Departure, ConnDirDown);
}

// The source and the target lie on the checkpoint's line, so the checkpoint
// shares the scene's outermost line with them. That line gives no room
// beyond the checkpoint: the router must add it for a tie too.
class CheckpointRoomBeyondSceneTie : public ::testing::TestWithParam<DirKind> {
};

TEST_P(CheckpointRoomBeyondSceneTie, EndsOnTheCheckpointLine) {
    const DirKind kind = GetParam();
    Router router(OrthogonalRouting);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 200)),
            ConnEnd(Point(400, 200)));
    conn->setRoutingCheckpoints({ checkpointWith(kCheckpoint, kind, ConnDirDown) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, kind, ConnDirDown);
    writeSvg(&router, &markers);

    expectRouteUsesSide(conn, kCheckpoint, kind, ConnDirDown);
}

INSTANTIATE_TEST_SUITE_P(Kinds, CheckpointRoomBeyondSceneTie,
        ::testing::Values(DirKind::Arrival, DirKind::Departure), kindParamName);

// One connector with two checkpoints on the bottom line of the scene: it
// leaves the first downwards and enters the second from below, so both
// legs use the room below the scene.
TEST(CheckpointRoomBeyondScene, TwoCheckpointsOfOneConnector) {
    Router router(OrthogonalRouting);
    const Point first(100, 200);
    const Point second(300, 200);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(400, 0)));
    conn->setRoutingCheckpoints({ Checkpoint(first, ConnDirAll, ConnDirDown),
            Checkpoint(second, ConnDirDown, ConnDirAll) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, first, DirKind::Departure, ConnDirDown);
    addDirectionMarkers(markers, second, DirKind::Arrival, ConnDirDown);
    writeSvg(&router, &markers);

    expectRouteUsesSide(conn, first, DirKind::Departure, ConnDirDown);
    expectRouteUsesSide(conn, second, DirKind::Arrival, ConnDirDown);
}

// Two connectors whose checkpoints both lie on the bottom line of the scene
// and depart downwards share the room below it: both routes turn there, on
// lines of their own, so that their horizontal segments below the scene
// don't overlap.
TEST(CheckpointRoomBeyondScene, TwoConnectorsShareTheRoom) {
    Router router(OrthogonalRouting);
    const Point cpA(200, 200);
    const Point cpB(210, 200);
    ConnRef *a = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(400, 0)));
    a->setRoutingCheckpoints({ Checkpoint(cpA, ConnDirAll, ConnDirDown) });
    ConnRef *b = new ConnRef(&router, ConnEnd(Point(0, 10)),
            ConnEnd(Point(400, 10)));
    b->setRoutingCheckpoints({ Checkpoint(cpB, ConnDirAll, ConnDirDown) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, cpA, DirKind::Departure, ConnDirDown);
    addDirectionMarkers(markers, cpB, DirKind::Departure, ConnDirDown);
    writeSvg(&router, &markers);

    expectRouteUsesSide(a, cpA, DirKind::Departure, ConnDirDown);
    expectRouteUsesSide(b, cpB, DirKind::Departure, ConnDirDown);
    EXPECT_EQ(innerSegmentOverlaps({ a, b }), "")
            << routeToString(a->displayRoute()) << "\n"
            << routeToString(b->displayRoute());
}

// The route turns idealNudgingDistance beyond the checkpoint, or 1 beyond it
// when the spacing is 0.
class CheckpointRoomBeyondSceneSpacing : public ::testing::TestWithParam<double> {
};

TEST_P(CheckpointRoomBeyondSceneSpacing, RouteTurnsAtTheSpacing) {
    const double spacing = GetParam();
    Router router(OrthogonalRouting);
    router.setRoutingParameter(idealNudgingDistance, spacing);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(400, 0)));
    conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirAll, ConnDirDown) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, DirKind::Departure, ConnDirDown);
    writeSvg(&router, &markers);

    expectRouteUsesSide(conn, kCheckpoint, DirKind::Departure, ConnDirDown);
    Point after;
    ASSERT_TRUE(routePointAfter(conn->displayRoute(), kCheckpoint, after));
    EXPECT_EQ(after, Point(kCheckpoint.x, kCheckpoint.y + ((spacing > 0) ? spacing : 1)))
            << routeToString(conn->displayRoute());
}

INSTANTIATE_TEST_SUITE_P(Spacings, CheckpointRoomBeyondSceneSpacing,
        ::testing::Values(10.0, 0.0),
        [](const ::testing::TestParamInfo<double>& info) {
            return "Spacing" + std::to_string((int) info.param);
        });

// Other orthogonal routes are searched on the same graph, so they can use
// the room added for a checkpoint where it gives them a cheaper route (see
// CheckpointRoomBeyondSceneCrossingPenalty below, and
// ClusterWithoutCornerShapes.RoomBeyondACheckpointGivesAWayAround in
// clusterCrossing.cpp). Where it doesn't, they stay as they are: a
// connector from a pin that faces the bottom of the scene, and one that goes
// around a shape on the bottom line, which can go above or below it at equal
// cost. The scene is routed with the third connector's checkpoint departing
// downwards and with ConnDirAll; the third connector is orthogonal, which
// adds the room, or polyline, which doesn't.
class CheckpointRoomBeyondSceneOtherRoutes
        : public ::testing::TestWithParam<ConnType> {
};

TEST_P(CheckpointRoomBeyondSceneOtherRoutes, StayTheSame) {
    const ConnType type = GetParam();
    std::vector<Polygon> routes[2];
    for (int needsRoom = 0; needsRoom < 2; ++needsRoom)
    {
        Router router(OrthogonalRouting | PolyLineRouting);
        Rectangle middle(Point(150, 100), Point(250, 200));
        new ShapeRef(&router, middle);
        Rectangle withPin(Point(300, 160), Point(340, 200));
        ShapeRef *pinShape = new ShapeRef(&router, withPin);
        new ShapeConnectionPin(pinShape, 1, 0.5, 1.0, true, 0.0, ConnDirDown);
        ConnRef *fromPin = new ConnRef(&router, ConnEnd(pinShape, 1),
                ConnEnd(Point(500, 50)));
        ConnRef *around = new ConnRef(&router, ConnEnd(Point(0, 150)),
                ConnEnd(Point(500, 150)));
        // Connectors are polyline by default in a router that allows both.
        fromPin->setRoutingType(ConnType_Orthogonal);
        around->setRoutingType(ConnType_Orthogonal);
        ConnRef *withCheckpoint = new ConnRef(&router, ConnEnd(Point(600, 0)),
                ConnEnd(Point(700, 0)));
        withCheckpoint->setRoutingType(type);
        withCheckpoint->setRoutingCheckpoints({ Checkpoint(Point(650, 200),
                ConnDirAll, needsRoom ? ConnDirDown : ConnDirAll) });
        router.processTransaction();
        writeSvg(&router, nullptr, needsRoom ? "-room" : "-noRoom");
        routes[needsRoom] = { fromPin->displayRoute(), around->displayRoute() };
    }
    for (size_t i = 0; i < routes[0].size(); ++i)
    {
        EXPECT_EQ(routeToString(routes[1][i]), routeToString(routes[0][i]))
                << "route " << i;
    }
}

INSTANTIATE_TEST_SUITE_P(Types, CheckpointRoomBeyondSceneOtherRoutes,
        ::testing::Values(ConnType_Orthogonal, ConnType_PolyLine),
        [](const ::testing::TestParamInfo<ConnType>& info) {
            return std::string((info.param == ConnType_Orthogonal) ?
                    "Orthogonal" : "PolyLine");
        });

// With crossingPenalty set, a route that runs along the scene's top line to
// avoid crossing a connector moves onto the room added above that line when
// the connector's checkpoint must be left upwards: the connector now leaves
// the scene through the top line. Without the penalty the route crosses the
// connector inside the scene and doesn't use the room. One router is edited
// over two transactions: the checkpoint's departure changes from ConnDirAll,
// which needs no room, to ConnDirUp, which adds a line at
// y = -idealNudgingDistance. The test checks the raw route (route()):
// nudging moves the displayed one off the top line in both steps.
class CheckpointRoomBeyondSceneCrossingPenalty
        : public ::testing::TestWithParam<double> {
};

TEST_P(CheckpointRoomBeyondSceneCrossingPenalty, OtherRouteAlongTheTopLine) {
    const double penalty = GetParam();
    Router router(OrthogonalRouting);
    router.setRoutingParameter(crossingPenalty, penalty);
    const double room = router.routingParameter(idealNudgingDistance);
    ConnRef *other = new ConnRef(&router, ConnEnd(Point(400, 100)),
            ConnEnd(Point(0, 60)));
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(250, 200)),
            ConnEnd(Point(50, 0)));
    const Point cp(200, 0);
    conn->setRoutingCheckpoints({ Checkpoint(cp, ConnDirAll, ConnDirAll) });
    router.processTransaction();
    writeSvg(&router, nullptr, "-1");

    auto minY = [](const Polygon& route) {
        double y = route.ps[0].y;
        for (size_t i = 1; i < route.size(); ++i)
        {
            y = std::min(y, route.ps[i].y);
        }
        return y;
    };
    // With the penalty, the route goes along the top line, around the
    // connector's end; without it, it crosses the connector.
    EXPECT_EQ(minY(other->route()), (penalty > 0) ? 0 : 60)
            << routeToString(other->route());

    conn->setRoutingCheckpoints({ Checkpoint(cp, ConnDirAll, ConnDirUp) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, cp, DirKind::Departure, ConnDirUp);
    writeSvg(&router, &markers, "-2");

    expectRouteUsesSide(conn, cp, DirKind::Departure, ConnDirUp);
    EXPECT_EQ(minY(other->route()), (penalty > 0) ? -room : 60)
            << routeToString(other->route());
}

INSTANTIATE_TEST_SUITE_P(Penalties, CheckpointRoomBeyondSceneCrossingPenalty,
        ::testing::Values(0.0, 200.0),
        [](const ::testing::TestParamInfo<double>& info) {
            return "CrossingPenalty" + std::to_string((int) info.param);
        });

// The room is added only for a checkpoint that needs it, so the
// visibility graph of other scenes stays within the scene: lines beyond it
// would change results elsewhere (another tree for a hyperedge, a way around
// a cluster). The checkpoint lies on the bottom line of the scene and its
// direction points into the scene, or it has a shape beyond it, or it
// belongs to a polyline connector, which doesn't use the orthogonal graph.
enum class NotNeeded { PointsIntoScene, ShapeBeyond, PolyLineConnector };

class CheckpointRoomBeyondSceneNotNeeded
        : public ::testing::TestWithParam<NotNeeded> {
};

TEST_P(CheckpointRoomBeyondSceneNotNeeded, GraphStaysWithinTheScene) {
    const NotNeeded kind = GetParam();
    Router router(OrthogonalRouting | PolyLineRouting);
    Box scene;
    scene.min = Point(0, 0);
    scene.max = Point(400, 200);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(400, 0)));
    conn->setRoutingType(ConnType_Orthogonal);
    switch (kind)
    {
        case NotNeeded::PointsIntoScene:
            conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirUp,
                    ConnDirUp) });
            break;
        case NotNeeded::ShapeBeyond:
        {
            Rectangle beyond(Point(190, 290), Point(210, 310));
            new ShapeRef(&router, beyond);
            scene.max.y = 310;
            conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirDown,
                    ConnDirDown) });
            break;
        }
        case NotNeeded::PolyLineConnector:
            conn->setRoutingType(ConnType_PolyLine);
            conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirDown,
                    ConnDirDown) });
            break;
    }
    router.processTransaction();
    writeSvg(&router);

    for (VertInf *vertex = router.vertices.connsBegin();
            vertex != router.vertices.end(); vertex = vertex->lstNext)
    {
        const Point& p = vertex->point;
        EXPECT_TRUE((p.x >= scene.min.x) && (p.x <= scene.max.x) &&
                (p.y >= scene.min.y) && (p.y <= scene.max.y))
                << "vertex at (" << p.x << ", " << p.y << ")";
    }
}

INSTANTIATE_TEST_SUITE_P(Checkpoints, CheckpointRoomBeyondSceneNotNeeded,
        ::testing::Values(NotNeeded::PointsIntoScene, NotNeeded::ShapeBeyond,
                NotNeeded::PolyLineConnector),
        [](const ::testing::TestParamInfo<NotNeeded>& info) {
            switch (info.param)
            {
                case NotNeeded::PointsIntoScene: return std::string("PointsIntoScene");
                case NotNeeded::ShapeBeyond: return std::string("ShapeBeyond");
                default: return std::string("PolyLineConnector");
            }
        });

// One router edited over several transactions, as an editor does: a shape
// is added beyond the checkpoint, moved to where it no longer lies beyond
// it, and deleted. The route leaves downwards after each.
TEST(CheckpointRoomBeyondScene, EditedRouter) {
    Router router(OrthogonalRouting);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(400, 0)));
    conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirAll, ConnDirDown) });
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, DirKind::Departure, ConnDirDown);
    auto check = [&](const std::string& step) {
        router.processTransaction();
        writeSvg(&router, &markers, step);
        SCOPED_TRACE("step " + step);
        expectRouteUsesSide(conn, kCheckpoint, DirKind::Departure, ConnDirDown);
    };
    check("-1");

    Rectangle beyond(Point(190, 290), Point(210, 310));
    ShapeRef *shape = new ShapeRef(&router, beyond);
    check("-2");

    Rectangle aside(Point(500, 0), Point(520, 20));
    router.moveShape(shape, aside);
    check("-3");

    router.deleteShape(shape);
    check("-4");
}
