#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <ostream>
#include <sstream>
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

// Adds to `markers` the arrows of addCheckpointDirectionMarkers() for the
// `kind` direction `dirs` of the checkpoint `cp`.
void addDirectionMarkers(LineReps& markers, const Point& cp, DirKind kind,
        ConnDirFlags dirs)
{
    addCheckpointDirectionMarkers(markers, cp,
            (kind == DirKind::Arrival) ? dirs : ConnDirNone,
            (kind == DirKind::Departure) ? dirs : ConnDirNone);
}

// What to check in the SVG of a connector from `src` to `dst` whose
// checkpoint has the `kind` direction restricted to `dirs`, drawn by
// addDirectionMarkers().
std::string checkpointNote(DirKind kind, ConnDirFlags dirs, const Point& src,
        const Point& dst)
{
    const bool oneSide = (dirs == ConnDirUp) || (dirs == ConnDirDown) ||
            (dirs == ConnDirLeft) || (dirs == ConnDirRight);
    return std::string("Expected: the route ") +
            (kind == DirKind::Arrival ? "enters" : "leaves") +
            " the checkpoint (red circle) along " +
            (oneSide ? "the red arrow" : "one of the red arrows") + ".\n"
            "The route runs from " + pointToString(src) + " to " +
            pointToString(dst) + ".";
}

// Writes the diagram of `router`, with `note`, `markers` and `labels`, to an
// SVG file
// named after the running test: its full gtest name with each '/' replaced by '_', e.g.
// CheckpointDirectionsTests_CheckpointDirections_RouteUsesRequestedSideOfCheckpoint_ArrivalUp_src0x0_dst400x400.
// The full name keeps the instantiation prefix and the parameter name, so
// every case gets its own file and the file name is what --gtest_filter
// matches. A '/' left in it would put the file in a directory that doesn't
// exist. The rest of the test names in this file are letters, digits and '_'.
// A test that writes several diagrams gives each a `suffix` ("-1", "-2", ...).
void writeSvg(Router *router, const std::string& note,
        LineReps *markers = nullptr, const std::string& suffix = "",
        const std::vector<SvgLabel>& labels = {})
{
    const ::testing::TestInfo *info =
            ::testing::UnitTest::GetInstance()->current_test_info();
    std::string name = std::string(info->test_suite_name()) + "_" + info->name()
            + suffix;
    std::replace(name.begin(), name.end(), '/', '_');
    writeDiagramSvg(router, IMAGE_OUTPUT_PATH "output/" + name, note, labels,
            markers);
}

// `value` for a note, with the fewest significant digits from 6 on that read
// back as the same double, e.g. "4", "0.001", "2e-06" or "1e+11".
std::string noteNumber(double value)
{
    // From 6 significant digits on, as the stream's default, so that 400
    // isn't written "4e+02"; 17 always read back as the same double.
    // strtod(), unlike stod(), doesn't throw when the text of a value near
    // the limits of double reads back out of range.
    std::string text;
    for (int precision = 6; precision <= 17; ++precision)
    {
        std::ostringstream out;
        out.precision(precision);
        out << value;
        text = out.str();
        if (std::strtod(text.c_str(), nullptr) == value)
        {
            break;
        }
    }
    return text;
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
    writeSvg(router.get(), checkpointNote(p.kind, p.dir, p.src, p.dst), &markers);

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
    writeSvg(router.get(), "Expected: the route enters the checkpoint (red "
            "circle) along the red arrow that points into it, and leaves "
            "along the one that points out.\nThe route runs from " +
            pointToString(p.src) + " to " + pointToString(p.dst) + ".",
            &markers);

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
    writeSvg(router.get(), checkpointNote(p.kind, p.dir, p.src, p.dst), &markers);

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
    writeSvg(router.get(), "Expected: the route leaves the shape's centre "
            "pin, which is visible only Up, upwards (towards smaller y).");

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
    writeSvg(router.get(), checkpointNote(p.kind, p.dir, src, dst), &markers);

    expectValidRoute(conn);
    expectNeighbourOnSide(conn->displayRoute(), kCheckpoint, p.kind, p.dir);
}

INSTANTIATE_TEST_SUITE_P(ShapeBeyond, CheckpointDirectionBeyondOutermostPoint,
        ::testing::ValuesIn(beyondCases(true)), beyondName);

// With nothing beyond the checkpoint, the route still leaves or arrives on
// the requested side, with a valid route: the router adds the room to turn
// beyond the checkpoint. Reproduces
// https://github.com/Aksem/adaptagrams/issues/75, where every case failed.
INSTANTIATE_TEST_SUITE_P(NothingBeyond, CheckpointDirectionBeyondOutermostPoint,
        ::testing::ValuesIn(beyondCases(false)), beyondName);

// ---- Room beyond the scene ---------------------------------------------------
// With nothing beyond a checkpoint on a side its route may use, the router
// adds a line beyond the scene on that side, at idealNudgingDistance from the
// scene's outermost line, or 1 from it when that is too small
// (https://github.com/Aksem/adaptagrams/issues/75). These tests vary what the
// NothingBeyond cases keep fixed: both kinds of direction on one checkpoint,
// a direction set that also points into the scene, ties on the outermost
// line, several checkpoints and connectors, the spacing, other connectors in
// the scene, fixed routes, and edits over transactions.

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
    writeSvg(&router, "Expected: the route enters the checkpoint (red "
            "circle) from the left and leaves it downwards, along the red "
            "arrows.", &markers);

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
    const Point src(0, 200);
    const Point dst(400, 200);
    ConnRef *conn = new ConnRef(&router, ConnEnd(src), ConnEnd(dst));
    conn->setRoutingCheckpoints({ checkpointWith(kCheckpoint, kind, ConnDirDown) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, kind, ConnDirDown);
    writeSvg(&router, checkpointNote(kind, ConnDirDown, src, dst), &markers);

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
    writeSvg(&router, "Expected: the route leaves the left checkpoint (red "
            "circle) downwards and enters the right one from below, along "
            "the red arrows.", &markers);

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
    writeSvg(&router, "Expected: both routes leave their checkpoint (red "
            "circles) downwards, along the red arrows, and no segment of one "
            "lies on top of a segment of the other, but for their first and "
            "last segments.", &markers);

    expectRouteUsesSide(a, cpA, DirKind::Departure, ConnDirDown);
    expectRouteUsesSide(b, cpB, DirKind::Departure, ConnDirDown);
    EXPECT_EQ(innerSegmentOverlaps({ a, b }), "")
            << routeToString(a->displayRoute()) << "\n"
            << routeToString(b->displayRoute());
}

// The route turns idealNudgingDistance beyond the checkpoint, or 1 beyond it
// when that spacing is 0 or puts the turn no more than 1e-6 from the
// checkpoint's line (the tolerance of VertInf::directionFrom()): a spacing of
// 1e-6 from a line at 0, or a larger one lost to rounding at large
// coordinates (2e-6 beside 1e11). Just above the tolerance, the spacing is
// kept. The scene lies at `offset` from the origin. The test reads the point
// after the checkpoint on the raw route, where the checkpoint is a vertex,
// and compares it exactly, which also says that the route leaves downwards:
// the helpers' tolerance of 0.001 can't tell a turn 2e-6 below from none.
// Where the turn lies further than that, the displayed route, which nudging
// can move, must leave downwards too.
struct SpacingCase
{
    const char *name;
    double spacing;
    double offset;
    double turn;  // Expected distance of the turn below the checkpoint.
};

class CheckpointRoomBeyondSceneSpacing
        : public ::testing::TestWithParam<SpacingCase> {
};

TEST_P(CheckpointRoomBeyondSceneSpacing, RouteTurnsAtTheSpacing) {
    const SpacingCase& c = GetParam();
    Router router(OrthogonalRouting);
    router.setRoutingParameter(idealNudgingDistance, c.spacing);
    const Point origin(c.offset, c.offset);
    const Point cp = origin + kCheckpoint;
    ConnRef *conn = new ConnRef(&router, ConnEnd(origin),
            ConnEnd(origin + Point(400, 0)));
    conn->setRoutingCheckpoints({ Checkpoint(cp, ConnDirAll, ConnDirDown) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, cp, DirKind::Departure, ConnDirDown);
    const std::string turn = "straight down and turns " +
            noteNumber(c.turn) + " below it";
    // The SVG gives coordinates 6 significant digits, so at 1e11 the whole
    // scene, note included, would lie on one point: that case writes none.
    if (std::fabs(c.offset) < 1e6)
    {
        writeSvg(&router, "idealNudgingDistance: " + noteNumber(c.spacing) +
                ".\nExpected: " + ((c.turn > 0.01) ?
                        "the route leaves the checkpoint (red circle) "
                        "downwards, along the red arrow; before nudging, it "
                        "leaves " + turn + "." :
                        "before nudging, the route leaves the checkpoint (red "
                        "circle) " + turn + ", too close to show in the "
                        "picture."), &markers);
    }

    expectValidRoute(conn);
    const Polygon& route = conn->route();
    size_t i = 0;
    while ((i + 1 < route.size()) && !(route.ps[i] == cp))
    {
        ++i;
    }
    ASSERT_LT(i + 1, route.size()) << "checkpoint not a vertex of the route";
    EXPECT_EQ(route.ps[i + 1].x, cp.x);
    EXPECT_EQ(route.ps[i + 1].y, cp.y + c.turn);
    if (c.turn > 0.01)
    {
        expectRouteUsesSide(conn, cp, DirKind::Departure, ConnDirDown);
    }
}

INSTANTIATE_TEST_SUITE_P(Spacings, CheckpointRoomBeyondSceneSpacing,
        ::testing::Values(SpacingCase{ "Spacing10", 10, 0, 10 },
                SpacingCase{ "SpacingThousandth", 0.001, 0, 0.001 },
                SpacingCase{ "SpacingAboveTolerance", 2e-6, -200, 2e-6 },
                SpacingCase{ "Spacing0", 0, 0, 1 },
                SpacingCase{ "SpacingAtTolerance", 1e-6, -200, 1 },
                SpacingCase{ "SpacingLostToRounding", 2e-6, 1e11, 1 }),
        [](const ::testing::TestParamInfo<SpacingCase>& info) {
            return std::string(info.param.name);
        });

// A checkpoint on the bottom line of the scene that may be left upwards or
// downwards: the route may use the room below the scene, so the router adds
// it, and the route takes it, because going up to the shape's bottom line
// and back is longer. Left upwards only, the route is longer.
TEST(CheckpointRoomBeyondScene, EitherSideTakesTheShorterWay) {
    Router router(OrthogonalRouting);
    Rectangle above(Point(150, 100), Point(250, 150));
    new ShapeRef(&router, above);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 200)),
            ConnEnd(Point(400, 200)));
    auto length = [](const Polygon& route) {
        double sum = 0;
        for (size_t i = 1; i < route.size(); ++i)
        {
            sum += std::fabs(route.ps[i].x - route.ps[i - 1].x) +
                    std::fabs(route.ps[i].y - route.ps[i - 1].y);
        }
        return sum;
    };

    conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirAll,
            ConnDirUp | ConnDirDown) });
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, DirKind::Departure,
            ConnDirUp | ConnDirDown);
    writeSvg(&router, "Expected: of the two red arrows, the route leaves "
            "the checkpoint (red circle) downwards, and turns " +
            noteNumber(router.routingParameter(idealNudgingDistance)) +
            " below it. It is shorter than in -2, where it must leave "
            "upwards.", &markers, "-1");
    expectRouteUsesSide(conn, kCheckpoint, DirKind::Departure, ConnDirDown);
    Point after;
    ASSERT_TRUE(routePointAfter(conn->displayRoute(), kCheckpoint, after));
    EXPECT_EQ(after, Point(kCheckpoint.x, kCheckpoint.y +
            router.routingParameter(idealNudgingDistance)))
            << routeToString(conn->displayRoute());
    const double eitherLength = length(conn->displayRoute());

    conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirAll,
            ConnDirUp) });
    router.processTransaction();
    LineReps upMarkers;
    addDirectionMarkers(upMarkers, kCheckpoint, DirKind::Departure, ConnDirUp);
    writeSvg(&router, "Expected: the route leaves the checkpoint (red circle) "
            "upwards, along the red arrow, and is longer than in -1, where it "
            "may also leave downwards.", &upMarkers, "-2");
    expectRouteUsesSide(conn, kCheckpoint, DirKind::Departure, ConnDirUp);
    EXPECT_LT(eitherLength, length(conn->displayRoute()))
            << routeToString(conn->displayRoute());
}

// Other orthogonal routes are searched on the same graph, so they can use
// the room added for a checkpoint where it gives them a cheaper route (see
// CheckpointRoomBeyondSceneCrossingPenalty below, and
// ClusterWithoutCornerShapes.RoomBeyondACheckpointGivesAWayAround in
// clusterCrossing.cpp). Where it doesn't, they stay as they are: a
// connector from a pin that faces the bottom of the scene, and one that goes
// around a shape on the bottom line, which can go above or below it at equal
// cost. The scene is routed with the third connector's checkpoint departing
// in any direction (diagram -1) and downwards (-2); the third connector is
// orthogonal, which adds the room in -2, or polyline, which doesn't.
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
        const bool checked = needsRoom && (type == ConnType_Orthogonal);
        LineReps markers;
        if (checked)
        {
            addDirectionMarkers(markers, Point(650, 200), DirKind::Departure,
                    ConnDirDown);
        }
        std::string note = needsRoom ?
                "withCheckpoint must leave its checkpoint (red circle) "
                "downwards.\nExpected: the routes of fromPin and around are "
                "the same as in -1, where it may leave in any direction." :
                "withCheckpoint may leave its checkpoint (red circle) in any "
                "direction.\nExpected: the routes of fromPin and around are "
                "the same as in -2, where it must leave downwards.";
        if (checked)
        {
            note += " withCheckpoint leaves it along the red arrow.";
        }
        else if (needsRoom)
        {
            note += " withCheckpoint is a polyline connector, which can't "
                    "leave a checkpoint towards a side with nothing beyond "
                    "it yet (#129): its route isn't checked.";
        }
        writeSvg(&router, note, &markers, needsRoom ? "-2" : "-1",
                { { Point(500, 50), "fromPin" }, { Point(0, 150), "around" },
                  { Point(600, 0), "withCheckpoint" } });
        if (checked)
        {
            // The room exists: the checkpoint is left downwards.
            expectRouteUsesSide(withCheckpoint, Point(650, 200),
                    DirKind::Departure, ConnDirDown);
        }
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
    const std::vector<SvgLabel> labels = { { Point(400, 100), "other" },
            { Point(250, 200), "conn" } };
    // The test checks the route before nudging, which the picture doesn't
    // show.
    const std::string unnudged = "before nudging (the picture shows it "
            "after nudging, a little higher)";
    writeSvg(&router, "crossingPenalty: " + noteNumber(penalty) +
            ".\nExpected: the highest point of other is at y = " +
            ((penalty > 0) ? "0, the scene's top line, " + unnudged :
                    std::string("60")) + ".", nullptr, "-1", labels);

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
    writeSvg(&router, "crossingPenalty: " + noteNumber(penalty) +
            ".\nExpected: conn leaves the checkpoint (red circle) upwards, "
            "along the red arrow, and the highest point of other is at y = " +
            ((penalty > 0) ? noteNumber(-room) + ", on the line added "
                    "above the scene, " + unnudged : std::string("60")) + ".",
            &markers, "-2", labels);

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
// belongs to a polyline connector, which doesn't use the orthogonal graph,
// or to a connector with a fixed route, which isn't routed.
enum class NotNeeded { PointsIntoScene, ShapeBeyond, PolyLineConnector, FixedRoute };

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
        case NotNeeded::FixedRoute:
        {
            conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirDown,
                    ConnDirDown) });
            PolyLine fixed;
            fixed.ps = { Point(0, 0), Point(0, 200), Point(400, 200),
                    Point(400, 0) };
            conn->setFixedRoute(fixed);
            break;
        }
    }
    router.processTransaction();
    std::string route;
    switch (kind)
    {
        case NotNeeded::PointsIntoScene:
        case NotNeeded::ShapeBeyond:
            // An orthogonal route can't do that without turning back on
            // itself.
            route = "The checkpoint (red circle) is entered from and left "
                    "towards one side, which the router finds no route for: "
                    "the diagonal is the fallback of #100. ";
            break;
        case NotNeeded::PolyLineConnector:
            route = "The connector is polyline, which can't use a checkpoint "
                    "direction towards a side with nothing beyond it yet "
                    "(#129): the route leaves out the checkpoint (red "
                    "circle). ";
            break;
        case NotNeeded::FixedRoute:
            route = "The connector has a fixed route. ";
            break;
    }
    writeSvg(&router, route + "The route isn't checked.\nExpected: no "
            "vertex of the visibility graph lies outside the scene, x 0 to " +
            noteNumber(scene.max.x) + " and y 0 to " +
            noteNumber(scene.max.y) + ". The picture doesn't show the graph: "
            "the test checks it.");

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
                NotNeeded::PolyLineConnector, NotNeeded::FixedRoute),
        [](const ::testing::TestParamInfo<NotNeeded>& info) {
            switch (info.param)
            {
                case NotNeeded::PointsIntoScene: return std::string("PointsIntoScene");
                case NotNeeded::ShapeBeyond: return std::string("ShapeBeyond");
                case NotNeeded::PolyLineConnector: return std::string("PolyLineConnector");
                default: return std::string("FixedRoute");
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
    auto check = [&](const std::string& step, const std::string& scene) {
        router.processTransaction();
        writeSvg(&router, scene + "\nExpected: the route leaves the "
                "checkpoint (red circle) downwards, along the red arrow.",
                &markers, step);
        SCOPED_TRACE("step " + step);
        expectRouteUsesSide(conn, kCheckpoint, DirKind::Departure, ConnDirDown);
    };
    check("-1", "No shape.");

    Rectangle beyond(Point(190, 290), Point(210, 310));
    ShapeRef *shape = new ShapeRef(&router, beyond);
    check("-2", "A shape added below the checkpoint.");

    Rectangle aside(Point(500, 0), Point(520, 20));
    router.moveShape(shape, aside);
    check("-3", "The shape moved to (500, 0), where nothing lies below the "
            "checkpoint.");

    router.deleteShape(shape);
    check("-4", "The shape deleted.");
}

// One router over two transactions: the checkpoint's connector has a fixed
// route, so the graph stays within the scene; then the fixed route is
// cleared, and the connector is routed again and leaves the checkpoint
// downwards, through the room the next graph adds.
TEST(CheckpointRoomBeyondScene, FixedRouteCleared) {
    Router router(OrthogonalRouting);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(400, 0)));
    conn->setRoutingCheckpoints({ Checkpoint(kCheckpoint, ConnDirAll,
            ConnDirDown) });
    PolyLine fixed;
    fixed.ps = { Point(0, 0), Point(0, 200), Point(400, 200), Point(400, 0) };
    conn->setFixedRoute(fixed);
    router.processTransaction();
    writeSvg(&router, "The connector has a fixed route.\nExpected: no "
            "vertex of the visibility graph lies outside the scene, x 0 to "
            "400 and y 0 to 200. The picture doesn't show the graph: the "
            "test checks it.", nullptr, "-1");
    for (VertInf *vertex = router.vertices.connsBegin();
            vertex != router.vertices.end(); vertex = vertex->lstNext)
    {
        const Point& p = vertex->point;
        EXPECT_TRUE((p.x >= 0) && (p.x <= 400) && (p.y >= 0) && (p.y <= 200))
                << "vertex at (" << p.x << ", " << p.y << ")";
    }

    conn->clearFixedRoute();
    router.processTransaction();
    LineReps markers;
    addDirectionMarkers(markers, kCheckpoint, DirKind::Departure, ConnDirDown);
    writeSvg(&router, "The fixed route cleared.\nExpected: the route leaves "
            "the checkpoint (red circle) downwards, along the red arrow.",
            &markers, "-2");
    expectRouteUsesSide(conn, kCheckpoint, DirKind::Departure, ConnDirDown);
}

// With idealNudgingDistance 0, the line beyond the scene lies 1 beyond it.
// From 2^53 (about 9e15) on, 1 can be lost to rounding, and at 1e17 it is,
// so no line can be added: there is none, the graph is the one the scene
// gets without restricted directions, and routing it doesn't fail an
// assertion in Debug builds (a line at the scene's outermost position would
// sort equal to the one already there). The connector has a
// checkpoint at the top left corner, entered from the left and left
// upwards, and one at the bottom right corner, entered from the right and
// left downwards: one for each side of the scene.
TEST(CheckpointRoomBeyondScene, NoRoomBeyondDoublePrecision) {
    const double o = 1e17;
    auto graphSize = [&](bool restricted) {
        Router router(OrthogonalRouting);
        router.setRoutingParameter(idealNudgingDistance, 0);
        ConnRef *conn = new ConnRef(&router, ConnEnd(Point(o + 100, o + 100)),
                ConnEnd(Point(o + 300, o + 100)));
        conn->setRoutingCheckpoints({
                Checkpoint(Point(o, o), restricted ? ConnDirLeft : ConnDirAll,
                        restricted ? ConnDirUp : ConnDirAll),
                Checkpoint(Point(o + 400, o + 200),
                        restricted ? ConnDirRight : ConnDirAll,
                        restricted ? ConnDirDown : ConnDirAll) });
        router.processTransaction();
        int vertices = 0;
        for (VertInf *v = router.vertices.connsBegin();
                v != router.vertices.end(); v = v->lstNext)
        {
            ++vertices;
        }
        return std::make_pair(vertices, router.visOrthogGraph.size());
    };
    EXPECT_EQ(graphSize(true), graphSize(false));
}
