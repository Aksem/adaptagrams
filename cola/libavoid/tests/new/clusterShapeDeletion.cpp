#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * A cluster whose points refer to a shape or a junction that the router then
 * frees: the cluster drops those points, and a cluster left with fewer than
 * 3 points is emptied (see ClusterRef's constructor in viscluster.h).
 * https://github.com/Aksem/adaptagrams/issues/134
 *
 * Each test that drops points checks the cluster's size before anything
 * reads its points, so that a cluster that kept the points fails there,
 * before routing reads freed memory, in builds without sanitizers too.
 */

using namespace Avoid;

namespace {

// Clustered routing on, with clusterCrossingPenalty and transactions as the
// Router constructor sets them by default, so that the tests don't depend
// on those defaults.
void useClusters(Router& router)
{
    router.ClusteredRouting = true;
    router.setRoutingParameter(clusterCrossingPenalty, 4000);
    router.setTransactionUse(true);
}

// The obstacle's own polygon, each point referring to the obstacle (id and
// vn set), so that a cluster made from it reads the points from it.
Polygon referencingPoly(const Obstacle *obstacle)
{
    Polygon p = obstacle->polygon();
    for (size_t i = 0; i < p.size(); ++i)
    {
        p.ps[i].id = obstacle->id();
        p.ps[i].vn = (unsigned short) i;
    }
    return p;
}

Polygon clusterPoints(const ClusterRef *cluster)
{
    return Polygon(cluster->polygon());
}

}  // namespace

// A caller can refer to a shape without setting ids: the bend points of a
// polyline route around a shape carry the shape's id and vertex number. The
// cluster takes two such points and one point of its own (#134's scene); the
// other tests set ids with referencingPoly(). The shape is deleted with the connector, so that nothing reads the cluster in
// that transaction. The cluster drops the bend points; the one point left
// is too few, so the polygon and the rectangular boundary are emptied, and
// the next connector gets a valid route. Reproduces #134: a cluster that
// kept the bend points would make routing the next connector read the freed
// shape (heap-use-after-free in cost()).
TEST(ClusterShapeDeletion, RouteBendPoints) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 150)),
            ConnEnd(Point(250, 150)));
    router.processTransaction();

    Polygon route = conn->displayRoute();
    Polygon cp;
    for (size_t i = 0; i < route.size(); ++i)
    {
        if (route.ps[i].id == shape->id())
        {
            cp.ps.push_back(route.ps[i]);
        }
    }
    ASSERT_EQ(cp.size(), 2u) << routeToString(route);
    cp.ps.push_back(Point(150, 300));
    ClusterRef *cluster = new ClusterRef(&router, cp);
    ASSERT_EQ(cluster->polygon().size(), 3u);

    router.deleteConnector(conn);
    router.deleteShape(shape);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 0u);
    EXPECT_TRUE(cluster->rectangularPolygon().empty());

    ConnRef *other = new ConnRef(&router, ConnEnd(Point(50, 50)),
            ConnEnd(Point(250, 50)));
    router.processTransaction();
    EXPECT_TRUE(other->hasValidRoute());
}


// ===== A cluster left with fewer than 3 points =====
//
// The cluster is the polygon of shape s, each point referring to s, and
// 0, 1 or 2 points of its own: (120, 300), then (280, 400). s is deleted.
// The cluster, left with fewer than 3 points, must have an empty polygon and
// an empty rectangular boundary, and the connector from (50, 350) to
// (350, 350), which crosses the box (120, 300)-(280, 400), must route
// straight, polyline and orthogonal alike.
//
// Small shapes sit at the four corners of that box. They give orthogonal
// routing lines along its sides, so that a connector that still avoided the
// box would go around it: with 2 points left and their box kept as the
// rectangular boundary, the orthogonal connector runs along y = 400.
// Without them, its route would be straight either way.
//
// Keeping the points left, with their bounding box as the rectangular
// boundary, fails the case of 0 points left on the boundary, and the others
// on the size.

struct FewPointsCase
{
    size_t kept;
    ConnType type;
};

std::string fewPointsName(const FewPointsCase& c)
{
    return std::to_string(c.kept) + "Left" + connTypeName(c.type);
}

class ClusterShapeDeletionFewPoints :
        public ::testing::TestWithParam<FewPointsCase> {
};

TEST_P(ClusterShapeDeletionFewPoints, ClusterIsEmptied) {
    const FewPointsCase& param = GetParam();
    Router router(PolyLineRouting | OrthogonalRouting);
    useClusters(router);
    ShapeRef *s = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    const Point corners[] = { Point(120, 300), Point(270, 300),
            Point(120, 390), Point(270, 390) };
    for (const Point& c : corners)
    {
        new ShapeRef(&router, Rectangle(c, Point(c.x + 10, c.y + 10)));
    }
    router.processTransaction();

    const std::vector<Point> own = { Point(120, 300), Point(280, 400) };
    Polygon poly = referencingPoly(s);
    for (size_t i = 0; i < param.kept; ++i)
    {
        poly.ps.push_back(own[i]);
    }
    ClusterRef *cluster = new ClusterRef(&router, poly);
    ASSERT_EQ(cluster->polygon().size(), 4 + param.kept);

    router.deleteShape(s);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 0u);
    EXPECT_TRUE(cluster->rectangularPolygon().empty())
            << routeToString(cluster->rectangularPolygon());

    ConnRef *conn = new ConnRef(&router);
    conn->setRoutingType(param.type);
    conn->setEndpoints(ConnEnd(Point(50, 350)), ConnEnd(Point(350, 350)));
    router.processTransaction();
    std::vector<SvgLabel> labels = { { Point(150, 150), "s (deleted)" } };
    for (size_t i = 0; i < param.kept; ++i)
    {
        labels.push_back({ own[i], "own " + std::to_string(i + 1) });
    }
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/ClusterShapeDeletionFewPoints_ClusterIsEmptied_" +
            fewPointsName(param),
            "The cluster was s's polygon and the points labelled own. s "
            "was deleted.\nExpected: no cluster is drawn (it was emptied); "
            "the connector from (50, 350) to (350, 350) is straight.",
            labels);

    EXPECT_TRUE(conn->hasValidRoute());
    EXPECT_EQ(conn->displayRoute().size(), 2u)
            << routeToString(conn->displayRoute());
}

INSTANTIATE_TEST_SUITE_P(Cases, ClusterShapeDeletionFewPoints,
        ::testing::Values(
            FewPointsCase{ 0, ConnType_PolyLine },
            FewPointsCase{ 0, ConnType_Orthogonal },
            FewPointsCase{ 1, ConnType_PolyLine },
            FewPointsCase{ 1, ConnType_Orthogonal },
            FewPointsCase{ 2, ConnType_PolyLine },
            FewPointsCase{ 2, ConnType_Orthogonal }),
        [](const ::testing::TestParamInfo<FewPointsCase>& info) {
            return fewPointsName(info.param);
        });

// An emptied cluster isn't drawn by Router::outputInstanceToSVG(): a path
// with no points would be "Z" alone, which isn't valid SVG.
TEST(ClusterShapeDeletion, EmptiedClusterIsNotDrawn) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();
    ClusterRef *cluster = new ClusterRef(&router, referencingPoly(shape));
    router.deleteShape(shape);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 0u);

    const std::string path = ::testing::TempDir() +
            "ClusterShapeDeletion_EmptiedClusterIsNotDrawn";
    router.outputInstanceToSVG(path);
    std::ifstream file(path + ".svg");
    ASSERT_TRUE(file.good()) << path << ".svg";
    std::stringstream svg;
    svg << file.rdbuf();
    const std::string id = "id=\"cluster-" + std::to_string(cluster->id());
    EXPECT_EQ(svg.str().find(id), std::string::npos)
            << "the SVG draws the cluster: " << id;
    std::remove((path + ".svg").c_str());
}


// The cluster covers shapes s1 (100, 100)-(200, 200) and s2
// (300, 100)-(400, 200), with two points referring to s1, four referring to
// s2, and one point of its own, (350, 250). Before the deletion, a connector
// from (250, 50) to (250, 250) doesn't go through the gap between s1 and s2.
// When s1 is deleted, the cluster keeps the other five points in their
// order, its rectangular boundary becomes their box, (300, 100)-(400, 250),
// and a connector from (150, 50) to (150, 250), across s1's old place,
// routes straight.
//
// (350, 250) is a corner of the small shape s3, so that it is a visibility
// vertex: cost() asserts that each point of the polygon a polyline
// connector reads is one.
//
// Keeping the rectangular boundary of the whole cluster fails both cases on
// the boundary, and the orthogonal one on its route too: its connector goes
// around s1's old place. Moving the last point into the place of a dropped
// one fails both on the order.
class ClusterShapeDeletionShrinks :
        public ::testing::TestWithParam<ConnType> {
};

TEST_P(ClusterShapeDeletionShrinks, ToRemainingPoints) {
    const ConnType type = GetParam();
    const std::string path = IMAGE_OUTPUT_PATH
            "output/ClusterShapeDeletionShrinks_ToRemainingPoints_" +
            connTypeName(type);
    Router router(PolyLineRouting | OrthogonalRouting);
    useClusters(router);
    ShapeRef *s1 = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ShapeRef *s2 = new ShapeRef(&router,
            Rectangle(Point(300, 100), Point(400, 200)));
    ShapeRef *s3 = new ShapeRef(&router,
            Rectangle(Point(350, 250), Point(360, 260)));
    router.processTransaction();

    // Rectangle's points: 0 top right, 1 bottom right, 2 bottom left,
    // 3 top left.
    const Polygon a = referencingPoly(s1);
    const Polygon b = referencingPoly(s2);
    Polygon poly;
    poly.ps = { a.ps[3], b.ps[3], b.ps[0], b.ps[1], Point(350, 250),
            b.ps[2], a.ps[2] };
    ClusterRef *cluster = new ClusterRef(&router, poly);
    ASSERT_EQ(cluster->polygon().size(), 7u);

    ConnRef *between = new ConnRef(&router);
    between->setRoutingType(type);
    between->setEndpoints(ConnEnd(Point(250, 50)), ConnEnd(Point(250, 250)));
    router.processTransaction();
    const std::vector<SvgLabel> labels = { { s1, "s1" }, { s2, "s2" },
            { s3, "s3" } };
    writeDiagramSvg(&router, path + "-1", "Expected: the cluster (dashed) "
            "covers s1 and s2; the connector from (250, 50) to (250, 250) "
            "doesn't go through the gap between them at x = 250.", labels);
    Box gap;
    gap.min = Point(200, 100);
    gap.max = Point(300, 200);
    EXPECT_FALSE(routeEntersBox(between->displayRoute(), gap))
            << routeToString(between->displayRoute());
    router.deleteConnector(between);

    router.deleteShape(s1);
    router.processTransaction();
    Polygon expected;
    expected.ps = { Point(300, 100), Point(400, 100), Point(400, 200),
            Point(350, 250), Point(300, 200) };
    ASSERT_EQ(cluster->polygon().size(), expected.size());
    EXPECT_TRUE(routesEqual(clusterPoints(cluster), expected))
            << routeToString(clusterPoints(cluster));
    const Box box = cluster->rectangularPolygon().offsetBoundingBox(0);
    EXPECT_EQ(box.min, Point(300, 100));
    EXPECT_EQ(box.max, Point(400, 250));

    ConnRef *across = new ConnRef(&router);
    across->setRoutingType(type);
    across->setEndpoints(ConnEnd(Point(150, 50)), ConnEnd(Point(150, 250)));
    router.processTransaction();
    writeDiagramSvg(&router, path + "-2", "s1 was deleted.\nExpected: the "
            "cluster (dashed) covers only s2 and the corner of s3 at "
            "(350, 250); the connector from (150, 50) to (150, 250), across "
            "s1's old place, is straight.", { { s2, "s2" }, { s3, "s3" } });
    EXPECT_TRUE(across->hasValidRoute());
    EXPECT_EQ(across->displayRoute().size(), 2u)
            << routeToString(across->displayRoute());
}

INSTANTIATE_TEST_SUITE_P(Types, ClusterShapeDeletionShrinks,
        ::testing::Values(ConnType_PolyLine, ConnType_Orthogonal),
        [](const ::testing::TestParamInfo<ConnType>& info) {
            return connTypeName(info.param);
        });


// ===== Ways the router frees an obstacle a cluster refers to =====
//
// In each, the cluster is emptied, and a connector routed afterwards gets
// a valid route.

// A cluster that refers to a junction, and the junction is deleted.
TEST(ClusterShapeDeletion, JunctionDeleted) {
    Router router(PolyLineRouting);
    useClusters(router);
    JunctionRef *junction = new JunctionRef(&router, Point(150, 150));
    router.processTransaction();
    ClusterRef *cluster = new ClusterRef(&router, referencingPoly(junction));
    ASSERT_EQ(cluster->polygon().size(), 4u);

    router.deleteJunction(junction);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 0u);
    EXPECT_TRUE(cluster->rectangularPolygon().empty());

    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 50)),
            ConnEnd(Point(250, 50)));
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
}

// With transactions off, deleteShape() frees the shape at once: the cluster
// has dropped its points when the call returns.
TEST(ClusterShapeDeletion, TransactionsOff) {
    Router router(PolyLineRouting);
    useClusters(router);
    router.setTransactionUse(false);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ClusterRef *cluster = new ClusterRef(&router, referencingPoly(shape));
    ASSERT_EQ(cluster->polygon().size(), 4u);

    router.deleteShape(shape);
    ASSERT_EQ(cluster->polygon().size(), 0u);
    EXPECT_TRUE(cluster->rectangularPolygon().empty());

    // Not the constructor with both ends: with transactions off it routes
    // before the connector is set up (#87).
    ConnRef *conn = new ConnRef(&router);
    conn->setEndpoints(ConnEnd(Point(50, 50)), ConnEnd(Point(250, 50)));
    EXPECT_TRUE(conn->hasValidRoute());
}

// Two clusters refer to the deleted shape: both are emptied.
TEST(ClusterShapeDeletion, SeveralClustersOneShape) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();
    ClusterRef *first = new ClusterRef(&router, referencingPoly(shape));
    ClusterRef *second = new ClusterRef(&router, referencingPoly(shape));

    router.deleteShape(shape);
    router.processTransaction();
    ASSERT_EQ(first->polygon().size(), 0u);
    ASSERT_EQ(second->polygon().size(), 0u);
    EXPECT_TRUE(first->rectangularPolygon().empty());
    EXPECT_TRUE(second->rectangularPolygon().empty());

    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 50)),
            ConnEnd(Point(250, 50)));
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
}

// A cluster created after deleteShape(), in the same transaction, refers to
// the shape (the router frees it only at processTransaction()), and is
// emptied when the shape is freed.
TEST(ClusterShapeDeletion, NewClusterAfterDeleteShapeSameTransaction) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();
    const Polygon poly = referencingPoly(shape);

    router.deleteShape(shape);
    ClusterRef *cluster = new ClusterRef(&router, poly);
    ASSERT_EQ(cluster->polygon().size(), 4u);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 0u);
    EXPECT_TRUE(cluster->rectangularPolygon().empty());

    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 50)),
            ConnEnd(Point(250, 50)));
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
}

// The same, with setNewPoly() on a cluster that existed before.
TEST(ClusterShapeDeletion, SetNewPolyAfterDeleteShapeSameTransaction) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ClusterRef *cluster = new ClusterRef(&router,
            Rectangle(Point(300, 300), Point(400, 400)));
    router.processTransaction();
    const Polygon poly = referencingPoly(shape);

    router.deleteShape(shape);
    cluster->setNewPoly(poly);
    ASSERT_EQ(cluster->polygon().size(), 4u);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 0u);
    EXPECT_TRUE(cluster->rectangularPolygon().empty());

    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 50)),
            ConnEnd(Point(250, 50)));
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
}


// ===== The caller's ClusterRef stays valid =====

// After the cluster is emptied, the caller can give it a new boundary with
// setNewPoly(), which sets its polygon and rectangular boundary, and then
// delete it.
TEST(ClusterShapeDeletion, NewPolyAfterItsShapeIsDeleted) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ShapeRef *other = new ShapeRef(&router,
            Rectangle(Point(300, 100), Point(400, 200)));
    router.processTransaction();
    ClusterRef *cluster = new ClusterRef(&router, referencingPoly(shape));

    router.deleteShape(shape);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 0u);

    cluster->setNewPoly(referencingPoly(other));
    router.processTransaction();
    EXPECT_TRUE(routesEqual(clusterPoints(cluster), other->polygon()))
            << routeToString(clusterPoints(cluster));
    const Box box = cluster->rectangularPolygon().offsetBoundingBox(0);
    EXPECT_EQ(box.min, Point(300, 100));
    EXPECT_EQ(box.max, Point(400, 200));

    router.deleteCluster(cluster);
    EXPECT_TRUE(router.clusterRefs.empty());
}

// The caller deletes a shape, then its cluster, in one transaction, as an
// editor that deletes a group does. deleteShape() leaves the cluster in the
// router; deleteCluster() frees it at once, so when processTransaction()
// frees the shape, dropping its points must not reach the freed cluster (a
// sanitizer build reports it if it does).
TEST(ClusterShapeDeletion, DeleteShapeThenItsCluster) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();
    ClusterRef *cluster = new ClusterRef(&router, referencingPoly(shape));
    router.processTransaction();

    router.deleteShape(shape);
    ASSERT_EQ(router.clusterRefs.size(), 1u);
    EXPECT_EQ(router.clusterRefs.front(), cluster);
    router.deleteCluster(cluster);
    router.processTransaction();
    EXPECT_TRUE(router.clusterRefs.empty());
}


// ===== What doesn't drop points =====

// Moving a shape doesn't free it: the cluster keeps its points, and they
// follow the shape. Guards against dropping on a move.
TEST(ClusterShapeDeletion, MoveShapeKeepsPoints) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();
    ClusterRef *cluster = new ClusterRef(&router, referencingPoly(shape));

    router.moveShape(shape, 300, 0);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 4u);
    EXPECT_TRUE(routesEqual(clusterPoints(cluster),
            Rectangle(Point(400, 100), Point(500, 200))))
            << routeToString(clusterPoints(cluster));
}

// Deleting a shape the cluster doesn't refer to leaves the cluster's
// polygon and rectangular boundary as they were. The shape the cluster
// refers to has moved before, and the rectangular boundary doesn't follow a
// move (see ClusterRef's constructor), so computing it again at the
// deletion would change it. Guards against computing every cluster's
// boundary again at any deletion.
TEST(ClusterShapeDeletion, DeletingAnotherShapeChangesNothing) {
    Router router(PolyLineRouting);
    useClusters(router);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ShapeRef *other = new ShapeRef(&router,
            Rectangle(Point(300, 300), Point(400, 400)));
    router.processTransaction();
    ClusterRef *cluster = new ClusterRef(&router, referencingPoly(shape));
    router.moveShape(shape, 0, 300);
    router.processTransaction();
    const Polygon pointsBefore = clusterPoints(cluster);
    const Polygon boxBefore = cluster->rectangularPolygon();

    router.deleteShape(other);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 4u);
    EXPECT_TRUE(routesEqual(clusterPoints(cluster), pointsBefore))
            << routeToString(clusterPoints(cluster));
    EXPECT_TRUE(routesEqual(cluster->rectangularPolygon(), boxBefore))
            << routeToString(cluster->rectangularPolygon());
}
