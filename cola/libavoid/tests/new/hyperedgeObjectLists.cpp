#include <algorithm>
#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * The lists of objects created and deleted by hyperedge improvement and
 * rerouting, and every object in them, stay valid until the next
 * processTransaction() (https://github.com/Aksem/adaptagrams/issues/44).
 * Reading id() of a freed object, and leaks, are only caught when built with
 * AddressSanitizer (-DADAPTAGRAMS_SANITIZE=ON, as in CI).
 * */

using namespace Avoid;

class HyperedgeObjectLists : public ::testing::Test {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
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

    // A hyperedge with two junctions 10 apart, joined by one connector.
    // Hyperedge improvement merges the junctions and deletes that connector.
    ConnRef *addMergeScene(void) {
        ShapeRef *s0 = addShape(0, 80);
        ShapeRef *s1 = addShape(300, 0);
        ShapeRef *s2 = addShape(300, 160);
        ShapeRef *s3 = addShape(300, 300);
        j1 = new JunctionRef(router, Point(150, 100));
        j2 = new JunctionRef(router, Point(160, 100));
        new ConnRef(router, ConnEnd(s0, 1), ConnEnd(j1));
        ConnRef *bridge = new ConnRef(router, ConnEnd(j1), ConnEnd(j2));
        new ConnRef(router, ConnEnd(j2), ConnEnd(s1, 1));
        new ConnRef(router, ConnEnd(j2), ConnEnd(s2, 1));
        new ConnRef(router, ConnEnd(j1), ConnEnd(s3, 1));
        return bridge;
    }

    // A hyperedge joining three shapes through one junction, below `y`.
    JunctionRef *addStar(double y) {
        ShapeRef *s0 = addShape(0, y + 80);
        ShapeRef *s1 = addShape(300, y);
        ShapeRef *s2 = addShape(300, y + 160);
        JunctionRef *junction = new JunctionRef(router, Point(150, y + 100));
        new ConnRef(router, ConnEnd(s0, 1), ConnEnd(junction));
        new ConnRef(router, ConnEnd(junction), ConnEnd(s1, 1));
        new ConnRef(router, ConnEnd(junction), ConnEnd(s2, 1));
        return junction;
    }

    // Reads id() of every object in every list.
    template <typename List>
    static std::vector<unsigned int> ids(const List& list) {
        std::vector<unsigned int> result;
        for (typename List::const_iterator it = list.begin();
                it != list.end(); ++it) {
            result.push_back((*it)->id());
        }
        return result;
    }

    static size_t readAllIds(const HyperedgeNewAndDeletedObjectLists& lists) {
        return ids(lists.newJunctionList).size() +
                ids(lists.deletedJunctionList).size() +
                ids(lists.newConnectorList).size() +
                ids(lists.deletedConnectorList).size() +
                ids(lists.changedConnectorList).size();
    }

    static bool isEmpty(const HyperedgeNewAndDeletedObjectLists& lists) {
        return lists.newJunctionList.empty() &&
                lists.deletedJunctionList.empty() &&
                lists.newConnectorList.empty() &&
                lists.deletedConnectorList.empty() &&
                lists.changedConnectorList.empty();
    }

    // An index the last transaction didn't reroute is a programming error:
    // debug builds fail an assertion, release builds warn and return empty
    // lists.
    static void expectIndexRejected(HyperedgeRerouter *rerouter,
            size_t index) {
#ifdef NDEBUG
        testing::internal::CaptureStderr();
        HyperedgeNewAndDeletedObjectLists lists =
                rerouter->newAndDeletedObjectLists(index);
        std::string err = testing::internal::GetCapturedStderr();
        EXPECT_TRUE(isEmpty(lists));
        EXPECT_NE(err.find("out of range"), std::string::npos) << err;
#else
        EXPECT_DEATH(rerouter->newAndDeletedObjectLists(index),
                "index < reroutedCount");
#endif
    }

    bool inScene(ConnRef *conn) const {
        return std::find(router->connRefs.begin(), router->connRefs.end(),
                conn) != router->connRefs.end();
    }

    Router *router;
    JunctionRef *j1 = nullptr;
    JunctionRef *j2 = nullptr;
};

TEST_F(HyperedgeObjectLists, ImprovementListsAreReadableAfterTransaction) {
    router->setRoutingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions, true);
    ConnRef *bridge = addMergeScene();
    const unsigned int bridgeId = bridge->id();
    router->processTransaction();

    HyperedgeNewAndDeletedObjectLists lists =
            router->newAndDeletedObjectListsFromHyperedgeImprovement();
    readAllIds(lists);

    ASSERT_EQ(lists.deletedConnectorList.size(), 1u);
    EXPECT_EQ(lists.deletedConnectorList.front(), bridge);
    EXPECT_EQ(lists.deletedConnectorList.front()->id(), bridgeId);
    EXPECT_FALSE(inScene(bridge));

    ASSERT_EQ(lists.deletedJunctionList.size(), 1u);
    JunctionRef *deletedJunction = lists.deletedJunctionList.front();
    EXPECT_TRUE(deletedJunction == j1 || deletedJunction == j2);

    for (ConnRef *conn : lists.newConnectorList) {
        EXPECT_TRUE(inScene(conn));
    }
}

TEST_F(HyperedgeObjectLists, ListsAreEmptyAfterTransactionWithoutImprovement) {
    router->setRoutingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions, true);
    addMergeScene();
    router->processTransaction();
    ASSERT_FALSE(isEmpty(
            router->newAndDeletedObjectListsFromHyperedgeImprovement()));

    router->setRoutingOption(improveHyperedgeRoutesMovingJunctions, false);
    router->setRoutingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions, false);
    // Frees the objects deleted by the improvement.
    EXPECT_TRUE(router->processTransaction());

    HyperedgeNewAndDeletedObjectLists lists =
            router->newAndDeletedObjectListsFromHyperedgeImprovement();
    EXPECT_TRUE(isEmpty(lists));
    readAllIds(lists);
}

TEST_F(HyperedgeObjectLists, ReroutingListsAreReadableAfterTransaction) {
    // Hyperedge improvement isn't needed here, and leaks
    // HyperedgeTreeNodes in this scene.
    router->setRoutingOption(improveHyperedgeRoutesMovingJunctions, false);
    JunctionRef *first = addStar(0);
    JunctionRef *second = addStar(400);
    router->processTransaction();

    HyperedgeRerouter *rerouter = router->hyperedgeRerouter();
    size_t firstIndex = rerouter->registerHyperedgeForRerouting(first);
    size_t secondIndex = rerouter->registerHyperedgeForRerouting(second);
    router->processTransaction();

    for (size_t index : { firstIndex, secondIndex }) {
        SCOPED_TRACE(index);
        HyperedgeNewAndDeletedObjectLists lists =
                rerouter->newAndDeletedObjectLists(index);
        readAllIds(lists);

        EXPECT_EQ(lists.deletedConnectorList.size(), 3u);
        for (ConnRef *conn : lists.deletedConnectorList) {
            EXPECT_FALSE(inScene(conn));
        }
        EXPECT_EQ(lists.newConnectorList.size(), 3u);
        for (ConnRef *conn : lists.newConnectorList) {
            EXPECT_TRUE(inScene(conn));
        }
    }
}

using HyperedgeObjectListsDeathTest = HyperedgeObjectLists;

TEST_F(HyperedgeObjectListsDeathTest,
        ReroutingListsRejectIndexAfterTransactionWithoutRerouting) {
    router->setRoutingOption(improveHyperedgeRoutesMovingJunctions, false);
    JunctionRef *star = addStar(0);
    router->processTransaction();

    HyperedgeRerouter *rerouter = router->hyperedgeRerouter();
    size_t index = rerouter->registerHyperedgeForRerouting(star);
    router->processTransaction();
    ASSERT_FALSE(isEmpty(rerouter->newAndDeletedObjectLists(index)));

    // A later transaction that reroutes no hyperedge.
    addShape(0, 400);
    ASSERT_TRUE(router->processTransaction());

    expectIndexRejected(rerouter, index);
}

TEST_F(HyperedgeObjectListsDeathTest,
        ReroutingListsRejectIndexBeforeTransaction) {
    JunctionRef *star = addStar(0);
    HyperedgeRerouter *rerouter = router->hyperedgeRerouter();
    size_t index = rerouter->registerHyperedgeForRerouting(star);

    expectIndexRejected(rerouter, index);
}

TEST_F(HyperedgeObjectLists, DeletedConnectorLeavesSceneAtOnce) {
    ShapeRef *left = addShape(0, 0);
    ShapeRef *right = addShape(300, 0);
    ConnRef *conn = new ConnRef(router, ConnEnd(left, 1), ConnEnd(right, 1));
    router->processTransaction();
    ASSERT_TRUE(inScene(conn));

    router->deleteConnector(conn);
    EXPECT_FALSE(inScene(conn));
    router->processTransaction();
    EXPECT_TRUE(router->connRefs.empty());
}

TEST_F(HyperedgeObjectLists, DeletingConnectorTwiceIsHarmless) {
    ShapeRef *left = addShape(0, 0);
    ShapeRef *right = addShape(300, 0);
    ConnRef *conn = new ConnRef(router, ConnEnd(left, 1), ConnEnd(right, 1));
    router->processTransaction();

    router->deleteConnector(conn);
    router->deleteConnector(conn);
    router->processTransaction();
    EXPECT_TRUE(router->connRefs.empty());
}

TEST_F(HyperedgeObjectLists, RouterFreesConnectorsDeletedAfterLastTransaction) {
    // Checked by LeakSanitizer: the router must free the connector even
    // though no transaction runs after it is deleted.
    ShapeRef *left = addShape(0, 0);
    ShapeRef *right = addShape(300, 0);
    ConnRef *conn = new ConnRef(router, ConnEnd(left, 1), ConnEnd(right, 1));
    router->processTransaction();
    router->deleteConnector(conn);
}
