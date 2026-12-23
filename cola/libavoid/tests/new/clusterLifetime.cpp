#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Who frees a ClusterRef: the router owns it, as it owns shapes and
 * connectors, so deleting the router, or the cluster through
 * Router::deleteCluster(), frees it. The tests that a cluster is freed rely
 * on LeakSanitizer (-DADAPTAGRAMS_SANITIZE=ON): without it they pass
 * whatever happens to the cluster.
 * https://github.com/Aksem/adaptagrams/issues/111
 */

using namespace Avoid;

// A cluster left in the router when the router is deleted is freed with it.
TEST(ClusterLifetime, RouterFreesItsClusters) {
    Router *router = new Router(PolyLineRouting);
    Rectangle rc(Point(100, 100), Point(200, 200));
    new ClusterRef(router, rc);
    router->processTransaction();
    delete router;
}

// Router::deleteCluster() removes the cluster from the scene at once: it is
// gone from Router::clusterRefs before the next processTransaction(). The
// router frees it, which LeakSanitizer checks.
TEST(ClusterLifetime, DeleteClusterFreesIt) {
    Router *router = new Router(PolyLineRouting);
    Rectangle rc(Point(100, 100), Point(200, 200));
    ClusterRef *cluster = new ClusterRef(router, rc);
    router->processTransaction();
    ASSERT_EQ(router->clusterRefs.size(), 1u);
    router->deleteCluster(cluster);
    EXPECT_TRUE(router->clusterRefs.empty());
    router->processTransaction();
    delete router;
}
