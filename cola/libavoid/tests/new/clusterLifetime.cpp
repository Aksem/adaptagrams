#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Who frees a ClusterRef: the router owns it, as it owns shapes and
 * connectors, so deleting the router, or the cluster through
 * Router::deleteCluster() and a transaction, frees it. These tests rely on
 * LeakSanitizer (-DADAPTAGRAMS_SANITIZE=ON): without it they pass whatever
 * happens to the cluster.
 */

using namespace Avoid;

// A cluster left in the router when the router is deleted.
// Today ~Router() doesn't delete its clusters, and ~ClusterRef() aborts
// unless the router calls it, so the cluster leaks. Reproduces
// https://github.com/Aksem/adaptagrams/issues/111. Disabled until it is fixed.
TEST(ClusterLifetime, DISABLED_RouterFreesItsClusters) {
    Router *router = new Router(PolyLineRouting);
    Rectangle rc(Point(100, 100), Point(200, 200));
    new ClusterRef(router, rc);
    router->processTransaction();
    delete router;
}

// A cluster removed with Router::deleteCluster() before the router is
// deleted. Today deleteCluster() only takes it out of the scene, and the
// cluster leaks. Reproduces https://github.com/Aksem/adaptagrams/issues/111.
// Disabled until it is fixed.
TEST(ClusterLifetime, DISABLED_DeleteClusterFreesIt) {
    Router *router = new Router(PolyLineRouting);
    Rectangle rc(Point(100, 100), Point(200, 200));
    ClusterRef *cluster = new ClusterRef(router, rc);
    router->processTransaction();
    router->deleteCluster(cluster);
    router->processTransaction();
    delete router;
}
