#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * A diagram editor keeps one router for the life of a diagram and changes it
 * on every edit (https://github.com/Aksem/adaptagrams/issues/58). These tests
 * edit one router over many transactions and check its routes after each.
 */

using namespace Avoid;

namespace {

// xorshift32. The test draws its own numbers so that the sequence of edits is
// the same with every standard library.
struct Rng {
    uint32_t state;

    uint32_t below(uint32_t n) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return state % n;
    }
};

// A router that aborts a transaction at its `abortAfter`-th progress report,
// as an editor does when a transaction takes too long. Only crossing
// improvement stops for an abort: the rest of the transaction still runs.
class EditorRouter : public Router {
public:
    explicit EditorRouter(unsigned int flags) : Router(flags) {}

    int abortAfter = 0;
    bool aborted = false;

    bool shouldContinueTransactionWithProgress(unsigned int, unsigned int,
            unsigned int, double) override {
        if (abortAfter > 0 && --abortAfter == 0) {
            aborted = true;
            return false;
        }
        return true;
    }
};

struct Bounds {
    double x, y, w, h;
};

Rectangle rectOf(const Bounds& box) {
    return Rectangle(Point(box.x, box.y),
            Point(box.x + box.w, box.y + box.h));
}

// Where the pins of a shape are: the middle of each side.
std::vector<Point> pinsOf(const Bounds& box) {
    return { Point(box.x + box.w / 2, box.y),
             Point(box.x + box.w / 2, box.y + box.h),
             Point(box.x, box.y + box.h / 2),
             Point(box.x + box.w, box.y + box.h / 2) };
}

bool near(const Point& a, const Point& b) {
    return std::fabs(a.x - b.x) < 0.01 && std::fabs(a.y - b.y) < 0.01;
}

// Whether the segment a-b runs through the inside of the box. The box is
// shrunk a little, so that a segment along a side or ending on a pin doesn't
// count.
bool entersBox(const Point& a, const Point& b, const Bounds& box) {
    double lo = 0, hi = 1;
    const double from[2] = { a.x, a.y };
    const double d[2] = { b.x - a.x, b.y - a.y };
    const double min[2] = { box.x + 0.01, box.y + 0.01 };
    const double max[2] = { box.x + box.w - 0.01, box.y + box.h - 0.01 };
    for (int i = 0; i < 2; ++i) {
        if (d[i] == 0) {
            if (from[i] <= min[i] || from[i] >= max[i]) {
                return false;
            }
            continue;
        }
        double t1 = (min[i] - from[i]) / d[i];
        double t2 = (max[i] - from[i]) / d[i];
        lo = std::max(lo, std::min(t1, t2));
        hi = std::min(hi, std::max(t1, t2));
    }
    return lo < hi;
}

bool onSegment(const Point& p, const Point& a, const Point& b) {
    return std::fabs(euclideanDist(a, p) + euclideanDist(p, b) -
            euclideanDist(a, b)) < 0.01;
}

// A connector end as the editor sees it: one of a shape's pins (pin class 1),
// or a free point when `shape` is 0.
struct End {
    unsigned int shape;
    Point point;
};

struct ShapeModel {
    ShapeRef *ref;
    Bounds box;
    bool exclusive;
    bool pins;
};

struct ConnModel {
    ConnRef *ref;
    End src, dst;
    std::vector<Point> checkpoints;
};

// What a random sequence of edits covers, besides what every sequence has:
// shapes, connectors between pins and free points, and exclusive pins.
enum Feature {
    Checkpoints = 1,        // edits set checkpoints
    CrossingPenalty = 2,    // edits switch a crossing penalty on and off
    Hyperedges = 4,         // hyperedges through junctions are added and
                            // deleted; hyperedge improvement is off
    Improvement = 8,        // with Hyperedges: the improvement options are
                            // switched on and off
    Rerouting = 16,         // with Hyperedges: hyperedges are also added as
                            // lists of terminals and rerouted through a
                            // junction
    RubberBand = 32,        // Router::RubberBandRouting
    Aborts = 64             // some transactions are aborted
};

struct Variant {
    std::string name;
    bool orthogonal;
    unsigned int features;

    bool has(Feature feature) const {
        return (features & feature) != 0;
    }
};

std::ostream& operator<<(std::ostream& os, const Variant& variant) {
    return os << variant.name;
}

// One router, and a model of what the editor put in it. The checks compare
// the router's routes with the model.
class Scene {
public:
    explicit Scene(const Variant& variant)
        : variant(variant),
          router(variant.orthogonal ? OrthogonalRouting : PolyLineRouting) {
        router.RubberBandRouting = variant.has(RubberBand);
        if (!variant.has(Improvement)) {
            minorImprovement = false;
        }
        configure(&router);
    }

    // The scene's routing settings, applied to `target`: the long-lived
    // router, or a new one to compare with.
    void configure(Router *target) const {
        if (variant.orthogonal) {
            target->setRoutingParameter(idealNudgingDistance, 4);
        }
        target->setRoutingParameter(segmentPenalty, 10);
        target->setRoutingParameter(crossingPenalty, crossing);
        target->setRoutingOption(improveHyperedgeRoutesMovingJunctions,
                minorImprovement);
        target->setRoutingOption(
                improveHyperedgeRoutesMovingAddingAndDeletingJunctions,
                majorImprovement);
    }

    // A shape with a pin on each side (see addPins()), or with no pins.
    unsigned int addShape(const Bounds& box, bool exclusive,
            bool pins = true) {
        Rectangle rect = rectOf(box);
        ShapeRef *shape = new ShapeRef(&router, rect);
        if (pins) {
            addPins(shape, exclusive);
        }
        shapes[shape->id()] = { shape, box, exclusive, pins };
        return shape->id();
    }

    void moveShape(unsigned int id, const Bounds& box) {
        shapes[id].box = box;
        router.moveShape(shapes[id].ref, rectOf(box));
    }

    // Deletes the shape and the connectors attached to it. Hyperedges are
    // attached only to shapes that are never deleted.
    void deleteShape(unsigned int id) {
        for (auto it = conns.begin(); it != conns.end(); ) {
            if (it->second.src.shape == id || it->second.dst.shape == id) {
                router.deleteConnector(it->second.ref);
                it = conns.erase(it);
            } else {
                ++it;
            }
        }
        router.deleteShape(shapes[id].ref);
        shapes.erase(id);
    }

    unsigned int addConn(const End& src, const End& dst) {
        ConnRef *conn = new ConnRef(&router, connEnd(src), connEnd(dst));
        conns[conn->id()] = { conn, src, dst, {} };
        return conn->id();
    }

    void deleteConn(unsigned int id) {
        router.deleteConnector(conns[id].ref);
        conns.erase(id);
    }

    void setSource(unsigned int id, const End& end) {
        conns[id].src = end;
        conns[id].ref->setSourceEndpoint(connEnd(end));
    }

    void setDestination(unsigned int id, const End& end) {
        conns[id].dst = end;
        conns[id].ref->setDestEndpoint(connEnd(end));
    }

    void setCheckpoints(unsigned int id, const std::vector<Point>& points) {
        conns[id].checkpoints = points;
        std::vector<Checkpoint> checkpoints;
        for (const Point& p : points) {
            checkpoints.push_back(Checkpoint(p));
        }
        conns[id].ref->setRoutingCheckpoints(checkpoints);
    }

    void setCrossingPenalty(double penalty) {
        crossing = penalty;
        router.setRoutingParameter(crossingPenalty, penalty);
    }

    void setImprovementOptions(bool minor, bool major) {
        minorImprovement = minor;
        majorImprovement = major;
        configure(&router);
    }

    // A hyperedge through one junction at `junction`, with a connector to
    // each terminal.
    void addJunctionHyperedge(const Point& junction,
            const std::vector<End>& terminals) {
        JunctionRef *ref = new JunctionRef(&router, junction);
        for (const End& end : terminals) {
            new ConnRef(&router, ConnEnd(ref), connEnd(end));
        }
        hyperedges.push_back(terminals);
    }

    // A hyperedge given to the HyperedgeRerouter as a list of terminals; the
    // next transaction creates its junctions and connectors.
    void addTerminalListHyperedge(const std::vector<End>& terminals) {
        ConnEndList ends;
        for (const End& end : terminals) {
            ends.push_back(connEnd(end));
        }
        router.hyperedgeRerouter()->registerHyperedgeForRerouting(ends);
        ++registered;
        hyperedges.push_back(terminals);
    }

    void process() {
        router.processTransaction();
        rerouted = registered;
        registered = 0;
    }

    // The junctions and connectors that hyperedge rerouting and improvement
    // created and deleted in the last transaction.
    HyperedgeNewAndDeletedObjectLists hyperedgeChanges() {
        HyperedgeNewAndDeletedObjectLists all =
                router.newAndDeletedObjectListsFromHyperedgeImprovement();
        for (size_t i = 0; i < rerouted; ++i) {
            HyperedgeNewAndDeletedObjectLists lists =
                    router.hyperedgeRerouter()->newAndDeletedObjectLists(i);
            all.newJunctionList.splice(all.newJunctionList.end(),
                    lists.newJunctionList);
            all.deletedJunctionList.splice(all.deletedJunctionList.end(),
                    lists.deletedJunctionList);
            all.newConnectorList.splice(all.newConnectorList.end(),
                    lists.newConnectorList);
            all.deletedConnectorList.splice(all.deletedConnectorList.end(),
                    lists.deletedConnectorList);
        }
        return all;
    }

    // The connectors and junctions of a hyperedge, found in the router by
    // following connectors through junctions. `terminals` are the keys of
    // its ends that are not junctions, sorted.
    struct LiveHyperedge {
        std::vector<ConnRef *> conns;
        std::vector<JunctionRef *> junctions;
        std::vector<std::string> terminals;
    };

    std::vector<LiveHyperedge> liveHyperedges() {
        std::map<JunctionRef *, std::vector<ConnRef *>> connsAt;
        for (ConnRef *conn : router.connRefs) {
            auto ends = conn->endpointConnEnds();
            for (const ConnEnd *end : { &ends.first, &ends.second }) {
                if (end->type() == ConnEndJunction) {
                    connsAt[end->junction()].push_back(conn);
                }
            }
        }
        std::vector<LiveHyperedge> result;
        // Junctions that rerouting or improvement deleted stay in the
        // router's list until the next transaction frees them. Their
        // connectors are gone already.
        JunctionRefList deleted = hyperedgeChanges().deletedJunctionList;
        std::set<JunctionRef *> seenJunctions(deleted.begin(), deleted.end());
        // Junctions in the order of the router's list, so that the result
        // doesn't depend on addresses.
        for (Obstacle *obstacle : router.m_obstacles) {
            JunctionRef *start = dynamic_cast<JunctionRef *>(obstacle);
            if (!start || seenJunctions.count(start)) {
                continue;
            }
            LiveHyperedge hyperedge;
            std::set<ConnRef *> seenConns;
            std::deque<JunctionRef *> queue = { start };
            seenJunctions.insert(start);
            while (!queue.empty()) {
                JunctionRef *junction = queue.front();
                queue.pop_front();
                hyperedge.junctions.push_back(junction);
                for (ConnRef *conn : connsAt[junction]) {
                    if (!seenConns.insert(conn).second) {
                        continue;
                    }
                    hyperedge.conns.push_back(conn);
                    auto ends = conn->endpointConnEnds();
                    for (const ConnEnd *end : { &ends.first, &ends.second }) {
                        if (end->type() != ConnEndJunction) {
                            hyperedge.terminals.push_back(keyOf(*end));
                        } else if (seenJunctions.insert(end->junction())
                                .second) {
                            queue.push_back(end->junction());
                        }
                    }
                }
            }
            std::sort(hyperedge.terminals.begin(), hyperedge.terminals.end());
            result.push_back(hyperedge);
        }
        return result;
    }

    // The live hyperedge with the terminals of hyperedges[index], or null.
    std::unique_ptr<LiveHyperedge> liveHyperedge(size_t index) {
        std::vector<std::string> wanted = keysOf(hyperedges[index]);
        for (LiveHyperedge& hyperedge : liveHyperedges()) {
            if (hyperedge.terminals == wanted) {
                return std::unique_ptr<LiveHyperedge>(
                        new LiveHyperedge(hyperedge));
            }
        }
        return nullptr;
    }

    void deleteHyperedge(size_t index) {
        std::unique_ptr<LiveHyperedge> live = liveHyperedge(index);
        if (live) {
            for (ConnRef *conn : live->conns) {
                router.deleteConnector(conn);
            }
            for (JunctionRef *junction : live->junctions) {
                router.deleteJunction(junction);
            }
        }
        hyperedges.erase(hyperedges.begin() + index);
    }

    // Registers a hyperedge for rerouting through one of its junctions.
    void rerouteHyperedge(size_t index) {
        std::unique_ptr<LiveHyperedge> live = liveHyperedge(index);
        if (live) {
            router.hyperedgeRerouter()->registerHyperedgeForRerouting(
                    live->junctions.front());
            ++registered;
        }
    }

    // Checks every route against the model. `when` names the step in failure
    // messages. Returns false if a check failed.
    bool check(const std::string& when) {
        int failures = 0;
        auto fail = [&](ConnRef *conn, const std::string& what) {
            ADD_FAILURE() << when << ", connector " << conn->id() << ": "
                    << what << "\n    route: "
                    << routeToString(conn->displayRoute());
            ++failures;
        };

        for (ConnRef *conn : router.connRefs) {
            const PolyLine& route = conn->displayRoute();
            if (route.size() < 2) {
                fail(conn, "has no route");
                continue;
            }
            if (!conn->hasValidRoute()) {
                fail(conn, "hasValidRoute() is false");
            }
            if (variant.orthogonal && !isOrthogonalRoute(route)) {
                fail(conn, "a segment is not axis aligned");
            }
            for (const auto& shape : shapes) {
                for (size_t i = 1; i < route.size(); ++i) {
                    if (entersBox(route.ps[i - 1], route.ps[i],
                            shape.second.box)) {
                        fail(conn, "enters shape " +
                                std::to_string(shape.first));
                        break;
                    }
                }
            }
        }

        std::map<std::string, int> exclusivePinUses;
        for (const auto& c : conns) {
            ConnRef *conn = c.second.ref;
            const PolyLine& route = conn->displayRoute();
            if (route.size() < 2) {
                continue;
            }
            if (!endsAt(route.ps.front(), c.second.src)) {
                fail(conn, "doesn't start at its source");
            }
            if (!endsAt(route.ps.back(), c.second.dst)) {
                fail(conn, "doesn't end at its destination");
            }
            for (const End *end : { &c.second.src, &c.second.dst }) {
                if (end->shape && shapes[end->shape].exclusive) {
                    const Point& p = (end == &c.second.src) ?
                            route.ps.front() : route.ps.back();
                    ++exclusivePinUses[pointToString(p)];
                }
            }
            size_t segment = 1;
            for (const Point& checkpoint : c.second.checkpoints) {
                while (segment < route.size() && !onSegment(checkpoint,
                        route.ps[segment - 1], route.ps[segment])) {
                    ++segment;
                }
                if (segment == route.size()) {
                    fail(conn, "misses checkpoint " +
                            pointToString(checkpoint));
                    break;
                }
            }
        }
        for (const auto& uses : exclusivePinUses) {
            if (uses.second > 1) {
                ADD_FAILURE() << when << ": " << uses.second
                        << " connectors share the exclusive pin at "
                        << uses.first;
                ++failures;
            }
        }

        std::vector<LiveHyperedge> live = liveHyperedges();
        std::vector<std::vector<std::string>> liveTerminals, modelTerminals;
        for (const LiveHyperedge& hyperedge : live) {
            liveTerminals.push_back(hyperedge.terminals);
            for (ConnRef *conn : hyperedge.conns) {
                const PolyLine& route = conn->displayRoute();
                if (route.size() < 2) {
                    continue;
                }
                auto ends = conn->endpointConnEnds();
                if (!connEndAt(route.ps.front(), ends.first)) {
                    fail(conn, "doesn't start at its source, " +
                            describe(ends.first));
                }
                if (!connEndAt(route.ps.back(), ends.second)) {
                    fail(conn, "doesn't end at its destination, " +
                            describe(ends.second));
                }
            }
        }
        for (const std::vector<End>& terminals : hyperedges) {
            modelTerminals.push_back(keysOf(terminals));
        }
        std::sort(liveTerminals.begin(), liveTerminals.end());
        std::sort(modelTerminals.begin(), modelTerminals.end());
        if (liveTerminals != modelTerminals) {
            ADD_FAILURE() << when << ": the hyperedges connect\n"
                    << listToString(liveTerminals) << "    instead of\n"
                    << listToString(modelTerminals);
            ++failures;
        }
        return failures == 0;
    }

    // A new router with the same scene: the same objects with the same ids,
    // junctions where the editor put them, and the same settings.
    std::unique_ptr<Router> copy() {
        std::unique_ptr<Router> result(new Router(
                variant.orthogonal ? OrthogonalRouting : PolyLineRouting));
        configure(result.get());
        std::map<unsigned int, ShapeRef *> newShapes;
        std::map<unsigned int, JunctionRef *> newJunctions;
        for (const auto& shape : shapes) {
            Rectangle rect = rectOf(shape.second.box);
            ShapeRef *ref = new ShapeRef(result.get(), rect, shape.first);
            if (shape.second.pins) {
                addPins(ref, shape.second.exclusive);
            }
            newShapes[shape.first] = ref;
        }
        JunctionRefList deleted = hyperedgeChanges().deletedJunctionList;
        for (Obstacle *obstacle : router.m_obstacles) {
            JunctionRef *junction = dynamic_cast<JunctionRef *>(obstacle);
            if (junction && std::find(deleted.begin(), deleted.end(),
                    junction) == deleted.end()) {
                newJunctions[junction->id()] = new JunctionRef(result.get(),
                        junction->position(), junction->id());
            }
        }
        auto copyEnd = [&](const ConnEnd& end) {
            switch (end.type()) {
            case ConnEndShapePin:
                return ConnEnd(newShapes[end.shape()->id()],
                        end.pinClassId());
            case ConnEndJunction:
                return ConnEnd(newJunctions[end.junction()->id()]);
            default:
                return ConnEnd(end.position());
            }
        };
        for (ConnRef *conn : router.connRefs) {
            auto ends = conn->endpointConnEnds();
            ConnRef *copy = new ConnRef(result.get(), copyEnd(ends.first),
                    copyEnd(ends.second), conn->id());
            copy->setRoutingCheckpoints(conn->routingCheckpoints());
        }
        return result;
    }

    void writeSvg(const std::string& name) {
        router.outputDiagramSVG(IMAGE_OUTPUT_PATH "output/" + name);
    }

    const Variant variant;
    EditorRouter router;
    std::map<unsigned int, ShapeModel> shapes;
    std::map<unsigned int, ConnModel> conns;
    std::vector<std::vector<End>> hyperedges;   // their terminals

private:
    // Pins of class 1 on the middle of each side, each visible outwards.
    static void addPins(ShapeRef *shape, bool exclusive) {
        const double pos[4][2] = {
            { 0.5, 0.0 }, { 0.5, 1.0 }, { 0.0, 0.5 }, { 1.0, 0.5 } };
        const ConnDirFlags dirs[4] = {
            ConnDirUp, ConnDirDown, ConnDirLeft, ConnDirRight };
        for (int i = 0; i < 4; ++i) {
            ShapeConnectionPin *pin = new ShapeConnectionPin(shape, 1,
                    pos[i][0], pos[i][1], true, 0.0, dirs[i]);
            pin->setExclusive(exclusive);
        }
    }

    ConnEnd connEnd(const End& end) {
        return end.shape ? ConnEnd(shapes[end.shape].ref, 1)
                         : ConnEnd(end.point);
    }

    bool endsAt(const Point& p, const End& end) {
        if (!end.shape) {
            return near(p, end.point);
        }
        for (const Point& pin : pinsOf(shapes[end.shape].box)) {
            if (near(p, pin)) {
                return true;
            }
        }
        return false;
    }

    bool connEndAt(const Point& p, const ConnEnd& end) {
        switch (end.type()) {
        case ConnEndShapePin:
            return endsAt(p, End{ end.shape()->id(), Point() });
        case ConnEndJunction:
            // Hyperedge improvement moves where the routes meet a junction
            // to its recommendedPosition(); position() stays where the
            // editor put the junction. Without improvement the routes meet
            // it at position(), and recommendedPosition() keeps what the
            // last improvement recommended. That holds from the first
            // transaction after improvement is switched off, also for
            // connectors that no edit touched (checked with one junction
            // and three shapes).
            return near(p, (minorImprovement || majorImprovement) ?
                    end.junction()->recommendedPosition() :
                    end.junction()->position());
        default:
            return near(p, end.position());
        }
    }

    static std::string describe(const ConnEnd& end) {
        if (end.type() == ConnEndJunction) {
            JunctionRef *junction = end.junction();
            return "junction " + std::to_string(junction->id()) + " at " +
                    pointToString(junction->position()) + ", recommended " +
                    pointToString(junction->recommendedPosition());
        }
        return keyOf(end);
    }

    static std::string keyOf(const End& end) {
        return end.shape ? "shape " + std::to_string(end.shape)
                         : "point " + pointToString(end.point);
    }

    static std::string keyOf(const ConnEnd& end) {
        if (end.type() == ConnEndShapePin) {
            return keyOf(End{ end.shape()->id(), Point() });
        }
        return keyOf(End{ 0, end.position() });
    }

    static std::vector<std::string> keysOf(const std::vector<End>& ends) {
        std::vector<std::string> keys;
        for (const End& end : ends) {
            keys.push_back(keyOf(end));
        }
        std::sort(keys.begin(), keys.end());
        return keys;
    }

    static std::string listToString(
            const std::vector<std::vector<std::string>>& lists) {
        std::string result;
        for (const auto& list : lists) {
            result += "     ";
            for (const std::string& key : list) {
                result += " [" + key + "]";
            }
            result += "\n";
        }
        return result;
    }

    size_t registered = 0;   // rerouting registrations since the last transaction
    size_t rerouted = 0;     // registrations the last transaction processed
    double crossing = 0;
    // Router's defaults.
    bool minorImprovement = true;
    bool majorImprovement = false;
};

// The routes of `scene` and of a new router with the same scene, after both
// have routed. Fails for each connector whose route differs.
bool sameRoutesAsANewRouter(Scene& scene, const std::string& when) {
    std::unique_ptr<Router> fresh = scene.copy();
    fresh->processTransaction();
    std::map<unsigned int, ConnRef *> freshConns;
    for (ConnRef *conn : fresh->connRefs) {
        freshConns[conn->id()] = conn;
    }
    bool same = true;
    for (ConnRef *conn : scene.router.connRefs) {
        ConnRef *other = freshConns[conn->id()];
        if (!routesEqual(conn->displayRoute(), other->displayRoute())) {
            ADD_FAILURE() << when << ", connector " << conn->id()
                    << ": differs from a new router's route\n    edited: "
                    << routeToString(conn->displayRoute())
                    << "\n    new:    "
                    << routeToString(other->displayRoute());
            same = false;
        }
    }
    return same;
}

}  // namespace


// ---- One shape moved on and off a connector's path -----------------------
//
// After every move the route equals the one a new router finds for the same
// scene. The shape has no pins: pins on the top and bottom of a lone shape
// let an orthogonal connector through it, edited or not (#80).

struct MovesVariant {
    std::string name;
    bool orthogonal;
    bool checkpoint;
};

std::ostream& operator<<(std::ostream& os, const MovesVariant& variant) {
    return os << variant.name;
}

class ShapeMovedOnAndOffAPath : public ::testing::TestWithParam<MovesVariant> {
};

TEST_P(ShapeMovedOnAndOffAPath, RouteEqualsANewRoutersAfterEachMove) {
    const MovesVariant& param = GetParam();
    Scene scene({ param.name, param.orthogonal, 0 });
    const Bounds shape = { 200, 60, 60, 80 };
    unsigned int shapeId = scene.addShape(shape, false, false);
    unsigned int conn = scene.addConn(End{ 0, Point(0, 100) },
            End{ 0, Point(500, 100) });
    if (param.checkpoint) {
        scene.setCheckpoints(conn, { Point(350, 160) });
    }

    // Onto the path, off it, back, higher up, far off, lower down, back to
    // where it started.
    const Bounds positions[] = { { 200, 60, 60, 80 }, { 200, 400, 60, 80 },
            { 200, 60, 60, 80 }, { 200, 30, 60, 80 }, { 200, -300, 60, 80 },
            { 200, 90, 60, 80 }, { 200, 60, 60, 80 } };
    for (int step = 1; step <= 7; ++step) {
        SCOPED_TRACE("step " + std::to_string(step));
        if (step > 1) {
            scene.moveShape(shapeId, positions[step - 1]);
        }
        scene.process();
        scene.writeSvg("ShapeMovedOnAndOffAPath_" + param.name + "-" +
                std::to_string(step));
        const std::string when = "step " + std::to_string(step);
        EXPECT_TRUE(scene.check(when));
        EXPECT_TRUE(sameRoutesAsANewRouter(scene, when));
    }
}

INSTANTIATE_TEST_SUITE_P(LongLivedRouter, ShapeMovedOnAndOffAPath,
    ::testing::Values(
        MovesVariant{ "Orthogonal", true, false },
        MovesVariant{ "Orthogonal_Checkpoint", true, true },
        MovesVariant{ "PolyLine", false, false },
        MovesVariant{ "PolyLine_Checkpoint", false, true }),
    [](const ::testing::TestParamInfo<MovesVariant>& info) {
        return info.param.name;
    });


// ---- A random sequence of edits ------------------------------------------
//
// Shapes on a grid of cells are added, moved and deleted; connectors between
// pins and free points are added, deleted and have an end dragged. Some
// shapes have exclusive pins. What else happens depends on the variant's
// features (see Feature).
//
// Seeds: each test runs the sequences of a range of seeds, so that one
// sequence that passes doesn't stand for the variant. A failure names its
// seed (LONG_LIVED_ROUTER_SEED runs it alone). A seed is no reproduction of a
// bug: any change to the edits changes the sequence of every seed. A bug
// found here gets a test of its own with a concrete scene.
//
// SVG output: the sequence of seed 1 writes its final state, and every
// sequence writes the state after a step that failed (not committed). One
// file per step would be one file per transaction of every sequence.

namespace {

const int kCols = 6, kRows = 5;
const double kCell = 200;
const int kInitialConns = 12;

// Shapes in these cells are never deleted. Hyperedges end only on them, or on
// free points.
const int kFixedCells[] = { 0, kCols - 1, kCols * (kRows - 1),
        kCols * kRows - 1 };

bool isFixedCell(int cell) {
    return std::find(std::begin(kFixedCells), std::end(kFixedCells), cell) !=
            std::end(kFixedCells);
}

// A shape somewhere inside the cell, never touching its border.
Bounds boundsIn(int cell, Rng& rng) {
    double x = (cell % kCols) * kCell + 30 + rng.below(8) * 10;
    double y = (cell / kCols) * kCell + 30 + rng.below(8) * 10;
    return { x, y, 70, 60 };
}

// A point on a border between cells, where no shape can be.
Point gapPoint(Rng& rng) {
    return Point(rng.below(kCols + 1) * kCell,
            rng.below(kRows * 4) * 50 + 7);
}

// The seeds 1 to `last`, or only the seed in LONG_LIVED_ROUTER_SEED if it is
// set. xorshift32 never leaves a state of 0, so 0 and values that aren't a
// number fail the test and the range is used.
std::vector<uint32_t> seedsToRun(uint32_t last) {
    std::vector<uint32_t> range;
    for (uint32_t seed = 1; seed <= last; ++seed) {
        range.push_back(seed);
    }
    const char *value = std::getenv("LONG_LIVED_ROUTER_SEED");
    if (!value) {
        return range;
    }
    char *end = nullptr;
    unsigned long parsed = std::strtoul(value, &end, 10);
    if (end == value || *end != '\0' || parsed == 0 || parsed > UINT32_MAX) {
        ADD_FAILURE() << "LONG_LIVED_ROUTER_SEED must be a number from 1 to "
                << UINT32_MAX << ", not \"" << value << "\"";
        return range;
    }
    return { static_cast<uint32_t>(parsed) };
}

class RandomEdits {
public:
    RandomEdits(const Variant& variant, uint32_t seed)
        : scene(variant), seed(seed), rng{ seed } {}

    // Runs `steps` edits, each in its own transaction. After each
    // transaction, checks the routes, and with `compare` also compares them
    // with a new router's. Stops at the first step that fails.
    void run(int steps, bool compare, const std::string& svgName) {
        build();
        scene.process();
        if (!verify("initial scene", compare, svgName)) {
            return;
        }
        for (int step = 1; step <= steps; ++step) {
            edit();
            scene.router.aborted = false;
            int abortAfter = (rng.below(8) == 0) ? 1 + rng.below(30) : 0;
            if (scene.variant.has(Aborts)) {
                scene.router.abortAfter = abortAfter;
            }
            scene.process();
            scene.router.abortAfter = 0;
            std::string when = "step " + std::to_string(step) + " (" +
                    lastEdit + (scene.router.aborted ? ", aborted" : "") + ")";
            if (!verify(when, compare, svgName)) {
                return;
            }
        }
        if (seed == 1) {
            scene.writeSvg(svgName);
        }
    }

private:
    bool verify(const std::string& when, bool compare,
            const std::string& svgName) {
        bool ok = scene.check(when);
        // An abort stops crossing improvement partway; a new router runs it
        // to the end.
        if (ok && compare && !scene.router.aborted) {
            ok = sameRoutesAsANewRouter(scene, when);
        }
        if (!ok) {
            scene.writeSvg(svgName + "_Seed" + std::to_string(seed) +
                    "-failed");
        }
        return ok;
    }

    void build() {
        for (int cell = 0; cell < kCols * kRows; ++cell) {
            if (rng.below(3) != 0 || isFixedCell(cell)) {
                addShapeIn(cell);
            }
        }
        for (int i = 0; i < kInitialConns; ++i) {
            End src = randomEnd(0);
            scene.addConn(src, otherEnd(src));
        }
        if (scene.variant.has(Hyperedges)) {
            scene.addJunctionHyperedge(Point(3 * kCell, 2 * kCell),
                    { fixedEnd(0), fixedEnd(1), fixedEnd(3) });
        }
    }

    void addShapeIn(int cell) {
        bool exclusive = !isFixedCell(cell) && rng.below(3) == 0;
        cells[cell] = scene.addShape(boundsIn(cell, rng), exclusive);
    }

    End fixedEnd(int index) {
        return End{ cells[kFixedCells[index]], Point() };
    }

    // How many connectors end on the shape.
    int usesOf(unsigned int shape) {
        int uses = 0;
        for (const auto& c : scene.conns) {
            uses += (c.second.src.shape == shape);
            uses += (c.second.dst.shape == shape);
        }
        return uses;
    }

    // A shape's pins, or a free point. A shape with exclusive pins is chosen
    // only while one of its four pins is free. `except` is a connector whose
    // end is being moved, so its own use doesn't count.
    End randomEnd(unsigned int except) {
        while (true) {
            if (rng.below(4) == 0) {
                return End{ 0, gapPoint(rng) };
            }
            auto it = cells.begin();
            std::advance(it, rng.below(cells.size()));
            unsigned int shape = it->second;
            int uses = usesOf(shape);
            if (except) {
                const ConnModel& c = scene.conns[except];
                uses -= (c.src.shape == shape) + (c.dst.shape == shape);
            }
            if (!scene.shapes[shape].exclusive || uses < 4) {
                return End{ shape, Point() };
            }
        }
    }

    // An end that differs from `other`.
    End otherEnd(const End& other, unsigned int except = 0) {
        while (true) {
            End end = randomEnd(except);
            if (end.shape != other.shape ||
                    (!end.shape && !near(end.point, other.point))) {
                return end;
            }
        }
    }

    unsigned int randomConn() {
        auto it = scene.conns.begin();
        std::advance(it, rng.below(scene.conns.size()));
        return it->first;
    }

    void edit() {
        const Variant& variant = scene.variant;
        int cell = rng.below(kCols * kRows);
        switch (rng.below(10)) {
        case 0:
        case 1:
            lastEdit = "shapes moved";
            for (int n = rng.below(3); n >= 0; --n) {
                if (cells.count(cell)) {
                    scene.moveShape(cells[cell], boundsIn(cell, rng));
                }
                cell = rng.below(kCols * kRows);
            }
            return;
        case 2:
            if (!cells.count(cell)) {
                lastEdit = "shape added";
                addShapeIn(cell);
                return;
            }
            break;
        case 3:
            if (cells.count(cell) && !isFixedCell(cell)) {
                lastEdit = "shape " + std::to_string(cells[cell]) +
                        " deleted";
                scene.deleteShape(cells[cell]);
                cells.erase(cell);
                return;
            }
            break;
        case 4: {
            End src = randomEnd(0);
            unsigned int id = scene.addConn(src, otherEnd(src));
            lastEdit = "connector " + std::to_string(id) + " added";
            return;
        }
        case 5:
            if (scene.conns.size() > 5) {
                unsigned int id = randomConn();
                lastEdit = "connector " + std::to_string(id) + " deleted";
                scene.deleteConn(id);
                return;
            }
            break;
        case 6:
            // Deleting shapes can delete every connector.
            if (!scene.conns.empty()) {
                // Rubber-band routing only follows a dragged destination.
                unsigned int id = randomConn();
                const ConnModel& c = scene.conns[id];
                if (variant.has(RubberBand)) {
                    scene.setDestination(id, otherEnd(c.src, id));
                    lastEdit = "connector " + std::to_string(id) +
                            " destination dragged";
                } else {
                    scene.setSource(id, otherEnd(c.dst, id));
                    lastEdit = "connector " + std::to_string(id) +
                            " source dragged";
                }
                return;
            }
            break;
        case 7:
            if (variant.has(Checkpoints) && !scene.conns.empty()) {
                unsigned int id = randomConn();
                std::vector<Point> points;
                for (int n = rng.below(3); n > 0; --n) {
                    points.push_back(gapPoint(rng));
                }
                scene.setCheckpoints(id, points);
                lastEdit = "connector " + std::to_string(id) + " has " +
                        std::to_string(points.size()) + " checkpoints";
                return;
            }
            break;
        case 8:
            if (variant.has(CrossingPenalty)) {
                double penalty = rng.below(2) ? 50 : 0;
                scene.setCrossingPenalty(penalty);
                lastEdit = "crossing penalty " + std::to_string(
                        static_cast<int>(penalty));
                return;
            }
            break;
        case 9:
            if (variant.has(Hyperedges)) {
                editHyperedges();
                return;
            }
            break;
        }
        lastEdit = "nothing changed";
    }

    void editHyperedges() {
        size_t count = scene.hyperedges.size();
        int op = rng.below(4);
        if ((op == 2 && !scene.variant.has(Rerouting)) ||
                (op == 3 && !scene.variant.has(Improvement))) {
            op = rng.below(2);
        }
        if (op == 0 && count == 3) {
            // As many as the scene holds: delete one instead.
            op = 1;
        }
        switch (op) {
        case 0: {
            // Fixed shapes and free points, three or four of them.
            std::vector<End> terminals;
            std::vector<int> fixed = { 0, 1, 2, 3 };
            for (int n = 3 + rng.below(2); n > 0; --n) {
                if (rng.below(2) == 0 && !fixed.empty()) {
                    size_t i = rng.below(fixed.size());
                    terminals.push_back(fixedEnd(fixed[i]));
                    fixed.erase(fixed.begin() + i);
                } else {
                    Point point = gapPoint(rng);
                    bool taken = false;
                    for (const End& end : terminals) {
                        taken = taken || (!end.shape && near(end.point, point));
                    }
                    if (!taken) {
                        terminals.push_back(End{ 0, point });
                    }
                }
            }
            if (scene.variant.has(Rerouting)) {
                scene.addTerminalListHyperedge(terminals);
                lastEdit = "hyperedge added as a list of terminals";
            } else {
                scene.addJunctionHyperedge(gapPoint(rng), terminals);
                lastEdit = "hyperedge added through a junction";
            }
            return;
        }
        case 1:
            if (count > 0) {
                size_t index = rng.below(count);
                scene.deleteHyperedge(index);
                lastEdit = "hyperedge " + std::to_string(index) + " deleted";
                return;
            }
            break;
        case 2:
            if (count > 0) {
                size_t index = rng.below(count);
                scene.rerouteHyperedge(index);
                lastEdit = "hyperedge " + std::to_string(index) +
                        " rerouted through a junction";
                return;
            }
            break;
        case 3: {
            bool minor = rng.below(2), major = rng.below(2);
            scene.setImprovementOptions(minor, major);
            lastEdit = std::string("hyperedge improvement: moving junctions ")
                    + (minor ? "on" : "off") + ", adding and deleting "
                    + (major ? "on" : "off");
            return;
        }
        }
        lastEdit = "nothing changed";
    }

    Scene scene;
    const uint32_t seed;
    Rng rng;
    std::map<int, unsigned int> cells;   // cell -> shape id
    std::string lastEdit;
};

const int kSteps = 40;

// Seeds of the tests that run in CI. CI runs them in a Debug build with
// sanitizers too, where one orthogonal sequence takes about 20 s.
const uint32_t kSeeds = 5;

// Seeds of the disabled tests, which run only by hand: enough to show each
// way a variant fails. A variant is enabled when it passes all of them in
// Debug and Release builds.
const uint32_t kSeedsOfDisabledTests = 20;

// Runs the sequences of seeds 1 to `lastSeed` (see seedsToRun()), and goes
// on after a sequence that failed.
void runSeeds(const Variant& variant, uint32_t lastSeed, bool compare,
        const std::string& svgName) {
    for (uint32_t seed : seedsToRun(lastSeed)) {
        SCOPED_TRACE("seed " + std::to_string(seed));
        RandomEdits(variant, seed).run(kSteps, compare, svgName);
    }
}

}  // namespace

class LongLivedRouter : public ::testing::TestWithParam<Variant> {
};

// Routes are checked after every transaction. The variants leave out what is
// known to fail; the disabled tests below cover it.
TEST_P(LongLivedRouter, RandomEdits) {
    runSeeds(GetParam(), kSeeds, false,
            "LongLivedRouter_RandomEdits_" + GetParam().name);
}

INSTANTIATE_TEST_SUITE_P(Variants, LongLivedRouter,
    ::testing::Values(
        Variant{ "Orthogonal_CrossingPenalty_Aborts", true,
                CrossingPenalty | Aborts | Hyperedges },
        Variant{ "PolyLine_CheckpointsAndCrossingPenalty", false,
                Checkpoints | CrossingPenalty | Hyperedges }),
    [](const ::testing::TestParamInfo<Variant>& info) {
        return info.param.name;
    });

// After every transaction, the routes should equal a new router's for the
// same scene. The variants leave out what makes them differ by design: a
// changed crossing penalty reroutes no connector that is up to date, and an
// abort leaves crossing improvement unfinished.
class LongLivedRouterEquality : public ::testing::TestWithParam<Variant> {
};

// Disabled: routes differ from a new router's in both variants, after shapes
// moved and other edits. Whether that is a fault is not known (#58).
TEST_P(LongLivedRouterEquality, DISABLED_SameRoutesAsANewRouter) {
    runSeeds(GetParam(), kSeedsOfDisabledTests, true,
            "LongLivedRouter_SameRoutesAsANewRouter_" + GetParam().name);
}

INSTANTIATE_TEST_SUITE_P(Variants, LongLivedRouterEquality,
    ::testing::Values(
        Variant{ "Orthogonal", true, Hyperedges },
        Variant{ "PolyLine_Checkpoints", false, Checkpoints | Hyperedges }),
    [](const ::testing::TestParamInfo<Variant>& info) {
        return info.param.name;
    });


// ---- Variants that fail today --------------------------------------------
//
// Each test runs a variant that fails today, and lists the issues that block
// it. The issues and their tests with a concrete scene are the reproductions;
// the observations of each seed are in the issues.

// Orthogonal routes with checkpoints. Disabled: routes miss their
// checkpoints, also without a crossing penalty. Blocked by #71 (its scene,
// which needs a crossing penalty: CheckpointWithCrossingPenalty in
// checkpointReroute.cpp). Whether the misses without a penalty have the same
// cause wasn't checked.
TEST(LongLivedRouterKnownFailures, DISABLED_RandomEdits_OrthogonalCheckpoints) {
    Variant variant{ "Orthogonal_Checkpoints", true, Checkpoints | Hyperedges };
    runSeeds(variant, kSeedsOfDisabledTests, false,
            "LongLivedRouter_RandomEdits_" + variant.name);
}

// Polyline routing with aborted transactions. Disabled: an abort during
// crossing improvement leaves connectors without a route. Blocked by #62
// (HasValidRouteAfterAbort in hasValidRoute.cpp).
TEST(LongLivedRouterKnownFailures, DISABLED_RandomEdits_PolyLineAborts) {
    Variant variant{ "PolyLine_CheckpointsAndCrossingPenalty_Aborts", false,
            Checkpoints | CrossingPenalty | Aborts | Hyperedges };
    runSeeds(variant, kSeedsOfDisabledTests, false,
            "LongLivedRouter_RandomEdits_" + variant.name);
}

// Rubber-band routing, with destinations dragged. Disabled: routes of
// connectors that weren't edited run through shapes, connectors share
// exclusive pins, and deleting a shape that a route bends around crashes.
// Blocked by an issue to follow for the first two (no concrete scene yet)
// and by #68 (RubberBandRoutingShapeDeleted in rubberBandRouting.cpp).
TEST(LongLivedRouterKnownFailures, DISABLED_RandomEdits_RubberBand) {
    Variant variant{ "PolyLine_RubberBand", false, RubberBand | Aborts };
    runSeeds(variant, kSeedsOfDisabledTests, false,
            "LongLivedRouter_RandomEdits_" + variant.name);
}

// Hyperedges registered with the HyperedgeRerouter, as lists of terminals and
// through a junction. Disabled: connectors that rerouting created report
// hasValidRoute() false, rerouting leaves out terminals, Debug builds fail an
// assertion and Release builds crash. Blocked by #51, #81 (the assertion;
// whether the crashes have the same cause wasn't checked) and an issue to
// follow for the left-out terminals (no concrete scene yet). The same
// rerouting also has the problem of #92, which the sequences didn't show.
TEST(LongLivedRouterKnownFailures, DISABLED_RandomEdits_HyperedgeRerouting) {
    Variant variant{ "Orthogonal_HyperedgeRerouting", true,
            Aborts | Hyperedges | Rerouting };
    runSeeds(variant, kSeedsOfDisabledTests, false,
            "LongLivedRouter_RandomEdits_" + variant.name);
}

// Hyperedges through junctions, with the improvement options switched on and
// off. Disabled: connectors that improvement created report hasValidRoute()
// false, and routes don't meet their junction. Blocked by #67
// (HasValidRouteHyperedgeImprovement in hasValidRoute.cpp), and maybe #77
// (HyperedgeImprovement in hyperedgeImprovement.cpp): whether the routes that
// don't meet their junction have that cause wasn't checked.
TEST(LongLivedRouterKnownFailures, DISABLED_RandomEdits_HyperedgeImprovement) {
    Variant variant{ "Orthogonal_HyperedgeImprovement", true,
            Aborts | Hyperedges | Improvement };
    runSeeds(variant, kSeedsOfDisabledTests, false,
            "LongLivedRouter_RandomEdits_" + variant.name);
}
