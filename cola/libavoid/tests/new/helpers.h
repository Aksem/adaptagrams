#ifndef ADAPTAGRAMS_HELPERS_H
#define ADAPTAGRAMS_HELPERS_H

#include <cmath>
#include <ostream>
#include <string>
#include <vector>
#include <gmock/gmock.h>
#include "libavoid/libavoid.h"


using namespace Avoid;

inline bool compare_float(double x, double y, double epsilon = 0.001f) {
    if (fabs(x - y) < epsilon)
        return true;
    return false;
}

// ---- Scenes --------------------------------------------------------------

// Adds a pin of class `pinClass` at the centre of `shape`, visible in `dirs`.
// libavoid decides whether the pin is exclusive: a pin visible in all
// directions is not, other pins are. Call setExclusive() to change it.
ShapeConnectionPin *addCentrePin(ShapeRef *shape, unsigned int pinClass,
        ConnDirFlags dirs = ConnDirNone);

// Adds a pin of class `pinClass` at (x, y) from the top left corner of
// `shape`'s bounding box, visible in `dirs`. The position is passed to
// libavoid as a proportion of the shape's width and height. libavoid decides
// whether the pin is exclusive, as for addCentrePin().
ShapeConnectionPin *addPinAt(ShapeRef *shape, unsigned int pinClass,
        double x, double y, ConnDirFlags dirs);

// A router that aborts the transaction the first time it reports progress
// in phase `abortPhase` (a Router::TransactionPhases value), and sets
// `aborted`. Later transactions run to the end. `flags` are the RouterFlag
// values of the Router constructor.
class AbortingRouter : public Router {
public:
    AbortingRouter(unsigned int abortPhase,
            unsigned int flags = OrthogonalRouting)
        : Router(flags), m_abort_phase(abortPhase) {}

    bool aborted = false;

    bool shouldContinueTransactionWithProgress(unsigned int,
            unsigned int phaseNumber, unsigned int, double) override {
        if (phaseNumber == m_abort_phase && !aborted) {
            aborted = true;
            return false;
        }
        return true;
    }

private:
    unsigned int m_abort_phase;
};

// ---- Router state --------------------------------------------------------

// The number of vertices in `router` that hold state of an A* search
// (VertInf::aStarPendingNodes or aStarDoneNodes). A search removes what it
// added, so after processTransaction() returns there should be none. An
// entry left behind points to memory of a finished search.
size_t verticesWithSearchState(Router *router);

// ---- Printing ------------------------------------------------------------

// Significant digits that print any double exactly. Use it when routes are
// compared as strings and the comparison must not hide small differences.
const int kExactPrecision = 17;

// "(x, y)", with up to `precision` significant digits (printf %g).
std::string pointToString(const Point& p, int precision = 6);

// "(x1, y1) (x2, y2) ...", with up to `precision` significant digits.
std::string routeToString(const Polygon& route, int precision = 6);

// ---- Routes --------------------------------------------------------------

// True if both routes have the same points, within `epsilon`.
bool routesEqual(const Polygon& a, const Polygon& b, double epsilon = 0.001);

// True if every segment of `route` is horizontal or vertical.
bool isOrthogonalRoute(const Polygon& route);

// True if some part of the segment a-b lies inside the box
// (minX, minY)-(maxX, maxY) by more than `eps`: a segment that runs along
// the box's boundary, or touches a corner, doesn't enter it.
bool segmentEntersBox(const Point& a, const Point& b, double minX,
        double minY, double maxX, double maxY, double eps = 1e-6);

// True if a segment of `route` enters `box`, as segmentEntersBox() decides.
bool routeEntersBox(const Polygon& route, const Box& box,
        double eps = 1e-6);

// The number of points where a segment of one route crosses a segment of
// another, both passing through: shared end points, touching and
// overlapping segments don't count.
int properCrossings(const std::vector<ConnRef *>& conns);

// Finds `p` on `route`, either as a point of the route or inside one of its
// segments, and returns the route point just before or just after it.
// Returns false if `p` is not on the route or has no such neighbour.
bool routePointBefore(const Polygon& route, const Point& p, Point& before);
bool routePointAfter(const Polygon& route, const Point& p, Point& after);

// The overlaps between segments of different connectors in `conns` where at
// least one of the two is an inner segment (neither the first nor the last of
// its route), one per line, e.g.
// "connector 3 (17, 154)-(742, 154) and connector 5 (17, 154)-(600, 154)";
// empty if there are none. Two segments overlap when they lie on one
// horizontal or vertical line and share a stretch longer than `eps`; diagonal
// segments are never reported. An overlap between two first or last segments
// isn't reported, because several connectors can end at one point.
std::string innerSegmentOverlaps(const std::vector<ConnRef *>& conns,
        double eps = 1e-6);

// ---- Directions (libavoid convention: y grows downward) -----------------

// The sides of `origin` that `p` lies on, e.g. ConnDirUp | ConnDirLeft when
// `p` has smaller x and smaller y. ConnDirNone if they are the same point.
ConnDirFlags sideOf(const Point& p, const Point& origin);

// Each flag in `dirs` replaced by its opposite, e.g. Up|Left -> Down|Right.
ConnDirFlags oppositeDirs(ConnDirFlags dirs);

// The names of the flags in `dirs` joined by `sep`, e.g. "Up|Left", or
// "None". Pass an empty separator for gtest test names, which only allow
// alphanumerics and underscores.
std::string dirsToString(ConnDirFlags dirs, const std::string& sep = "|");

// ---- gtest printers ------------------------------------------------------

namespace Avoid {
    void PrintTo(const Point& p, std::ostream *os);
    void PrintTo(ConnRef *conn, std::ostream *os);
}

MATCHER_P(IsEqualToRoute, value, "equal routes") {
    std::vector<Point> actualRoute = arg->displayRoute().ps;
    if (actualRoute.size() != value.size()) {
        *result_listener << "Length of routes is not equal " << actualRoute.size() << " != " << value.size() << " (expected)";
        return false;
    }

    bool result = true;
    *result_listener << "\n";
    for (int i = 0; i < actualRoute.size(); i++) {
        if (!(compare_float(actualRoute.at(i).x, value.at(i).x) &&
              compare_float(actualRoute.at(i).y, value.at(i).y))) {
            *result_listener << "Point " << (i + 1) << ": actual (" << actualRoute.at(i).x << ", "
                             << actualRoute.at(i).y << "), expected (" << value.at(i).x << ", " << value.at(i).y
                             << ")\n";
            result = false;
        }
    }
    return result;
}

#endif //ADAPTAGRAMS_HELPERS_H
