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

// The length of the stretch that the segments a-b and c-d share, if they lie
// within `eps` of one horizontal or vertical line. Zero if they only touch,
// negative if they lie on no such common line or have a gap between them.
double sharedLength(const Point& a, const Point& b, const Point& c,
        const Point& d, double eps = 1e-6);

// The length that the displayed routes of `a` and `b` share, first and last
// segments included: the sum over all pairs of their segments. Diagonal
// segments aren't counted.
double sharedLength(ConnRef *a, ConnRef *b, double eps = 1e-6);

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

// The unit vector from a point towards its side `dir`, one of ConnDirUp,
// ConnDirDown, ConnDirLeft and ConnDirRight. Fails the current test and
// returns (0, 0) for any other value.
Point unitTowards(ConnDirFlags dir);

// ---- SVG output ----------------------------------------------------------

// A text drawn on a test's SVG, e.g. the name the test gives a shape, so
// that the note can refer to it.
struct SvgLabel {
    // At `at`.
    SvgLabel(const Point& at, std::string text);
    // At the centre of `shape`'s bounding box.
    SvgLabel(const ShapeRef *shape, std::string text);

    Point at;
    std::string text;
};

// Labels at both ends of the displayed route of each connector: "c1 from" and
// "c1 to" for the first of `conns`, "c2 from" and "c2 to" for the second, ...
std::vector<SvgLabel> connEndLabels(const std::vector<ConnRef *>& conns);

// Writes the diagram of `router` to `path` + ".svg", as
// Router::outputDiagramSVG(path, markers) does, and adds what a reader
// needs to check the picture without reading the test (in the layers
// "TestNotes" and, under the diagram, "TestGrid"):
//  - `note` below the diagram: what to check in the picture, e.g.
//    "Expected: at most 1 crossing; no route passes left of s1 and s2."
//    Lines are wrapped to the width of the diagram; '\n' starts a new one.
//  - `labels`, in blue.
//  - the clusters (dashed) and the checkpoints of every connector (red
//    circles), which outputDiagramSVG() doesn't draw.
//  - rulers with the coordinates along the top and the left edge, a light
//    grid at their ticks (darker at x = 0 and y = 0), and arrows in the
//    corner that show the axes grow right (x) and down (y).
// The diagram is fitted to the shapes, routes, clusters, checkpoints,
// markers and labels, not to the router's vertices as outputDiagramSVG()
// fits it, so two versions of libavoid that give the same routes write the
// same file.
// Fails the current test if the file can't be read back or written, e.g.
// because a directory of `path` doesn't exist or isn't writable: where
// outputDiagramSVG() skips the file without a word, a wrong path would
// leave the test's SVG missing unnoticed.
void writeDiagramSvg(Router *router, const std::string& path,
        const std::string& note, const std::vector<SvgLabel>& labels = {},
        LineReps *markers = nullptr);

// Adds to `markers` an arrow for each side of the checkpoint `cp` in
// `arrival`, from that side into `cp`, and for each side in `departure`,
// from `cp` out towards that side: the ways a route has to go through it.
// With several sides in one set, the route has to use only one of them, so
// the other arrows can lie off the route. Pass ConnDirNone for no arrows,
// not ConnDirAll, which draws four.
void addCheckpointDirectionMarkers(LineReps& markers, const Point& cp,
        ConnDirFlags arrival, ConnDirFlags departure);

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
