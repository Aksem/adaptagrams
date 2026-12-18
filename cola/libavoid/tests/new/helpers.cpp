#include "helpers.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

size_t verticesWithSearchState(Router *router)
{
    size_t count = 0;
    for (VertInf *vertex = router->vertices.connsBegin();
            vertex != router->vertices.end(); vertex = vertex->lstNext)
    {
        if (!vertex->aStarPendingNodes.empty() ||
                !vertex->aStarDoneNodes.empty())
        {
            ++count;
        }
    }
    return count;
}

std::string pointToString(const Point& p, int precision)
{
    char buf[64];
    std::snprintf(buf, sizeof buf, "(%.*g, %.*g)", precision, p.x, precision, p.y);
    return buf;
}

std::string routeToString(const Polygon& route, int precision)
{
    std::string s;
    for (size_t i = 0; i < route.size(); ++i)
    {
        if (i > 0)
        {
            s += ' ';
        }
        s += pointToString(route.ps[i], precision);
    }
    return s;
}

ShapeConnectionPin *addCentrePin(ShapeRef *shape, unsigned int pinClass,
        ConnDirFlags dirs)
{
    return new ShapeConnectionPin(shape, pinClass,
            ATTACH_POS_CENTRE, ATTACH_POS_CENTRE, true, 0.0, dirs);
}

ShapeConnectionPin *addPinAt(ShapeRef *shape, unsigned int pinClass,
        double x, double y, ConnDirFlags dirs)
{
    Box box = shape->polygon().offsetBoundingBox(0);
    return new ShapeConnectionPin(shape, pinClass, x / box.width(),
            y / box.height(), true, 0.0, dirs);
}

bool routeEntersBox(const Polygon& route, const Box& box, double eps)
{
    for (size_t i = 1; i < route.size(); ++i)
    {
        if (segmentEntersBox(route.ps[i - 1], route.ps[i], box.min.x,
                box.min.y, box.max.x, box.max.y, eps))
        {
            return true;
        }
    }
    return false;
}

namespace {

// The length of the stretch that the segments a-b and c-d share, if they lie
// on one horizontal or vertical line. Zero if they only touch, negative if
// they lie on no such common line or have a gap between them.
double sharedLength(const Point& a, const Point& b, const Point& c,
        const Point& d, double eps)
{
    for (size_t dim = 0; dim < 2; ++dim)
    {
        // The segments lie on one line along `dim` if the other coordinate
        // is the same at all four ends.
        size_t other = 1 - dim;
        if (std::fabs(a[other] - b[other]) <= eps &&
                std::fabs(c[other] - d[other]) <= eps &&
                std::fabs(a[other] - c[other]) <= eps)
        {
            double low = std::max(std::min(a[dim], b[dim]),
                    std::min(c[dim], d[dim]));
            double high = std::min(std::max(a[dim], b[dim]),
                    std::max(c[dim], d[dim]));
            return high - low;
        }
    }
    return -1;
}

}  // namespace

std::string innerSegmentOverlaps(const std::vector<ConnRef *>& conns,
        double eps)
{
    std::ostringstream out;
    for (size_t i = 0; i < conns.size(); ++i)
    {
        const PolyLine& r1 = conns[i]->displayRoute();
        for (size_t j = i + 1; j < conns.size(); ++j)
        {
            const PolyLine& r2 = conns[j]->displayRoute();
            // Segment k runs from point k to point k + 1; the first and the
            // last are 0 and size() - 2.
            for (size_t k = 0; k + 1 < r1.size(); ++k)
            {
                bool kAtEnd = (k == 0) || (k + 2 == r1.size());
                for (size_t l = 0; l + 1 < r2.size(); ++l)
                {
                    bool lAtEnd = (l == 0) || (l + 2 == r2.size());
                    if (kAtEnd && lAtEnd)
                    {
                        continue;
                    }
                    if (sharedLength(r1.ps[k], r1.ps[k + 1], r2.ps[l],
                            r2.ps[l + 1], eps) > eps)
                    {
                        out << "connector " << conns[i]->id() << " "
                            << pointToString(r1.ps[k]) << "-"
                            << pointToString(r1.ps[k + 1])
                            << " and connector " << conns[j]->id() << " "
                            << pointToString(r2.ps[l]) << "-"
                            << pointToString(r2.ps[l + 1]) << "\n";
                    }
                }
            }
        }
    }
    return out.str();
}

bool routesEqual(const Polygon& a, const Polygon& b, double epsilon)
{
    if (a.size() != b.size())
    {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i)
    {
        if (!compare_float(a.ps[i].x, b.ps[i].x, epsilon) ||
                !compare_float(a.ps[i].y, b.ps[i].y, epsilon))
        {
            return false;
        }
    }
    return true;
}

namespace {

const double kEps = 0.001;

bool samePoint(const Point& a, const Point& b)
{
    return compare_float(a.x, b.x, kEps) && compare_float(a.y, b.y, kEps);
}

// True if `p` lies on the segment from `a` to `b`, ends included.
bool onSegment(const Point& a, const Point& b, const Point& p)
{
    if (p.x < std::min(a.x, b.x) - kEps || p.x > std::max(a.x, b.x) + kEps ||
            p.y < std::min(a.y, b.y) - kEps || p.y > std::max(a.y, b.y) + kEps)
    {
        return false;
    }
    double length = std::hypot(b.x - a.x, b.y - a.y);
    if (length < kEps)
    {
        return samePoint(a, p);
    }
    // Distance of `p` from the line through `a` and `b`.
    double cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    return std::fabs(cross) / length < kEps;
}

}  // namespace

bool isOrthogonalRoute(const Polygon& route)
{
    for (size_t i = 0; i + 1 < route.size(); ++i)
    {
        const Point& a = route.ps[i];
        const Point& b = route.ps[i + 1];
        if (!compare_float(a.x, b.x, kEps) && !compare_float(a.y, b.y, kEps))
        {
            return false;
        }
    }
    return true;
}

int properCrossings(const std::vector<ConnRef *>& conns)
{
    auto orient = [](const Point& a, const Point& b, const Point& c) {
        const double v = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        return (v > 1e-9) - (v < -1e-9);
    };
    int count = 0;
    for (size_t i = 0; i < conns.size(); ++i)
    {
        for (size_t j = i + 1; j < conns.size(); ++j)
        {
            const PolyLine& r = conns[i]->displayRoute();
            const PolyLine& s = conns[j]->displayRoute();
            for (size_t m = 1; m < r.size(); ++m)
            {
                for (size_t n = 1; n < s.size(); ++n)
                {
                    const Point& p = r.ps[m - 1];
                    const Point& q = r.ps[m];
                    const Point& u = s.ps[n - 1];
                    const Point& v = s.ps[n];
                    if ((orient(p, q, u) * orient(p, q, v) < 0) &&
                            (orient(u, v, p) * orient(u, v, q) < 0))
                    {
                        ++count;
                    }
                }
            }
        }
    }
    return count;
}

bool segmentEntersBox(const Point& a, const Point& b, double minX,
        double minY, double maxX, double maxY, double eps)
{
    // Clip the segment to the closed box (Liang-Barsky), then test the
    // middle of what is left: the clipped part is a segment of the convex
    // box, so it lies inside it if its middle does.
    double t0 = 0.0, t1 = 1.0;
    const double d[2] = { b.x - a.x, b.y - a.y };
    const double lo[2] = { minX - a.x, minY - a.y };
    const double hi[2] = { maxX - a.x, maxY - a.y };
    for (int k = 0; k < 2; ++k)
    {
        if (d[k] == 0.0)
        {
            if ((lo[k] > 0.0) || (hi[k] < 0.0))
            {
                return false;
            }
            continue;
        }
        double tLo = lo[k] / d[k];
        double tHi = hi[k] / d[k];
        if (tLo > tHi)
        {
            std::swap(tLo, tHi);
        }
        t0 = std::max(t0, tLo);
        t1 = std::min(t1, tHi);
    }
    if (t0 > t1)
    {
        return false;
    }
    const double t = (t0 + t1) / 2.0;
    const Point m(a.x + t * d[0], a.y + t * d[1]);
    return (m.x > minX + eps) && (m.x < maxX - eps) &&
            (m.y > minY + eps) && (m.y < maxY - eps);
}

bool routePointBefore(const Polygon& route, const Point& p, Point& before)
{
    // The first segment that ends at, or passes through, `p`.
    for (size_t i = 0; i + 1 < route.size(); ++i)
    {
        const Point& a = route.ps[i];
        if (onSegment(a, route.ps[i + 1], p) && !samePoint(a, p))
        {
            before = a;
            return true;
        }
    }
    return false;
}

bool routePointAfter(const Polygon& route, const Point& p, Point& after)
{
    // The first segment that starts at, or passes through, `p`.
    for (size_t i = 0; i + 1 < route.size(); ++i)
    {
        const Point& b = route.ps[i + 1];
        if (onSegment(route.ps[i], b, p) && !samePoint(b, p))
        {
            after = b;
            return true;
        }
    }
    return false;
}

ConnDirFlags sideOf(const Point& p, const Point& origin)
{
    ConnDirFlags dirs = ConnDirNone;
    if (p.y < origin.y - kEps) dirs |= ConnDirUp;
    if (p.y > origin.y + kEps) dirs |= ConnDirDown;
    if (p.x < origin.x - kEps) dirs |= ConnDirLeft;
    if (p.x > origin.x + kEps) dirs |= ConnDirRight;
    return dirs;
}

ConnDirFlags oppositeDirs(ConnDirFlags dirs)
{
    ConnDirFlags result = ConnDirNone;
    if (dirs & ConnDirUp) result |= ConnDirDown;
    if (dirs & ConnDirDown) result |= ConnDirUp;
    if (dirs & ConnDirLeft) result |= ConnDirRight;
    if (dirs & ConnDirRight) result |= ConnDirLeft;
    return result;
}

std::string dirsToString(ConnDirFlags dirs, const std::string& sep)
{
    if (dirs == ConnDirNone)
    {
        return "None";
    }
    const std::pair<ConnDirFlags, const char *> names[] = {
        { ConnDirUp, "Up" }, { ConnDirDown, "Down" },
        { ConnDirLeft, "Left" }, { ConnDirRight, "Right" },
    };
    std::string s;
    for (const auto& n : names)
    {
        if (dirs & n.first)
        {
            s += (s.empty() ? "" : sep) + n.second;
        }
    }
    return s;
}

namespace Avoid {
    void PrintTo(const Point& p, std::ostream *os) {
        *os << pointToString(p);
    }

    void PrintTo(ConnRef *conn, std::ostream *os) {
        if (!conn) {
            *os << "NULL";
            return;
        }
        *os << "["<< routeToString(conn->displayRoute()) << "]";
    }
}
