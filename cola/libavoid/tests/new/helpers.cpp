#include "helpers.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <locale>
#include <sstream>
#include <utility>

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

double sharedLength(ConnRef *a, ConnRef *b, double eps)
{
    const std::vector<Point>& p = a->displayRoute().ps;
    const std::vector<Point>& q = b->displayRoute().ps;
    double length = 0;
    for (size_t i = 1; i < p.size(); ++i)
    {
        for (size_t j = 1; j < q.size(); ++j)
        {
            length += std::max(0.0,
                    sharedLength(p[i - 1], p[i], q[j - 1], q[j], eps));
        }
    }
    return length;
}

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

SvgLabel::SvgLabel(const Point& at, std::string text)
    : at(at), text(std::move(text))
{
}

SvgLabel::SvgLabel(const ShapeRef *shape, std::string text)
    : text(std::move(text))
{
    Box box = shape->polygon().offsetBoundingBox(0.0);
    at = Point((box.min.x + box.max.x) / 2, (box.min.y + box.max.y) / 2);
}

namespace {

std::string escapeXml(const std::string& text)
{
    std::string s;
    for (char c : text)
    {
        switch (c)
        {
            case '&': s += "&amp;"; break;
            case '<': s += "&lt;"; break;
            case '>': s += "&gt;"; break;
            case '"': s += "&quot;"; break;
            default: s += c;
        }
    }
    return s;
}

// `text` split at '\n', and each line broken between words so that it has
// at most `width` characters, unless a single word is longer.
std::vector<std::string> wrapText(const std::string& text, size_t width)
{
    std::vector<std::string> lines;
    std::istringstream paragraphs(text);
    std::string paragraph;
    while (std::getline(paragraphs, paragraph))
    {
        std::istringstream words(paragraph);
        std::string word, line;
        while (words >> word)
        {
            if (!line.empty() && line.size() + 1 + word.size() > width)
            {
                lines.push_back(line);
                line.clear();
            }
            line += (line.empty() ? "" : " ") + word;
        }
        lines.push_back(line);
    }
    return lines;
}

// A step for the ticks of a ruler `length` long: 1, 2 or 5 times a power of
// ten, giving about 8 ticks.
double rulerStep(double length)
{
    const double raw = length / 8;
    const double power = std::pow(10.0, std::floor(std::log10(raw)));
    for (double multiple : { 1.0, 2.0, 5.0 })
    {
        if (multiple * power >= raw)
        {
            return multiple * power;
        }
    }
    return 10 * power;
}

std::string numberToString(double value)
{
    std::ostringstream s;
    s.imbue(std::locale::classic());
    s << value;
    return s.str();
}

}  // namespace

std::vector<SvgLabel> connEndLabels(const std::vector<ConnRef *>& conns)
{
    std::vector<SvgLabel> labels;
    for (size_t i = 0; i < conns.size(); ++i)
    {
        const std::string name = "c" + std::to_string(i + 1);
        const std::vector<Point>& route = conns[i]->displayRoute().ps;
        labels.push_back(SvgLabel(route.front(), name + " from"));
        labels.push_back(SvgLabel(route.back(), name + " to"));
    }
    return labels;
}

void writeDiagramSvg(Router *router, const std::string& path,
        const std::string& note, const std::vector<SvgLabel>& labels,
        LineReps *markers)
{
    router->outputDiagramSVG(path, markers);
    const std::string file = path + ".svg";
    std::string svg;
    {
        std::ifstream in(file);
        if (!in)
        {
            ADD_FAILURE() << "Can't read " << file;
            return;
        }
        std::ostringstream content;
        content << in.rdbuf();
        svg = content.str();
    }

    // outputDiagramSVG() writes `viewBox="x y w h"` on the <svg> element
    // and ends the file with "</svg>".
    const std::string viewBoxAttr = "viewBox=\"";
    const size_t viewBoxBegin = svg.find(viewBoxAttr);
    const size_t svgEnd = svg.rfind("</svg>");
    if (viewBoxBegin == std::string::npos || svgEnd == std::string::npos)
    {
        ADD_FAILURE() << "No viewBox or </svg> in " << file;
        return;
    }
    const size_t valuesBegin = viewBoxBegin + viewBoxAttr.size();
    const size_t valuesEnd = svg.find('"', valuesBegin);
    double x, y, w, h;
    std::istringstream values(svg.substr(valuesBegin, valuesEnd - valuesBegin));
    values.imbue(std::locale::classic());
    if (!(values >> x >> y >> w >> h))
    {
        ADD_FAILURE() << "Can't parse the viewBox of " << file;
        return;
    }

    // The picture is fitted to what it shows: shapes, routes, clusters,
    // checkpoints and markers. The viewBox of outputDiagramSVG() covers the
    // router's vertices instead, which leaves out clusters and markers, so
    // they could lie outside the picture, and includes the dummy vertices
    // of the orthogonal visibility graph, so a change to that graph that
    // leaves every route the same would move the whole layer.
    double minX = 0, minY = 0, maxX = 0, maxY = 0;
    bool empty = true;
    auto include = [&](const Point& p) {
        minX = empty ? p.x : std::min(minX, p.x);
        minY = empty ? p.y : std::min(minY, p.y);
        maxX = empty ? p.x : std::max(maxX, p.x);
        maxY = empty ? p.y : std::max(maxY, p.y);
        empty = false;
    };
    for (Obstacle *obstacle : router->m_obstacles)
    {
        // outputDiagramSVG() draws shapes only, not junctions.
        if (dynamic_cast<ShapeRef *>(obstacle))
        {
            Box box = obstacle->polygon().offsetBoundingBox(0.0);
            include(box.min);
            include(box.max);
        }
    }
    for (ClusterRef *cluster : router->clusterRefs)
    {
        const PolygonInterface& poly = cluster->polygon();
        for (size_t i = 0; i < poly.size(); ++i)
        {
            include(poly.at(i));
        }
    }
    for (ConnRef *conn : router->connRefs)
    {
        for (const Point& p : conn->displayRoute().ps)
        {
            include(p);
        }
        for (const Checkpoint& checkpoint : conn->routingCheckpoints())
        {
            include(checkpoint.point);
        }
    }
    if (markers)
    {
        for (const LineRep& marker : *markers)
        {
            include(marker.begin);
            include(marker.end);
        }
    }
    for (const SvgLabel& label : labels)
    {
        include(label.at);
    }
    if (!empty)
    {
        // The margin of outputDiagramSVG().
        x = minX - 8;
        y = minY - 8;
        w = maxX - minX + 16;
        h = maxY - minY + 16;
    }

    // The SVG is scaled to fit the window, so text sized in scene units
    // keeps the same size on screen whatever the size of the scene.
    const double fontSize = std::max(w, h) / 45;
    // 0.6 em is the advance of a monospace character: wrapping by it keeps
    // every line within the width.
    const double charWidth = 0.6 * fontSize;
    // Room for the labels' text and the checkpoints' circles (radius
    // fontSize / 2), which are sized by the box itself.
    auto grow = [&](double left, double top, double right, double bottom) {
        const double newX = std::min(x, left);
        const double newY = std::min(y, top);
        w = std::max(x + w, right) - newX;
        h = std::max(y + h, bottom) - newY;
        x = newX;
        y = newY;
    };
    for (const SvgLabel& label : labels)
    {
        const double halfWidth = label.text.size() * charWidth / 2;
        grow(label.at.x - halfWidth, label.at.y - fontSize / 2,
                label.at.x + halfWidth, label.at.y + fontSize / 2);
    }
    for (ConnRef *conn : router->connRefs)
    {
        for (const Checkpoint& checkpoint : conn->routingCheckpoints())
        {
            const Point& p = checkpoint.point;
            grow(p.x - fontSize, p.y - fontSize, p.x + fontSize,
                    p.y + fontSize);
        }
    }
    const size_t minChars = 50;
    if (w < minChars * charWidth)
    {
        x -= (minChars * charWidth - w) / 2;
        w = minChars * charWidth;
    }
    const double margin = fontSize;
    const std::vector<std::string> lines = note.empty() ?
            std::vector<std::string>() :
            wrapText(note, static_cast<size_t>((w - 2 * margin) / charWidth));
    const double lineHeight = 1.3 * fontSize;
    const double diagramBottom = y + h;

    // Rulers along the top and the left edge, with a grid at their ticks
    // behind the diagram, so that coordinates can be read off the picture.
    // The ticks are multiples of the step, and the line x = 0 or y = 0 is
    // darker where it is in view. The corner between the rulers shows
    // which way the axes grow: x to the right, y downward.
    const double step = rulerStep(std::max(w, h));
    const long firstX = static_cast<long>(std::ceil(x / step));
    const long lastX = static_cast<long>(std::floor((x + w) / step));
    const long firstY = static_cast<long>(std::ceil(y / step));
    const long lastY = static_cast<long>(std::floor(diagramBottom / step));
    const double tickFontSize = 0.8 * fontSize;
    const double tickCharWidth = 0.6 * tickFontSize;
    size_t widestY = 0;
    for (long k = firstY; k <= lastY; ++k)
    {
        widestY = std::max(widestY, numberToString(k * step).size());
    }
    const double topBand = 2.4 * fontSize;
    const double leftBand = std::max(2.6 * fontSize,
            widestY * tickCharWidth + 0.5 * fontSize);

    std::ostringstream grid;
    grid.imbue(std::locale::classic());
    grid << "<g id=\"grid\" inkscape:groupmode=\"layer\" "
            "inkscape:label=\"TestGrid\">\n";
    auto gridLine = [&](const std::string& id, long k, const Point& a,
            const Point& b) {
        grid << "<path id=\"" << id << "\" d=\"M " << a.x << " " << a.y
                << " L " << b.x << " " << b.y << "\" style=\"fill: none; "
                "stroke: " << (k == 0 ? "#a0a0a0" : "#e0e0e0")
                << "; stroke-width: " << fontSize / 15 << "px;\" />\n";
    };
    for (long k = firstX; k <= lastX; ++k)
    {
        gridLine("grid-x-" + std::to_string(k), k, Point(k * step, y),
                Point(k * step, diagramBottom));
    }
    for (long k = firstY; k <= lastY; ++k)
    {
        gridLine("grid-y-" + std::to_string(k), k, Point(x, k * step),
                Point(x + w, k * step));
    }
    grid << "</g>\n";

    const std::string textStyle = "font-family: monospace; font-size: ";
    std::ostringstream rulers;
    rulers.imbue(std::locale::classic());
    const std::string tickStyle = textStyle + numberToString(tickFontSize) +
            "px; fill: #707070;";
    for (long k = firstX; k <= lastX; ++k)
    {
        rulers << "<text id=\"ruler-x-" << k << "\" x=\"" << k * step
                << "\" y=\"" << y - topBand / 2 << "\" text-anchor=\"middle\" "
                "dominant-baseline=\"central\" style=\"" << tickStyle << "\">"
                << numberToString(k * step) << "</text>\n";
    }
    for (long k = firstY; k <= lastY; ++k)
    {
        rulers << "<text id=\"ruler-y-" << k << "\" x=\""
                << x - 0.25 * fontSize << "\" y=\"" << k * step
                << "\" text-anchor=\"end\" dominant-baseline=\"central\" "
                "style=\"" << tickStyle << "\">" << numberToString(k * step)
                << "</text>\n";
    }
    {
        const Point o(x - leftBand + 0.4 * fontSize, y - topBand + 0.4 * fontSize);
        const double length = 1.2 * fontSize;
        const double head = 0.3 * fontSize;
        rulers << "<path id=\"axes\" d=\"M " << o.x << " " << o.y << " L "
                << o.x + length << " " << o.y << " M " << o.x + length - head
                << " " << o.y - head << " L " << o.x + length << " " << o.y
                << " L " << o.x + length - head << " " << o.y + head << " M "
                << o.x << " " << o.y << " L " << o.x << " " << o.y + length
                << " M " << o.x - head << " " << o.y + length - head << " L "
                << o.x << " " << o.y + length << " L " << o.x + head << " "
                << o.y + length - head << "\" style=\"fill: none; "
                "stroke: #707070; stroke-width: " << fontSize / 10
                << "px;\" />\n";
        rulers << "<text id=\"axes-x\" x=\"" << o.x + length + 0.25 * fontSize
                << "\" y=\"" << o.y << "\" dominant-baseline=\"central\" "
                "style=\"" << tickStyle << "\">x</text>\n";
        rulers << "<text id=\"axes-y\" x=\"" << o.x + 0.5 * fontSize
                << "\" y=\"" << o.y + length << "\" dominant-baseline=\"central\" "
                "style=\"" << tickStyle << "\">y</text>\n";
    }

    if (!lines.empty())
    {
        h += margin + lines.size() * lineHeight;
    }

    std::ostringstream layer;
    layer.imbue(std::locale::classic());
    layer << "<g id=\"notes\" inkscape:groupmode=\"layer\" "
            "inkscape:label=\"TestNotes\">\n";
    for (ClusterRef *cluster : router->clusterRefs)
    {
        const PolygonInterface& poly = cluster->polygon();
        layer << "<path id=\"note-cluster-" << cluster->id() << "\" d=\"";
        for (size_t i = 0; i < poly.size(); ++i)
        {
            layer << (i == 0 ? "M " : "L ") << poly.at(i).x << " "
                    << poly.at(i).y << " ";
        }
        layer << "Z\" style=\"fill: none; stroke: #1f5fbf; "
                "stroke-width: 1px; stroke-dasharray: 4 3;\" />\n";
    }
    for (ConnRef *conn : router->connRefs)
    {
        const std::vector<Checkpoint> checkpoints = conn->routingCheckpoints();
        for (size_t i = 0; i < checkpoints.size(); ++i)
        {
            layer << "<circle id=\"note-checkpoint-" << conn->id() << "-" << i
                    << "\" cx=\"" << checkpoints[i].point.x << "\" cy=\""
                    << checkpoints[i].point.y << "\" r=\"" << fontSize / 2
                    << "\" style=\"fill: none; stroke: red; "
                    "stroke-width: 1px;\" />\n";
        }
    }
    layer << rulers.str();
    for (size_t i = 0; i < labels.size(); ++i)
    {
        layer << "<text id=\"note-label-" << i << "\" x=\"" << labels[i].at.x
                << "\" y=\"" << labels[i].at.y << "\" text-anchor=\"middle\" "
                "dominant-baseline=\"central\" style=\"" << textStyle
                << fontSize << "px; fill: #1f5fbf; paint-order: stroke; "
                "stroke: white; stroke-width: " << fontSize / 4 << "px;\">"
                << escapeXml(labels[i].text) << "</text>\n";
    }
    for (size_t i = 0; i < lines.size(); ++i)
    {
        layer << "<text id=\"note-text-" << i << "\" x=\"" << x + margin
                << "\" y=\"" << diagramBottom + margin + i * lineHeight
                << "\" dominant-baseline=\"hanging\" style=\"" << textStyle
                << fontSize << "px; fill: black; white-space: pre;\">"
                << escapeXml(lines[i]) << "</text>\n";
    }
    layer << "</g>\n";

    std::ostringstream viewBox;
    viewBox.imbue(std::locale::classic());
    viewBox << x - leftBand << " " << y - topBand << " " << w + leftBand
            << " " << h + topBand;
    svg.insert(svgEnd, layer.str());
    // The grid goes first, under the diagram.
    const size_t svgTagEnd = svg.find('>', svg.find("<svg")) + 1;
    svg.insert(svgTagEnd, "\n" + grid.str());
    svg.replace(valuesBegin, valuesEnd - valuesBegin, viewBox.str());

    std::ofstream out(file, std::ios::trunc);
    out << svg;
    if (!out)
    {
        ADD_FAILURE() << "Can't write " << file;
    }
}

void addCheckpointDirectionMarkers(LineReps& markers, const Point& cp,
        ConnDirFlags arrival, ConnDirFlags departure)
{
    const double length = 40;
    const double head = 8;
    for (bool isArrival : { true, false })
    {
        const ConnDirFlags dirs = isArrival ? arrival : departure;
        for (ConnDirFlags side : { ConnDirUp, ConnDirDown, ConnDirLeft,
                ConnDirRight })
        {
            if (!(dirs & side))
            {
                continue;
            }
            Point u = unitTowards(side);
            Point outer(cp.x + length * u.x, cp.y + length * u.y);
            Point from = isArrival ? outer : cp;
            Point to = isArrival ? cp : outer;
            // The direction of travel, and the two strokes of the arrowhead
            // at `to`, each 45 degrees off the shaft.
            double dx = isArrival ? -u.x : u.x;
            double dy = isArrival ? -u.y : u.y;
            markers.push_back({ from, to });
            markers.push_back({ to, Point(to.x - head * (dx + dy),
                    to.y - head * (dy - dx)) });
            markers.push_back({ to, Point(to.x - head * (dx - dy),
                    to.y - head * (dy + dx)) });
        }
    }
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
