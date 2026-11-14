#include "eval/Loops.h"

#include <cmath>
#include <map>
#include <numbers>

namespace rc::eval {

std::vector<std::pair<double, double>> samplePolyline(const EntityGeometry& g, int segments) {
    std::vector<std::pair<double, double>> p;
    auto& v = g.v;
    switch (g.kind) {
    case EntityKind::Line:
        p = {{v[0], v[1]}, {v[2], v[3]}};
        break;
    case EntityKind::Circle:
        for (int i = 0; i <= 2 * segments; ++i) {
            double a = 2 * std::numbers::pi * i / (2 * segments);
            p.push_back({v[0] + v[2] * std::cos(a), v[1] + v[2] * std::sin(a)});
        }
        break;
    case EntityKind::Arc: {
        double a0 = v[3], a1 = v[4];
        double sweep = std::fmod(a1 - a0, 2 * std::numbers::pi);
        if (sweep <= 0) sweep += 2 * std::numbers::pi;
        for (int i = 0; i <= segments; ++i) {
            double a = a0 + sweep * i / segments;
            p.push_back({v[0] + v[2] * std::cos(a), v[1] + v[2] * std::sin(a)});
        }
        break;
    }
    case EntityKind::Bezier: {
        size_t n = v.size() / 2;
        for (int i = 0; i <= segments; ++i) {
            double t = double(i) / segments;
            std::vector<double> X(n), Y(n);
            for (size_t k = 0; k < n; ++k) { X[k] = v[2 * k]; Y[k] = v[2 * k + 1]; }
            for (size_t level = 1; level < n; ++level)
                for (size_t k = 0; k + level < n; ++k) {
                    X[k] = (1 - t) * X[k] + t * X[k + 1];
                    Y[k] = (1 - t) * Y[k] + t * Y[k + 1];
                }
            p.push_back({X[0], Y[0]});
        }
        break;
    }
    case EntityKind::ExpressionCurve:
        for (size_t i = 0; i + 1 < g.polyline.size(); i += 2) p.push_back({g.polyline[i], g.polyline[i + 1]});
        break;
    case EntityKind::Rectangle:   // counter-clockwise from the bottom-left corner, closed
        p = {{v[0], v[1]}, {v[2], v[1]}, {v[2], v[3]}, {v[0], v[3]}, {v[0], v[1]}};
        break;
    case EntityKind::Point: break;
    }
    return p;
}

bool Loop::contains(double x, double y) const {
    bool inside = false;
    for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        auto [xi, yi] = polygon[i];
        auto [xj, yj] = polygon[j];
        if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) inside = !inside;
    }
    return inside;
}

namespace {
double shoelace(const std::vector<std::pair<double, double>>& p) {
    double a = 0;
    for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) a += p[j].first * p[i].second - p[i].first * p[j].second;
    return a / 2;
}
} // namespace

LoopResult findLoops(const std::vector<EntityGeometry>& entities) {
    LoopResult res;
    struct Edge {
        const EntityGeometry* g;
        int a, b;   // vertex ids of start and end
        bool used = false;
    };
    std::vector<std::pair<double, double>> vertices;
    auto vertexOf = [&](double x, double y) {
        for (size_t i = 0; i < vertices.size(); ++i)
            if (std::hypot(vertices[i].first - x, vertices[i].second - y) <= kCoincidenceTolerance) return int(i);
        vertices.push_back({x, y});
        return int(vertices.size()) - 1;
    };
    std::vector<Edge> edges;
    for (auto& g : entities) {
        if (g.construction || g.kind == EntityKind::Point) continue;
        if (g.kind == EntityKind::Circle || g.kind == EntityKind::Rectangle) {
            Loop l;
            l.entities = {g.name};
            l.reversed = {false};
            l.polygon = samplePolyline(g, 64);
            l.polygon.pop_back();
            l.signedArea = shoelace(l.polygon);
            res.loops.push_back(l);
            continue;
        }
        auto pts = samplePolyline(g);
        if (pts.size() < 2) continue;
        int a = vertexOf(pts.front().first, pts.front().second);
        int b = vertexOf(pts.back().first, pts.back().second);
        edges.push_back({&g, a, b});
    }
    std::map<int, std::vector<int>> incident;
    for (size_t i = 0; i < edges.size(); ++i) {
        incident[edges[i].a].push_back(int(i));
        if (edges[i].b != edges[i].a) incident[edges[i].b].push_back(int(i));
    }
    for (auto& [v, list] : incident) {
        if (list.size() > 2) {
            std::string names;
            for (int e : list) names += (names.empty() ? "`" : ", `") + edges[size_t(e)].g->name + "`";
            res.problems.push_back("the end point at (" + std::to_string(vertices[size_t(v)].first) + ", " +
                                   std::to_string(vertices[size_t(v)].second) + ") joins " + std::to_string(list.size()) +
                                   " curves (" + names + "); a profile needs exactly two at each end point");
        }
    }
    for (size_t start = 0; start < edges.size(); ++start) {
        if (edges[start].used) continue;
        Loop l;
        int cur = int(start);
        int vertex = edges[start].a;
        bool closed = false;
        while (true) {
            Edge& e = edges[size_t(cur)];
            e.used = true;
            bool rev = e.a != vertex;
            l.entities.push_back(e.g->name);
            l.reversed.push_back(rev);
            auto pts = samplePolyline(*e.g);
            if (rev) std::reverse(pts.begin(), pts.end());
            for (size_t i = 0; i + 1 < pts.size(); ++i) {
                l.polygon.push_back(pts[i]);
                l.segmentEntity.push_back(int(l.entities.size()) - 1);
            }
            vertex = rev ? e.a : e.b;
            if (vertex == edges[start].a) { closed = true; break; }
            int next = -1;
            for (int cand : incident[vertex])
                if (!edges[size_t(cand)].used) { next = cand; break; }
            if (next < 0) break;
            cur = next;
        }
        if (closed && l.polygon.size() >= 3) {
            l.signedArea = shoelace(l.polygon);
            res.loops.push_back(l);
        } else {
            std::string names;
            for (auto& n : l.entities) names += (names.empty() ? "`" : ", `") + n + "`";
            res.problems.push_back("the chain " + names + " is open: its end points do not meet");
        }
    }
    return res;
}

} // namespace rc::eval
