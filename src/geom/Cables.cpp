#include "geom/Cables.h"

#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"
#include "eval/Loops.h"
#include "expr/Units.h"
#include "geom/Build.h"
#include "solver/Profile.h"

#include <chrono>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS_Vertex.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <Bnd_Box.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rc::geom {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

std::string mm(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.3g mm", v);
    return buf;
}

std::string deg(double rad) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.1f deg", rad * 180.0 / M_PI);
    return buf;
}

// The signed angle turning a to b about the unit axis n (a and b normal to n).
double signedAngle(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& n) {
    return std::atan2(a.cross(b).dot(n), a.dot(b));
}

// v without its component along unit u, normalised; zero if v is (nearly) along u.
Eigen::Vector3d normalPart(const Eigen::Vector3d& v, const Eigen::Vector3d& u) {
    Eigen::Vector3d w = v - v.dot(u) * u;
    double n = w.norm();
    return n < 1e-9 ? Eigen::Vector3d::Zero() : Eigen::Vector3d(w / n);
}

} // namespace

double CableSection::halfWidth() const {
    double h = 0;
    for (auto& w : wires) {
        h = std::max(h, std::abs(w.y) + w.r);
        for (auto& p : w.ring) h = std::max(h, std::abs(w.y + p.x()));
    }
    return h;
}

double CableSection::halfThickness() const {
    double h = 0;
    for (auto& w : wires) {
        h = std::max(h, std::abs(w.z) + w.r);
        for (auto& p : w.ring) h = std::max(h, std::abs(w.z + p.y()));
    }
    return h;
}

namespace {

// [CAB-8] A wire that is a closed loop of the section, not one circle: its pieces, ring and centroid, in the cable's
// (Y, Z). Empty `why` when done.
void loopWire(const eval::Loop& loop, const std::vector<eval::EntityGeometry>& entities, const eval::Placement& plane,
              CableSection::Wire& w, std::string& why) {
    struct Seg {
        Eigen::Vector2d a, m, b;
        bool arc = false;
    };
    auto yz = [&](double u, double v) {
        const Eigen::Vector3d p = plane.toWorld(u, v);
        return Eigen::Vector2d(p.y(), p.z());
    };
    std::vector<Seg> segs;
    std::vector<Eigen::Vector2d> ring;
    for (size_t i = 0; i < loop.entities.size(); ++i) {
        const eval::EntityGeometry* g = nullptr;
        for (auto& e : entities)
            if (e.name == loop.entities[i]) g = &e;
        if (!g) {
            why = "entity " + q(loop.entities[i]) + " has no geometry";
            return;
        }
        const bool rev = i < loop.reversed.size() && loop.reversed[i];
        auto pts = eval::samplePolyline(*g, g->kind == EntityKind::Arc ? 8 : 16);
        if (rev) std::reverse(pts.begin(), pts.end());
        if (g->kind == EntityKind::Arc) {
            segs.push_back({yz(pts.front().first, pts.front().second), yz(pts[4].first, pts[4].second),
                            yz(pts.back().first, pts.back().second), true});
        } else {   // lines (and a rectangle's sides) as they are; other curves as a polyline
            for (size_t k = 0; k + 1 < pts.size(); ++k)
                segs.push_back({yz(pts[k].first, pts[k].second), {}, yz(pts[k + 1].first, pts[k + 1].second), false});
        }
        for (size_t k = 0; k + 1 < pts.size(); ++k) {
            ring.push_back(yz(pts[k].first, pts[k].second));
            if (g->kind == EntityKind::Line || g->kind == EntityKind::Rectangle)   // a flat side may pass nearest the bend's centre
                for (int j = 1; j < 4; ++j) {
                    const double u = j / 4.0;
                    ring.push_back(yz(pts[k].first + u * (pts[k + 1].first - pts[k].first),
                                      pts[k].second + u * (pts[k + 1].second - pts[k].second)));
                }
        }
    }
    if (segs.size() < 2 || ring.size() < 3) {
        why = "its loop is too small to sweep";
        return;
    }
    // Area and centroid (shoelace), then counter-clockwise in (Y, Z).
    double area = 0;
    Eigen::Vector2d c = Eigen::Vector2d::Zero();
    for (size_t k = 0; k < ring.size(); ++k) {
        const Eigen::Vector2d &p = ring[k], &n = ring[(k + 1) % ring.size()];
        const double cr = p.x() * n.y() - n.x() * p.y();
        area += cr;
        c += (p + n) * cr;
    }
    if (std::abs(area) < 1e-9) {
        why = "its loop encloses no area";
        return;
    }
    c /= 3 * area;
    if (area < 0) {
        std::reverse(segs.begin(), segs.end());
        for (auto& sg : segs) std::swap(sg.a, sg.b);
        std::reverse(ring.begin(), ring.end());
    }
    w.y = c.x();
    w.z = c.y();
    w.r = 0;
    for (auto& sg : segs) w.outline.push_back({sg.a - c, sg.m - c, sg.arc});
    for (auto& p : ring) w.ring.push_back(p - c);
}

} // namespace

std::optional<CableSection> cableSection(const Project& project, const std::string& cable, std::string& why) {
    const Component* c = project.component(cable);
    if (!c) {
        why = "there is no Component " + q(cable);
        return std::nullopt;
    }
    if (!c->cable) {
        why = "Component " + q(cable) + " does not define a cable (it has no <cable> element)";
        return std::nullopt;
    }
    const CableDef& def = *c->cable;
    if (!c->sketch(def.section)) {
        why = "cable " + q(cable) + ": its section sketch " + q(def.section) + " does not exist";
        return std::nullopt;
    }
    if (def.wires.empty()) {
        why = "cable " + q(cable) + " has no wires";
        return std::nullopt;
    }
    try {
        eval::ComponentSystem cs(project, *c, project.resolvedFor(cable));
        eval::Placement plane = cs.anchors().sketchPlane(def.section);
        if (std::abs(std::abs(plane.z.x()) - 1) > 1e-6) {
            why = "cable " + q(cable) + ": the section sketch " + q(def.section) +
                  " must lie on a plane normal to the Component's X axis (e.g. origin.yz): the cable runs along X";
            return std::nullopt;
        }
        auto geometry = cs.sketchGeometry();
        const auto& entities = geometry[def.section];
        CableSection sec;
        std::optional<eval::LoopResult> loops;
        std::vector<const eval::Loop*> used;
        for (auto& w : def.wires) {
            const eval::EntityGeometry* g = nullptr;
            for (auto& e : entities)
                if (e.name == w.entity) g = &e;
            const Material* m = project.material(w.material);
            if (!m) {
                why = "cable " + q(cable) + ": wire " + q(w.entity) + " names material " + q(w.material) + ", which does not exist";
                return std::nullopt;
            }
            if (g && g->kind == EntityKind::Circle && g->v.size() >= 3) {
                Eigen::Vector3d p = plane.toWorld(g->v[0], g->v[1]);
                CableSection::Wire cw;
                cw.name = w.entity;
                cw.material = w.material;
                cw.colour = m->colour;
                cw.y = p.y();
                cw.z = p.z();
                cw.r = g->v[2];
                sec.wires.push_back(cw);
                continue;
            }
            // [CAB-8] Any entity of another closed loop: that loop.
            if (!loops) loops = eval::findLoops(entities);
            const eval::Loop* loop = nullptr;
            if (g)
                for (auto& l : loops->loops)
                    for (auto& e : l.entities)
                        if (e == w.entity) loop = &l;
            if (!loop) {
                why = "cable " + q(cable) + ": wire " + q(w.entity) + " is neither a circle nor part of a closed loop of sketch " +
                      q(def.section) + (g ? (loops->problems.empty() ? "" : " (" + loops->problems[0] + ")") : " (there is no such entity)");
                return std::nullopt;
            }
            if (std::find(used.begin(), used.end(), loop) != used.end()) {
                why = "cable " + q(cable) + ": wire " + q(w.entity) + " is in the same loop as another wire: name each loop once";
                return std::nullopt;
            }
            used.push_back(loop);
            CableSection::Wire cw;
            cw.name = w.entity;
            cw.material = w.material;
            cw.colour = m->colour;
            std::string bad;
            loopWire(*loop, entities, plane, cw, bad);
            if (!bad.empty()) {
                why = "cable " + q(cable) + ": wire " + q(w.entity) + ": " + bad;
                return std::nullopt;
            }
            sec.wires.push_back(cw);
        }
        // [CAB-6] The limits, in the cable's own Component (its dimensions).
        if (!def.minBendFlat.empty()) sec.minBendFlat = cs.evaluateScalar(def.minBendFlat, expr::kLength, "cable " + q(cable) + " min_bend_flat");
        if (!def.minBendEdgewise.empty())
            sec.minBendEdgewise = cs.evaluateScalar(def.minBendEdgewise, expr::kLength, "cable " + q(cable) + " min_bend_edgewise");
        if (!def.maxTwist.empty()) sec.maxTwist = cs.evaluateScalar(def.maxTwist, expr::kNone, "cable " + q(cable) + " max_twist");
        return sec;
    } catch (const Rejection& e) {
        why = "cable " + q(cable) + ": " + e.problem.message;
        return std::nullopt;
    }
}

// Keep in sync with layPath() in src/export/webgl/cables.js: the HTML export [EXM-7] lays cables with a JS copy of this
// function's geometry (not its checks); the WebGL test in tests/sandbox compares the two.
std::optional<RoutePath> routePath(eval::ComponentSystem& cs, const Route& route, const CableSection* section,
                                   std::vector<Problem>& problems) {
    const std::string what = "route " + q(route.name);
    auto fail = [&](const std::string& msg, const std::string& hint) -> std::optional<RoutePath> {
        Problem p;
        p.code = "route_invalid";
        p.component = cs.component().qualifiedName;
        p.message = what + ": " + msg;
        p.hint = hint;
        p.guide = "cables";
        p.members = {route.name};
        problems.push_back(p);
        return std::nullopt;
    };
    // [CAB-7] Stations: the two ends, corners (a via with a bend radius: the cable rounds it) and through frames
    // (the cable passes through the origin along +X).
    enum class Kind { End, Corner, Through };
    struct Station {
        std::string name;
        eval::Placement f;
        double r = 0;
        Kind kind = Kind::End;
    };
    std::vector<Station> st;
    try {
        auto frame = [&](const std::string& a, const std::string& role) {
            eval::Placement p = cs.anchors().evaluate(a, what + " " + role);
            if (p.type != "frame") throw reject("route_invalid", what + ": " + role + " " + q(a) + " is a " + p.type + ", not a frame");
            return p;
        };
        st.push_back({route.from, frame(route.from, "from"), 0, Kind::End});
        for (auto& v : route.via) {
            Station s{v.anchor, frame(v.anchor, "via"), 0, v.through ? Kind::Through : Kind::Corner};
            if (!v.through) s.r = cs.evaluateScalar(v.bendRadius, expr::kLength, what + " bend radius at " + q(v.anchor));
            st.push_back(s);
        }
        st.push_back({route.to, frame(route.to, "to"), 0, Kind::End});
    } catch (const Rejection& e) {
        std::string m = e.problem.message;
        if (m.rfind(what + ": ", 0) == 0) m = m.substr(what.size() + 2);
        return fail(m, e.problem.hint.empty() ? "a route's from, via and to are frame anchors of this Component or "
                                                "anchors its instances expose (\"servo.cable_exit_frame\")"
                                              : e.problem.hint);
    }
    const size_t n = st.size();
    // [CAB-7] A span between a through frame and a neighbour that is not a corner is a curve (a cubic Bezier leaving
    // and arriving along both frames' X); every other span is straight.
    std::vector<bool> curve(n - 1, false);
    for (size_t i = 0; i + 1 < n; ++i)
        curve[i] = st[i].kind != Kind::Corner && st[i + 1].kind != Kind::Corner &&
                   (st[i].kind == Kind::Through || st[i + 1].kind == Kind::Through);
    std::vector<Eigen::Vector3d> d(n - 1);
    std::vector<double> L(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) {
        Eigen::Vector3d v = st[i + 1].f.origin - st[i].f.origin;
        L[i] = v.norm();
        if (L[i] < 1e-6)
            return fail(q(st[i].name) + " and " + q(st[i + 1].name) + " are at the same point", "move one of the frames");
        d[i] = v / L[i];
    }
    std::vector<double> theta(n, 0), tl(n, 0);
    for (size_t i = 1; i + 1 < n; ++i) {
        if (st[i].kind != Kind::Corner) continue;
        theta[i] = std::acos(std::clamp(d[i - 1].dot(d[i]), -1.0, 1.0));
        if (theta[i] > M_PI - 1e-3)
            return fail("the cable turns straight back at " + q(st[i].name), "move the via so the route goes on past it");
        if (st[i].r <= 0)
            return fail("the bend radius at " + q(st[i].name) + " must be positive", "give a bend radius larger than the cable's half width");
        tl[i] = theta[i] < 1e-9 ? 0 : st[i].r * std::tan(theta[i] / 2);
    }
    for (size_t i = 0; i + 1 < n; ++i)
        if (!curve[i] && tl[i] + tl[i + 1] > L[i] + 1e-9)
            return fail("between " + q(st[i].name) + " and " + q(st[i + 1].name) + " there are " + mm(L[i]) +
                            ", the bends there need " + mm(tl[i] + tl[i + 1]) + " of straight run",
                        "use smaller bend radii there, or move the frames further apart");

    RoutePath out;
    // Ribbon direction at the start: `from`'s Y normal to the way the cable leaves (its Z if Y is along it).
    const Eigen::Vector3d dir0 = curve[0] ? Eigen::Vector3d(st[0].f.x.normalized()) : d[0];
    Eigen::Vector3d y0 = normalPart(st[0].f.y, dir0);
    if (y0.isZero()) y0 = normalPart(st[0].f.z, dir0);
    if (y0.isZero()) y0 = dir0.unitOrthogonal();
    // Untwisted samples (the ribbon carried along without turning about the direction of travel); the
    // stations' twist targets are collected on the way. [CAB-4] A via's Y holds through its whole bend (a target
    // where the arc starts and one where it ends): the ribbon twists on the straight runs and curves only. Twisting
    // inside a tight bend swings the outer wires across the bend's centre, where they fold through each other.
    std::vector<Eigen::Vector3d> P, X, Y0;
    std::vector<double> S;
    struct Target {
        size_t sample;
        Eigen::Vector3d wanted;   // the frame's Y
        size_t station;
    };
    std::vector<Target> targets;
    struct Arc {
        size_t bend, first, last;   // samples first..last lie on the arc
        Eigen::Vector3d centre, axis;
    };
    std::vector<Arc> arcs;
    struct Curve {
        size_t bend, first, last;
        std::vector<double> r;               // radius of curvature at each sample (huge where straight)
        std::vector<Eigen::Vector3d> normal; // towards the centre of curvature
    };
    std::vector<Curve> curves;
    double s = 0;
    auto push = [&](const Eigen::Vector3d& p, const Eigen::Vector3d& x, const Eigen::Vector3d& y) {
        if (!P.empty()) s += (p - P.back()).norm();
        P.push_back(p);
        X.push_back(x);
        Y0.push_back(y);
        S.push_back(s);
    };
    Eigen::Vector3d yCur = y0;
    push(st[0].f.origin, dir0, yCur);
    targets.push_back({0, st[0].f.y, 0});
    for (size_t i = 0; i + 1 < n; ++i) {
        const size_t j = i + 1;   // the station this span arrives at
        if (curve[i]) {
            // [CAB-7] Cubic Bezier: handles along the frames' X, a third of the chord long.
            const Eigen::Vector3d p0 = st[i].f.origin, p3 = st[j].f.origin;
            const double h = L[i] / 3;
            const Eigen::Vector3d p1 = p0 + h * st[i].f.x.normalized(), p2 = p3 - h * st[j].f.x.normalized();
            auto at = [&](double t) {
                const double u = 1 - t;
                return Eigen::Vector3d(u * u * u * p0 + 3 * u * u * t * p1 + 3 * u * t * t * p2 + t * t * t * p3);
            };
            auto d1 = [&](double t) {
                const double u = 1 - t;
                return Eigen::Vector3d(3 * u * u * (p1 - p0) + 6 * u * t * (p2 - p1) + 3 * t * t * (p3 - p2));
            };
            auto d2 = [&](double t) { return Eigen::Vector3d(6 * (1 - t) * (p2 - 2 * p1 + p0) + 6 * t * (p3 - 2 * p2 + p1)); };
            double approx = (p1 - p0).norm() + (p2 - p1).norm() + (p3 - p2).norm();
            const int m = std::max(16, int(std::ceil(approx / 0.25)));
            Curve cv;
            cv.bend = out.bends.size();
            cv.first = P.size() - 1;
            RouteBend bend;
            bend.via = st[i].name;
            bend.to = st[j].name;
            out.bends.push_back(bend);
            auto curvature = [&](double t) {
                const Eigen::Vector3d a = d1(t), b = d2(t);
                const double sp = a.norm(), k = sp < 1e-12 ? 0 : a.cross(b).norm() / (sp * sp * sp);
                Eigen::Vector3d nrm = sp < 1e-12 ? Eigen::Vector3d::Zero() : normalPart(b, a / sp);
                cv.r.push_back(k < 1e-12 ? 1e12 : 1 / k);
                cv.normal.push_back(nrm);
            };
            curvature(0);
            for (int k = 1; k <= m; ++k) {
                const double t = double(k) / m;
                Eigen::Vector3d x = d1(t);
                x = x.norm() < 1e-12 ? X.back() : Eigen::Vector3d(x.normalized());
                // Parallel transport: the ribbon turns with the direction, without twisting about it.
                yCur = Eigen::Quaterniond::FromTwoVectors(X.back(), x) * yCur;
                yCur = normalPart(yCur, x);
                push(at(t), x, yCur);
                curvature(t);
            }
            cv.last = P.size() - 1;
            curves.push_back(std::move(cv));
        } else {
            const Eigen::Vector3d a = st[i].f.origin + tl[i] * d[i], b = st[j].f.origin - tl[j] * d[i];
            if (!X.empty() && (X.back() - d[i]).norm() > 1e-9) {   // after a curve or at a through frame: turn the ribbon with it
                yCur = normalPart(Eigen::Quaterniond::FromTwoVectors(X.back(), d[i]) * yCur, d[i]);
                X.back() = d[i];
                Y0.back() = yCur;
            }
            const double len = (b - a).norm();
            const int m = std::max(1, int(std::ceil(len / 0.5)));
            for (int k = 1; k <= m; ++k) push(a + (b - a) * (double(k) / m), d[i], yCur);
        }
        if (j + 1 == n) break;   // the last span ends at `to`
        if (st[j].kind != Kind::Corner || tl[j] == 0) {
            targets.push_back({P.size() - 1, st[j].f.y, j});
            continue;
        }
        const Eigen::Vector3d din = d[i], dout = d[j];
        const Eigen::Vector3d nIn = normalPart(dout, din);   // towards the centre at the arc's start
        const Eigen::Vector3d axis = din.cross(nIn);
        const double r = st[j].r, th = theta[j];
        const Eigen::Vector3d b = P.back();
        const Eigen::Vector3d C = b + r * nIn;
        const int steps = std::max(2, int(std::ceil(std::max(th / (5.0 * M_PI / 180), r * th / 0.5))));
        const Eigen::Vector3d yStart = yCur;
        targets.push_back({P.size() - 1, st[j].f.y, j});
        Arc arc{out.bends.size(), P.size() - 1, 0, C, axis};
        for (int k = 1; k <= steps; ++k) {
            const double phi = th * k / steps;
            const Eigen::Vector3d p = C - r * std::cos(phi) * nIn + r * std::sin(phi) * din;
            const Eigen::Vector3d x = std::cos(phi) * din + std::sin(phi) * nIn;
            yCur = Eigen::AngleAxisd(phi, axis) * yStart;
            push(p, x, yCur);
        }
        arc.last = P.size() - 1;
        arcs.push_back(arc);
        targets.push_back({P.size() - 1, st[j].f.y, j});
        RouteBend bend;
        bend.via = st[j].name;
        bend.radius = r;
        bend.angle = th;
        out.bends.push_back(bend);
    }
    targets.push_back({P.size() - 1, st[n - 1].f.y, n - 1});
    out.length = s;

    // Twist: at each target the angle (about the direction of travel) from the carried ribbon to the frame's Y;
    // at most half a turn from one target to the next; eased between them.
    std::vector<double> alpha(targets.size(), 0);
    for (size_t k = 0; k < targets.size(); ++k) {
        const size_t i = targets[k].sample;
        Eigen::Vector3d want = normalPart(targets[k].wanted, X[i]);
        double raw = want.isZero() ? (k ? alpha[k - 1] : 0) : signedAngle(Y0[i], want, X[i]);
        if (k == 0) alpha[k] = raw;
        else alpha[k] = alpha[k - 1] + std::remainder(raw - alpha[k - 1], 2 * M_PI);
    }
    out.p = P;
    out.x = X;
    out.s = S;
    out.y.resize(P.size());
    size_t seg = 0;
    for (size_t i = 0; i < P.size(); ++i) {
        while (seg + 1 < targets.size() - 1 && targets[seg + 1].sample <= i) ++seg;
        const size_t i0 = targets[seg].sample, i1 = targets[std::min(seg + 1, targets.size() - 1)].sample;
        double a = alpha[seg];
        if (i1 > i0 && S[i1] > S[i0]) {
            double u = std::clamp((S[i] - S[i0]) / (S[i1] - S[i0]), 0.0, 1.0);
            u = u * u * (3 - 2 * u);   // eased in and out: no kink in the outer wires where the twist rate changes
            a = alpha[seg] + u * (alpha[std::min(seg + 1, targets.size() - 1)] - alpha[seg]);
        }
        out.y[i] = Eigen::AngleAxisd(a, X[i]) * Y0[i];
    }
    // Per straight run or curve between stations: from where the cable leaves one (its bend's end) to where it
    // reaches the next (its bend's start).
    for (size_t k = 0; k + 1 < targets.size(); ++k)
        if (targets[k + 1].station == targets[k].station + 1)
            out.twists.push_back({st[targets[k].station].name, st[targets[k + 1].station].name, alpha[k + 1] - alpha[k],
                                  S[targets[k + 1].sample] - S[targets[k].sample]});

    auto folds = [&](const RouteBend& bend, const CableSection::Wire& w, double radial, double wr) {
        return fail((bend.to.empty() ? "at " + q(bend.via) : "on the curve from " + q(bend.via) + " to " + q(bend.to)) + " wire " +
                        q(w.name) + " would fold: it comes " + mm(radial) + " from the centre of the bend, less than its " +
                        (w.round() ? "radius " : "reach towards the centre ") + mm(wr),
                    bend.to.empty() ? "use a larger bend radius there (this bend is " + deg(bend.axisToRibbon) +
                                          " from flat; an edgewise bend needs more than half the ribbon's width), or turn the via's Y "
                                          "along the bend's axis for a flat bend"
                                    : "move the two frames further apart, or turn their X so the curve bends less");
    };
    // Corners: how the ribbon lies in each, and the tightest wire anywhere along it.
    for (const Arc& arc : arcs) {
        RouteBend& bend = out.bends[arc.bend];
        const size_t mid = (arc.first + arc.last) / 2;
        bend.axisToRibbon = std::acos(std::clamp(std::abs(arc.axis.dot(out.y[mid])), 0.0, 1.0));
        bend.innermost = bend.radius;
        if (!section) continue;
        for (size_t i = arc.first; i <= arc.last; ++i) {
            const Eigen::Vector3d y = out.y[i], z = out.x[i].cross(y);
            for (auto& w : section->wires) {
                Eigen::Vector3d v = out.p[i] + w.y * y + w.z * z - arc.centre;
                v -= v.dot(arc.axis) * arc.axis;
                const double radial = v.norm();
                bend.innermost = std::min(bend.innermost, radial);
                double reach = w.r;   // [CAB-8] a loop: how far its outline comes towards the centre (signed)
                if (radial > 1e-12)
                    for (auto& o : w.ring) reach = std::max(reach, -(o.x() * y + o.y() * z).dot(v / radial));
                if (radial - reach <= 1e-3) return folds(bend, w, radial, reach);
            }
        }
    }
    // [CAB-7] Curves: the tightest point, how the ribbon lies there, the tightest wire anywhere along it.
    for (const Curve& cv : curves) {
        RouteBend& bend = out.bends[cv.bend];
        size_t tight = 0;
        for (size_t k = 0; k < cv.r.size(); ++k)
            if (cv.r[k] < cv.r[tight]) tight = k;
        bend.radius = cv.r[tight];
        bend.innermost = bend.radius;
        double turn = 0;
        for (size_t i = cv.first; i < cv.last; ++i) turn += std::acos(std::clamp(out.x[i].dot(out.x[i + 1]), -1.0, 1.0));
        bend.angle = turn;
        const size_t ti = cv.first + tight;
        const Eigen::Vector3d axis = out.x[ti].cross(cv.normal[tight]);
        bend.axisToRibbon = axis.norm() < 1e-9 ? 0 : std::acos(std::clamp(std::abs(axis.normalized().dot(out.y[ti])), 0.0, 1.0));
        if (!section) continue;
        for (size_t k = 0; k < cv.r.size(); ++k) {
            if (cv.r[k] > 1e9) continue;
            const size_t i = cv.first + k;
            const Eigen::Vector3d y = out.y[i], z = out.x[i].cross(y);
            for (auto& w : section->wires) {
                const double radial = cv.r[k] - (w.y * y + w.z * z).dot(cv.normal[k]);
                bend.innermost = std::min(bend.innermost, radial);
                double reach = w.r;   // [CAB-8]
                for (auto& o : w.ring) reach = std::max(reach, (o.x() * y + o.y() * z).dot(cv.normal[k]));
                if (radial - reach <= 1e-3) return folds(bend, w, radial, reach);
            }
        }
    }
    // A curve that does not bend (its frames in line) is not a bend.
    std::erase_if(out.bends, [](const RouteBend& b) { return !b.to.empty() && b.angle < 1e-3; });
    // [CAB-7] Through frames next to a straight run: the run should follow their X.
    for (size_t j = 1; j + 1 < n; ++j) {
        if (st[j].kind != Kind::Through) continue;
        const Eigen::Vector3d fx = st[j].f.x.normalized();
        double k = 0;
        if (!curve[j - 1]) k = std::max(k, std::acos(std::clamp(d[j - 1].dot(fx), -1.0, 1.0)));
        if (!curve[j]) k = std::max(k, std::acos(std::clamp(d[j].dot(fx), -1.0, 1.0)));
        if (k > 1e-3) out.kinks.push_back({st[j].name, k});
    }
    out.startAngle = std::acos(std::clamp(st[0].f.x.normalized().dot(X.front()), -1.0, 1.0));
    out.endAngle = std::acos(std::clamp(st[n - 1].f.x.normalized().dot(X.back()), -1.0, 1.0));
    return out;
}

double CableSection::minBendAt(double axisToRibbon) const {
    if (minBendFlat < 0 && minBendEdgewise < 0) return -1;
    const double f = minBendFlat < 0 ? 0 : minBendFlat, e = minBendEdgewise < 0 ? f : minBendEdgewise;
    const double c = std::cos(axisToRibbon), sn = std::sin(axisToRibbon);
    return f * c * c + e * sn * sn;
}

void routeLimitProblems(eval::ComponentSystem& cs, const Route& route, const CableSection& section, const RoutePath& path,
                        std::vector<Problem>& problems) {
    auto warn = [&](const std::string& code, const std::string& msg, const std::string& hint) {
        Problem p;
        p.severity = Severity::Warning;
        p.code = code;
        p.component = cs.component().qualifiedName;
        p.message = "route " + q(route.name) + ": " + msg;
        p.hint = hint;
        p.guide = "cables";
        p.members = {route.name};
        problems.push_back(p);
    };
    for (auto& b : path.bends) {
        const double limit = section.minBendAt(b.axisToRibbon);
        if (limit < 0 || b.innermost >= limit - 1e-6) continue;
        const std::string where = b.to.empty() ? "the bend at " + q(b.via) : "the curve from " + q(b.via) + " to " + q(b.to);
        warn("cable_bend_too_tight",
             where + " is tighter than the cable allows: its innermost wire bends at " + mm(b.innermost) + ", the cable's limit there is " +
                 mm(limit) + " (" + deg(b.axisToRibbon) + " from flat)",
             b.to.empty() ? "use a larger bend radius there, or turn the via's Y along the bend's axis (flat bends allow less)"
                          : "move the two frames further apart, or turn their X so the curve bends less");
    }
    if (section.maxTwist > 0)
        for (auto& t : path.twists) {
            if (t.length <= 1e-9) continue;
            const double rate = std::abs(t.angle) * 180 / M_PI / t.length;
            if (rate <= section.maxTwist + 1e-9) continue;
            char buf[160];
            std::snprintf(buf, sizeof buf, "the ribbon twists %.1f deg over %.3g mm from %s to %s: %.2f deg/mm, the cable's limit is %.2f",
                          std::abs(t.angle) * 180 / M_PI, t.length, q(t.from).c_str(), q(t.to).c_str(), rate, section.maxTwist);
            warn("cable_twist_too_fast", buf, "turn the frames' Y closer to each other, or move them further apart");
        }
    for (auto& [via, k] : path.kinks)
        if (k > 2 * M_PI / 180)
            warn("cable_kink", "the straight run next to through frame " + q(via) + " is " + deg(k) + " off its X: the cable kinks there",
                 "turn the through frame's X along the run (a groove's direction), or make it a corner with a bend radius");
    if (!route.length.empty()) {
        try {
            const double len = cs.evaluateScalar(route.length, expr::kLength, "route " + q(route.name) + " length");
            if (path.length > len + 1e-6)
                warn("cable_too_short", "the path needs " + mm(path.length) + " of cable, the route's length is " + mm(len),
                     "use a longer cable, or move the frames so the path is shorter");
        } catch (const Rejection& e) {
            warn("cable_too_short", "its length " + q(route.length) + " cannot be evaluated: " + e.problem.message, "fix the length expression");
        }
    }
}

namespace {
uint64_t pathKey(const RoutePath& path) {
    uint64_t h = 0xcbf29ce484222325ull;
    auto mix = [&](double v) {
        const unsigned long long r = (unsigned long long)std::llround(v * 1e5);   // 10 nm
        for (int i = 0; i < 8; ++i) h = (h ^ ((r >> (8 * i)) & 0xff)) * 0x100000001b3ull;
    };
    for (size_t i = 0; i < path.p.size(); ++i)
        for (int k = 0; k < 3; ++k) { mix(path.p[i][k]); mix(path.y[i][k]); }
    return h | 1;
}
} // namespace

uint64_t routeKey(eval::ComponentSystem& cs, const Route& route) {
    std::vector<Problem> ignored;
    auto path = routePath(cs, route, nullptr, ignored);
    return path ? pathKey(*path) : 0;
}

std::vector<Body> routeBodies(const Project& project, eval::ComponentSystem& cs, const Eigen::Matrix3d& A,
                              const Eigen::Vector3d& t, std::vector<Problem>& problems, const std::string* only, bool quick) {
    std::vector<Body> out;
    const Component& comp = cs.component();
    // ROBOTCAD_PROFILE: how long laying the routes takes (it runs again at every pose).
    struct Timer {
        const Component& c;
        bool on = solver::profile::enabled();
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        ~Timer() {
            if (on && !c.routes.empty())
                std::fprintf(stderr, "[profile] routes of %s: %zu in %.1f ms\n", c.qualifiedName.c_str(), c.routes.size(),
                             std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        }
    } timer{comp};
    for (auto& route : comp.routes) {
        if (only && route.name != *only) continue;
        if (!eval::requiresHolds(route.requires_, comp, cs.params())) continue;
        auto fail = [&](const std::string& msg, const std::string& hint) {
            Problem p;
            p.code = "route_invalid";
            p.component = comp.qualifiedName;
            p.message = "route " + q(route.name) + ": " + msg;
            p.hint = hint;
            p.guide = "cables";
            p.members = {route.name};
            problems.push_back(p);
        };
        if (comp.layer(route.name)) {
            fail("a layer has the same name; a route's wires are bodies named after it", "rename the route or the layer");
            continue;
        }
        std::string why;
        auto section = cableSection(project, route.cable, why);
        if (!section) {
            fail(why, "a route's cable is a Component with a <cable> element: a section sketch of circles or closed loops and a material per wire");
            continue;
        }
        auto path = routePath(cs, route, &*section, problems);
        if (!path) continue;
        if (!quick) routeLimitProblems(cs, route, *section, *path, problems);   // [CAB-6]
        if (quick) {   // [CAB-5] rings of each wire's circle at the path's samples, joined by quads
            // Keep in sync with wireMesh() in src/export/webgl/cables.js (the HTML export's copy of these rings).
            constexpr int kSides = 12;
            const bool flip = A.determinant() < 0;   // a reflection turns the triangles inside out
            for (auto& w : section->wires) {
                Body b;
                b.layer = route.name;
                b.name = route.name + "." + w.name;
                b.route = route.name;
                b.routeKey = 0;   // not the swept solid: a later move lays it again
                b.material = w.material;
                b.colour = w.colour;
                b.features = {route.name};
                Mesh& m = b.mesh;
                Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e300), hi = Eigen::Vector3d::Constant(-1e300);
                auto vertex = [&](const Eigen::Vector3d& p, const Eigen::Vector3d& n) {
                    const Eigen::Vector3d wp = A * p + t, wn = A * n;
                    lo = lo.cwiseMin(wp);
                    hi = hi.cwiseMax(wp);
                    m.positions.insert(m.positions.end(), {float(wp.x()), float(wp.y()), float(wp.z())});
                    m.normals.insert(m.normals.end(), {float(wn.x()), float(wn.y()), float(wn.z())});
                };
                auto tri = [&](unsigned a, unsigned b2, unsigned c) {
                    if (flip) std::swap(b2, c);
                    m.indices.insert(m.indices.end(), {a, b2, c});
                    m.triangleFace.push_back(1);
                };
                // The ring in (Y, Z) about the wire's centre, and its outward normals: a circle's, or [CAB-8] a loop's.
                std::vector<Eigen::Vector2d> ring, normal;
                if (w.round())
                    for (int k = 0; k < kSides; ++k) {
                        const double a = 2 * M_PI * k / kSides;
                        normal.push_back({std::cos(a), std::sin(a)});
                        ring.push_back(w.r * normal.back());
                    }
                else {
                    ring = w.ring;
                    for (size_t k = 0; k < ring.size(); ++k) {
                        const Eigen::Vector2d d = ring[(k + 1) % ring.size()] - ring[(k + ring.size() - 1) % ring.size()];
                        normal.push_back(Eigen::Vector2d(d.y(), -d.x()).normalized());
                    }
                }
                const int sides = int(ring.size());
                const size_t n = path->p.size();
                for (size_t i = 0; i < n; ++i) {
                    const Eigen::Vector3d y = path->y[i], z = path->x[i].cross(y);
                    const Eigen::Vector3d c = path->p[i] + w.y * y + w.z * z;
                    for (int k = 0; k < sides; ++k)
                        vertex(c + ring[k].x() * y + ring[k].y() * z, normal[k].x() * y + normal[k].y() * z);
                }
                for (size_t i = 0; i + 1 < n; ++i)
                    for (int k = 0; k < sides; ++k) {
                        const unsigned a = unsigned(i * sides + k), b2 = unsigned(i * sides + (k + 1) % sides);
                        tri(a, b2, a + sides);
                        tri(b2, b2 + sides, a + sides);
                    }
                for (int end = 0; end < 2; ++end) {   // flat caps
                    const size_t i = end ? n - 1 : 0;
                    const Eigen::Vector3d y = path->y[i], z = path->x[i].cross(y), nrm = end ? path->x[i] : Eigen::Vector3d(-path->x[i]);
                    const Eigen::Vector3d c = path->p[i] + w.y * y + w.z * z;
                    const unsigned centre = unsigned(m.positions.size() / 3);
                    vertex(c, nrm);
                    for (int k = 0; k < sides; ++k) vertex(c + ring[k].x() * y + ring[k].y() * z, nrm);
                    for (int k = 0; k < sides; ++k) {
                        const unsigned a = centre + 1 + unsigned(k), b2 = centre + 1 + unsigned((k + 1) % sides);
                        if (end) tri(centre, a, b2);
                        else tri(centre, b2, a);
                    }
                }
                for (int k = 0; k < 3; ++k) { b.bboxMin[k] = lo[k]; b.bboxMax[k] = hi[k]; }
                out.push_back(std::move(b));
            }
            continue;
        }
        // [CAB-2] Each wire is lofted through its own circle at every sample of the path: placed exactly where
        // the path puts the wire (as the quick display mesh is), facing along the wire, its start point on the
        // ribbon's Y so neighbouring circles line up; ruled between neighbours (0.5 mm apart at most).
        // (The kernel's sweeps did not hold: along each wire's own line they came out hollow on twisted runs,
        // and along the centre line with a guide curve the section flipped in tight bends.)
        for (auto& w : section->wires) {
            try {
                std::vector<Eigen::Vector3d> c, ys, zs;
                for (size_t i = 0; i < path->p.size(); ++i) {
                    const Eigen::Vector3d y = path->y[i], z = path->x[i].cross(y);
                    const Eigen::Vector3d q = A * (path->p[i] + w.y * y + w.z * z) + t;
                    if (!c.empty() && (q - c.back()).norm() < 1e-4) continue;
                    c.push_back(q);
                    ys.push_back(A * y);
                    zs.push_back(A * z);
                }
                if (c.size() < 2) throw Standard_Failure("the route is too short");
                // [CAB-8] A loop: its outline at every sample (scaled about its centre by `scale`), the same pieces in
                // the same order each time, so the loft's sections match edge for edge.
                auto loopLoft = [&](double scale) {
                    BRepOffsetAPI_ThruSections loft(true, true, 1e-6);
                    loft.CheckCompatibility(false);
                    const size_t np = w.outline.size();
                    for (size_t i = 0; i < c.size(); ++i) {
                        auto at = [&](const Eigen::Vector2d& o) {
                            const Eigen::Vector3d p = c[i] + scale * (o.x() * ys[i] + o.y() * zs[i]);
                            return gp_Pnt(p.x(), p.y(), p.z());
                        };
                        std::vector<TopoDS_Vertex> v;
                        for (auto& pc : w.outline) v.push_back(BRepBuilderAPI_MakeVertex(at(pc.a)));
                        BRepBuilderAPI_MakeWire mw;
                        for (size_t k = 0; k < np; ++k) {
                            const TopoDS_Vertex &v0 = v[k], &v1 = v[(k + 1) % np];
                            if (w.outline[k].arc) {
                                GC_MakeArcOfCircle arc(at(w.outline[k].a), at(w.outline[k].m), at(w.outline[(k + 1) % np].a));
                                if (!arc.IsDone()) throw Standard_Failure("an arc of the outline could not be made");
                                mw.Add(BRepBuilderAPI_MakeEdge(arc.Value(), v0, v1).Edge());
                            } else
                                mw.Add(BRepBuilderAPI_MakeEdge(v0, v1).Edge());
                            if (!mw.IsDone()) throw Standard_Failure("the outline did not close");
                        }
                        loft.AddWire(mw.Wire());
                    }
                    loft.Build();
                    if (!loft.IsDone()) throw Standard_Failure("the loft failed");
                    TopoDS_Shape shape = loft.Shape();
                    GProp_GProps g;
                    BRepGProp::VolumeProperties(shape, g);
                    if (g.Mass() < 0) shape.Reverse();   // a mirrored placement turns the outline round
                    return shape;
                };
                auto lofted = [&](double radius) {
                    BRepOffsetAPI_ThruSections loft(true, true, 1e-6);
                    loft.CheckCompatibility(false);
                    for (size_t i = 0; i < c.size(); ++i) {
                        const Eigen::Vector3d tan = (c[std::min(i + 1, c.size() - 1)] - c[i > 0 ? i - 1 : 0]).normalized();
                        Eigen::Vector3d xd = ys[i] - ys[i].dot(tan) * tan;
                        if (xd.norm() < 1e-9) xd = tan.unitOrthogonal();
                        xd.normalize();
                        gp_Ax2 ax(gp_Pnt(c[i].x(), c[i].y(), c[i].z()), gp_Dir(tan.x(), tan.y(), tan.z()), gp_Dir(xd.x(), xd.y(), xd.z()));
                        loft.AddWire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(ax, radius))).Wire());
                    }
                    loft.Build();
                    if (!loft.IsDone()) throw Standard_Failure("the loft failed");
                    return loft.Shape();
                };
                // [CAB-8] A loop is lofted at scale 1, and its interference copy scaled by 1 - kCableTouch about its centre.
                TopoDS_Shape swept = w.round() ? lofted(w.r) : loopLoft(1.0);
                Body b;
                b.layer = route.name;
                b.name = route.name + "." + w.name;
                b.route = route.name;
                b.routeKey = pathKey(*path);
                b.material = w.material;
                b.colour = w.colour;
                b.features = {route.name};
                b.shape = std::make_shared<TopoDS_Shape>(swept);
                b.checkShape = std::make_shared<TopoDS_Shape>(w.round() ? lofted(w.r * (1 - kCableTouch)) : loopLoft(1 - kCableTouch));   // [CAB-6]
                Bnd_Box box;
                BRepBndLib::Add(*b.shape, box, false);
                box.Get(b.bboxMin[0], b.bboxMin[1], b.bboxMin[2], b.bboxMax[0], b.bboxMax[1], b.bboxMax[2]);
                out.push_back(std::move(b));
            } catch (const Standard_Failure& e) {
                fail("wire " + q(w.name) + " could not be swept (" + std::string(e.GetMessageString() ? e.GetMessageString() : "kernel exception") +
                         ")",
                     "check the bend radii: a bend tighter than the cable folds it");
            }
        }
    }
    return out;
}

} // namespace rc::geom
