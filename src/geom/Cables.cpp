#include "geom/Cables.h"

#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"
#include "expr/Units.h"
#include "geom/Build.h"
#include "solver/Profile.h"

#include <chrono>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <Bnd_Box.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_Array1OfPnt.hxx>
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
    for (auto& w : wires) h = std::max(h, std::abs(w.y) + w.r);
    return h;
}

double CableSection::halfThickness() const {
    double h = 0;
    for (auto& w : wires) h = std::max(h, std::abs(w.z) + w.r);
    return h;
}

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
        for (auto& w : def.wires) {
            const eval::EntityGeometry* g = nullptr;
            for (auto& e : entities)
                if (e.name == w.entity) g = &e;
            if (!g || g->kind != EntityKind::Circle || g->v.size() < 3) {
                why = "cable " + q(cable) + ": wire " + q(w.entity) + " is not a circle of sketch " + q(def.section);
                return std::nullopt;
            }
            const Material* m = project.material(w.material);
            if (!m) {
                why = "cable " + q(cable) + ": wire " + q(w.entity) + " names material " + q(w.material) + ", which does not exist";
                return std::nullopt;
            }
            Eigen::Vector3d p = plane.toWorld(g->v[0], g->v[1]);
            sec.wires.push_back({w.entity, w.material, m->colour, p.y(), p.z(), g->v[2]});
        }
        return sec;
    } catch (const Rejection& e) {
        why = "cable " + q(cable) + ": " + e.problem.message;
        return std::nullopt;
    }
}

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
    struct Station {
        std::string name;
        eval::Placement f;
        double r = 0;
    };
    std::vector<Station> st;
    try {
        auto frame = [&](const std::string& a, const std::string& role) {
            eval::Placement p = cs.anchors().evaluate(a, what + " " + role);
            if (p.type != "frame") throw reject("route_invalid", what + ": " + role + " " + q(a) + " is a " + p.type + ", not a frame");
            return p;
        };
        st.push_back({route.from, frame(route.from, "from"), 0});
        for (auto& v : route.via) {
            Station s{v.anchor, frame(v.anchor, "via"), 0};
            s.r = cs.evaluateScalar(v.bendRadius, expr::kLength, what + " bend radius at " + q(v.anchor));
            st.push_back(s);
        }
        st.push_back({route.to, frame(route.to, "to"), 0});
    } catch (const Rejection& e) {
        std::string m = e.problem.message;
        if (m.rfind(what + ": ", 0) == 0) m = m.substr(what.size() + 2);
        return fail(m, e.problem.hint.empty() ? "a route's from, via and to are frame anchors of this Component or "
                                                "anchors its instances expose (\"servo.cable_exit_frame\")"
                                              : e.problem.hint);
    }
    const size_t n = st.size();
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
        theta[i] = std::acos(std::clamp(d[i - 1].dot(d[i]), -1.0, 1.0));
        if (theta[i] > M_PI - 1e-3)
            return fail("the cable turns straight back at " + q(st[i].name), "move the via so the route goes on past it");
        if (st[i].r <= 0)
            return fail("the bend radius at " + q(st[i].name) + " must be positive", "give a bend radius larger than the cable's half width");
        tl[i] = theta[i] < 1e-9 ? 0 : st[i].r * std::tan(theta[i] / 2);
    }
    for (size_t i = 0; i + 1 < n; ++i)
        if (tl[i] + tl[i + 1] > L[i] + 1e-9)
            return fail("between " + q(st[i].name) + " and " + q(st[i + 1].name) + " there are " + mm(L[i]) +
                            ", the bends there need " + mm(tl[i] + tl[i + 1]) + " of straight run",
                        "use smaller bend radii there, or move the frames further apart");

    RoutePath out;
    // Ribbon direction at the start: `from`'s Y normal to the first run (its Z if Y is along the run).
    Eigen::Vector3d y0 = normalPart(st[0].f.y, d[0]);
    if (y0.isZero()) y0 = normalPart(st[0].f.z, d[0]);
    if (y0.isZero()) y0 = d[0].unitOrthogonal();
    // Untwisted samples (the ribbon carried along without turning about the direction of travel); the
    // stations' twist targets are collected on the way. [CAB-4] A via's Y holds through its whole bend (a target
    // where the arc starts and one where it ends): the ribbon twists on the straight runs only. Twisting inside a
    // tight bend swings the outer wires across the bend's centre, where they fold through each other.
    std::vector<Eigen::Vector3d> P, X, Y0;
    std::vector<double> S;
    struct Target {
        size_t sample;
        Eigen::Vector3d wanted;   // the frame's Y
        size_t station;
    };
    std::vector<Target> targets;
    struct Arc {
        size_t station, first, last;   // samples first..last lie on the arc
        Eigen::Vector3d centre, axis;
        double r, th;
    };
    std::vector<Arc> arcs;
    double s = 0;
    auto push = [&](const Eigen::Vector3d& p, const Eigen::Vector3d& x, const Eigen::Vector3d& y) {
        if (!P.empty()) s += (p - P.back()).norm();
        P.push_back(p);
        X.push_back(x);
        Y0.push_back(y);
        S.push_back(s);
    };
    Eigen::Vector3d yCur = y0;
    push(st[0].f.origin, d[0], yCur);
    targets.push_back({0, st[0].f.y, 0});
    for (size_t i = 0; i + 1 < n; ++i) {
        Eigen::Vector3d a = st[i].f.origin + tl[i] * d[i], b = st[i + 1].f.origin - tl[i + 1] * d[i];
        const double len = (b - a).norm();
        const int m = std::max(1, int(std::ceil(len / 0.5)));
        for (int k = 1; k <= m; ++k) push(a + (b - a) * (double(k) / m), d[i], yCur);
        if (i + 2 == n) break;   // the last run ends at `to`
        const size_t j = i + 1;  // the via this run arrives at
        if (tl[j] == 0) {
            targets.push_back({P.size() - 1, st[j].f.y, j});
            continue;
        }
        const Eigen::Vector3d din = d[i], dout = d[j];
        const Eigen::Vector3d nIn = normalPart(dout, din);   // towards the centre at the arc's start
        const Eigen::Vector3d axis = din.cross(nIn);
        const double r = st[j].r, th = theta[j];
        const Eigen::Vector3d C = b + r * nIn;
        const int steps = std::max(2, int(std::ceil(std::max(th / (5.0 * M_PI / 180), r * th / 0.5))));
        const Eigen::Vector3d yStart = yCur;
        targets.push_back({P.size() - 1, st[j].f.y, j});
        Arc arc{j, P.size() - 1, 0, C, axis, r, th};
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
    // Per straight run between stations: from where the cable leaves one (its bend's end) to where it reaches
    // the next (its bend's start).
    for (size_t k = 0; k + 1 < targets.size(); ++k)
        if (targets[k + 1].station == targets[k].station + 1)
            out.twists.push_back({st[targets[k].station].name, st[targets[k + 1].station].name, alpha[k + 1] - alpha[k],
                                  S[targets[k + 1].sample] - S[targets[k].sample]});

    // Bends: how the ribbon lies in each, and the tightest wire anywhere along it.
    for (size_t b2 = 0; b2 < arcs.size(); ++b2) {
        const Arc& arc = arcs[b2];
        RouteBend& bend = out.bends[b2];
        const size_t mid = (arc.first + arc.last) / 2;
        bend.axisToRibbon = std::acos(std::clamp(std::abs(arc.axis.dot(out.y[mid])), 0.0, 1.0));
        bend.innermost = bend.radius;
        if (!section) continue;
        for (size_t i = arc.first; i <= arc.last; ++i) {
            const Eigen::Vector3d y = out.y[i], z = out.x[i].cross(y);
            for (auto& w : section->wires) {
                Eigen::Vector3d v = out.p[i] + w.y * y + w.z * z - arc.centre;
                const double radial = (v - v.dot(arc.axis) * arc.axis).norm();
                bend.innermost = std::min(bend.innermost, radial);
                if (radial - w.r <= 1e-3)
                    return fail("at " + q(bend.via) + " wire " + q(w.name) + " would fold: with the bend radius " + mm(bend.radius) +
                                    " it comes " + mm(radial) + " from the centre of the bend, less than its radius " + mm(w.r),
                                "use a larger bend radius there (this bend is " + deg(bend.axisToRibbon) +
                                    " from flat; an edgewise bend needs more than half the ribbon's width), or turn the via's Y "
                                    "along the bend's axis for a flat bend");
            }
        }
    }
    out.startAngle = std::acos(std::clamp(st[0].f.x.dot(d[0]), -1.0, 1.0));
    out.endAngle = std::acos(std::clamp(st[n - 1].f.x.dot(d[n - 2]), -1.0, 1.0));
    return out;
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
            fail(why, "a route's cable is a Component with a <cable> element: a section sketch of circles and a material per wire");
            continue;
        }
        auto path = routePath(cs, route, &*section, problems);
        if (!path) continue;
        if (quick) {   // [CAB-5] rings of each wire's circle at the path's samples, joined by quads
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
                const size_t n = path->p.size();
                for (size_t i = 0; i < n; ++i) {
                    const Eigen::Vector3d y = path->y[i], z = path->x[i].cross(y);
                    const Eigen::Vector3d c = path->p[i] + w.y * y + w.z * z;
                    for (int k = 0; k < kSides; ++k) {
                        const double a = 2 * M_PI * k / kSides;
                        const Eigen::Vector3d radial = std::cos(a) * y + std::sin(a) * z;
                        vertex(c + w.r * radial, radial);
                    }
                }
                for (size_t i = 0; i + 1 < n; ++i)
                    for (int k = 0; k < kSides; ++k) {
                        const unsigned a = unsigned(i * kSides + k), b2 = unsigned(i * kSides + (k + 1) % kSides);
                        tri(a, b2, a + kSides);
                        tri(b2, b2 + kSides, a + kSides);
                    }
                for (int end = 0; end < 2; ++end) {   // flat caps
                    const size_t i = end ? n - 1 : 0;
                    const Eigen::Vector3d y = path->y[i], z = path->x[i].cross(y), nrm = end ? path->x[i] : Eigen::Vector3d(-path->x[i]);
                    const Eigen::Vector3d c = path->p[i] + w.y * y + w.z * z;
                    const unsigned centre = unsigned(m.positions.size() / 3);
                    vertex(c, nrm);
                    for (int k = 0; k < kSides; ++k) {
                        const double a = 2 * M_PI * k / kSides;
                        vertex(c + w.r * (std::cos(a) * y + std::sin(a) * z), nrm);
                    }
                    for (int k = 0; k < kSides; ++k) {
                        const unsigned a = centre + 1 + unsigned(k), b2 = centre + 1 + unsigned((k + 1) % kSides);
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
                std::vector<Eigen::Vector3d> c, ys;
                for (size_t i = 0; i < path->p.size(); ++i) {
                    const Eigen::Vector3d y = path->y[i], z = path->x[i].cross(y);
                    const Eigen::Vector3d q = A * (path->p[i] + w.y * y + w.z * z) + t;
                    if (!c.empty() && (q - c.back()).norm() < 1e-4) continue;
                    c.push_back(q);
                    ys.push_back(A * y);
                }
                if (c.size() < 2) throw Standard_Failure("the route is too short");
                BRepOffsetAPI_ThruSections loft(true, true, 1e-6);
                loft.CheckCompatibility(false);
                for (size_t i = 0; i < c.size(); ++i) {
                    const Eigen::Vector3d tan = (c[std::min(i + 1, c.size() - 1)] - c[i > 0 ? i - 1 : 0]).normalized();
                    Eigen::Vector3d xd = ys[i] - ys[i].dot(tan) * tan;
                    if (xd.norm() < 1e-9) xd = tan.unitOrthogonal();
                    xd.normalize();
                    gp_Ax2 ax(gp_Pnt(c[i].x(), c[i].y(), c[i].z()), gp_Dir(tan.x(), tan.y(), tan.z()), gp_Dir(xd.x(), xd.y(), xd.z()));
                    loft.AddWire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(ax, w.r))).Wire());
                }
                loft.Build();
                if (!loft.IsDone()) throw Standard_Failure("the loft failed");
                TopoDS_Shape swept = loft.Shape();
                Body b;
                b.layer = route.name;
                b.name = route.name + "." + w.name;
                b.route = route.name;
                b.routeKey = pathKey(*path);
                b.material = w.material;
                b.colour = w.colour;
                b.features = {route.name};
                b.shape = std::make_shared<TopoDS_Shape>(swept);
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
