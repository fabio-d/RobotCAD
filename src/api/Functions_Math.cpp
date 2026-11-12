// A small maths library for custom analyses in scripts [SCR-9].
// Vectors are arrays [x, y, z] (or [x, y]); lengths in mm.
#include "api/Common.h"

#include <Eigen/Dense>
#include <cmath>

namespace rc::api {

namespace {

Eigen::Vector3d vec(script::CallContext& ctx, const Args& a, size_t i, const char* name) {
    if (i >= a.size() || !isArrayLike(a[i])) throw badArgument(ctx, std::string("`") + name + "` must be an array [x, y, z]");
    int n = a[i].property("length").toInt();
    if (n != 2 && n != 3) throw badArgument(ctx, std::string("`") + name + "` must have 2 or 3 numbers");
    Eigen::Vector3d v(0, 0, 0);
    for (int k = 0; k < n; ++k) v[k] = a[i].property(quint32(k)).toNumber();
    return v;
}

QVariantList out(const Eigen::Vector3d& v) { return {v.x(), v.y(), v.z()}; }

std::vector<Eigen::Vector3d> points(script::CallContext& ctx, const QJSValue& arr, const char* name) {
    if (!isArrayLike(arr)) throw badArgument(ctx, std::string("`") + name + "` must be an array of points");
    std::vector<Eigen::Vector3d> pts;
    int n = arr.property("length").toInt();
    for (int i = 0; i < n; ++i) {
        Args one{arr.property(quint32(i))};
        pts.push_back(vec(ctx, one, 0, name));
    }
    return pts;
}

struct PlaneFit {
    Eigen::Vector3d point, normal;
};

PlaneFit planeFrom(script::CallContext& ctx, const QJSValue& v) {
    if (!v.isObject() || !isArrayLike(v.property("point")) || !isArrayLike(v.property("normal")))
        throw badArgument(ctx, "a plane is { point: [x, y, z], normal: [x, y, z] }");
    Args a{v.property("point"), v.property("normal")};
    return {vec(ctx, a, 0, "point"), vec(ctx, a, 1, "normal").normalized()};
}

Impl binary(Eigen::Vector3d (*f)(const Eigen::Vector3d&, const Eigen::Vector3d&)) {
    return [f](script::CallContext& ctx, const Args& a) { return ctx.toJS(out(f(vec(ctx, a, 0, "a"), vec(ctx, a, 1, "b")))); };
}

} // namespace

void registerMathFunctions(Registry& r) {
    auto vecArgs = std::vector<Arg>{{"a", "number[]", "vector [x, y, z]", false}, {"b", "number[]", "vector [x, y, z]", false}};
    r.add({.name = "vec_add", .category = "maths", .readOnly = true, .args = vecArgs, .returns = "number[3]",
           .summary = "a + b", .description = "Component-wise sum of two vectors.", .reply = "[x, y, z].",
           .errors = {}, .guides = {"scripts"}, .example = "return vec_add([1, 2, 3], [1, 1, 1]);",
           .impl = binary([](const Eigen::Vector3d& a, const Eigen::Vector3d& b) -> Eigen::Vector3d { return a + b; })});
    r.add({.name = "vec_sub", .category = "maths", .readOnly = true, .args = vecArgs, .returns = "number[3]",
           .summary = "a - b", .description = "Component-wise difference.", .reply = "[x, y, z].",
           .errors = {}, .guides = {"scripts"}, .example = "return vec_sub([1, 2, 3], [1, 1, 1]);",
           .impl = binary([](const Eigen::Vector3d& a, const Eigen::Vector3d& b) -> Eigen::Vector3d { return a - b; })});
    r.add({.name = "vec_cross", .category = "maths", .readOnly = true, .args = vecArgs, .returns = "number[3]",
           .summary = "a x b", .description = "Cross product (right-handed).", .reply = "[x, y, z].",
           .errors = {}, .guides = {"scripts"}, .example = "return vec_cross([1, 0, 0], [0, 1, 0]);",
           .impl = binary([](const Eigen::Vector3d& a, const Eigen::Vector3d& b) -> Eigen::Vector3d { return a.cross(b); })});
    r.add({.name = "vec_dot", .category = "maths", .readOnly = true, .args = vecArgs, .returns = "number",
           .summary = "a . b", .description = "Dot product.", .reply = "a number.",
           .errors = {}, .guides = {"scripts"}, .example = "return vec_dot([1, 2, 3], [4, 5, 6]);",
           .impl = [](script::CallContext& ctx, const Args& a) { return QJSValue(vec(ctx, a, 0, "a").dot(vec(ctx, a, 1, "b"))); }});
    r.add({.name = "vec_scale", .category = "maths", .readOnly = true,
           .args = {{"a", "number[]", "vector [x, y, z]", false}, {"s", "number", "factor", false}}, .returns = "number[3]",
           .summary = "s * a", .description = "Scales a vector.", .reply = "[x, y, z].",
           .errors = {}, .guides = {"scripts"}, .example = "return vec_scale([1, 2, 3], 2);",
           .impl = [](script::CallContext& ctx, const Args& a) { return ctx.toJS(out(vec(ctx, a, 0, "a") * argNumber(ctx, a, 1, "s"))); }});
    r.add({.name = "vec_length", .category = "maths", .readOnly = true,
           .args = {{"a", "number[]", "vector [x, y, z]", false}}, .returns = "number",
           .summary = "|a|", .description = "Euclidean length.", .reply = "a number (mm for positions).",
           .errors = {}, .guides = {"scripts"}, .example = "return vec_length([3, 4, 0]);",
           .impl = [](script::CallContext& ctx, const Args& a) { return QJSValue(vec(ctx, a, 0, "a").norm()); }});
    r.add({.name = "vec_normalize", .category = "maths", .readOnly = true,
           .args = {{"a", "number[]", "vector [x, y, z], not zero", false}}, .returns = "number[3]",
           .summary = "a / |a|", .description = "Unit vector in the direction of a.", .reply = "[x, y, z].",
           .errors = {"zero vector"}, .guides = {"scripts"}, .example = "return vec_normalize([0, 0, 5]);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               auto v = vec(ctx, a, 0, "a");
               if (v.norm() == 0) throw badArgument(ctx, "cannot normalize a zero vector");
               return ctx.toJS(out(v.normalized()));
           }});
    r.add({.name = "fit_plane", .category = "maths", .readOnly = true,
           .args = {{"points", "number[][]", "at least 3 points [x, y, z]", false}}, .returns = "{ point: number[3], normal: number[3] }",
           .summary = "Least-squares plane through points",
           .description = "Fits a plane to points (least squares). Use with max_distance_from_plane to test whether "
                          "points are coplanar, e.g. four feet standing level.",
           .reply = "{ point: the centroid, normal: unit normal }.", .errors = {"fewer than 3 points"},
           .guides = {"scripts"}, .example = "return fit_plane([[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]]);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               if (a.empty()) throw badArgument(ctx, "points are missing");
               auto pts = points(ctx, a[0], "points");
               if (pts.size() < 3) throw badArgument(ctx, "at least 3 points are needed");
               Eigen::Vector3d c = Eigen::Vector3d::Zero();
               for (auto& p : pts) c += p;
               c /= double(pts.size());
               Eigen::MatrixXd M(pts.size(), 3);
               for (size_t i = 0; i < pts.size(); ++i) M.row(Eigen::Index(i)) = (pts[i] - c).transpose();
               Eigen::JacobiSVD<Eigen::MatrixXd> svd(M, Eigen::ComputeFullV);
               Eigen::Vector3d n = svd.matrixV().col(2);
               return ctx.toJS(QVariantMap{{"point", out(c)}, {"normal", out(n)}});
           }});
    r.add({.name = "distance_point_plane", .category = "maths", .readOnly = true,
           .args = {{"point", "number[]", "[x, y, z]", false}, {"plane", "{ point, normal }", "a plane as fit_plane returns it", false}},
           .returns = "number", .summary = "Signed distance from a point to a plane",
           .description = "Positive on the side the normal points to.", .reply = "a number (mm).", .errors = {},
           .guides = {"scripts"}, .example = "return distance_point_plane([0, 0, 5], {point: [0, 0, 0], normal: [0, 0, 1]});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               auto p = vec(ctx, a, 0, "point");
               if (a.size() < 2) throw badArgument(ctx, "plane is missing");
               auto pl = planeFrom(ctx, a[1]);
               return QJSValue((p - pl.point).dot(pl.normal));
           }});
    r.add({.name = "max_distance_from_plane", .category = "maths", .readOnly = true,
           .args = {{"points", "number[][]", "points [x, y, z]", false}, {"plane", "{ point, normal }", "a plane", false}},
           .returns = "number", .summary = "Largest unsigned distance of points from a plane",
           .description = "Geometric test of coplanarity: compare with a tolerance.", .reply = "a number (mm).", .errors = {},
           .guides = {"scripts"},
           .example = "const pts = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0.1]];\nreturn max_distance_from_plane(pts, fit_plane(pts));",
           .impl = [](script::CallContext& ctx, const Args& a) {
               if (a.size() < 2) throw badArgument(ctx, "points and plane are needed");
               auto pts = points(ctx, a[0], "points");
               auto pl = planeFrom(ctx, a[1]);
               double m = 0;
               for (auto& p : pts) m = std::max(m, std::abs((p - pl.point).dot(pl.normal)));
               return QJSValue(m);
           }});
}

} // namespace rc::api
