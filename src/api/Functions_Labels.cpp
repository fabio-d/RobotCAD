// Labels and query anchors [LBL-*, ANC-4, QRY-*]: list_labels, faces(), edges(),
// declare_query.
#include "api/Common.h"
#include "geom/Build.h"
#include "geom/Labels.h"

#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <TopoDS.hxx>

#include <cmath>
#include <set>

namespace rc::api {

namespace {

QVariantList v3(const std::array<double, 3>& a) {
    auto c = [](double x) { return std::fabs(x) < 1e-9 ? 0.0 : x; };
    return {c(a[0]), c(a[1]), c(a[2])};
}

double r4(double x) { return std::fabs(x) < 1e-9 ? 0.0 : std::round(x * 1e4) / 1e4; }

// The JSON text of a script value (objects and arrays as JSON).
QJsonValue jsonValue(script::CallContext& ctx, const QJSValue& v) {
    return QJsonValue::fromVariant(ctx.engine->fromScriptValue<QVariant>(v));
}

// Builds query text from the builder's arguments; rejects invalid selectors.
QJSValue queryBuilder(script::CallContext& ctx, const Args& a, const std::string& kind) {
    std::string name = argString(ctx, a, 0, "name");
    requireIdentifier(ctx, name, "a query anchor");
    if (a.size() < 2 || !a[1].isObject() || isArrayLike(a[1]))
        throw badArgument(ctx, kind == "faces" ? "the second argument is a selector object, e.g. {feature: \"body\", role: \"side\"}"
                                               : "the second argument is {between: [face, face]} or {of: face}");
    QJsonObject o = jsonValue(ctx, a[1]).toObject();
    QJSValue opts = argObject(ctx, a, 2, "options");
    if (opts.hasProperty("count")) o["count"] = jsonValue(ctx, opts.property("count"));
    std::string text = QJsonDocument(o).toJson(QJsonDocument::Compact).toStdString();
    geom::QueryDef d;
    try {
        d = geom::parseQuery(kind, text);
    } catch (const std::invalid_argument& e) {
        throw badArgument(ctx, e.what());
    }
    return reply(ctx, {{"query", QString::fromStdString(kind)},
                       {"name", QString::fromStdString(name)},
                       {"definition", QString::fromStdString(geom::queryToText(d))}});
}

QVariantMap matchMap(const geom::QueryMatch& m, const std::vector<geom::QueryBody>& bodies) {
    QVariantMap x{{"label", QString::fromStdString(m.label)},
                  {"body", QString::fromStdString(bodies[m.body].key)},
                  {"type", QString::fromStdString(m.surface)},
                  {"centre", v3(m.centre)}};
    x[m.face ? "area" : "length"] = r4(m.size);
    return x;
}

geom::BuildResult buildFor(script::CallContext& ctx, const std::string& comp) {
    eval::ComponentSystem cs(ctx.project, ctx.component(comp), ctx.project.resolvedFor(comp));
    geom::BuildOptions bo;
    bo.tessellate = false;
    return geom::build(ctx.project, cs, bo);
}

} // namespace

// Matches of a declared query anchor, for list_anchors and measure.
QVariantMap queryAnchorSummary(script::CallContext& ctx, const std::string& comp, const std::string& name,
                               const geom::BuildResult& built) {
    const Component& c = ctx.component(comp);
    geom::QueryDef d = geom::queryOf(c, name);
    std::vector<geom::QueryBody> bodies;
    std::string atStep;
    auto found = geom::queryMatches(c, name, built, bodies, &atStep);
    QVariantList items;
    for (size_t i = 0; i < found.size() && i < 20; ++i) items.push_back(matchMap(found[i], bodies));
    QVariantMap m{{"expected", QString::fromStdString(d.countText())},
                  {"found", int(found.size())},
                  {"matches", items}};
    if (!atStep.empty()) m["at_step"] = QString::fromStdString(atStep);
    if (!d.countOk(found.size())) m["problem"] = QString::fromStdString(geom::queryMismatch(name, d, found));
    return m;
}

void registerLabelFunctions(Registry& r) {
    r.add({.name = "list_labels",
           .category = "labels",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ body?: string, edges?: boolean }",
                     "body: one body (\"walls\", \"lid/shell\"; default every body); edges: also list the edges", true}},
           .returns = "{ body, faces: { labels: string[], type, area, centre, normal? }[], edges?: { label, type, "
                      "length, centre }[] }[]",
           .summary = "Provenance labels of the faces (and edges) of built bodies",
           .description = "Every face of a built body carries labels saying where it came from [LBL-1]: "
                          "`[instance/]feature:entity:role`, where role is side (made by a profile curve, the curve is "
                          "the entity), start or end (the profile at either end), fillet or chamfer. A face split by a "
                          "later operation keeps its label on every piece; faces merged into one keep all their "
                          "labels. An edge is labelled by its two faces, `A | B`, with `#2`... when the same faces "
                          "meet more than once [LBL-2]. Read this before writing a faces() or edges() query.",
           .reply = "array per body of { body, construction?: true for operands and keep-outs (queries never match "
                    "these), faces: [{ labels, type: plane | cylinder | cone | sphere | torus | "
                    "freeform | other, area mm2, centre [x,y,z] mm, normal (planes, pointing out of the body) }], "
                    "edges (with edges: true): [{ label, type: line | circle | other, length mm, centre }] }.",
           .errors = {"unknown Component", "no such body (the bodies are listed)"},
           .guides = {"labels"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"The body\");\n"
                    "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 20, height: 10, centre: [0, 0]}));\n"
                    "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", distance: 5, layer: \"solid\"}));",
           .example = "return list_labels(\"Main\", {body: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue opts = argObject(ctx, a, 1, "options");
               std::string only = field(opts, "body").value_or("");
               bool withEdges = boolField(opts, "edges");
               auto built = buildFor(ctx, comp);
               auto bodies = geom::queryBodies(built, true);
               std::set<std::string> construction;
               for (auto& b : built.bodies)
                   if (b.construction) construction.insert(b.instance.empty() ? b.name : b.instance + "/" + b.name);
               QVariantList out;
               for (auto& b : bodies) {
                   if (!only.empty() && b.key != only) continue;
                   QVariantList faces;
                   for (int i = 1; i <= b.labels->faces.Extent(); ++i) {
                       std::string type;
                       double area;
                       std::array<double, 3> centre, normal{};
                       normal[0] = std::nan("");
                       geom::faceInfo(TopoDS::Face(b.labels->faces(i)), type, area, centre, &normal);
                       QVariantList labels;
                       for (auto& l : b.labels->labels[size_t(i - 1)]) labels.push_back(QString::fromStdString(l.text()));
                       QVariantMap f{{"labels", labels}, {"type", QString::fromStdString(type)}, {"area", r4(area)}, {"centre", v3(centre)}};
                       if (type == "plane" && !std::isnan(normal[0])) f["normal"] = v3(normal);
                       faces.push_back(f);
                   }
                   QVariantMap m{{"body", QString::fromStdString(b.key)}, {"faces", faces}};
                   if (construction.count(b.key)) m["construction"] = true;   // not matched by queries
                   if (withEdges) {
                       QVariantList edges;
                       for (auto& e : geom::labelEdges(b.shape, *b.labels)) {
                           std::string type;
                           double len;
                           std::array<double, 3> centre;
                           geom::edgeInfo(e.edge, type, len, centre);
                           edges.push_back(QVariantMap{{"label", QString::fromStdString(e.text())},
                                                       {"type", QString::fromStdString(type)},
                                                       {"length", r4(len)},
                                                       {"centre", v3(centre)}});
                       }
                       m["edges"] = edges;
                   }
                   out.push_back(m);
               }
               if (out.isEmpty()) {
                   std::string list;
                   for (auto& b : bodies) list += (list.empty() ? "" : ", ") + q(b.key);
                   std::string why = only.empty() ? "list_labels: " + q(comp) + " has no bodies"
                                                  : "list_labels: no body " + q(only) + " in " + q(comp) + "; the bodies are " +
                                                        (list.empty() ? std::string("none") : list);
                   for (auto& p : built.problems)
                       if (p.severity == Severity::Error) { why += ". The build failed: " + p.message; break; }
                   throw reject("unknown_item", why, {}, "labels");
               }
               return ctx.toJS(out);
           }});

    r.add({.name = "faces",
           .category = "labels",
           .readOnly = true,
           .args = {{"name", "string", "the query anchor's name: what and where (\"lid_top_face\")", false},
                    {"selector", "{ feature?: string, entity?: string, role?: string, instance?: string }",
                     "fields left out mean any; entity \"outline\" also matches \"outline.top\"", false},
                    {"options", "{ count?: number | \"any\" }", "expected count: default exactly 1", true}},
           .returns = "{ query: \"faces\", name, definition }",
           .summary = "Describe a faces query for declare_query",
           .description = "Selects faces by their provenance labels (list_labels shows them) [QRY-1]. role is "
                          "side, start, end, fillet or chamfer; instance selects faces that come from a child instance "
                          "(\"lid\", \"arm/lid\"). The count is strict on purpose [QRY-3]: exactly 1 unless you say "
                          "otherwise, so a face that splits or vanishes after an edit is caught [REF-1].",
           .reply = "{ query: \"faces\", name, definition: the stored text }.",
           .errors = {"unknown selector field", "invalid role", "invalid count"},
           .guides = {"labels"},
           .example = "return faces(\"block_top_face\", {feature: \"block\", role: \"end\"});",
           .impl = [](script::CallContext& ctx, const Args& a) { return queryBuilder(ctx, a, "faces"); }});

    r.add({.name = "edges",
           .category = "labels",
           .readOnly = true,
           .args = {{"name", "string", "the query anchor's name (\"lid_rim_edges\")", false},
                    {"spec", "{ between: [face, face] } | { of: face }",
                     "a face is the name of a declared faces query or an inline selector object", false},
                    {"options", "{ count?: number | \"any\" }", "expected count: default exactly 1", true}},
           .returns = "{ query: \"edges\", name, definition }",
           .summary = "Describe an edges query for declare_query",
           .description = "Selects edges by the faces that meet there [QRY-2]: `between` gives the edges where two "
                          "faces meet; `of` gives the whole boundary of a face (the usual \"round the top rim\"). "
                          "Seam edges of round faces are never included. The count is exactly 1 by default.",
           .reply = "{ query: \"edges\", name, definition: the stored text }.",
           .errors = {"neither or both of between / of", "invalid face selector", "invalid count"},
           .guides = {"labels"},
           .example = "return edges(\"block_top_rim\", {of: {feature: \"block\", role: \"end\"}}, {count: 4});",
           .impl = [](script::CallContext& ctx, const Args& a) { return queryBuilder(ctx, a, "edges"); }});

    r.add({.name = "declare_query",
           .category = "labels",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"query", "faces(...) | edges(...)", "the query", false},
                    {"doc", "string", "what it selects and what it is for", false},
                    {"options", "{ requires?: string }", "optional `requires` condition", true}},
           .returns = "{ ok: true, expected: string, found: number, matches: { label, body, type, centre }[] }",
           .summary = "Declare a query anchor: faces or edges of the built geometry, found by label",
           .description = "A query anchor is an anchor found on built geometry by provenance label, with an expected "
                          "count [ANC-4]. It is re-checked after every edit, in this Component and every Component "
                          "that uses it: an edit that makes it vanish, split or change count is rejected with what "
                          "happened [REF-1, REF-2]. Use it in fillet and chamfer, measure and render_view highlight. "
                          "It cannot place things (no mates, no sketch planes) [ORD-3]: use analytic anchors for that.",
           .reply = "{ ok, expected: \"exactly 1\" | \"at least one\" ..., found: matches now, matches: up to 20 of "
                    "{ label, body, type, centre, area | length } } (a count mismatch is an error when the script ends).",
           .errors = {"duplicate name", "not a faces() or edges() value", "count mismatch (at the end of the script)"},
           .guides = {"labels"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"The body\");\n"
                    "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 20, height: 10, centre: [0, 0]}));\n"
                    "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", distance: 5, layer: \"solid\"}));",
           .example = "return declare_query(\"Main\", faces(\"block_top_face\", {feature: \"block\", role: \"end\"}),\n"
                      "                     \"Top face of the block, +Z\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               if (a.size() < 2 || !a[1].isObject() || !a[1].hasProperty("query"))
                   throw badArgument(ctx, "the second argument is faces(name, selector) or edges(name, spec)");
               std::string kind = field(a[1], "query").value_or("");
               std::string name = field(a[1], "name").value_or("");
               std::string def = field(a[1], "definition").value_or("");
               std::string doc = argString(ctx, a, 2, "doc");
               QJSValue opts = argObject(ctx, a, 3, "options");
               try {
                   geom::parseQuery(kind, def);
               } catch (const std::invalid_argument& e) {
                   throw badArgument(ctx, e.what());
               }
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a query anchor");
               requireUnique(ctx, c.anchors, name, "anchor", comp);
               requireDoc(ctx, doc, "a query anchor");
               Anchor an;
               an.name = name;
               an.type = kind;
               an.definition = def;
               an.doc = doc;
               an.requires_ = field(opts, "requires").value_or("");
               insertSorted(c.anchors, an);
               QVariantMap m{{"ok", true}};
               try {
                   // What it finds now (the final check runs when the script ends).
                   auto s = queryAnchorSummary(ctx, comp, name, buildFor(ctx, comp));
                   for (auto it = s.begin(); it != s.end(); ++it) m[it.key()] = it.value();
               } catch (const Rejection& r) {
                   m["note"] = QString::fromStdString("not evaluated yet: " + r.problem.message);
               }
               return reply(ctx, m);
           }});
}

} // namespace rc::api
