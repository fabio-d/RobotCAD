#include "api/BlueprintTool.h"

#include "core/Problem.h"
#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"
#include "expr/Ast.h"
#include "render/Blueprints.h"

#include <QBuffer>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QImageReader>
#include <QJsonArray>

#include <cmath>

namespace rc::api {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

[[noreturn]] void refuse(const std::string& msg, const std::string& hint = {}) {
    throw reject("invalid_argument", "add_blueprint: " + msg, hint, "blueprints");
}

std::string num(double v) { return expr::formatNumber(std::round(v * 1e6) / 1e6); }

// [u, v] (normalised, 0..1) from a JSON array, or nullopt when absent.
std::optional<std::pair<double, double>> point(const QJsonObject& o, const char* key, const char* what) {
    if (!o.contains(key)) return std::nullopt;
    QJsonArray a = o.value(key).toArray();
    if (a.size() != 2 || !a[0].isDouble() || !a[1].isDouble())
        refuse(std::string(what) + " is [u, v]: two numbers from 0 to 1, (0, 0) the image's top-left corner");
    double u = a[0].toDouble(), v = a[1].toDouble();
    if (u < 0 || u > 1 || v < 0 || v > 1)
        refuse(std::string(what) + " [" + num(u) + ", " + num(v) + "] is outside the image: coordinates are normalised, "
               "from 0 to 1 ((0, 0) top-left, (1, 1) bottom-right of the whole file), not pixels");
    return std::make_pair(u, v);
}

} // namespace

AddBlueprintResult addBlueprint(const Project& project, const QJsonObject& args) {
    const std::string comp = args.value("component").toString().toStdString();
    const std::string name = args.value("name").toString().toStdString();
    const bool replace = args.value("replace").toBool(false);
    const Component* c = project.component(comp);
    if (comp.empty() || !c) refuse(comp.empty() ? "`component` is missing" : "there is no Component " + q(comp));
    if (!isValidIdentifier(name))
        refuse("`name` " + q(name) + " is not a valid name; use letters, digits and underscores, starting with a letter",
               "say what it shows: \"front_drawing\", \"side_photo\"");
    const Blueprint* old = c->blueprint(name);
    if (old && !replace)
        refuse(q(comp) + " already has a blueprint " + q(name), "pass replace: true to change it (only the fields you give change)");
    if (!old && replace) refuse(q(comp) + " has no blueprint " + q(name) + " to replace");
    if (!old)
        for (auto& k : c->kindsOf(name))
            refuse(q(name) + " is already a " + k + " of " + q(comp) + "; members of different kinds need different names");

    Blueprint b = old ? *old : Blueprint{};
    b.name = name;
    if (args.contains("doc")) b.doc = args.value("doc").toString().toStdString();
    if (b.doc.empty()) refuse("`doc` is missing: say what the image shows and where it comes from");

    // The image: the file's bytes, kept as they are.
    const std::string image = args.value("image").toString().toStdString();
    if (!image.empty()) {
        QString path = QString::fromStdString(image);
        if (QFileInfo(path).isRelative() && !project.root.empty()) path = QDir(QString::fromStdString(project.root)).filePath(path);
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly))
            refuse("cannot read the image " + q(path.toStdString()) + ": " + f.errorString().toStdString(),
                   "give a path RobotCAD can read on this machine (relative paths are in the project directory)");
        if (f.size() > 25 * 1024 * 1024) refuse("the image is larger than 25 MB; reduce it first");
        auto bytes = std::make_shared<const std::string>(f.readAll().toStdString());
        QByteArray raw = QByteArray::fromRawData(bytes->data(), qsizetype(bytes->size()));
        QBuffer buf(&raw);
        buf.open(QIODevice::ReadOnly);
        QImageReader reader(&buf);
        const QSize size = reader.size();
        std::string fmt = reader.format().toLower().toStdString();
        if (!size.isValid() || fmt.empty())
            refuse(q(path.toStdString()) + " is not an image RobotCAD can read (PNG, JPEG, BMP, GIF, WebP)");
        if (fmt == "jpeg") fmt = "jpg";
        b.bytes = bytes;
        b.format = fmt;
        b.pixelWidth = size.width();
        b.pixelHeight = size.height();
    } else if (!old) {
        refuse("`image` is missing: the path of the image file");
    }

    // The plane: a standard view, or a frame anchor of the Component.
    if (args.contains("on")) b.on = args.value("on").toString().toStdString();
    if (b.on.empty())
        refuse("`on` is missing: a standard view (front, back, left, right, top, bottom) or a frame anchor of " + q(comp));

    // Placement on the image (normalised coordinates of the whole file).
    if (auto o = point(args, "origin", "origin")) { b.originU = o->first; b.originV = o->second; }
    if (args.contains("crop")) {
        QJsonArray a = args.value("crop").toArray();
        if (a.size() != 4) refuse("crop is [u0, v0, u1, v1]: the top-left and bottom-right corners of the part to show");
        double cr[4];
        for (int i = 0; i < 4; ++i) {
            cr[i] = a[i].toDouble(-1);
            if (cr[i] < 0 || cr[i] > 1) refuse("crop values are normalised, from 0 to 1, not pixels");
        }
        if (cr[2] <= cr[0] || cr[3] <= cr[1]) refuse("crop: u1 must be greater than u0, and v1 greater than v0");
        for (int i = 0; i < 4; ++i) b.crop[i] = cr[i];
    }

    // Scale: the whole image's width in mm, or two image points and their real distance.
    const bool hasWidth = args.contains("width"), hasScale = args.contains("scale");
    if (hasWidth && hasScale) refuse("give `width` or `scale`, not both");
    if (hasWidth) {
        const double w = args.value("width").toDouble(0);
        if (!(w > 0)) refuse("width is the real width, in mm, of the whole image (all its pixels), more than 0");
        b.width = w;
        b.scalePoints.clear();
    } else if (hasScale) {
        QJsonObject s = args.value("scale").toObject();
        auto from = point(s, "from", "scale.from"), to = point(s, "to", "scale.to");
        const double d = s.value("distance").toDouble(0);
        if (!from || !to || !(d > 0))
            refuse("scale is {from: [u, v], to: [u, v], distance: mm}: two points on the image and their real distance");
        const double du = (to->first - from->first) * b.pixelWidth, dv = (to->second - from->second) * b.pixelHeight;
        const double px = std::hypot(du, dv);
        if (px < 2) refuse("scale.from and scale.to are less than 2 pixels apart; choose points far apart");
        b.width = b.pixelWidth * d / px;
        b.scalePoints = {from->first, from->second, to->first, to->second, d};
    } else if (!old) {
        refuse("the scale is missing: `width` (the whole image's width in mm) or `scale` (two points and their distance)");
    }
    if (args.contains("opacity")) {
        const double op = args.value("opacity").toDouble(-1);
        if (op < 0 || op > 1) refuse("opacity is from 0 (invisible) to 1 (opaque)");
        b.opacity = op;
    }

    // Check the plane now: an unknown or wrong anchor is refused, with what there is.
    {
        eval::ComponentSystem cs(project, *c, project.resolvedFor(comp));
        try {
            render::blueprintPlane(b, cs.anchors());
        } catch (const Rejection& r) {
            std::string frames;
            for (auto& an : c->anchors)
                if (an.type == "frame") frames += (frames.empty() ? "" : ", ") + q(an.name);
            throw reject("invalid_argument", "add_blueprint: " + r.problem.message,
                         "on is front, back, left, right, top or bottom (the plane through the origin facing that view), "
                         "or a frame anchor of " + q(comp) + (frames.empty() ? std::string() : " (" + frames + ")"),
                         "blueprints");
        }
    }

    AddBlueprintResult res;
    res.project = project;
    Component& ce = res.project.editComponent(comp);
    if (old) {
        for (auto& x : ce.blueprints)
            if (x.name == name) x = b;
    } else {
        ce.blueprints.push_back(b);
        ce.sortMembers();
    }

    const double s = b.mmPerPixel();
    const bool view = render::isStandardSide(b.on);
    std::string t = std::string(old ? "Changed" : "Added") + " blueprint " + q(name) + " of " + q(comp) + " on " +
                    (view ? "the " + b.on + " view (the plane through the origin facing it)" : "frame " + q(b.on) +
                                                                                                   " (its XY plane, seen from +Z: image right = X, up = Y)") +
                    ".\n";
    t += "Image: " + std::to_string(b.pixelWidth) + " x " + std::to_string(b.pixelHeight) + " px (" + b.format +
         "); the whole image is " + num(b.width) + " x " + num(b.pixelHeight * s) + " mm, " + num(s) + " mm per pixel";
    if (b.scalePoints.size() == 5) t += " (from the scale points, " + num(b.scalePoints[4]) + " mm apart)";
    t += ".\nImage point [" + num(b.originU) + ", " + num(b.originV) + "] is at " +
         (view ? std::string("the origin") : "the frame's origin") + ".";
    if (!(b.crop[0] == 0 && b.crop[1] == 0 && b.crop[2] == 1 && b.crop[3] == 1))
        t += " Shown: crop [" + num(b.crop[0]) + ", " + num(b.crop[1]) + "] to [" + num(b.crop[2]) + ", " + num(b.crop[3]) +
             "], " + num((b.crop[2] - b.crop[0]) * b.pixelWidth * s) + " x " + num((b.crop[3] - b.crop[1]) * b.pixelHeight * s) + " mm.";
    t += "\nLook at it: render_view(\"" + comp + "\", {view: \"" +
         (view ? b.on : "blueprint:" + name) + "\"}) draws it behind the Component; the window shows it in that "
         "orthographic view. Check the scale against a dimension printed on the drawing (list_blueprints gives the corners).";
    res.text = t;
    return res;
}

} // namespace rc::api
