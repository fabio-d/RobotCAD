#include "app/View3D.h"

#include <QClipboard>
#include <QGuiApplication>
#include <QMenu>
#include <QHelpEvent>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QQuaternion>
#include <QPainter>
#include <QToolTip>
#include <QWheelEvent>
#include <cmath>
#include <limits>
#include <map>

namespace rc::app {

namespace {
QVector3D toQ(const Eigen::Vector3d& v) { return QVector3D(float(v.x()), float(v.y()), float(v.z())); }

const char* kShadedVs = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
uniform mat4 mvp;
uniform mat4 view;
out vec3 vNormal;
void main() {
    vNormal = mat3(view) * normal;
    gl_Position = mvp * vec4(position, 1.0);
})";

const char* kShadedFs = R"(#version 330 core
in vec3 vNormal;
uniform vec4 colour;
out vec4 fragColour;
void main() {
    vec3 n = normalize(vNormal);
    if (!gl_FrontFacing) n = -n;
    float light = 0.35 + 0.65 * max(dot(n, vec3(0.0, 0.0, 1.0)), 0.0);
    fragColour = vec4(colour.rgb * light, colour.a);
})";

const char* kFlatVs = R"(#version 330 core
layout(location = 0) in vec3 position;
uniform mat4 mvp;
void main() { gl_Position = mvp * vec4(position, 1.0); })";

const char* kFlatFs = R"(#version 330 core
uniform vec4 colour;
out vec4 fragColour;
void main() { fragColour = colour; })";

const char* kColouredVs = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 rgb;
uniform mat4 mvp;
out vec3 vColour;
void main() { vColour = rgb; gl_Position = mvp * vec4(position, 1.0); })";

const char* kColouredFs = R"(#version 330 core
in vec3 vColour;
uniform float alpha;
out vec4 fragColour;
void main() { fragColour = vec4(vColour, alpha); })";

// [UI-X1] Weighted blended order-independent transparency (McGuire and Bavoil 2013).
// Pass 0 accumulates premultiplied colour * weight (blend ONE, ONE); pass 1
// multiplies the revealage by (1 - alpha) (blend ZERO, ONE_MINUS_SRC_COLOR).
// GL 3.3 has no per-target blend functions, so the two go to two targets in two passes.
const char* kOitFs = R"(#version 330 core
in vec3 vNormal;
uniform vec4 colour;
uniform int pass;
out vec4 fragColour;
void main() {
    // A zero normal (degenerate triangle) would put NaN into the sums and spoil the pixel.
    vec3 n = dot(vNormal, vNormal) > 1e-12 ? normalize(vNormal) : vec3(0.0, 0.0, 1.0);
    if (!gl_FrontFacing) n = -n;
    float light = 0.35 + 0.65 * max(dot(n, vec3(0.0, 0.0, 1.0)), 0.0);
    float a = colour.a;
    float z = gl_FragCoord.z;
    float w = a * clamp(3e3 * pow(1.0 - z, 3.0), 1e-2, 3e3);
    if (pass == 0) fragColour = vec4(colour.rgb * light * a, a) * w;
    else fragColour = vec4(a);
})";

const char* kTexturedVs = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec2 uv;
uniform mat4 mvp;
out vec2 vUv;
void main() { vUv = uv; gl_Position = mvp * vec4(position, 1.0); })";

const char* kTexturedFs = R"(#version 330 core
in vec2 vUv;
uniform sampler2D image;
uniform float opacity;
out vec4 fragColour;
void main() { vec4 c = texture(image, vUv); fragColour = vec4(c.rgb, c.a * opacity); })";

const char* kQuadVs = R"(#version 330 core
out vec2 uv;
void main() {
    vec2 p = vec2((gl_VertexID & 1) * 2.0 - 1.0, (gl_VertexID >> 1) * 2.0 - 1.0);
    uv = p * 0.5 + 0.5;
    gl_Position = vec4(p, 0.0, 1.0);
})";

const char* kCompositeFs = R"(#version 330 core
in vec2 uv;
uniform sampler2D accum;
uniform sampler2D reveal;
out vec4 fragColour;
void main() {
    vec4 s = texture(accum, uv);
    float r = texture(reveal, uv).r;
    if (r >= 0.9999) discard;
    vec3 avg = clamp(s.rgb / max(s.a, 1e-5), 0.0, 1.0);
    fragColour = vec4(avg, 1.0 - r);
})";

bool rayTriangle(const QVector3D& o, const QVector3D& d, const QVector3D& a, const QVector3D& b, const QVector3D& c, float& t) {
    QVector3D e1 = b - a, e2 = c - a;
    QVector3D p = QVector3D::crossProduct(d, e2);
    float det = QVector3D::dotProduct(e1, p);
    if (std::fabs(det) < 1e-12f) return false;
    float inv = 1.0f / det;
    QVector3D s = o - a;
    float u = QVector3D::dotProduct(s, p) * inv;
    if (u < 0 || u > 1) return false;
    QVector3D qv = QVector3D::crossProduct(s, e1);
    float v = QVector3D::dotProduct(d, qv) * inv;
    if (v < 0 || u + v > 1) return false;
    t = QVector3D::dotProduct(e2, qv) * inv;
    return t > 0;
}

} // namespace

View3D::View3D(QWidget* parent) : QOpenGLWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(200, 150);
    setViewAngles(-45, 30);
}

View3D::~View3D() {
    makeCurrent();
    freeGpu();
    textures_.clear();
    bpVbo_.destroy();
    accum_.reset();
    reveal_.reset();
    doneCurrent();
}

void View3D::setScene(Scene scene, bool keepCamera) {
    if (scene.toolpaths.empty()) scene.toolpaths = std::move(scene_.toolpaths);   // As printed stays on
    scene_ = std::move(scene);
    dirty_ = true;
    // Picked items hold indices into the scene: keep only those still pointing at the same thing.
    auto stillThere = [&](const PickItem& it) {
        switch (it.kind) {
        case PickItem::Vertex: case PickItem::Face:
            return size_t(it.index) < scene_.bodies.size() && scene_.bodies[size_t(it.index)].id == it.id;
        case PickItem::Edge:
            return size_t(it.index) < scene_.bodies.size() && scene_.bodies[size_t(it.index)].id == it.id &&
                   size_t(it.sub) < scene_.bodies[size_t(it.index)].mesh.edges.size();
        case PickItem::Anchor: return size_t(it.index) < scene_.anchors.size() && scene_.anchors[size_t(it.index)].id == it.id;
        case PickItem::Curve: return size_t(it.index) < scene_.curves.size() && scene_.curves[size_t(it.index)].id == it.id;
        default: return true;
        }
    };
    if (!std::all_of(items_.begin(), items_.end(), stillThere)) items_.clear();
    if (!stillThere(refItem_)) clearMeasureReference();
    hoverCands_.clear();
    computeMeasurement();
    if (!keepCamera) fitAll();
    update();
}

void View3D::setToolpaths(std::vector<SceneToolpaths> paths) {
    scene_.toolpaths = std::move(paths);
    dirty_ = true;
    update();
}

void View3D::setMarker(std::optional<Marker> m) {
    marker_ = std::move(m);
    update();
}

void View3D::setReplaced(const std::set<std::string>& ids) {
    if (ids == replaced_) return;
    replaced_ = ids;
    update();
}

bool View3D::isHidden(const std::string& id) const {
    if (hidden_.count(id)) return true;
    // An instance hides everything under it: "instance:cyl" hides "instance:cyl/solid".
    // A layer row hides every body of that layer: "instance:cyl/solid" hides "instance:cyl/solid#2".
    for (auto& h : hidden_)
        if (id.size() > h.size() && id.compare(0, h.size(), h) == 0 && (id[h.size()] == '/' || id[h.size()] == '#')) return true;
    return false;
}

void View3D::setHiddenKinds(const std::set<std::string>& kinds) {
    hiddenKinds_ = kinds;
    update();
}

void View3D::setHidden(const std::set<std::string>& ids) {
    hidden_ = ids;
    update();
}

void View3D::setHighlighted(const std::set<std::string>& ids) {
    highlighted_ = ids;
    update();
}

namespace {
const float kHalfFov = 17.5f;   // degrees: half the vertical field of view (perspective); ortho shows the same height
} // namespace

// The distance at which a box (its corners, around `target_`) fits the view as the camera looks now,
// horizontally and vertically, with a margin. Perspective: each corner nearer the camera needs more room.
float View3D::fitDistance(const QVector3D& lo, const QVector3D& hi) const {
    const float aspect = height() > 0 && width() > 0 ? float(width()) / float(height()) : 1.0f;
    const float tv = std::tan(qDegreesToRadians(kHalfFov)), th = tv * aspect;
    const QVector3D R = cameraRight(), U = cameraUp(), B = cameraBack();
    float d = 0;
    for (int i = 0; i < 8; ++i) {
        const QVector3D c(i & 1 ? hi.x() : lo.x(), i & 2 ? hi.y() : lo.y(), i & 4 ? hi.z() : lo.z());
        const QVector3D v = c - target_;
        const float x = std::abs(QVector3D::dotProduct(v, R)) * 1.08f, y = std::abs(QVector3D::dotProduct(v, U)) * 1.08f;
        const float z = ortho_ ? 0.0f : QVector3D::dotProduct(v, B);
        d = std::max({d, z + x / th, z + y / tv});
    }
    return std::max(10.0f, d);
}

// [UI-S3] Find in 3D view: frame what an outline row stands for (the id itself, or everything under it:
// "instance:a" covers "instance:a/b", "layer:x" covers "layer:x#2"); "" frames everything (Fit all).
bool View3D::fitTo(const std::string& id) {
    auto covers = [&](const std::string& x) {
        if (id.empty() || x == id) return true;
        return x.size() > id.size() && x.compare(0, id.size(), id) == 0 && (x[id.size()] == '/' || x[id.size()] == '#');
    };
    QVector3D lo(1e30f, 1e30f, 1e30f), hi(-1e30f, -1e30f, -1e30f);
    bool any = false;
    auto add = [&](const QVector3D& p) {
        lo = QVector3D(std::min(lo.x(), p.x()), std::min(lo.y(), p.y()), std::min(lo.z(), p.z()));
        hi = QVector3D(std::max(hi.x(), p.x()), std::max(hi.y(), p.y()), std::max(hi.z(), p.z()));
        any = true;
    };
    for (auto& b : scene_.bodies)
        if (covers(b.id))
            for (size_t i = 0; i + 2 < b.mesh.positions.size(); i += 3)
                add({b.mesh.positions[i], b.mesh.positions[i + 1], b.mesh.positions[i + 2]});
    for (auto& c : scene_.curves)
        if (covers(c.id))
            for (auto& p : c.points) add(p);
    for (auto& a : scene_.anchors)
        if (covers(a.id)) add(a.origin);
    if (!id.empty()) {
        if (!any) return false;
        target_ = (lo + hi) / 2;
        fitted_ = {lo, hi};
        distance_ = fitDistance(lo, hi);
        update();
        return true;
    }
    for (auto& b : scene_.blueprints) {   // a drawing to trace counts, even before anything is built
        QVector3D R = toQ(b.right), U = toQ(b.up), K = toQ(b.back);
        QVector3D c = R * float(b.centreRight) + U * float(b.centreUp) + K * float(b.depth);
        for (float sr : {-0.5f, 0.5f})
            for (float su : {-0.5f, 0.5f}) add(c + R * (sr * float(b.width)) + U * (su * float(b.height)));
    }
    if (!any) {
        target_ = {0, 0, 0};
        distance_ = 100;
        fitted_.reset();
    } else {
        target_ = (lo + hi) / 2;
        fitted_ = {lo, hi};
        distance_ = fitDistance(lo, hi);
    }
    update();
    return true;
}

void View3D::fitAll() { fitTo(""); }

bool View3D::hasDrawn(const std::string& id) const {
    auto covers = [&](const std::string& x) {
        return x == id || (x.size() > id.size() && x.compare(0, id.size(), id) == 0 && (x[id.size()] == '/' || x[id.size()] == '#'));
    };
    for (auto& b : scene_.bodies) if (covers(b.id)) return true;
    for (auto& c : scene_.curves) if (covers(c.id)) return true;
    for (auto& a : scene_.anchors) if (covers(a.id)) return true;
    return false;
}

namespace {
// The camera's orientation from its right, up and back (towards the viewer) directions.
QQuaternion cameraFrom(const QVector3D& right, const QVector3D& up, const QVector3D& back) {
    return QQuaternion::fromAxes(right.normalized(), up.normalized(), back.normalized());
}
} // namespace

// Standard views look at the scene from one side, Z up (top and bottom: Y up, as on a drawing).
void View3D::setStandardView(const QString& name) {
    const QVector3D X(1, 0, 0), Y(0, 1, 0), Z(0, 0, 1);
    if (name == "front") rot_ = cameraFrom(X, Z, -Y);
    else if (name == "back") rot_ = cameraFrom(-X, Z, Y);
    else if (name == "right") rot_ = cameraFrom(Y, Z, X);
    else if (name == "left") rot_ = cameraFrom(-Y, Z, -X);
    else if (name == "top") rot_ = cameraFrom(X, Y, Z);
    else if (name == "bottom") rot_ = cameraFrom(X, -Y, -Z);
    else return setViewAngles(-45, 30);
    viewName_ = name;
    if (fitted_) distance_ = fitDistance(fitted_->first, fitted_->second);   // still framed: from this side
    emit viewChanged();
    update();
}

// Yaw about Z from the front view, pitch above the XY plane.
void View3D::setViewAngles(float yaw, float pitch) {
    float y = qDegreesToRadians(yaw), p = qDegreesToRadians(std::clamp(pitch, -89.9f, 89.9f));
    QVector3D back(std::sin(y) * std::cos(p), -std::cos(y) * std::cos(p), std::sin(p));
    QVector3D right = QVector3D::crossProduct(QVector3D(0, 0, 1), back).normalized();
    rot_ = cameraFrom(right, QVector3D::crossProduct(back, right), back);
    viewName_ = yaw == -45 && pitch == 30 ? "iso" : "";
    if (fitted_) distance_ = fitDistance(fitted_->first, fitted_->second);
    emit viewChanged();
    update();
}

std::vector<std::string> View3D::visibleBlueprints() const {
    std::vector<std::string> out;
    if (!ortho_) return out;
    for (auto& b : scene_.blueprints)
        if (QVector3D::dotProduct(cameraBack(), toQ(b.back)) > 0.9999f && QVector3D::dotProduct(cameraUp(), toQ(b.up)) > 0.9999f)
            out.push_back(b.id);
    return out;
}

bool View3D::lookAtBlueprint(const std::string& name) {
    for (auto& b : scene_.blueprints) {
        if (b.id != name) continue;
        rot_ = cameraFrom(toQ(b.right), toQ(b.up), toQ(b.back));
        viewName_.clear();
        for (const char* v : {"front", "back", "left", "right", "top", "bottom"}) {
            QQuaternion was = rot_;
            setStandardView(v);
            const bool same = QVector3D::dotProduct(cameraBack(), toQ(b.back)) > 0.9999f &&
                              QVector3D::dotProduct(cameraUp(), toQ(b.up)) > 0.9999f;
            if (same) break;
            rot_ = was;
            viewName_.clear();
        }
        QVector3D R = toQ(b.right), U = toQ(b.up), K = toQ(b.back);
        target_ = R * float(b.centreRight) + U * float(b.centreUp) + K * float(b.depth);
        distance_ = std::max(10.0f, float(std::hypot(b.width, b.height)) * 1.2f);
        fitted_.reset();
        if (!ortho_) setOrtho(true);
        emit viewChanged();
        update();
        return true;
    }
    return false;
}

// [BP-2] Behind everything (no depth), in the view's plane through the origin.
void View3D::drawBlueprints(const QMatrix4x4& mvp) {
    auto visible = visibleBlueprints();
    if (visible.empty() || !textured_.isLinked()) return;
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    textured_.bind();
    textured_.setUniformValue("mvp", mvp);
    textured_.setUniformValue("image", 0);
    for (auto& b : scene_.blueprints) {
        if (std::find(visible.begin(), visible.end(), b.id) == visible.end()) continue;
        auto& tex = textures_[b.key];
        if (!tex) {
            if (b.image.isNull()) continue;
            tex = std::make_unique<QOpenGLTexture>(b.image);   // row 0 = the image's top
            tex->setMinificationFilter(QOpenGLTexture::LinearMipMapLinear);
            tex->setMagnificationFilter(QOpenGLTexture::Linear);
            tex->setWrapMode(QOpenGLTexture::ClampToEdge);
        }
        QVector3D R = toQ(b.right), U = toQ(b.up), K = toQ(b.back);
        const float w = float(b.width), h = float(b.height);
        QVector3D c = R * float(b.centreRight) + U * float(b.centreUp) + K * float(b.depth);
        auto P = [&](float sr, float su) { return c + R * (sr * w / 2) + U * (su * h / 2); };
        QVector3D tl = P(-1, 1), tr = P(1, 1), bl = P(-1, -1), br = P(1, -1);
        float data[] = {bl.x(), bl.y(), bl.z(), 0, 1, br.x(), br.y(), br.z(), 1, 1,
                        tl.x(), tl.y(), tl.z(), 0, 0, tr.x(), tr.y(), tr.z(), 1, 0};
        bpVao_->bind();
        bpVbo_.bind();
        bpVbo_.allocate(data, sizeof data);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), nullptr);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
        textured_.setUniformValue("opacity", float(b.opacity));
        tex->bind(0);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        tex->release(0);
        bpVao_->release();
    }
    textured_.release();
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
}

void View3D::setOrtho(bool on) {
    ortho_ = on;
    if (fitted_) distance_ = fitDistance(fitted_->first, fitted_->second);
    emit viewChanged();
    update();
}

QVector3D View3D::cameraRight() const { return rot_.rotatedVector(QVector3D(1, 0, 0)); }
QVector3D View3D::cameraUp() const { return rot_.rotatedVector(QVector3D(0, 1, 0)); }
QVector3D View3D::cameraBack() const { return rot_.rotatedVector(QVector3D(0, 0, 1)); }

QMatrix4x4 View3D::viewMatrix() const {
    QMatrix4x4 m;
    m.lookAt(target_ + cameraBack() * distance_, target_, cameraUp());
    return m;
}

QMatrix4x4 View3D::projMatrix() const {
    QMatrix4x4 m;
    float aspect = height() > 0 ? float(width()) / float(height()) : 1.0f;
    if (ortho_) {
        // The same height at the target as the perspective view shows, so switching keeps the size.
        float h = distance_ * std::tan(qDegreesToRadians(kHalfFov));
        m.ortho(-h * aspect, h * aspect, -h, h, -distance_ * 100.0f, distance_ * 100.0f);
    } else {
        m.perspective(2 * kHalfFov, aspect, distance_ * 0.01f, distance_ * 100.0f);
    }
    return m;
}

// World size of one pixel at the target's depth.
float View3D::pixelSize() const {
    return 2 * distance_ * std::tan(qDegreesToRadians(kHalfFov)) / std::max(1, height());
}

void View3D::initializeGL() {
    initializeOpenGLFunctions();
    glReady_ = shaded_.addShaderFromSourceCode(QOpenGLShader::Vertex, kShadedVs) &&
               shaded_.addShaderFromSourceCode(QOpenGLShader::Fragment, kShadedFs) && shaded_.link() &&
               flat_.addShaderFromSourceCode(QOpenGLShader::Vertex, kFlatVs) &&
               flat_.addShaderFromSourceCode(QOpenGLShader::Fragment, kFlatFs) && flat_.link() &&
               coloured_.addShaderFromSourceCode(QOpenGLShader::Vertex, kColouredVs) &&
               coloured_.addShaderFromSourceCode(QOpenGLShader::Fragment, kColouredFs) && coloured_.link();
    oitReady_ = glReady_ && oit_.addShaderFromSourceCode(QOpenGLShader::Vertex, kShadedVs) &&
                oit_.addShaderFromSourceCode(QOpenGLShader::Fragment, kOitFs) && oit_.link() &&
                composite_.addShaderFromSourceCode(QOpenGLShader::Vertex, kQuadVs) &&
                composite_.addShaderFromSourceCode(QOpenGLShader::Fragment, kCompositeFs) && composite_.link();
    textured_.addShaderFromSourceCode(QOpenGLShader::Vertex, kTexturedVs);
    textured_.addShaderFromSourceCode(QOpenGLShader::Fragment, kTexturedFs);
    textured_.link();
    bpVao_ = std::make_unique<QOpenGLVertexArrayObject>();
    bpVao_->create();
    bpVbo_.create();
    quadVao_ = std::make_unique<QOpenGLVertexArrayObject>();
    quadVao_->create();
    lineVao_ = std::make_unique<QOpenGLVertexArrayObject>();
    lineVao_->create();
    lineVbo_.create();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    blendOver();
}

// Ordinary "over" blending that leaves the destination alpha at 1: the widget's
// image is composed into the window as premultiplied, and an alpha below 1 there
// turns translucent pixels into saturated colour fringes.
void View3D::blendOver() { glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE); }

// A view framed before it had its final size (a hidden tab, a preview being laid out) frames again,
// until the user moves the camera.
void View3D::resizeGL(int, int) {
    if (fitted_) distance_ = fitDistance(fitted_->first, fitted_->second);
}

void View3D::setXRay(bool on) {
    xray_ = on;
    update();
}

bool View3D::ensureOitTargets() {
    if (!oitReady_) return false;
    const qreal dpr = devicePixelRatioF();
    QSize size(std::max(1, int(width() * dpr)), std::max(1, int(height() * dpr)));
    if (!accum_ || accum_->size() != size) {
        QOpenGLFramebufferObjectFormat f;
        f.setAttachment(QOpenGLFramebufferObject::NoAttachment);
        f.setInternalTextureFormat(GL_RGBA16F);
        accum_ = std::make_unique<QOpenGLFramebufferObject>(size, f);
        reveal_ = std::make_unique<QOpenGLFramebufferObject>(size, f);
    }
    return accum_->isValid() && reveal_->isValid();
}

void View3D::drawBodiesXRay(const QMatrix4x4& mvp, const QMatrix4x4& view) {
    // What is hovered (in the view or in the outline) stands out: everything else fades.
    auto hoveredBody = [&](const SceneBody& b) { return hoverId_ == b.id || isHighlighted(b.id); };
    bool anyHover = !hoverId_.empty() || !highlighted_.empty();
    const bool isolate = anyHover && (QGuiApplication::queryKeyboardModifiers() & Qt::AltModifier);
    auto visible = [&](const SceneBody& b) { return !isHidden(b.id) && !replaced_.count(b.id) && !hiddenKinds_.count(b.kind); };
    if (ensureOitTargets()) {
        const GLuint screen = defaultFramebufferObject();
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        for (int pass = 0; pass < 2; ++pass) {
            QOpenGLFramebufferObject* target = pass == 0 ? accum_.get() : reveal_.get();
            target->bind();
            glViewport(0, 0, target->width(), target->height());
            if (pass == 0) glClearColor(0, 0, 0, 0);
            else glClearColor(1, 1, 1, 1);
            glClear(GL_COLOR_BUFFER_BIT);
            if (pass == 0) glBlendFunc(GL_ONE, GL_ONE);
            else glBlendFunc(GL_ZERO, GL_ONE_MINUS_SRC_COLOR);
            oit_.bind();
            oit_.setUniformValue("mvp", mvp);
            oit_.setUniformValue("view", view);
            oit_.setUniformValue("pass", pass);
            for (size_t i = 0; i < scene_.bodies.size(); ++i) {
                auto& b = scene_.bodies[i];
                if (!visible(b) || hoveredBody(b)) continue;
                float a = b.construction ? 0.12f : 0.25f;
                if (anyHover) a = isolate ? 0.0f : b.construction ? 0.05f : 0.10f;
                if (!inContext(b.id)) a = std::min(a, 0.04f);
                if (a <= 0) continue;
                QColor c = b.colour;
                c.setAlphaF(a);
                oit_.setUniformValue("colour", c);
                gpu_[i].vao->bind();
                glDrawElements(GL_TRIANGLES, gpu_[i].count, GL_UNSIGNED_INT, nullptr);
                gpu_[i].vao->release();
            }
            oit_.release();
        }
        glBindFramebuffer(GL_FRAMEBUFFER, screen);
        const qreal dpr = devicePixelRatioF();
        glViewport(0, 0, int(width() * dpr), int(height() * dpr));
        blendOver();
        composite_.bind();
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, accum_->texture());
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, reveal_->texture());
        composite_.setUniformValue("accum", 0);
        composite_.setUniformValue("reveal", 1);
        quadVao_->bind();
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        quadVao_->release();
        glActiveTexture(GL_TEXTURE0);
        composite_.release();
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);
    }
    // The hovered bodies last, opaque and red, over everything: a fresh depth buffer
    // keeps their own faces in order while nothing else can cover them.
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);   // its own edges stay in front of its faces
    glPolygonOffset(1, 1);
    shaded_.bind();
    shaded_.setUniformValue("mvp", mvp);
    shaded_.setUniformValue("view", view);
    for (size_t i = 0; i < scene_.bodies.size(); ++i) {
        auto& b = scene_.bodies[i];
        if (!visible(b) || !hoveredBody(b)) continue;
        shaded_.setUniformValue("colour", QColor("#E04040"));
        gpu_[i].vao->bind();
        glDrawElements(GL_TRIANGLES, gpu_[i].count, GL_UNSIGNED_INT, nullptr);
        gpu_[i].vao->release();
    }
    shaded_.release();
    glDisable(GL_POLYGON_OFFSET_FILL);
    // The depth buffer now holds only the hovered bodies: edges, curves and anchors
    // show everywhere except behind them.
}

void View3D::freeGpu() {
    for (auto& g : gpu_) {
        g.vbo.destroy();
        g.ibo.destroy();
        g.edgeVbo.destroy();
    }
    gpu_.clear();
    for (auto& g : gpuPaths_) g.vbo.destroy();
    gpuPaths_.clear();
}

void View3D::upload() {
    freeGpu();
    gpu_.resize(scene_.bodies.size());
    for (size_t i = 0; i < scene_.bodies.size(); ++i) {
        auto& m = scene_.bodies[i].mesh;
        auto& g = gpu_[i];
        std::vector<float> inter;
        inter.reserve(m.positions.size() * 2);
        for (size_t k = 0; k + 2 < m.positions.size(); k += 3) {
            inter.insert(inter.end(), {m.positions[k], m.positions[k + 1], m.positions[k + 2]});
            inter.insert(inter.end(), {m.normals[k], m.normals[k + 1], m.normals[k + 2]});
        }
        g.vao = std::make_unique<QOpenGLVertexArrayObject>();
        g.vao->create();
        g.vao->bind();
        g.vbo.create();
        g.vbo.bind();
        g.vbo.allocate(inter.data(), int(inter.size() * sizeof(float)));
        g.ibo.create();
        g.ibo.bind();
        g.ibo.allocate(m.indices.data(), int(m.indices.size() * sizeof(unsigned)));
        g.count = int(m.indices.size());
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
        g.vao->release();

        std::vector<float> edges;
        for (auto& line : m.edges) {
            g.edgeRanges.push_back({int(edges.size() / 3), int(line.size() / 3)});
            edges.insert(edges.end(), line.begin(), line.end());
        }
        g.edgeVao = std::make_unique<QOpenGLVertexArrayObject>();
        g.edgeVao->create();
        g.edgeVao->bind();
        g.edgeVbo.create();
        g.edgeVbo.bind();
        g.edgeVbo.allocate(edges.data(), int(edges.size() * sizeof(float)));
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
        g.edgeVao->release();
    }
    gpuPaths_.resize(scene_.toolpaths.size());
    for (size_t i = 0; i < scene_.toolpaths.size(); ++i) {
        const auto& tp = scene_.toolpaths[i];
        auto& g = gpuPaths_[i];
        std::vector<float> inter;
        const size_t n = std::min(tp.xyz.size(), tp.rgb.size()) / 3;
        inter.reserve(n * 6);
        for (size_t k = 0; k < n; ++k)
            inter.insert(inter.end(), {tp.xyz[k * 3], tp.xyz[k * 3 + 1], tp.xyz[k * 3 + 2], tp.rgb[k * 3], tp.rgb[k * 3 + 1], tp.rgb[k * 3 + 2]});
        g.vao = std::make_unique<QOpenGLVertexArrayObject>();
        g.vao->create();
        g.vao->bind();
        g.vbo.create();
        g.vbo.bind();
        g.vbo.allocate(inter.data(), int(inter.size() * sizeof(float)));
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
        g.vao->release();
        g.count = int(n);
    }
    dirty_ = false;
}

void View3D::drawLines(const std::vector<QVector3D>& pts, const QColor& c, GLenum mode, float width) {
    if (pts.empty()) return;
    lineVao_->bind();
    lineVbo_.bind();
    lineVbo_.allocate(pts.data(), int(pts.size() * sizeof(QVector3D)));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(QVector3D), nullptr);
    flat_.setUniformValue("colour", c);
    glLineWidth(width);
    glDrawArrays(mode, 0, GLsizei(pts.size()));
    lineVao_->release();
}

void View3D::paintGL() {
    glClearColor(0.93f, 0.94f, 0.96f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!glReady_) return;
    if (shot_) {
        drawScreenshot();
        return;
    }
    if (dirty_) upload();
    // The overlay's QPainter changes GL state: set what this pass relies on every frame.
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glEnable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    blendOver();
    QMatrix4x4 view = viewMatrix(), mvp = projMatrix() * view;
    drawBlueprints(mvp);
    auto covers = [](const std::string& sel, const std::string& id) {
        return !sel.empty() && (id == sel || (id.size() > sel.size() && id.compare(0, sel.size(), sel) == 0 &&
                                              (id[sel.size()] == '/' || id[sel.size()] == '#')));
    };

    // Opaque bodies first, then construction bodies translucent.
    if (xray_) drawBodiesXRay(mvp, view);
    else for (int pass = 0; pass < 2; ++pass) {
        shaded_.bind();
        shaded_.setUniformValue("mvp", mvp);
        shaded_.setUniformValue("view", view);
        glEnable(GL_POLYGON_OFFSET_FILL);
        // Construction bodies sit a little further back: where one lies exactly on a
        // part's face (a cavity on the floor it cut), the part's face wins cleanly
        // instead of fighting it pixel by pixel.
        if (pass == 0) glPolygonOffset(1, 1);
        else glPolygonOffset(4, 16);
        if (pass == 1) glDepthMask(GL_FALSE);
        for (size_t i = 0; i < scene_.bodies.size(); ++i) {
            auto& b = scene_.bodies[i];
            // [UI-S2] Outside the entered instance: ghosted with the construction bodies.
            const bool ghost = b.construction || !inContext(b.id);
            if (isHidden(b.id) || replaced_.count(b.id) || hiddenKinds_.count(b.kind) || ghost != (pass == 1)) continue;
            QColor c = isHighlighted(b.id) || hoverId_ == b.id ? QColor("#E04040")
                       : covers(selected_, b.id)                ? QColor("#F09020")
                                                                : b.colour;
            c.setAlphaF(!inContext(b.id) ? 0.12f : b.construction ? 0.35f : 1.0f);
            shaded_.setUniformValue("colour", c);
            gpu_[i].vao->bind();
            glDrawElements(GL_TRIANGLES, gpu_[i].count, GL_UNSIGNED_INT, nullptr);
            gpu_[i].vao->release();
        }
        glDepthMask(GL_TRUE);
        glDisable(GL_POLYGON_OFFSET_FILL);
        shaded_.release();
    }
    flat_.bind();
    flat_.setUniformValue("mvp", mvp);
    for (size_t i = 0; i < scene_.bodies.size(); ++i) {
        if (isHidden(scene_.bodies[i].id) || replaced_.count(scene_.bodies[i].id) || hiddenKinds_.count(scene_.bodies[i].kind)) continue;
        QColor edge(30, 30, 30);
        if (xray_) {
            const bool hov = hoverId_ == scene_.bodies[i].id || isHighlighted(scene_.bodies[i].id);
            const bool anyHover = !hoverId_.empty() || !highlighted_.empty();
            edge.setAlphaF(hov ? 1.0f : anyHover ? 0.15f : scene_.bodies[i].construction ? 0.3f : 0.6f);
        }
        if (!inContext(scene_.bodies[i].id)) edge.setAlphaF(0.1f);
        flat_.setUniformValue("colour", edge);
        glLineWidth(1.0f);
        gpu_[i].edgeVao->bind();
        for (auto [first, count] : gpu_[i].edgeRanges) glDrawArrays(GL_LINE_STRIP, first, count);
        gpu_[i].edgeVao->release();
    }
    // [PLAN-12] Toolpaths, depth tested with the bodies; translucent like the bodies they stand in for (X-ray, or
    // outside the entered instance).
    if (!gpuPaths_.empty()) {
        glEnable(GL_BLEND);
        blendOver();   // X-ray's passes leave their own blending
        coloured_.bind();
        coloured_.setUniformValue("mvp", mvp);
        glLineWidth(1.5f);
        for (size_t i = 0; i < gpuPaths_.size() && i < scene_.toolpaths.size(); ++i) {
            const std::string& id = scene_.toolpaths[i].id;
            if (isHidden(id) || !gpuPaths_[i].count) continue;
            const std::string body = id.rfind("toolpaths:", 0) == 0 ? id.substr(10) : id;
            const float alpha = !inContext(body) ? 0.12f : xray_ ? 0.3f : 1.0f;
            coloured_.setUniformValue("alpha", alpha);
            glDepthMask(alpha < 1 ? GL_FALSE : GL_TRUE);
            gpuPaths_[i].vao->bind();
            glDrawArrays(GL_LINES, 0, gpuPaths_[i].count);
            gpuPaths_[i].vao->release();
        }
        glDepthMask(GL_TRUE);
        flat_.bind();
        flat_.setUniformValue("mvp", mvp);
    }
    for (auto& c : scene_.curves) {
        if (isHidden(c.id) || hiddenKinds_.count("sketch") || !inContext(c.id)) continue;
        QColor col = isHighlighted(c.id) || hoverId_ == c.id ? QColor("#E04040")
                     : covers(selected_, c.id)                ? QColor("#F09020")
                     : c.construction                             ? QColor("#7090C0")
                                                                  : QColor("#2060D0");
        drawLines(c.points, col, GL_LINE_STRIP, 2.0f);
    }
    float s = distance_ * 0.05f;
    for (auto& a : scene_.anchors) {
        if (isHidden(a.id) || hiddenKinds_.count("anchor") || !inContext(a.id)) continue;
        // Hovered: the same axis colours, thinner lines (red would hide which axis is which).
        bool hi = isHighlighted(a.id) || hoverId_ == a.id;
        const float w = hi ? 1.0f : 2.5f;
        if (a.type == "frame" || a.type == "plane") {
            drawLines({a.origin, a.origin + a.x * s}, QColor("#D03030"), GL_LINES, w);
            drawLines({a.origin, a.origin + a.y * s}, QColor("#30A030"), GL_LINES, w);
        }
        if (a.type != "point")
            drawLines({a.origin, a.origin + a.z * s}, QColor("#3040D0"), GL_LINES, w);
        float d = s * 0.15f;
        drawLines({a.origin - QVector3D(d, 0, 0), a.origin + QVector3D(d, 0, 0), a.origin - QVector3D(0, d, 0),
                   a.origin + QVector3D(0, d, 0), a.origin - QVector3D(0, 0, d), a.origin + QVector3D(0, 0, d)},
                  covers(selected_, a.id) ? QColor("#F09020") : QColor("#202020"), GL_LINES, covers(selected_, a.id) ? 4.0f : 2.0f);
    }
    flat_.release();
    drawOverlay();
}

QPointF View3D::toScreen(const QVector3D& w) const {
    QVector3D n = (projMatrix() * viewMatrix()).map(w);
    return QPointF((n.x() + 1) / 2 * width(), (1 - n.y()) / 2 * height());
}

bool View3D::inContext(const std::string& id) const {
    if (context_.empty()) return true;
    const std::string pre = "instance:" + context_ + "/";
    return id.compare(0, pre.size(), pre) == 0;
}

namespace {

QVector3D vtx(const geom::Mesh& m, unsigned k) {
    return QVector3D(m.positions[3 * k], m.positions[3 * k + 1], m.positions[3 * k + 2]);
}

// The point of segment p0-p1 nearest to the ray o + t d (d unit): where the cursor is on it in 3D
// (interpolating on screen would be skewed by perspective).
QVector3D nearestOnSegment(const QVector3D& p0, const QVector3D& p1, const QVector3D& o, const QVector3D& d) {
    QVector3D u = p1 - p0, w = p0 - o;
    float a = QVector3D::dotProduct(u, u), b = QVector3D::dotProduct(u, d), c = QVector3D::dotProduct(u, w),
          e = QVector3D::dotProduct(d, w);
    float den = a - b * b;   // |d| = 1
    float s = den > 1e-12f * a ? (b * e - c) / den : 0;
    return p0 + u * std::clamp(s, 0.0f, 1.0f);
}

std::vector<QVector3D> polyline(const std::vector<float>& line) {
    std::vector<QVector3D> pts;
    for (size_t i = 0; i + 2 < line.size(); i += 3) pts.push_back({line[i], line[i + 1], line[i + 2]});
    return pts;
}

QString mm(double v) {
    QString s = QString::number(v, 'f', 3);
    if (s == "-0.000") s = "0.000";
    return s;
}

double angleDeg(const QVector3D& a, const QVector3D& b) {
    double c = std::clamp(double(QVector3D::dotProduct(a.normalized(), b.normalized())), -1.0, 1.0);
    return std::acos(c) * 180.0 / M_PI;
}

// What a picked item stands for in a measurement.
struct Prim {
    enum K { Point, Line, Plane } k = Point;
    QVector3D p, d;   // point; line: a point on it near the pick and the direction; plane: point and normal
    QString what;
};

// A polyline as a straight line, a circle (its centre) or a point near the pick.
Prim curvePrim(const std::vector<QVector3D>& pts, const QVector3D& hit, const QString& kind) {
    Prim r;
    r.p = hit;
    r.what = "point on " + kind;
    if (pts.size() < 2) return r;
    QVector3D p0 = pts.front(), pn = pts.back();
    // Straight: every point on the line through the ends.
    QVector3D d = pn - p0;
    float len = d.length();
    if (len > 1e-6f) {
        QVector3D u = d / len;
        bool straight = true;
        for (auto& q : pts) {
            QVector3D w = q - p0;
            if ((w - u * QVector3D::dotProduct(w, u)).length() > 1e-4f * len + 1e-5f) { straight = false; break; }
        }
        if (straight) {
            r.k = Prim::Line;
            r.d = u;
            r.p = p0 + u * QVector3D::dotProduct(hit - p0, u);
            r.what = "straight " + kind + " (as a line)";
            return r;
        }
    }
    // A circle or an arc: the circumcentre of three points, checked on all of them.
    if (pts.size() >= 5) {
        QVector3D a = pts.front(), b = pts[pts.size() / 3], c = pts[2 * pts.size() / 3];
        QVector3D ab = b - a, ac = c - a, n = QVector3D::crossProduct(ab, ac);
        float n2 = n.lengthSquared();
        if (n2 > 1e-12f) {
            QVector3D centre = a + (QVector3D::crossProduct(n, ab) * ac.lengthSquared() +
                                    QVector3D::crossProduct(ac, n) * ab.lengthSquared()) / (2 * n2);
            float rad = (a - centre).length();
            QVector3D nu = n.normalized();
            bool circle = rad > 1e-6f;
            for (auto& q : pts)
                if (std::fabs((q - centre).length() - rad) > 2e-3f * rad + 1e-4f ||
                    std::fabs(QVector3D::dotProduct(q - centre, nu)) > 2e-3f * rad + 1e-4f) { circle = false; break; }
            if (circle) {
                r.p = centre;
                r.d = nu;
                r.what = QString("centre of circular %1 (diameter %2 mm)").arg(kind, mm(2 * rad));
                return r;
            }
        }
    }
    return r;
}

} // namespace

std::vector<PickItem> View3D::candidates(const QPoint& p) const {
    std::vector<PickItem> out;
    QMatrix4x4 inv = (projMatrix() * viewMatrix()).inverted();
    float x = 2.0f * p.x() / std::max(1, width()) - 1, y = 1 - 2.0f * p.y() / std::max(1, height());
    QVector3D a = inv.map(QVector3D(x, y, -1)), b = inv.map(QVector3D(x, y, 1));
    QVector3D dir = (b - a).normalized();
    auto depthOf = [&](const QVector3D& w) { return QVector3D::dotProduct(w - a, dir); };
    auto bodyVisible = [&](const SceneBody& body) {
        return !isHidden(body.id) && !hiddenKinds_.count(body.kind) && inContext(body.id);
    };
    const QPointF cursor(p);
    for (size_t bi = 0; bi < scene_.bodies.size(); ++bi) {
        auto& body = scene_.bodies[bi];
        if (!bodyVisible(body)) continue;
        auto& m = body.mesh;
        // Faces under the ray: the nearest hit of each.
        std::map<int, PickItem> faces;
        for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            float t;
            if (!rayTriangle(a, dir, vtx(m, m.indices[i]), vtx(m, m.indices[i + 1]), vtx(m, m.indices[i + 2]), t)) continue;
            size_t tri = i / 3;
            int face = tri < m.triangleFace.size() ? m.triangleFace[tri] : 0;
            int key = face > 0 ? face : -int(tri + 1);
            auto it = faces.find(key);
            if (it != faces.end() && it->second.depth <= t) continue;
            PickItem pi;
            pi.kind = PickItem::Face;
            pi.index = int(bi);
            pi.sub = key;
            pi.depth = t;
            pi.hit = a + dir * t;
            pi.id = body.id;
            std::string lbl = face > 0 && size_t(face) <= body.faceLabels.size() ? body.faceLabels[size_t(face - 1)] : "";
            pi.text = QString::fromStdString((lbl.empty() ? "" : "Face " + lbl + "\n") + body.label);
            faces[key] = pi;
        }
        for (auto& [k, pi] : faces) out.push_back(pi);
        // Edges and their end vertices near the cursor on screen.
        for (size_t li = 0; li < m.edges.size(); ++li) {
            auto pts = polyline(m.edges[li]);
            double best = 6;
            QVector3D bestPt;
            for (size_t i = 0; i + 1 < pts.size(); ++i) {
                QPointF s0 = toScreen(pts[i]), s1 = toScreen(pts[i + 1]);
                QPointF v = s1 - s0, w = cursor - s0;
                double len2 = v.x() * v.x() + v.y() * v.y();
                double t = len2 > 0 ? std::clamp((w.x() * v.x() + w.y() * v.y()) / len2, 0.0, 1.0) : 0;
                double d = QLineF(s0 + v * t, cursor).length();
                if (d < best) { best = d; bestPt = nearestOnSegment(pts[i], pts[i + 1], a, dir); }
            }
            if (best < 6) {
                PickItem pi;
                pi.kind = PickItem::Edge;
                pi.index = int(bi);
                pi.sub = int(li);
                pi.hit = bestPt;
                pi.depth = depthOf(bestPt);
                pi.id = body.id;
                pi.text = "Edge of " + QString::fromStdString(body.label);
                out.push_back(pi);
            }
            for (const QVector3D& end : {pts.empty() ? QVector3D() : pts.front(), pts.empty() ? QVector3D() : pts.back()}) {
                if (pts.empty() || QLineF(toScreen(end), cursor).length() >= 8) continue;
                bool dup = false;   // ends shared by several edges: one vertex
                for (auto& o : out)
                    if (o.kind == PickItem::Vertex && (o.hit - end).length() < 1e-4f * distance_) dup = true;
                if (dup) continue;
                PickItem pi;
                pi.kind = PickItem::Vertex;
                pi.index = int(bi);
                pi.sub = int(li);
                pi.hit = end;
                pi.depth = depthOf(end);
                pi.id = body.id;
                pi.text = "Vertex of " + QString::fromStdString(body.label);
                out.push_back(pi);
            }
        }
    }
    for (size_t ai = 0; ai < scene_.anchors.size(); ++ai) {
        auto& an = scene_.anchors[ai];
        if (isHidden(an.id) || hiddenKinds_.count("anchor") || !inContext(an.id)) continue;
        if (QLineF(toScreen(an.origin), cursor).length() >= 8) continue;
        PickItem pi;
        pi.kind = PickItem::Anchor;
        pi.index = int(ai);
        pi.hit = an.origin;
        pi.depth = depthOf(an.origin);
        pi.id = an.id;
        pi.text = QString::fromStdString(an.label);
        out.push_back(pi);
    }
    for (size_t ci = 0; ci < scene_.curves.size(); ++ci) {
        auto& c = scene_.curves[ci];
        if (isHidden(c.id) || hiddenKinds_.count("sketch") || !inContext(c.id)) continue;
        double best = 6;
        QVector3D bestPt;
        for (size_t i = 0; i + 1 < c.points.size(); ++i) {
            QPointF s0 = toScreen(c.points[i]), s1 = toScreen(c.points[i + 1]);
            QPointF v = s1 - s0, w = cursor - s0;
            double len2 = v.x() * v.x() + v.y() * v.y();
            double t = len2 > 0 ? std::clamp((w.x() * v.x() + w.y() * v.y()) / len2, 0.0, 1.0) : 0;
            double d = QLineF(s0 + v * t, cursor).length();
            if (d < best) { best = d; bestPt = nearestOnSegment(c.points[i], c.points[i + 1], a, dir); }
        }
        if (best >= 6) continue;
        PickItem pi;
        pi.kind = PickItem::Curve;
        pi.index = int(ci);
        pi.hit = bestPt;
        pi.depth = depthOf(bestPt);
        pi.id = c.id;
        pi.text = QString::fromStdString(c.label);
        out.push_back(pi);
    }
    // Nearest first. Things on a surface lie at the surface's depth: a vertex, an edge, an anchor
    // or a curve beats the face it lies on (a small allowance), but not a face well in front of it.
    auto key = [&](const PickItem& it) {
        float bias = it.kind == PickItem::Vertex ? 0.012f : it.kind == PickItem::Face ? 0.0f : 0.010f;
        return it.depth - bias * distance_;
    };
    std::stable_sort(out.begin(), out.end(), [&](const PickItem& l, const PickItem& r) { return key(l) < key(r); });
    return out;
}

// [UI-S1] Selecting picks things of the outline: a body (any face of it), an anchor, a curve.
std::vector<PickItem> View3D::selectCandidates(const QPoint& p) const {
    std::vector<PickItem> out;
    std::set<std::string> seen;
    for (auto& c : candidates(p)) {
        if (c.kind == PickItem::Edge || c.kind == PickItem::Vertex) continue;
        if (seen.insert(c.id).second) out.push_back(c);
    }
    return out;
}


void View3D::clearMeasure() {
    items_.clear();
    computeMeasurement();
    update();
}

void View3D::setMode(Mode m) {
    if (mode_ == m) return;
    mode_ = m;
    hoverCands_.clear();
    hoverId_.clear();
    if (m == Mode::Select) clearMeasure();
    setCursor(m == Mode::Measure ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

void View3D::setContext(const std::string& instancePath) {
    context_ = instancePath;
    hoverCands_.clear();
    hoverId_.clear();
    if (!selected_.empty() && !inContext(selected_)) selected_.clear();
    update();
}

void View3D::setSelected(const std::string& id) {
    selected_ = id;
    update();
}

// What a picked item stands for in a measurement (point, line or plane).
Prim primOf(const Scene& scene_, const PickItem& it) {
        Prim r;
        r.p = it.hit;
        switch (it.kind) {
        case PickItem::Vertex: r.what = "vertex"; break;
        case PickItem::Edge:
            r = curvePrim(polyline(scene_.bodies[size_t(it.index)].mesh.edges[size_t(it.sub)]), it.hit, "edge");
            break;
        case PickItem::Curve: r = curvePrim(scene_.curves[size_t(it.index)].points, it.hit, "sketch curve"); break;
        case PickItem::Anchor: {
            auto& an = scene_.anchors[size_t(it.index)];
            QString name = QString::fromStdString(an.label).section('`', 1, 1);
            r.p = an.origin;
            if (an.type == "axis") { r.k = Prim::Line; r.d = an.z.normalized(); r.what = "axis `" + name + "`"; }
            else if (an.type == "plane") { r.k = Prim::Plane; r.d = an.z.normalized(); r.what = "plane `" + name + "`"; }
            else r.what = (an.type == "frame" ? "origin of frame `" : "point `") + name + "`";
            break;
        }
        case PickItem::Face: {
            auto& mesh = scene_.bodies[size_t(it.index)].mesh;
            // Planar when every triangle of the face has the same normal.
            std::vector<size_t> tris;
            if (it.sub < 0) tris.push_back(size_t(-it.sub - 1));
            else
                for (size_t t = 0; t < mesh.triangleFace.size(); ++t)
                    if (mesh.triangleFace[t] == it.sub) tris.push_back(t);
            QVector3D n0;
            bool planar = !tris.empty() && it.sub > 0;
            for (size_t t : tris) {
                QVector3D A = vtx(mesh, mesh.indices[3 * t]), B = vtx(mesh, mesh.indices[3 * t + 1]),
                          C = vtx(mesh, mesh.indices[3 * t + 2]);
                QVector3D n = QVector3D::crossProduct(B - A, C - A);
                if (n.length() < 1e-9f) continue;
                n.normalize();
                if (n0.isNull()) n0 = n;
                else if (QVector3D::dotProduct(n, n0) < 1 - 1e-5f) { planar = false; break; }
            }
            if (planar && !n0.isNull()) { r.k = Prim::Plane; r.d = n0; r.what = "planar face"; }
            else r.what = "point on a curved face";
            break;
        }
        default: break;
        }
        return r;
}

void View3D::computeMeasurement() {
    Measurement m;
    if (items_.size() == 2) {
        auto prim = [&](const PickItem& it) { return primOf(scene_, it); };
        Prim A = prim(items_[0]), B = prim(items_[1]);
        if (A.k > B.k) std::swap(A, B);   // point < line < plane
        QString head = A.what + " to " + B.what + ": ";
        auto par = [](const QVector3D& u, const QVector3D& v) { return std::fabs(QVector3D::dotProduct(u, v)) > 1 - 1e-6f; };
        m.valid = true;
        if (A.k == Prim::Point && B.k == Prim::Point) {
            const QVector3D* axes = refAxes_;
            QString in = refName_.isEmpty() ? QString("world axes") : refName_;
            QVector3D d = B.p - A.p;
            m.a = A.p;
            m.b = B.p;
            m.legs = true;
            for (int i = 0; i < 3; ++i) m.axes[i] = axes[i];
            m.label = mm(d.length()) + " mm";
            m.text = head + "distance " + mm(d.length()) + " mm\n" +
                     QString("%1 %2, %3 %4, %5 %6 mm (%7)")
                         .arg(refAxisNames_[0], mm(QVector3D::dotProduct(d, axes[0])), refAxisNames_[1],
                              mm(QVector3D::dotProduct(d, axes[1])), refAxisNames_[2], mm(QVector3D::dotProduct(d, axes[2])), in);
        } else if (A.k == Prim::Point && B.k == Prim::Line) {
            QVector3D foot = B.p + B.d * QVector3D::dotProduct(A.p - B.p, B.d);
            m.a = A.p;
            m.b = foot;
            m.label = mm((A.p - foot).length()) + " mm";
            m.text = head + "distance " + m.label + " (perpendicular to the line)";
        } else if (A.k == Prim::Point && B.k == Prim::Plane) {
            float sd = QVector3D::dotProduct(A.p - B.p, B.d);
            m.a = A.p;
            m.b = A.p - B.d * sd;
            m.label = mm(std::fabs(sd)) + " mm";
            m.text = head + "distance " + m.label + " (along the plane's normal)";
        } else if (A.k == Prim::Line && B.k == Prim::Line) {
            if (par(A.d, B.d)) {
                QVector3D foot = B.p + B.d * QVector3D::dotProduct(A.p - B.p, B.d);
                m.a = A.p;
                m.b = foot;
                m.label = mm((A.p - foot).length()) + " mm";
                m.text = head + "parallel, distance " + m.label;
            } else {
                // Closest points of two skew lines.
                QVector3D w = A.p - B.p;
                float aa = 1, bb = QVector3D::dotProduct(A.d, B.d), cc = 1;
                float dd = QVector3D::dotProduct(A.d, w), ee = QVector3D::dotProduct(B.d, w);
                float den = aa * cc - bb * bb;
                float s = (bb * ee - cc * dd) / den, t = (aa * ee - bb * dd) / den;
                m.a = A.p + A.d * s;
                m.b = B.p + B.d * t;
                m.label = mm((m.a - m.b).length()) + " mm";
                m.text = head + "not parallel (" + QString::number(angleDeg(A.d, B.d), 'f', 2) +
                         " deg); shortest distance " + m.label;
            }
        } else if (A.k == Prim::Line && B.k == Prim::Plane) {
            if (std::fabs(QVector3D::dotProduct(A.d, B.d)) < 1e-6f) {
                float sd = QVector3D::dotProduct(A.p - B.p, B.d);
                m.a = A.p;
                m.b = A.p - B.d * sd;
                m.label = mm(std::fabs(sd)) + " mm";
                m.text = head + "parallel, distance " + m.label;
            } else {
                m.text = head + "the line crosses the plane (" + QString::number(90 - angleDeg(A.d, B.d), 'f', 2) +
                         " deg to it): no distance";
                m.a = m.b = A.p;
            }
        } else {
            if (par(A.d, B.d)) {
                float sd = QVector3D::dotProduct(B.p - A.p, A.d);
                m.a = B.p;
                m.b = B.p - A.d * sd;
                m.label = mm(std::fabs(sd)) + " mm";
                m.text = head + "parallel, distance " + m.label;
            } else {
                double ang = angleDeg(A.d, B.d);
                m.text = head + "not parallel (" + QString::number(std::min(ang, 180 - ang), 'f', 2) + " deg): no distance";
                m.a = m.b = A.p;
            }
        }
    }
    QString before = measurement_.text;
    measurement_ = m;
    if (before != m.text) emit measured(m.text);
}

void View3D::clearMeasureReference() {
    refAxes_[0] = {1, 0, 0};
    refAxes_[1] = {0, 1, 0};
    refAxes_[2] = {0, 0, 1};
    refAxisNames_[0] = "dX";
    refAxisNames_[1] = "dY";
    refAxisNames_[2] = "dZ";
    refName_.clear();
    refId_.clear();
    refItem_ = PickItem{};
    computeMeasurement();
    update();
}

bool View3D::setMeasureReference(const PickItem& it) {
    if (it.kind == PickItem::None) {
        clearMeasureReference();
        return true;
    }
    // Two unit axes perpendicular to n, the first as close to world X (else Y) as possible.
    auto across = [](const QVector3D& n, QVector3D& u, QVector3D& v) {
        QVector3D seed = std::fabs(n.x()) < 0.9f ? QVector3D(1, 0, 0) : QVector3D(0, 1, 0);
        u = (seed - n * QVector3D::dotProduct(seed, n)).normalized();
        v = QVector3D::crossProduct(n, u).normalized();
    };
    if (it.kind == PickItem::Anchor && scene_.anchors[size_t(it.index)].type == "frame") {
        auto& an = scene_.anchors[size_t(it.index)];
        refAxes_[0] = an.x.normalized();
        refAxes_[1] = an.y.normalized();
        refAxes_[2] = an.z.normalized();
        refAxisNames_[0] = "dX";
        refAxisNames_[1] = "dY";
        refAxisNames_[2] = "dZ";
        refName_ = "axes of frame `" + QString::fromStdString(an.label).section('`', 1, 1) + "`";
    } else {
        Prim r = primOf(scene_, it);
        if (r.k == Prim::Plane) {
            QVector3D n = r.d.normalized(), u, v;
            across(n, u, v);
            refAxes_[0] = u;
            refAxes_[1] = v;
            refAxes_[2] = n;
            refAxisNames_[0] = "in plane 1";
            refAxisNames_[1] = "in plane 2";
            refAxisNames_[2] = "normal";
            refName_ = "axes of the " + r.what;
        } else if (r.k == Prim::Line) {
            QVector3D d = r.d.normalized(), u, v;
            across(d, u, v);
            refAxes_[0] = d;
            refAxes_[1] = u;
            refAxes_[2] = v;
            refAxisNames_[0] = "along";
            refAxisNames_[1] = "across 1";
            refAxisNames_[2] = "across 2";
            refName_ = "axes of the " + r.what;
        } else {
            emit hovered("Not a reference: Ctrl+click a frame anchor, a planar face or a straight edge (empty space: world axes)");
            return false;
        }
    }
    refId_ = it.id;
    refItem_ = it;
    computeMeasurement();
    update();
    return true;
}

void View3D::clickAt(const QPoint& p, bool deeper, bool asReference) {
    const bool ctrl = deeper;
    const bool same = ctrl && QLineF(QPointF(p), QPointF(lastClick_)).length() < 4;
    auto cands = mode_ == Mode::Measure ? candidates(p) : selectCandidates(p);
    cycle_ = same && !cands.empty() ? (cycle_ + 1) % int(cands.size()) : 0;
    lastClick_ = p;
    PickItem pick = cands.empty() ? PickItem{} : cands[size_t(cycle_)];
    if (asReference && mode_ == Mode::Measure) {
        setMeasureReference(pick);
        hoverCands_ = cands;
        hoverPos_ = p;
        update();
        return;
    }
    if (mode_ == Mode::Select) {
        selected_ = pick.id;
        emit selected(QString::fromStdString(pick.id));
        if (!pick.text.isEmpty()) emit hovered(pick.text);
    } else {
        if (same && !items_.empty()) items_.back() = pick;   // step deeper on the same spot
        else {
            if (items_.size() >= 2) items_.clear();
            if (pick.kind != PickItem::None) items_.push_back(pick);
        }
        if (pick.kind == PickItem::None && !same) items_.clear();
        computeMeasurement();
    }
    hoverCands_ = cands;
    hoverPos_ = p;
    update();
}

void View3D::updateHover(const QPoint& p) {
    if (QLineF(QPointF(p), QPointF(lastClick_)).length() >= 4) cycle_ = 0;   // left the spot
    hoverCands_ = mode_ == Mode::Measure ? candidates(p) : selectCandidates(p);
    hoverPos_ = p;
    const PickItem* cur = hoverCands_.empty() ? nullptr : &hoverCands_[size_t(std::min<int>(cycle_, int(hoverCands_.size()) - 1))];
    QString text = cur ? cur->text : QString();
    if (cur && hoverCands_.size() > 1) text += QString("\n(%1 of %2 under the cursor: Shift+click steps deeper)").arg(cycle_ + 1).arg(hoverCands_.size());
    std::string id = mode_ == Mode::Select && cur ? cur->id : std::string();
    bool redraw = id != hoverId_ || mode_ == Mode::Measure;
    if (id != hoverId_ || text != hoverText_) {
        hoverId_ = id;
        hoverText_ = text;
        emit hovered(text.section('\n', 0, 0));
    }
    if (redraw) update();
}

std::string View3D::pick(const QPoint& p, QString* text) const {
    auto c = mode_ == Mode::Measure ? candidates(p) : selectCandidates(p);
    if (c.empty()) return {};
    const auto& it = c[size_t(std::min<int>(cycle_, int(c.size()) - 1))];
    if (text) *text = it.text;
    return it.id;
}

void View3D::drawPickItem(const PickItem& it, const QColor& c) {
    switch (it.kind) {
    case PickItem::Face: {
        auto& m = scene_.bodies[size_t(it.index)].mesh;
        std::vector<QVector3D> tris;
        for (size_t t = 0; t * 3 + 2 < m.indices.size(); ++t) {
            bool in = it.sub < 0 ? t == size_t(-it.sub - 1) : (t < m.triangleFace.size() && m.triangleFace[t] == it.sub);
            if (!in) continue;
            for (int k = 0; k < 3; ++k) tris.push_back(vtx(m, m.indices[3 * t + size_t(k)]));
        }
        QColor f = c;
        f.setAlphaF(0.45f);
        drawLines(tris, f, GL_TRIANGLES, 1.0f);
        break;
    }
    case PickItem::Edge:
        drawLines(polyline(scene_.bodies[size_t(it.index)].mesh.edges[size_t(it.sub)]), c, GL_LINE_STRIP, 4.0f);
        break;
    case PickItem::Curve: drawLines(scene_.curves[size_t(it.index)].points, c, GL_LINE_STRIP, 4.0f); break;
    default: break;   // vertices and anchors: a ring in the overlay
    }
}

void View3D::drawOverlay() {
    if (capturing_) return;   // a screenshot shows the scene, not the help boxes
    const bool measure = mode_ == Mode::Measure;
    std::vector<std::pair<QPointF, QColor>> rings;
    QMatrix4x4 mvp = projMatrix() * viewMatrix();
    flat_.bind();
    flat_.setUniformValue("mvp", mvp);
    glDisable(GL_DEPTH_TEST);   // a snapped item shows even when it is behind something (Shift cycling)
    auto ring = [&](const PickItem& it, const QColor& c) {
        if (it.kind == PickItem::Vertex || it.kind == PickItem::Anchor) rings.push_back({toScreen(it.hit), c});
    };
    if (measure) {
        const QColor picked("#E07000"), snap("#00A0E0");
        if (refItem_.kind != PickItem::None) drawPickItem(refItem_, QColor(40, 170, 80));   // the reference axes' item
        for (auto& it : items_) { drawPickItem(it, picked); ring(it, picked); }
        if (!hoverCands_.empty()) {
            const auto& h = hoverCands_[size_t(std::min<int>(cycle_, int(hoverCands_.size()) - 1))];
            drawPickItem(h, snap);
            ring(h, snap);
        }
        if (measurement_.valid && (measurement_.a - measurement_.b).length() > 0) {
            if (measurement_.legs) {
                QVector3D d = measurement_.b - measurement_.a, p = measurement_.a;
                const QColor axis[3] = {QColor("#D03030"), QColor("#30A030"), QColor("#3040D0")};
                for (int i = 0; i < 3; ++i) {
                    QVector3D q = p + measurement_.axes[i] * QVector3D::dotProduct(d, measurement_.axes[i]);
                    drawLines({p, q}, axis[i], GL_LINES, 1.5f);
                    p = q;
                }
            }
            drawLines({measurement_.a, measurement_.b}, QColor("#202020"), GL_LINES, 2.5f);
        }
    }
    if (marker_) {   // [MASS-3] the plumb line, and a cross where it meets the ground
        const QVector3D g(marker_->at.x(), marker_->at.y(), marker_->groundZ);
        drawLines({marker_->at, g}, QColor("#303030"), GL_LINES, 1.5f);
        const float c = pixelSize() * 8;
        drawLines({g - QVector3D(c, 0, 0), g + QVector3D(c, 0, 0), g - QVector3D(0, c, 0), g + QVector3D(0, c, 0)}, QColor("#303030"), GL_LINES, 1.5f);
    }
    glEnable(GL_DEPTH_TEST);
    flat_.release();

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    if (marker_) {   // [MASS-3] the classic quartered ball, constant size
        const QPointF p = toScreen(marker_->at);
        const qreal r = 9;
        const QRectF box(p.x() - r, p.y() - r, 2 * r, 2 * r);
        painter.setPen(Qt::NoPen);
        for (int k = 0; k < 4; ++k) {
            painter.setBrush(k % 2 ? Qt::white : Qt::black);
            painter.drawPie(box, k * 90 * 16, 90 * 16);
        }
        painter.setPen(QPen(Qt::black, 1.5));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(box);
        if (!marker_->label.isEmpty()) {
            QRectF t = painter.boundingRect(QRectF(p.x() + r + 6, p.y() - 10, 400, 20), Qt::AlignLeft | Qt::AlignVCenter, marker_->label).adjusted(-4, -2, 4, 2);
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(255, 255, 255, 220));
            painter.drawRoundedRect(t, 3, 3);
            painter.setPen(QColor("#202020"));
            painter.drawText(t, Qt::AlignCenter, marker_->label);
        }
    }
    // Help boxes stack at the top left (as in screenshot mode): the entered instance first.
    qreal top = 10;
    if (!context_.empty()) {
        QString t = "Inside instance " + QString::fromStdString(context_) + "  (Back: Alt+Left, Home: top level)";
        QRectF box = painter.boundingRect(QRectF(10, top, width() - 20, 24), Qt::AlignLeft, t).adjusted(-6, -3, 6, 3);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(40, 90, 160, 220));
        painter.drawRoundedRect(box, 4, 4);
        painter.setPen(Qt::white);
        painter.drawText(box.adjusted(6, 3, -6, -3), Qt::AlignLeft, t);
        top = box.bottom() + 6;
    }
    for (auto& [pt, c] : rings) {
        painter.setPen(QPen(c, 2.5));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(pt, 6, 6);
    }
    if (measure) {
        if (measurement_.valid && !measurement_.label.isEmpty()) {
            QPointF mid = toScreen((measurement_.a + measurement_.b) / 2);
            QFont f = painter.font();
            f.setBold(true);
            painter.setFont(f);
            QRectF r = painter.boundingRect(QRectF(mid, QSizeF(1, 1)), Qt::AlignCenter | Qt::TextDontClip, measurement_.label)
                           .adjusted(-5, -2, 5, 2);
            painter.setPen(QColor("#202020"));
            painter.setBrush(QColor(255, 250, 220, 235));
            painter.drawRoundedRect(r, 3, 3);
            painter.drawText(r, Qt::AlignCenter, measurement_.label);
            painter.setFont(QFont());
        }
        QString help = items_.empty() ? "Measure: click the first item"
                       : items_.size() == 1 ? "Measure: click the second item"
                                            : measurement_.text;
        help += "\nAxes: " + (refName_.isEmpty() ? QString("world") : refName_) +
                " (Ctrl+click a frame anchor, a planar face or a straight edge to change them; Ctrl+click empty space: world)."
                "\nShift+click on the same spot: the next item under it (deeper). Esc: clear.";
        QRectF box = painter.boundingRect(QRectF(10, top, width() - 20, 200), Qt::AlignLeft | Qt::TextWordWrap, help).adjusted(-6, -4, 6, 4);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(255, 255, 255, 220));
        painter.drawRoundedRect(box, 4, 4);
        painter.setPen(QColor("#202020"));
        painter.drawText(box.adjusted(6, 4, -6, -4), Qt::AlignLeft | Qt::TextWordWrap, help);
    }
    painter.end();
}

void View3D::mousePressEvent(QMouseEvent* e) {
    if (shot_) {
        if (e->button() == Qt::LeftButton) {
            drawing_ = true;
            lastInk_ = e->pos();
            inkUndo_.push_back(ink_.copy());   // a stroke (or an erase) is one step
            inkRedo_.clear();
        } else if (e->button() == Qt::RightButton) {
            screenshotMenu(e->pos());
        }   // [UI-SH1] other buttons do nothing: only Esc (or the tool bar) ends a screenshot
        return;
    }
    lastPos_ = e->pos();
    pressPos_ = e->pos();
    pressMoved_ = false;
    // Orbit about what is under the cursor (else the view's centre): the point stays put on screen.
    pivot_ = target_;
    if (e->button() == Qt::LeftButton)
        for (auto& c : candidates(e->pos()))
            if (c.kind == PickItem::Face) { pivot_ = c.hit; break; }
}

void View3D::mouseReleaseEvent(QMouseEvent* e) {
    if (shot_) {
        drawing_ = false;
        return;
    }
    if (e->button() == Qt::LeftButton && !pressMoved_)
        clickAt(e->pos(), e->modifiers() & Qt::ShiftModifier, e->modifiers() & Qt::ControlModifier);
}

void View3D::mouseDoubleClickEvent(QMouseEvent* e) {
    if (shot_) return;
    if (e->button() != Qt::LeftButton || mode_ != Mode::Select) return;
    std::string id = pick(e->pos(), nullptr);
    if (!id.empty()) emit enterRequested(QString::fromStdString(id));
}

bool View3D::isHighlighted(const std::string& id) const {
    if (highlighted_.count(id)) return true;
    // A highlighted instance or layer covers what is under it ("instance:a" -> "instance:a/b", "x" -> "x#2").
    for (auto& h : highlighted_)
        if (id.size() > h.size() && id.compare(0, h.size(), h) == 0 && (id[h.size()] == '/' || id[h.size()] == '#')) return true;
    return false;
}

void View3D::mouseMoveEvent(QMouseEvent* e) {
    if (shot_) {
        if (drawing_ && (e->buttons() & Qt::LeftButton)) {
            QPainter p(&ink_);
            p.setRenderHint(QPainter::Antialiasing);
            const QPoint o = shotOffset();
            if (eraser_) {
                p.setCompositionMode(QPainter::CompositionMode_Clear);
                p.setPen(QPen(Qt::transparent, 18, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            } else {
                p.setPen(QPen(pen_, 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            }
            p.drawLine(lastInk_ - o, e->pos() - o);
            lastInk_ = e->pos();
            update();
        }
        return;
    }
    QPoint d = e->pos() - lastPos_;
    lastPos_ = e->pos();
    if (e->buttons() && (e->pos() - pressPos_).manhattanLength() > 3) pressMoved_ = true;
    if ((e->buttons() & Qt::LeftButton) && !pressMoved_) return;   // maybe a click
    if (e->buttons() & Qt::LeftButton) {
        // [UI-V8] Orbit about the screen's axes (a trackball): no poles, no gimbal lock; sideways
        // turns about the screen's vertical, up and down about its horizontal. Shift: turntable
        // (sideways about the world Z axis, which keeps Z upright on screen).
        const bool turntable = e->modifiers() & Qt::ShiftModifier;
        QVector3D yawAxis = turntable ? QVector3D(0, 0, 1) : cameraUp();
        QQuaternion r = QQuaternion::fromAxisAndAngle(yawAxis, -d.x() * 0.4f) *
                        QQuaternion::fromAxisAndAngle(cameraRight(), -d.y() * 0.4f);
        rot_ = (r * rot_).normalized();
        target_ = pivot_ + r.rotatedVector(target_ - pivot_);
        fitted_.reset();
        if (!viewName_.isEmpty()) {
            viewName_.clear();
            emit viewChanged();
        }
        update();
    } else if (e->buttons() & (Qt::MiddleButton | Qt::RightButton)) {
        // Pan: the scene follows the cursor exactly at the target's depth.
        float k = pixelSize();
        target_ -= cameraRight() * d.x() * k - cameraUp() * d.y() * k;
        fitted_.reset();
        update();
    } else {
        updateHover(e->pos());
    }
}

// Alt isolates the hovered item in X-ray: redraw when it changes.
void View3D::keyPressEvent(QKeyEvent* e) {
    if (shot_) {
        if (e->matches(QKeySequence::Copy) || e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) copyScreenshot();
        else if (e->matches(QKeySequence::Undo)) undoStroke();
        else if (e->matches(QKeySequence::Redo) ||
                 (e->key() == Qt::Key_Z && e->modifiers() == (Qt::ControlModifier | Qt::ShiftModifier)))
            redoStroke();
        else if (e->key() == Qt::Key_Escape) endScreenshot();   // the only key that leaves
        return;
    }
    if (e->key() == Qt::Key_Escape && mode_ == Mode::Measure) clearMeasure();
    if (e->key() == Qt::Key_Alt && xray_) update();
    QOpenGLWidget::keyPressEvent(e);
}

// The cursor left the view: nothing is under it any more.
void View3D::leaveEvent(QEvent* e) {
    hoverCands_.clear();
    if (!hoverId_.empty() || !hoverText_.isEmpty()) {
        hoverId_.clear();
        hoverText_.clear();
        emit hovered(QString());
    }
    update();
    QOpenGLWidget::leaveEvent(e);
}

void View3D::keyReleaseEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_Alt && xray_) update();
    QOpenGLWidget::keyReleaseEvent(e);
}

// Zoom toward the cursor: the point under it (at the target's depth) stays put.
void View3D::wheelEvent(QWheelEvent* e) {
    if (shot_) return;   // the picture is frozen: no zoom
    float f = std::pow(0.999f, float(e->angleDelta().y()));
    float nd = std::clamp(distance_ * f, 0.1f, 1e6f);
    f = nd / distance_;
    QPointF p = e->position();
    float k = pixelSize();
    QVector3D under = target_ + cameraRight() * float(p.x() - width() / 2.0) * k - cameraUp() * float(p.y() - height() / 2.0) * k;
    target_ = under + (target_ - under) * f;
    distance_ = nd;
    fitted_.reset();
    update();
}

bool View3D::event(QEvent* e) {
    if (e->type() == QEvent::ToolTip && shot_) return true;
    if (e->type() == QEvent::ToolTip) {
        auto* he = static_cast<QHelpEvent*>(e);
        QString text;
        if (!pick(he->pos(), &text).empty()) QToolTip::showText(he->globalPos(), text, this);
        else QToolTip::hideText();
        return true;
    }
    return QOpenGLWidget::event(e);
}


// ---------------------------------------------------------------------------
// [UI-SH1] Screenshot mode
// ---------------------------------------------------------------------------

namespace {
QCursor pencilCursor() {
    QPixmap pm(24, 24);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(QColor("#202020"), 1.2));
    p.setBrush(QColor("#F0C040"));
    p.drawPolygon(QPolygonF({QPointF(5, 15), QPointF(17, 3), QPointF(21, 7), QPointF(9, 19)}));
    p.setBrush(QColor("#F0D8B0"));
    p.drawPolygon(QPolygonF({QPointF(5, 15), QPointF(9, 19), QPointF(2, 22)}));
    p.setBrush(QColor("#202020"));
    p.drawEllipse(QPointF(2.5, 21.5), 1.2, 1.2);
    return QCursor(pm, 2, 22);
}
} // namespace

void View3D::startScreenshot() {
    if (shot_) return;
    hoverCands_.clear();
    hoverId_.clear();
    hoverText_.clear();
    capturing_ = true;
    shotImage_ = grabFramebuffer();   // the scene as it is, without the help boxes
    capturing_ = false;
    shotSize_ = size();
    ink_ = QImage(shotImage_.size(), QImage::Format_ARGB32_Premultiplied);
    ink_.setDevicePixelRatio(shotImage_.devicePixelRatio());
    ink_.fill(Qt::transparent);
    inkUndo_.clear();
    inkRedo_.clear();
    shot_ = true;
    drawing_ = false;
    setCursor(pencilCursor());
    emit hovered("Screenshot: draw on the picture, then Ctrl+C or Return copies it");
    update();
}

void View3D::endScreenshot() {
    if (!shot_) return;
    shot_ = false;
    drawing_ = false;
    shotImage_ = QImage();
    ink_ = QImage();
    inkUndo_.clear();
    inkRedo_.clear();
    setCursor(mode_ == Mode::Measure ? Qt::CrossCursor : Qt::ArrowCursor);
    emit screenshotEnded();
    update();
}

// The picture keeps its size: centred in a larger view (bands around it), cropped around its centre
// in a smaller one.
QPoint View3D::shotOffset() const {
    return QPoint((width() - shotSize_.width()) / 2, (height() - shotSize_.height()) / 2);
}

QImage View3D::screenshotImage() const {
    if (!shot_) return {};
    QImage out = shotImage_.copy();
    {
        QPainter p(&out);
        p.drawImage(QPoint(0, 0), ink_);
    }
    // What is visible: the part of the picture inside the view.
    QRect visible = QRect(-shotOffset(), size()).intersected(QRect(QPoint(0, 0), shotSize_));
    const qreal dpr = out.devicePixelRatio();
    QImage cut = out.copy(QRect(QPointF(visible.topLeft()) .toPoint() * dpr, visible.size() * dpr));
    cut.setDevicePixelRatio(dpr);
    return cut;
}

bool View3D::undoStroke() {
    if (!shot_ || inkUndo_.empty()) return false;
    inkRedo_.push_back(ink_);
    ink_ = inkUndo_.back();
    inkUndo_.pop_back();
    update();
    return true;
}

bool View3D::redoStroke() {
    if (!shot_ || inkRedo_.empty()) return false;
    inkUndo_.push_back(ink_);
    ink_ = inkRedo_.back();
    inkRedo_.pop_back();
    update();
    return true;
}

void View3D::copyScreenshot() {
    if (!shot_) return;
    QGuiApplication::clipboard()->setImage(screenshotImage());
    emit hovered("Copied to the clipboard");
    emit screenshotCopied();
}

void View3D::screenshotMenu(const QPoint& at) {
    QMenu m;
    struct C { const char* name; QColor c; };
    for (auto& [name, c] : {C{"Red", QColor(220, 30, 30)}, C{"Blue", QColor(30, 90, 220)}, C{"Green", QColor(30, 160, 60)},
                            C{"Black", QColor(20, 20, 20)}, C{"White", QColor(250, 250, 250)}}) {
        QPixmap sw(14, 14);
        sw.fill(c);
        QAction* a = m.addAction(QIcon(sw), name);
        QColor col = c;
        connect(a, &QAction::triggered, this, [this, col] { pen_ = col; eraser_ = false; });
    }
    m.addSeparator();
    connect(m.addAction("Eraser"), &QAction::triggered, this, [this] { eraser_ = true; });
    m.exec(mapToGlobal(at));
}

void View3D::drawScreenshot() {
    QPainter p(this);
    p.fillRect(rect(), QColor::fromRgbF(0.93f, 0.94f, 0.96f));
    const QPoint o = shotOffset();
    p.drawImage(o, shotImage_);
    p.drawImage(o, ink_);
    // The help box, as in measure mode.
    QString help = "Screenshot: the view is frozen. Draw on it with the mouse (right click: colour or eraser), then "
                   "press Ctrl+C or Return to copy what you see to the clipboard. Ctrl+Z undoes a stroke, Ctrl+Shift+Z redoes it. "
                   "Esc leaves.";
    QRectF box = p.boundingRect(QRectF(10, 10, width() - 20, 200), Qt::AlignLeft | Qt::TextWordWrap, help).adjusted(-6, -4, 6, 4);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 255, 255, 220));
    p.drawRoundedRect(box, 4, 4);
    p.setPen(QColor("#202020"));
    p.drawText(box.adjusted(6, 4, -6, -4), Qt::AlignLeft | Qt::TextWordWrap, help);
}

} // namespace rc::app
