#include "app/View3D.h"

#include <QGuiApplication>
#include <QHelpEvent>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QToolTip>
#include <QWheelEvent>
#include <cmath>
#include <limits>

namespace rc::app {

namespace {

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
}

View3D::~View3D() {
    makeCurrent();
    freeGpu();
    accum_.reset();
    reveal_.reset();
    doneCurrent();
}

void View3D::setScene(Scene scene, bool keepCamera) {
    scene_ = std::move(scene);
    dirty_ = true;
    if (!keepCamera) fitAll();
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

void View3D::fitAll() {
    QVector3D lo(1e30f, 1e30f, 1e30f), hi(-1e30f, -1e30f, -1e30f);
    bool any = false;
    auto add = [&](const QVector3D& p) {
        lo = QVector3D(std::min(lo.x(), p.x()), std::min(lo.y(), p.y()), std::min(lo.z(), p.z()));
        hi = QVector3D(std::max(hi.x(), p.x()), std::max(hi.y(), p.y()), std::max(hi.z(), p.z()));
        any = true;
    };
    for (auto& b : scene_.bodies)
        for (size_t i = 0; i + 2 < b.mesh.positions.size(); i += 3)
            add({b.mesh.positions[i], b.mesh.positions[i + 1], b.mesh.positions[i + 2]});
    for (auto& c : scene_.curves)
        for (auto& p : c.points) add(p);
    for (auto& a : scene_.anchors) add(a.origin);
    if (!any) {
        target_ = {0, 0, 0};
        distance_ = 100;
    } else {
        target_ = (lo + hi) / 2;
        distance_ = std::max(10.0f, (hi - lo).length() * 1.4f);
    }
    update();
}

void View3D::setStandardView(const QString& name) {
    if (name == "front") { yaw_ = 0; pitch_ = 0; }
    else if (name == "top") { yaw_ = 0; pitch_ = 89.9f; }
    else if (name == "right") { yaw_ = 90; pitch_ = 0; }
    else { yaw_ = -45; pitch_ = 30; }
    update();
}

QMatrix4x4 View3D::viewMatrix() const {
    // Z is up. yaw about Z, pitch above the XY plane; front view looks along +Y.
    float y = qDegreesToRadians(yaw_), p = qDegreesToRadians(pitch_);
    QVector3D dir(std::sin(y) * std::cos(p), -std::cos(y) * std::cos(p), std::sin(p));
    QMatrix4x4 m;
    m.lookAt(target_ + dir * distance_, target_, QVector3D(0, 0, 1));
    return m;
}

QMatrix4x4 View3D::projMatrix() const {
    QMatrix4x4 m;
    float aspect = height() > 0 ? float(width()) / float(height()) : 1.0f;
    m.perspective(35.0f, aspect, distance_ * 0.01f, distance_ * 100.0f);
    return m;
}

void View3D::initializeGL() {
    initializeOpenGLFunctions();
    glReady_ = shaded_.addShaderFromSourceCode(QOpenGLShader::Vertex, kShadedVs) &&
               shaded_.addShaderFromSourceCode(QOpenGLShader::Fragment, kShadedFs) && shaded_.link() &&
               flat_.addShaderFromSourceCode(QOpenGLShader::Vertex, kFlatVs) &&
               flat_.addShaderFromSourceCode(QOpenGLShader::Fragment, kFlatFs) && flat_.link();
    oitReady_ = glReady_ && oit_.addShaderFromSourceCode(QOpenGLShader::Vertex, kShadedVs) &&
                oit_.addShaderFromSourceCode(QOpenGLShader::Fragment, kOitFs) && oit_.link() &&
                composite_.addShaderFromSourceCode(QOpenGLShader::Vertex, kQuadVs) &&
                composite_.addShaderFromSourceCode(QOpenGLShader::Fragment, kCompositeFs) && composite_.link();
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

void View3D::resizeGL(int, int) {}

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
    auto visible = [&](const SceneBody& b) { return !isHidden(b.id) && !hiddenKinds_.count(b.kind); };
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
    if (dirty_) upload();
    QMatrix4x4 view = viewMatrix(), mvp = projMatrix() * view;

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
            if (isHidden(b.id) || hiddenKinds_.count(b.kind) || b.construction != (pass == 1)) continue;
            QColor c = isHighlighted(b.id) || hoverId_ == b.id ? QColor("#E04040") : b.colour;
            c.setAlphaF(b.construction ? 0.35f : 1.0f);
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
        if (isHidden(scene_.bodies[i].id) || hiddenKinds_.count(scene_.bodies[i].kind)) continue;
        QColor edge(30, 30, 30);
        if (xray_) {
            const bool hov = hoverId_ == scene_.bodies[i].id || isHighlighted(scene_.bodies[i].id);
            const bool anyHover = !hoverId_.empty() || !highlighted_.empty();
            edge.setAlphaF(hov ? 1.0f : anyHover ? 0.15f : scene_.bodies[i].construction ? 0.3f : 0.6f);
        }
        flat_.setUniformValue("colour", edge);
        glLineWidth(1.0f);
        gpu_[i].edgeVao->bind();
        for (auto [first, count] : gpu_[i].edgeRanges) glDrawArrays(GL_LINE_STRIP, first, count);
        gpu_[i].edgeVao->release();
    }
    for (auto& c : scene_.curves) {
        if (isHidden(c.id) || hiddenKinds_.count("sketch")) continue;
        QColor col = isHighlighted(c.id) || hoverId_ == c.id ? QColor("#E04040")
                     : c.construction                             ? QColor("#7090C0")
                                                                  : QColor("#2060D0");
        drawLines(c.points, col, GL_LINE_STRIP, 2.0f);
    }
    float s = distance_ * 0.05f;
    for (auto& a : scene_.anchors) {
        if (isHidden(a.id) || hiddenKinds_.count("anchor")) continue;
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
                  QColor("#202020"), GL_LINES, 2.0f);
    }
    flat_.release();
}

std::string View3D::pick(const QPoint& p, QString* text) const {
    QMatrix4x4 inv = (projMatrix() * viewMatrix()).inverted();
    float x = 2.0f * p.x() / std::max(1, width()) - 1, y = 1 - 2.0f * p.y() / std::max(1, height());
    QVector3D a = inv.map(QVector3D(x, y, -1)), b = inv.map(QVector3D(x, y, 1));
    QVector3D dir = (b - a).normalized();
    float best = std::numeric_limits<float>::max();
    std::string id;
    for (auto& body : scene_.bodies) {
        if (isHidden(body.id) || hiddenKinds_.count(body.kind)) continue;
        auto& m = body.mesh;
        for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            auto V = [&](unsigned k) { return QVector3D(m.positions[3 * k], m.positions[3 * k + 1], m.positions[3 * k + 2]); };
            float t;
            if (rayTriangle(a, dir, V(m.indices[i]), V(m.indices[i + 1]), V(m.indices[i + 2]), t) && t < best) {
                best = t;
                id = body.id;
                if (text) {
                    // [QRY-8] The face's provenance label first: the status bar shows the first line.
                    size_t tri = i / 3;
                    int face = tri < m.triangleFace.size() ? m.triangleFace[tri] : 0;
                    std::string lbl = face > 0 && size_t(face) <= body.faceLabels.size() ? body.faceLabels[size_t(face - 1)] : "";
                    *text = QString::fromStdString((lbl.empty() ? "" : "Face " + lbl + "\n") + body.label);
                }
            }
        }
    }
    // Curves and anchors win when the cursor is within a few pixels.
    QMatrix4x4 mvp = projMatrix() * viewMatrix();
    auto screen = [&](const QVector3D& w) {
        QVector3D n = mvp.map(w);
        return QPointF((n.x() + 1) / 2 * width(), (1 - n.y()) / 2 * height());
    };
    double bestPx = 6;
    for (auto& an : scene_.anchors) {
        if (isHidden(an.id) || hiddenKinds_.count("anchor")) continue;
        double d = QLineF(screen(an.origin), p).length();
        if (d < bestPx) { bestPx = d; id = an.id; if (text) *text = QString::fromStdString(an.label); }
    }
    for (auto& c : scene_.curves) {
        if (isHidden(c.id) || hiddenKinds_.count("sketch")) continue;
        for (size_t i = 0; i + 1 < c.points.size(); ++i) {
            QPointF s0 = screen(c.points[i]), s1 = screen(c.points[i + 1]);
            QPointF v = s1 - s0, w = QPointF(p) - s0;
            double len2 = v.x() * v.x() + v.y() * v.y();
            double t = len2 > 0 ? std::clamp((w.x() * v.x() + w.y() * v.y()) / len2, 0.0, 1.0) : 0;
            double d = QLineF(s0 + v * t, p).length();
            if (d < bestPx) { bestPx = d; id = c.id; if (text) *text = QString::fromStdString(c.label); }
        }
    }
    return id;
}

void View3D::mousePressEvent(QMouseEvent* e) {
    lastPos_ = e->pos();
    // Like grabbing a ball: dragging its lower half sideways turns it the other way.
    orbitSign_ = e->pos().y() > height() / 2 ? -1.0f : 1.0f;
}

bool View3D::isHighlighted(const std::string& id) const {
    if (highlighted_.count(id)) return true;
    // A highlighted instance or layer covers what is under it ("instance:a" -> "instance:a/b", "x" -> "x#2").
    for (auto& h : highlighted_)
        if (id.size() > h.size() && id.compare(0, h.size(), h) == 0 && (id[h.size()] == '/' || id[h.size()] == '#')) return true;
    return false;
}

void View3D::mouseMoveEvent(QMouseEvent* e) {
    QPoint d = e->pos() - lastPos_;
    lastPos_ = e->pos();
    if (e->buttons() & Qt::LeftButton) {
        yaw_ += d.x() * 0.4f * orbitSign_;
        pitch_ = std::clamp(pitch_ + d.y() * 0.4f, -89.9f, 89.9f);
        update();
    } else if (e->buttons() & (Qt::MiddleButton | Qt::RightButton)) {
        QMatrix4x4 v = viewMatrix();
        QVector3D right(v(0, 0), v(0, 1), v(0, 2)), up(v(1, 0), v(1, 1), v(1, 2));
        float k = distance_ * 0.0015f;
        target_ -= right * d.x() * k - up * d.y() * k;
        update();
    } else {
        QString text;
        std::string id = pick(e->pos(), &text);
        if (id != hoverId_ || text != hoverText_) {   // faces of one body differ in text only
            bool redraw = id != hoverId_;
            hoverId_ = id;
            hoverText_ = text;
            emit hovered(text);
            if (redraw) update();
        }
    }
}

// Alt isolates the hovered item in X-ray: redraw when it changes.
void View3D::keyPressEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_Alt && xray_) update();
    QOpenGLWidget::keyPressEvent(e);
}

void View3D::keyReleaseEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_Alt && xray_) update();
    QOpenGLWidget::keyReleaseEvent(e);
}

void View3D::wheelEvent(QWheelEvent* e) {
    distance_ *= std::pow(0.999f, float(e->angleDelta().y()));
    distance_ = std::clamp(distance_, 0.1f, 1e6f);
    update();
}

bool View3D::event(QEvent* e) {
    if (e->type() == QEvent::ToolTip) {
        auto* he = static_cast<QHelpEvent*>(e);
        QString text;
        if (!pick(he->pos(), &text).empty()) QToolTip::showText(he->globalPos(), text, this);
        else QToolTip::hideText();
        return true;
    }
    return QOpenGLWidget::event(e);
}

} // namespace rc::app
