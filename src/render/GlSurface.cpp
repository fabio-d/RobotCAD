#include "render/GlSurface.h"

#include <QGuiApplication>
#include <QOffscreenSurface>
#include <QOpenGLBuffer>
#include <QOpenGLContext>
#include <QOpenGLExtraFunctions>
#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QThread>

#include <chrono>
#include <future>
#include <memory>

namespace rc::render {

namespace {

const char* kVs = R"(#version 330 core
layout(location = 0) in vec3 pos;
layout(location = 1) in vec3 nrm;
uniform mat4 mvp;
out vec3 wp;
out vec3 wn;
void main() {
    wp = pos;
    wn = nrm;
    gl_Position = mvp * vec4(pos, 1.0);
}
)";

const char* kFs = R"(#version 330 core
in vec3 wp;
in vec3 wn;
uniform vec4 colour;
uniform vec3 fwd;
uniform int lit;
uniform int useSection;
uniform vec4 sectionPlane;
out vec4 frag;
void main() {
    if (useSection == 1 && dot(sectionPlane.xyz, wp) + sectionPlane.w > 0.0) discard;
    float I = 1.0;
    if (lit == 1) {
        float l = length(wn) > 0.0 ? abs(dot(normalize(wn), fwd)) : 1.0;
        I = 0.32 + 0.68 * l;
    }
    frag = vec4(colour.rgb * I, colour.a);
}
)";

// Lives on the GUI thread; created on first use and kept for the life of the process.
class GlRenderer {
public:
    bool init(std::string* error) {
        if (ready_) return true;
        if (failed_) {
            *error = failure_;
            return false;
        }
        QSurfaceFormat f;
        f.setVersion(3, 3);
        f.setProfile(QSurfaceFormat::CoreProfile);
        f.setDepthBufferSize(24);
        ctx_ = std::make_unique<QOpenGLContext>();
        ctx_->setFormat(f);
        surface_ = std::make_unique<QOffscreenSurface>();
        if (!ctx_->create()) return fail("no OpenGL context could be created (is a display available?)", error);
        surface_->setFormat(ctx_->format());
        surface_->create();
        if (!surface_->isValid() || !ctx_->makeCurrent(surface_.get()))
            return fail("the OpenGL context could not be made current on an offscreen surface", error);
        prog_ = std::make_unique<QOpenGLShaderProgram>();
        if (!prog_->addShaderFromSourceCode(QOpenGLShader::Vertex, kVs) ||
            !prog_->addShaderFromSourceCode(QOpenGLShader::Fragment, kFs) || !prog_->link())
            return fail("the view shaders do not compile: " + prog_->log().toStdString(), error);
        ready_ = true;
        return true;
    }

    std::optional<QImage> render(const SurfaceRequest& rq, std::string* error) {
        if (!init(error)) return std::nullopt;
        if (!ctx_->makeCurrent(surface_.get())) {
            *error = "the OpenGL context could not be made current";
            return std::nullopt;
        }
        auto* gl = ctx_->extraFunctions();
        QOpenGLFramebufferObjectFormat ff;
        ff.setAttachment(QOpenGLFramebufferObject::Depth);
        ff.setSamples(4);
        QOpenGLFramebufferObject fbo(rq.width, rq.height, ff);
        if (!fbo.isValid()) {
            *error = "no OpenGL framebuffer of " + std::to_string(rq.width) + " x " + std::to_string(rq.height);
            return std::nullopt;
        }
        fbo.bind();
        gl->glViewport(0, 0, rq.width, rq.height);
        gl->glClearColor(rq.background.redF(), rq.background.greenF(), rq.background.blueF(), 1.0f);
        gl->glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        gl->glEnable(GL_DEPTH_TEST);
        gl->glDepthFunc(GL_LEQUAL);
        gl->glDisable(GL_CULL_FACE);

        prog_->bind();
        prog_->setUniformValue("mvp", rq.viewProjection);
        prog_->setUniformValue("fwd", rq.forward.normalized());
        prog_->setUniformValue("useSection", rq.section ? 1 : 0);
        if (rq.section) {
            QVector3D n(float(rq.section->normal.x()), float(rq.section->normal.y()), float(rq.section->normal.z()));
            QVector3D p(float(rq.section->point.x()), float(rq.section->point.y()), float(rq.section->point.z()));
            prog_->setUniformValue("sectionPlane", QVector4D(n, -QVector3D::dotProduct(n, p)));
        }

        // Geometry of each visible body, uploaded once per render.
        struct Gpu {
            const ViewBody* body;
            std::unique_ptr<QOpenGLVertexArrayObject> fillVao, edgeVao;
            QOpenGLBuffer vbo{QOpenGLBuffer::VertexBuffer}, ibo{QOpenGLBuffer::IndexBuffer}, ebo{QOpenGLBuffer::VertexBuffer};
            int indexCount = 0, edgeVertices = 0;
        };
        std::vector<std::unique_ptr<Gpu>> gpu;
        for (auto& b : *rq.bodies) {
            if (b.style.hidden || !b.mesh) continue;
            auto g = std::make_unique<Gpu>();
            g->body = &b;
            const geom::Mesh& m = *b.mesh;
            std::vector<float> inter;
            inter.reserve(m.positions.size() * 2);
            for (size_t i = 0; i + 2 < m.positions.size(); i += 3) {
                inter.insert(inter.end(), {m.positions[i], m.positions[i + 1], m.positions[i + 2]});
                inter.insert(inter.end(), {m.normals[i], m.normals[i + 1], m.normals[i + 2]});
            }
            g->fillVao = std::make_unique<QOpenGLVertexArrayObject>();
            g->fillVao->create();
            g->fillVao->bind();
            g->vbo.create();
            g->vbo.bind();
            g->vbo.allocate(inter.data(), int(inter.size() * sizeof(float)));
            g->ibo.create();
            g->ibo.bind();
            g->ibo.allocate(m.indices.data(), int(m.indices.size() * sizeof(unsigned)));
            gl->glEnableVertexAttribArray(0);
            gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
            gl->glEnableVertexAttribArray(1);
            gl->glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
            g->fillVao->release();
            g->indexCount = int(m.indices.size());
            std::vector<float> lines;
            for (auto& e : m.edges)
                for (size_t i = 0; i + 5 < e.size(); i += 3)
                    lines.insert(lines.end(), {e[i], e[i + 1], e[i + 2], e[i + 3], e[i + 4], e[i + 5]});
            g->edgeVao = std::make_unique<QOpenGLVertexArrayObject>();
            g->edgeVao->create();
            g->edgeVao->bind();
            g->ebo.create();
            g->ebo.bind();
            g->ebo.allocate(lines.data(), int(lines.size() * sizeof(float)));
            gl->glEnableVertexAttribArray(0);
            gl->glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
            gl->glDisableVertexAttribArray(1);
            g->edgeVao->release();
            g->edgeVertices = int(lines.size() / 3);
            gpu.push_back(std::move(g));
        }

        auto baseColour = [](const ViewBody& b) {
            QColor c = b.style.colour.value_or(b.colour);
            if (b.style.highlight) c = QColor((c.red() + 255) / 2, (c.green() + 140) / 2, c.blue() / 2);
            return c;
        };
        auto fill = [&](const Gpu& g, double alpha) {
            QColor c = baseColour(*g.body);
            prog_->setUniformValue("lit", 1);
            prog_->setUniformValue("colour", QVector4D(float(c.redF()), float(c.greenF()), float(c.blueF()), float(alpha)));
            gl->glEnable(GL_POLYGON_OFFSET_FILL);
            // Transparent bodies sit a little further back, so a ghost lying exactly on a
            // part's face (a cavity on the floor it cut) does not fight it.
            if (alpha < 1.0) gl->glPolygonOffset(4.0f, 16.0f);
            else gl->glPolygonOffset(1.0f, 1.0f);
            g.fillVao->bind();
            gl->glDrawElements(GL_TRIANGLES, g.indexCount, GL_UNSIGNED_INT, nullptr);
            g.fillVao->release();
            gl->glDisable(GL_POLYGON_OFFSET_FILL);
        };
        auto edges = [&](const Gpu& g, QColor c) {
            if (!g.edgeVertices) return;
            prog_->setUniformValue("lit", 0);
            prog_->setUniformValue("colour", QVector4D(float(c.redF()), float(c.greenF()), float(c.blueF()), 1.0f));
            gl->glVertexAttrib3f(1, 0, 0, 0);
            gl->glLineWidth(g.body->style.highlight ? 2.0f : 1.0f);
            g.edgeVao->bind();
            gl->glDrawArrays(GL_LINES, 0, g.edgeVertices);
            g.edgeVao->release();
        };
        auto edgeColour = [&](const ViewBody& b) {
            if (b.style.highlight) return QColor(230, 110, 0);
            if (b.style.style == "contour" || b.style.transparency > 0) return b.style.colour.value_or(b.colour).darker(160);
            return QColor(45, 45, 45);
        };

        std::vector<const Gpu*> opaque, transparent, onTop;
        for (auto& g : gpu) {
            if (!g->body->style.occlude) onTop.push_back(g.get());
            else if (g->body->style.transparency > 0.0) transparent.push_back(g.get());
            else opaque.push_back(g.get());
        }
        // Opaque solids and their edges, then transparent ones (no depth writes), then items on top.
        for (auto* g : opaque)
            if (g->body->style.style != "contour") fill(*g, 1.0);
        for (auto* g : opaque) edges(*g, edgeColour(*g->body));
        gl->glEnable(GL_BLEND);
        gl->glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gl->glDepthMask(GL_FALSE);
        for (auto* g : transparent) {
            if (g->body->style.style != "contour") fill(*g, 1.0 - std::clamp(g->body->style.transparency, 0.0, 1.0));
            edges(*g, edgeColour(*g->body));
        }
        gl->glDepthMask(GL_TRUE);
        if (!onTop.empty()) {
            gl->glClear(GL_DEPTH_BUFFER_BIT);
            for (auto* g : onTop) {
                if (g->body->style.style != "contour") fill(*g, 1.0 - std::clamp(g->body->style.transparency, 0.0, 1.0));
                edges(*g, edgeColour(*g->body));
            }
        }
        gl->glDisable(GL_BLEND);
        prog_->release();
        fbo.release();
        QImage img = fbo.toImage(true).convertToFormat(QImage::Format_RGB32);
        gpu.clear();   // buffers are destroyed while the context is current
        ctx_->doneCurrent();
        return img;
    }

private:
    bool fail(const std::string& why, std::string* error) {
        failed_ = true;
        failure_ = why;
        *error = why;
        return false;
    }
    std::unique_ptr<QOpenGLContext> ctx_;
    std::unique_ptr<QOffscreenSurface> surface_;
    std::unique_ptr<QOpenGLShaderProgram> prog_;
    bool ready_ = false, failed_ = false;
    std::string failure_;
};

GlRenderer& renderer() {
    // Deliberately never destroyed: OpenGL objects must not outlive the platform at exit.
    static GlRenderer* r = new GlRenderer;
    return *r;
}

} // namespace

std::optional<QImage> renderSurface(const SurfaceRequest& request, std::string* error) {
    auto* app = qobject_cast<QGuiApplication*>(QCoreApplication::instance());
    if (!app) {
        *error = "3D views need the graphical application (no QGuiApplication)";
        return std::nullopt;
    }
    if (QThread::currentThread() == app->thread()) return renderer().render(request, error);
    // Hand the work to the GUI thread and wait. A timeout keeps a script from
    // hanging forever if the GUI thread is busy or shutting down.
    auto promise = std::make_shared<std::promise<std::pair<std::optional<QImage>, std::string>>>();
    auto future = promise->get_future();
    // The job owns copies of the meshes: after a timeout the caller's data is gone.
    struct Owned {
        std::vector<geom::Mesh> meshes;
        std::vector<ViewBody> bodies;
        SurfaceRequest request;
    };
    auto owned = std::make_shared<Owned>();
    owned->meshes.reserve(request.bodies->size());
    for (auto& b : *request.bodies) owned->meshes.push_back(b.mesh ? *b.mesh : geom::Mesh{});
    owned->bodies = *request.bodies;
    for (size_t i = 0; i < owned->bodies.size(); ++i)
        if (owned->bodies[i].mesh) owned->bodies[i].mesh = &owned->meshes[i];
    owned->request = request;
    owned->request.bodies = &owned->bodies;
    QMetaObject::invokeMethod(app, [promise, owned] {
        std::string err;
        auto img = renderer().render(owned->request, &err);
        promise->set_value({img, err});
    }, Qt::QueuedConnection);
    if (future.wait_for(std::chrono::seconds(60)) != std::future_status::ready) {
        *error = "the GUI thread did not render the view within 60 s";
        return std::nullopt;
    }
    auto [img, err] = future.get();
    if (!img) *error = err;
    return img;
}

} // namespace rc::render
