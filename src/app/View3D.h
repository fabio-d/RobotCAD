// A 3D view of one Component: bodies, sketch curves and anchors, drawn with
// our own OpenGL renderer. View state only: camera, visibility and hover never
// enter the design [UI-4, UI-L3].
#pragma once

#include "geom/Build.h"

#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFramebufferObject>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QVector3D>
#include <memory>
#include <set>

namespace rc::app {

struct SceneBody {
    std::string id;            // "body:<name>"
    std::string label;         // hover text
    QColor colour;
    bool construction = false;
    std::string kind = "material";         // material | construction (for the outline's type filter)
    geom::Mesh mesh;
    std::vector<std::string> faceLabels;   // per face (mesh.triangleFace - 1): provenance labels [QRY-8]
};

struct SceneCurve {
    std::string id;            // "entity:<sketch>.<name>"
    std::string label;
    std::vector<QVector3D> points;
    bool construction = false;
};

struct SceneAnchor {
    std::string id;            // "anchor:<name>"
    std::string label;
    QVector3D origin, x, y, z;
    std::string type;
};

struct Scene {
    std::vector<SceneBody> bodies;
    std::vector<SceneCurve> curves;
    std::vector<SceneAnchor> anchors;
};

class View3D : public QOpenGLWidget, protected QOpenGLFunctions {
    Q_OBJECT
public:
    explicit View3D(QWidget* parent = nullptr);
    ~View3D() override;

    void setScene(Scene scene, bool keepCamera);
    void setHidden(const std::set<std::string>& ids);
    // Kinds switched off by the outline's filter: material, construction, anchor, sketch.
    void setHiddenKinds(const std::set<std::string>& kinds);
    bool isHidden(const std::string& id) const;
    void setHighlighted(const std::set<std::string>& ids);
    void fitAll();
    void setStandardView(const QString& name);   // iso, front, top, right
    // X-ray: every body translucent (weighted blended order-independent
    // transparency), edges kept; a hovered item is drawn last, opaque, in red.
    void setXRay(bool on);
    bool xRay() const { return xray_; }

signals:
    void hovered(const QString& text);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void keyPressEvent(QKeyEvent* e) override;
    void keyReleaseEvent(QKeyEvent* e) override;
    bool event(QEvent* e) override;

private:
    struct GpuMesh {
        std::unique_ptr<QOpenGLVertexArrayObject> vao;
        QOpenGLBuffer vbo{QOpenGLBuffer::VertexBuffer};
        QOpenGLBuffer ibo{QOpenGLBuffer::IndexBuffer};
        int count = 0;
        std::unique_ptr<QOpenGLVertexArrayObject> edgeVao;
        QOpenGLBuffer edgeVbo{QOpenGLBuffer::VertexBuffer};
        std::vector<std::pair<int, int>> edgeRanges;
    };
    void upload();
    void freeGpu();
    QMatrix4x4 viewMatrix() const;
    QMatrix4x4 projMatrix() const;
    std::string pick(const QPoint& p, QString* text) const;
    void drawLines(const std::vector<QVector3D>& pts, const QColor& c, GLenum mode, float width);
    void drawBodiesXRay(const QMatrix4x4& mvp, const QMatrix4x4& view);
    bool ensureOitTargets();
    void blendOver();

    Scene scene_;
    std::set<std::string> hidden_, highlighted_, hiddenKinds_;
    bool dirty_ = true;
    std::vector<GpuMesh> gpu_;
    QOpenGLShaderProgram shaded_, flat_, oit_, composite_;
    std::unique_ptr<QOpenGLFramebufferObject> accum_, reveal_;   // WBOIT targets
    std::unique_ptr<QOpenGLVertexArrayObject> quadVao_;
    bool oitReady_ = false;
    bool xray_ = false;
    std::unique_ptr<QOpenGLVertexArrayObject> lineVao_;
    QOpenGLBuffer lineVbo_{QOpenGLBuffer::VertexBuffer};
    bool glReady_ = false;

    // Camera: orbit around a target.
    QVector3D target_{0, 0, 0};
    float distance_ = 200, yaw_ = -45, pitch_ = 30;
    QPoint lastPos_;
    std::string hoverId_;
    QString hoverText_;
    float orbitSign_ = 1.0f;
    bool isHighlighted(const std::string& id) const;
};

} // namespace rc::app
