// A 3D view of one Component: bodies, sketch curves and anchors, drawn with
// our own OpenGL renderer. View state only: camera, visibility and hover never
// enter the design [UI-4, UI-L3].
#pragma once

#include "geom/Build.h"
#include "render/ViewImage.h"

#include <QImage>
#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFramebufferObject>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLTexture>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QQuaternion>
#include <QVector3D>
#include <memory>
#include <optional>
#include <map>
#include <set>

namespace rc::app {

struct SceneBody {
    std::string id;            // "body:<name>"
    // Where it comes from (for As printed): the Component holding the body, its layer and name, and that
    // Component's frame in the view's world at the shown pose.
    std::string owner, layer, name, instance;
    QMatrix4x4 frame;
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

// [PLAN-12] A slicer's toolpaths: line segments (pairs of points), a colour per point.
struct SceneToolpaths {
    std::string id;            // "toolpaths:<what>"
    std::vector<float> xyz;    // x y z per point, two points per segment
    std::vector<float> rgb;    // r g b per point, 0..1
};

struct Scene {
    std::vector<SceneBody> bodies;
    std::vector<SceneToolpaths> toolpaths;
    std::vector<SceneCurve> curves;
    std::vector<SceneAnchor> anchors;
    std::vector<render::BlueprintDraw> blueprints;   // [BP-2] the Component's, at this pose
};

// [UI-S1] What the cursor would pick: candidates under it, nearest first (Shift+click on the same
// spot steps to the next one, deeper).
struct PickItem {
    enum Kind { None, Vertex, Edge, Face, Anchor, Curve } kind = None;
    int index = -1;            // body (vertex, edge, face), anchor or curve index in the scene
    int sub = -1;              // edge: polyline; face: face number (1-based), or -(triangle + 1) when unknown
    QVector3D hit;             // the point on the item nearest the cursor ray
    float depth = 0;
    std::string id;            // the scene id of what it belongs to (body, anchor, curve)
    QString text;
};

// [UI-V5] A ruler between two picked items: a point (vertex, circle centre, point anchor), a line
// (straight edge, axis) or a plane (planar face, plane anchor). One-dimensional measures only.
struct Measurement {
    bool valid = false;
    QVector3D a, b;            // the measured segment (drawn), empty when a == b
    bool legs = false;         // point to point: draw the components along the reference axes
    QVector3D axes[3];         // the reference axes (world or a frame anchor)
    QString label;             // at the middle of the segment
    QString text;              // the full result
};

class View3D : public QOpenGLWidget, protected QOpenGLFunctions {
    Q_OBJECT
public:
    enum class Mode { Select, Measure };
    explicit View3D(QWidget* parent = nullptr);
    ~View3D() override;

    void setScene(Scene scene, bool keepCamera);
    const Scene& scene() const { return scene_; }
    // [PLAN-12] As printed: toolpaths drawn with the scene (replacing the scene's own), and bodies they stand in for
    // (not drawn, but still picked by their shape: select and enter them as usual). Kept until changed.
    void setToolpaths(std::vector<SceneToolpaths> paths);
    void setReplaced(const std::set<std::string>& ids);
    // [MASS-3] The centre of mass marker: a quartered ball on top of everything, a plumb line down to `groundZ`, a label.
    struct Marker {
        QVector3D at;
        float groundZ = 0;
        QString label;
    };
    void setMarker(std::optional<Marker> m);
    const std::string& selectedId() const { return selected_; }
    void setHidden(const std::set<std::string>& ids);
    // Kinds switched off by the outline's filter: material, construction, anchor, sketch.
    void setHiddenKinds(const std::set<std::string>& kinds);
    bool isHidden(const std::string& id) const;
    void setHighlighted(const std::set<std::string>& ids);
    void fitAll();
    // Frames an item and everything under it ("instance:a", "layer:x", "anchor:p"); false when it
    // has nothing drawn. "" frames everything.
    bool fitTo(const std::string& id);
    float fitDistance(const QVector3D& lo, const QVector3D& hi) const;   // the box fills the view, with a margin
    bool hasDrawn(const std::string& id) const;   // something in the scene is that item or under it
    void setStandardView(const QString& name);   // iso, front, back, top, bottom, left, right
    QString viewName() const { return viewName_; }   // "" after orbiting
    void setOrtho(bool on);
    // [BP-2] Blueprints (in the scene) are drawn behind everything when the view is orthographic
    // and looks straight at them. lookAtBlueprint turns the camera so (and frames it); false if unknown.
    std::vector<std::string> visibleBlueprints() const;
    bool lookAtBlueprint(const std::string& name);
    bool ortho() const { return ortho_; }
    QVector3D cameraRight() const;
    QVector3D cameraUp() const;
    QVector3D cameraBack() const;               // towards the viewer
    const QVector3D& target() const { return target_; }
    float distance() const { return distance_; }
    float pixelSize() const;                     // world size of a pixel at the target's depth
    void setViewAngles(float yaw, float pitch);
    // X-ray: every body translucent (weighted blended order-independent
    // transparency), edges kept; a hovered item is drawn last, opaque, in red.
    void setXRay(bool on);
    bool xRay() const { return xray_; }

    void setMode(Mode m);
    Mode mode() const { return mode_; }
    // [UI-SH1] Screenshot: the view freezes into a picture to draw on (left drag; right click for
    // the colours and the eraser); Ctrl+C or Return copies what is visible to the clipboard. Only Esc
    // or the tool bar action ends it (screenshotEnded); changes underneath leave the picture as it is.
    void startScreenshot();
    void endScreenshot();
    bool screenshotting() const { return shot_; }
    QImage screenshotImage() const;            // what Ctrl+C copies
    void copyScreenshot();
    // Ctrl+Z / Ctrl+Shift+Z (or Ctrl+Y) in screenshot mode: the strokes of this screenshot only.
    bool undoStroke();
    bool redoStroke();
    // [UI-S2] Entered instance ("a/b"; "" = the whole Component): the rest is drawn ghosted
    // and cannot be picked.
    void setContext(const std::string& instancePath);
    const std::string& context() const { return context_; }
    bool inContext(const std::string& id) const;
    void setSelected(const std::string& id);
    // [UI-V5] The reference axes for point-to-point components, picked with Ctrl+click: a frame
    // anchor (its axes), a planar face or plane anchor (two in-plane axes and the normal), or a
    // straight edge or axis anchor (along it and two across). Nothing picked = world axes.
    // Returns false (and keeps the reference) when the item cannot be a reference.
    bool setMeasureReference(const PickItem& it);
    void clearMeasureReference();
    const QString& measureReferenceName() const { return refName_; }   // "" = world axes
    void clearMeasure();
    const Measurement& measurement() const { return measurement_; }
    // For tests and the window: candidates under a widget position; picking as a click would.
    std::vector<PickItem> candidates(const QPoint& p) const;
    // A click: `deeper` (Shift) on the same spot steps to the next item behind; `asReference` (Ctrl)
    // in measure mode picks the reference axes instead of a measured item.
    void clickAt(const QPoint& p, bool deeper, bool asReference = false);
    const std::vector<PickItem>& measureItems() const { return items_; }
    QPointF toScreen(const QVector3D& w) const;   // widget position of a world point

signals:
    void hovered(const QString& text);
    void selected(const QString& id);         // select mode: a click ("" = nothing there)
    void enterRequested(const QString& id);   // select mode: a double click on something
    void measured(const QString& text);       // measure mode: the result changed ("" = cleared)
    void viewChanged();                       // the standard view or the projection changed
    void screenshotEnded();
    void screenshotCopied();

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void mouseDoubleClickEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void keyPressEvent(QKeyEvent* e) override;
    void keyReleaseEvent(QKeyEvent* e) override;
    void leaveEvent(QEvent* e) override;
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
    std::vector<PickItem> selectCandidates(const QPoint& p) const;   // one per scene id
    void updateHover(const QPoint& p);
    void drawPickItem(const PickItem& it, const QColor& c);
    void drawOverlay();
    void computeMeasurement();

    Scene scene_;
    std::set<std::string> hidden_, highlighted_, hiddenKinds_;
    bool dirty_ = true;
    std::set<std::string> replaced_;
    std::optional<Marker> marker_;
    std::vector<GpuMesh> gpu_;
    QOpenGLShaderProgram shaded_, flat_, oit_, composite_;
    QOpenGLShaderProgram coloured_;   // per-vertex colour lines (toolpaths)
    struct GpuLines {
        std::unique_ptr<QOpenGLVertexArrayObject> vao;
        QOpenGLBuffer vbo{QOpenGLBuffer::VertexBuffer};
        int count = 0;
    };
    std::vector<GpuLines> gpuPaths_;
    std::unique_ptr<QOpenGLFramebufferObject> accum_, reveal_;   // WBOIT targets
    std::unique_ptr<QOpenGLVertexArrayObject> quadVao_;
    bool oitReady_ = false;
    bool xray_ = false;
    std::unique_ptr<QOpenGLVertexArrayObject> lineVao_;
    QOpenGLBuffer lineVbo_{QOpenGLBuffer::VertexBuffer};
    bool glReady_ = false;

    // Camera: orbit around a target.
    QVector3D target_{0, 0, 0};
    float distance_ = 200;
    QQuaternion rot_;   // camera orientation (set to the iso view on construction)
    QVector3D pivot_;
    bool ortho_ = false;
    std::map<std::string, std::unique_ptr<QOpenGLTexture>> textures_;   // by BlueprintDraw::key
    QOpenGLShaderProgram textured_;
    std::unique_ptr<QOpenGLVertexArrayObject> bpVao_;
    QOpenGLBuffer bpVbo_{QOpenGLBuffer::VertexBuffer};
    void drawBlueprints(const QMatrix4x4& mvp);
    QString viewName_ = "iso";
    QPoint lastPos_;
    std::string hoverId_;
    QString hoverText_;
    bool isHighlighted(const std::string& id) const;

    // Screenshot state: the frozen picture (logical size shotSize_), the drawing on it, the pen.
    bool shot_ = false, capturing_ = false, drawing_ = false;
    QImage shotImage_, ink_;
    QSize shotSize_;
    QColor pen_ = QColor(220, 30, 30);
    bool eraser_ = false;
    QPoint lastInk_;
    std::vector<QImage> inkUndo_, inkRedo_;   // the drawing before each stroke; cleared at each new screenshot
    QPoint shotOffset() const;                // where the picture's top left sits in the widget
    void screenshotMenu(const QPoint& at);
    void drawScreenshot();

    Mode mode_ = Mode::Select;
    std::string context_, selected_;
    std::optional<std::pair<QVector3D, QVector3D>> fitted_;   // the box last framed, until the camera moves
    QVector3D refAxes_[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    QString refName_, refAxisNames_[3] = {"dX", "dY", "dZ"};
    std::string refId_;                   // the scene id of the reference item, "" = world
    PickItem refItem_;                    // drawn in green
    QPoint pressPos_;
    bool pressMoved_ = false;
    QPoint lastClick_{-1000, -1000};
    int cycle_ = 0;                       // Shift+click on the same spot: index into the candidates
    std::vector<PickItem> hoverCands_;    // under the cursor (measure mode: snap)
    QPoint hoverPos_;
    std::vector<PickItem> items_;         // measure mode: the picked items (0..2)
    Measurement measurement_;
};

} // namespace rc::app
