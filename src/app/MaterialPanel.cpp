#include "app/MaterialPanel.h"

#include "geom/Build.h"

#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Ax2.hxx>

#include <QScrollArea>
#include <QVBoxLayout>

namespace rc::app {

namespace {
QString h(const std::string& s) { return QString::fromStdString(s).toHtmlEscaped(); }
} // namespace

Scene materialPreviewScene(const QColor& colour, const std::string& label) {
    // Built once: the shapes do not depend on the material, only their colour does.
    static const std::vector<geom::Mesh> meshes = [] {
        std::vector<TopoDS_Shape> shapes;
        TopoDS_Shape cube = BRepPrimAPI_MakeBox(gp_Pnt(-10, -10, 0), 20, 20, 20).Shape();
        BRepFilletAPI_MakeFillet fillet(cube);
        TopTools_IndexedMapOfShape edges;   // each edge once (an explorer visits it from both faces)
        TopExp::MapShapes(cube, TopAbs_EDGE, edges);
        for (int i = 1; i <= edges.Extent(); ++i) fillet.Add(2.5, TopoDS::Edge(edges(i)));
        try {
            shapes.push_back(fillet.Shape());
        } catch (const Standard_Failure&) {
            shapes.push_back(cube);
        }
        shapes.push_back(BRepPrimAPI_MakeSphere(gp_Pnt(32, 0, 11), 11).Shape());
        shapes.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(62, 0, 0), gp_Dir(0, 0, 1)), 9, 22).Shape());
        shapes.push_back(BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(94, 0, 5), gp_Dir(0, 0, 1)), 10, 4.5).Shape());
        std::vector<geom::Mesh> out;
        geom::BuildOptions opt;
        opt.linearDeflection = 0.03;
        opt.angularDeflection = 0.15;
        for (auto& s : shapes) out.push_back(geom::tessellateShape(s, opt));
        return out;
    }();
    Scene scene;
    const char* names[] = {"rounded cube", "sphere", "cylinder", "torus"};
    for (size_t i = 0; i < meshes.size(); ++i) {
        SceneBody b;
        b.id = std::string("preview:") + names[i];
        b.label = "Preview of " + label + " on a " + names[i];
        b.colour = colour;
        b.mesh = meshes[i];
        scene.bodies.push_back(std::move(b));
    }
    return scene;
}

// [UI-MAT1] The preview on the top 60%, the properties in a scroll area below (both directions).
MaterialPanel::MaterialPanel(QWidget* parent) : QWidget(parent) {
    auto* l = new QVBoxLayout(this);
    l->setContentsMargins(4, 4, 4, 4);
    preview_ = new View3D;
    preview_->setMinimumHeight(60);
    l->addWidget(preview_, 6);
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    info_ = new QLabel("Select a material in the project tree to see its properties.");
    info_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    info_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    info_->setMargin(4);
    scroll->setWidget(info_);
    l->addWidget(scroll, 4);
}

void MaterialPanel::showMaterial(std::shared_ptr<const Project> project, const std::string& qn) {
    auto it = project->materials.find(qn);
    if (it == project->materials.end()) return;
    const Material& m = *it->second;
    material_ = qn;
    QColor c(QString::fromStdString(m.colour));
    preview_->setViewAngles(-12, 22);   // nearly from the front: the four shapes side by side
    preview_->setScene(materialPreviewScene(c, qn), false);
    // Where it is used: the material layers that name it.
    QStringList used;
    for (auto& [cqn, comp] : project->components)
        for (auto& layer : comp->layers)
            if (layer.kind == "material" && layer.material == qn) used << h(cqn + " - layer " + layer.name);
    QString html = QString("<b>%1</b>").arg(h(qn));   // the colour is in the preview
    if (!m.doc.empty()) html += "<p>" + h(m.doc) + "</p>";
    if (!m.notes.empty()) {
        html += "<p><b>Notes</b><ul>";
        for (auto& n : m.notes) html += "<li>" + h(n) + "</li>";
        html += "</ul></p>";
    }
    html += "<p><b>Used by</b> " + (used.isEmpty() ? QString("no layer yet") : "<br>" + used.join("<br>")) + "</p>";
    info_->setText(html);
}

} // namespace rc::app
