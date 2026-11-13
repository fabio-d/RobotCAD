// [UI-MAT1] A material selected in the project tree: its properties, where it is used, and a
// preview on simple shapes. View only: materials are edited by the model [PRI-1].
#pragma once

#include "app/View3D.h"
#include "core/Model.h"

#include <QLabel>
#include <QWidget>

#include <memory>

namespace rc::app {

class MaterialPanel : public QWidget {
    Q_OBJECT
public:
    explicit MaterialPanel(QWidget* parent = nullptr);
    void showMaterial(std::shared_ptr<const Project> project, const std::string& qn);
    const std::string& material() const { return material_; }
    QString propertiesText() const { return info_->text(); }

private:
    View3D* preview_;
    QLabel* info_;
    std::string material_;
};

// The preview shapes (a rounded cube, a sphere, a cylinder and a torus in a row) in one colour.
Scene materialPreviewScene(const QColor& colour, const std::string& label);

} // namespace rc::app
