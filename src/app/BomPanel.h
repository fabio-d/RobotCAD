// [BOM-9] The Bill of Materials tab: the stored BOM snapshot of a product (PLAN_BOM.md, section 5). A root
// picker and filters on top, the parts as a tree on the left, the selected part's details on the right. The
// snapshot is shown even when stale, with a banner and an Update button (the update_bom job).
#pragma once

#include "api/Bom.h"
#include "app/LatestJob.h"
#include "app/View3D.h"
#include "script/Session.h"

#include <QComboBox>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTreeWidget>
#include <QWidget>

#include <memory>

namespace rc::app {

class BomPanel : public QWidget {
    Q_OBJECT
public:
    explicit BomPanel(script::Session* session, QWidget* parent = nullptr);
    // The product to show (when it is one), e.g. the current design tab's Component.
    void preselect(const std::string& component);
    std::string root() const;

signals:
    // Show a copy in the 3D view of its product: "instance:<path>/<body>" (or "instance:<path>").
    void findInView(QString component, QString id);

public slots:
    void refresh();

private:
    void fillRoots();
    void fillTree();
    void showPart(const bom::Part* p);
    const bom::Part* selectedPart() const;

    script::Session* session_;
    QComboBox* roots_ = nullptr;
    QComboBox* supply_ = nullptr;
    QComboBox* process_ = nullptr;
    QWidget* banner_ = nullptr;
    QLabel* bannerText_ = nullptr;
    QPushButton* update_ = nullptr;
    QTreeWidget* tree_ = nullptr;
    View3D* view_ = nullptr;
    QLabel* numbers_ = nullptr;
    QWidget* copies_ = nullptr;
    QLabel* cuts_ = nullptr;
    QPlainTextEdit* note_ = nullptr;
    QPushButton* saveNote_ = nullptr;
    std::optional<bom::RootData> data_;
    std::string shownPart_;
    bool updating_ = false;
    struct PartScene {
        std::string part;
        Scene scene;
    };
    std::unique_ptr<LatestJob<PartScene>> sceneJob_;
};

} // namespace rc::app
