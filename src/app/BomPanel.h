// [BOM-9] The Bill of Materials tab: the stored BOM snapshot of a product (PLAN_BOM.md, section 5). A root
// picker on top, the parts as a sortable tree on the left, the selected row's details on the right (the 3D
// preview on top, everything else in one scroll area). The snapshot is shown even when stale, with a banner
// and an Update button (the update_bom job, run as the window's own job).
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

#include <map>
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
    void findInView(QString component, QString id, bool instance);

public slots:
    void refresh();

private:
    void fillRoots();
    void fillTree();
    void showPart(const bom::Part* p);
    void showGroup(const std::string& component);   // a Component's row with several parts: its variants
    void clearDetail();
    void requestScene(const bom::Part& p);   // the part in 3D, built in the background
    const bom::Part* selectedPart() const;
    QString variantLabel(const bom::Part& p) const;
    QStringList cutsOf(const bom::Part& p) const;   // the outside modifiers that cut it, with their owners

    script::Session* session_;
    QComboBox* roots_ = nullptr;
    QWidget* banner_ = nullptr;
    QLabel* bannerText_ = nullptr;
    QPushButton* update_ = nullptr;
    QPushButton* laser_ = nullptr;   // [LASER-1] Export laser parts
    QTreeWidget* tree_ = nullptr;
    View3D* view_ = nullptr;
    QLabel* numbers_ = nullptr;
    QWidget* copies_ = nullptr;
    QLabel* notesTitle_ = nullptr;
    QPlainTextEdit* note_ = nullptr;
    QPushButton* saveNote_ = nullptr;
    std::optional<bom::RootData> data_;
    std::string shownPart_;
    std::map<std::string, std::string> variantNames_;   // part id -> "Variant #n" (numbered per Component and body)
    bool updating_ = false;
    struct PartScene {
        std::string part;
        Scene scene;
    };
    std::unique_ptr<LatestJob<PartScene>> sceneJob_;
};

} // namespace rc::app
