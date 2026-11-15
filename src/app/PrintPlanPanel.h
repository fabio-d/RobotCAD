// [PLAN-*] The Print Plan tab (PLAN_BOM.md, section 6): per product, its print groups as sections of part
// tiles, an amber "Ungrouped" section, a detail panel. The user drags tiles between groups, splits a count
// with the tile's spin box, makes, renames and deletes groups, sets their settings and template; the tab
// has its own undo (Ctrl+Z). Plans are not part of the design: no revision, no design undo.
#pragma once

#include "api/Bom.h"
#include "script/Session.h"

#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <QWidget>

#include <vector>

namespace rc::app {

class PrintPlanPanel : public QWidget {
    Q_OBJECT
public:
    explicit PrintPlanPanel(script::Session* session, QWidget* parent = nullptr);
    void preselect(const std::string& component);
    std::string root() const;
    // Applies plan operations from the window (with undo); false and a message box when refused.
    bool apply(const QVariantList& operations);
    void undo();
    void showPart(const std::string& part);

signals:
    // [PLAN-5] Export one group (empty: all groups) to 3MF.
    void exportRequested(QString root, QString group);

public slots:
    void refresh();

private:
    void fillRoots();
    void rebuild();
    QWidget* makeSection(const bom::PlanGroup* group, const std::vector<std::pair<std::string, int>>& tiles);
    QWidget* makeTile(const std::string& part, int count, const bom::PlanGroup* group);
    void editGroupSettings(const std::string& group);

    script::Session* session_;
    QComboBox* roots_ = nullptr;
    QWidget* banner_ = nullptr;
    QLabel* bannerText_ = nullptr;
    QPushButton* update_ = nullptr;
    QPushButton* exportAll_ = nullptr;
    QWidget* sections_ = nullptr;      // the gallery, rebuilt on every change
    QVBoxLayout* sectionsLayout_ = nullptr;
    QLabel* detail_ = nullptr;
    QTreeWidget* problems_ = nullptr;
    std::optional<bom::RootData> data_;
    std::vector<bom::Plan> undo_;      // [PLAN-2] the tab's own undo (plans before each change)
    std::string shownPart_;
    bool updating_ = false;
};

} // namespace rc::app
