// [PLAN-*] The Print Plan tab (CHECKPOINT.md, "Print plan rework", step 3): per product, a 3D view of the selected
// group's bed on top (as in its 3MF: the user's placements; our default layout when not exported yet), and below
// the groups as icons on the left ("Ungrouped" first) and the selected group's details on the right: its files'
// states, the export button, and its parts as icons with their counts. Drag a part onto a group on the left to move
// it; everything else is in right-click menus. No undo: plans are not part of the design (no revision either).
// The plan's problems go to the window's Problems dock.
#pragma once

#include "api/Bom.h"
#include "api/PrintStatus.h"
#include "app/LatestJob.h"
#include "core/Problem.h"
#include "script/Session.h"
#include "slicer/Slicer.h"

#include <QCheckBox>
#include <QComboBox>
#include <QFileSystemWatcher>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QProcess>
#include <QPushButton>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <QWidget>

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <vector>

namespace rc::app {

class View3D;

class PrintPlanPanel : public QWidget {
    Q_OBJECT
public:
    explicit PrintPlanPanel(script::Session* session, QWidget* parent = nullptr);
    ~PrintPlanPanel() override;
    void preselect(const std::string& component);
    std::string root() const;
    // Applies plan operations (the groups' files follow); false and a message box when refused.
    bool apply(const QVariantList& operations);
    // The group shown on the right ("" = Ungrouped).
    void selectGroup(const std::string& group);
    std::string selectedGroup() const;
    // The plan's problems, for the window's Problems dock (with the files' states and the last export's warnings).
    std::vector<Problem> problems() const;
    const std::vector<bom::GroupStatus>& statuses() const { return statuses_; }
    // [PLAN-5] The warnings of the last export of a group (never dropped: they stay among the problems until the
    // next export of that group).
    void setExportWarnings(const std::string& group, const std::vector<std::string>& warnings);
    bool checking() const { return job_ && job_->running(); }
    // [PLAN-12] As printed (View > As printed): the bed shows the G-code's toolpaths instead of the parts.
    void setAsPrinted(bool on);
    // [SLC-10] Slices a group's 3MF into its G-code in the background (PrusaSlicer's own, written under a temporary
    // name and renamed when it succeeded). Every message the slicer prints is kept among the problems.
    void slice(const std::string& group);
    bool slicing() const { return process_ != nullptr; }
    // After an export of `group` (the window's job): ask whether to slice too when the file changed.
    void exportFinished(const std::string& group, bool ok, const std::string& reply);

signals:
    // Export a group: written anew from `templateName` when `reset` (or there is no file yet), else updated.
    void exportRequested(QString root, QString group, QString templateName, bool reset);
    void problemsChanged();

public slots:
    void refresh();

protected:
    bool event(QEvent* e) override;

private:
    void fillRoots();
    void fillGroups();
    void fillDetails();
    void showBed();
    void recheck();          // the files' states: quick now, the rest in the background
    void watchFiles();
    void requestExport(const std::string& group, bool reset);
    void groupMenu(const QPoint& p);
    void partMenu(const QPoint& p);
    void launchSlicer(bool viewer, int bed);
    void sliceBed(const std::string& group, int bed);
    void sliceFinished(const std::string& group, int bed);
    void movePart(const std::string& part, const std::string& from, const std::string& to, int count);
    QIcon groupIcon(const bom::PlanGroup* g, const bom::GroupStatus* st) const;
    QIcon partIcon(const std::string& part, int count) const;
    const bom::GroupStatus* statusOf(const std::string& group) const;

    script::Session* session_;
    QComboBox* roots_ = nullptr;
    QWidget* banner_ = nullptr;
    QLabel* bannerText_ = nullptr;
    QPushButton* update_ = nullptr;
    View3D* bed_ = nullptr;
    QLabel* bedNote_ = nullptr;
    QListWidget* groups_ = nullptr;
    QLabel* title_ = nullptr;
    QLabel* state_ = nullptr;
    QToolButton* export_ = nullptr;
    QCheckBox* done_ = nullptr;
    QListWidget* parts_ = nullptr;
    QPushButton* slice_ = nullptr;
    QPushButton* open_ = nullptr;
    QPushButton* viewer_ = nullptr;
    std::vector<QPushButton*> bedViewers_;   // [SLC-14] beds 2, 3, ...
    QHBoxLayout* viewerRow_ = nullptr;
    QProcess* process_ = nullptr;
    std::string slicingGroup_;
    int slicingBed_ = 0, slicingBeds_ = 1;          // [SLC-14] the bed being sliced, of how many
    std::unique_ptr<QTemporaryDir> bedDir_;        // the other beds' projects while slicing
    std::string slicingProgress_;
    std::map<std::string, std::vector<std::pair<bool, std::string>>> sliceMessages_;   // per group: error?, line
    std::optional<bom::RootData> data_;
    std::vector<bom::GroupStatus> statuses_;
    std::map<std::string, std::vector<std::string>> exportWarnings_;
    std::unique_ptr<LatestJob<std::vector<bom::GroupStatus>>> job_;
    QFileSystemWatcher watcher_;
    QTimer recheckTimer_;
    std::string shownBedFile_;
    qint64 shownBedTime_ = 0;
    bool updating_ = false;
    bool sized_ = false;
    bool asPrinted_ = false;
    std::set<std::string> thumbnailsAsked_;   // products whose missing thumbnails were asked for (once)
};

} // namespace rc::app
