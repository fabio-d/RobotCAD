// The main window, modelled on an IDE in read-only mode [UI-1..3].
// The UI does not edit the design [PRI-1]; it saves and
// shows. Everything else (camera, visibility, favourites) is view state.
#pragma once

#include "app/LatestJob.h"
#include "api/PrintExport.h"
#include "api/Mass.h"
#include "app/MonitorWindow.h"
#include "app/Scene.h"
#include "app/View3D.h"
#include "mcp/McpServer.h"
#include "script/Session.h"

#include <QCheckBox>
#include <QDockWidget>
#include <QLabel>
#include <QSlider>
#include <QListWidget>
#include <QMainWindow>
#include <QPlainTextEdit>
#include <QTabWidget>
#include <QTableWidget>
#include <QToolButton>
#include <QTimer>
#include <QTreeWidget>

#include <array>
#include <functional>
#include <map>
#include <set>

namespace rc::app {

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    // [SAVE-7] Keep the files of removed elements on disk without asking (--no-delete-stale-files).
    void setKeepStaleFiles(bool keep) { keepStaleFiles_ = keep; }
    MainWindow(script::Session* session, mcp::McpServer* server, QWidget* parent = nullptr);
    // [PRJ-11] File > New Project and Open Project: `switcher` opens a folder's project (ProjectHost::open), empty
    // when done, else why not. Without one, the two actions are disabled.
    void setProjectSwitcher(std::function<QString(const QString&)> switcher);
    // [PRJ-11] Where `old` was, with its docks' layouts (a window opened for another project).
    void takeLayoutFrom(MainWindow& old);
    bool slicing() const;   // a print group is being sliced

public slots:
    void openComponent(const QString& qn);
    void showPrintPlan();   // View > Print Plan
    void setAsPrinted(bool on) { if (asPrintedAction_) asPrintedAction_->setChecked(on); }   // View > As printed
    void setCentreOfMass(bool on) { if (massAction_) massAction_->setChecked(on); }          // View > Centre of mass
    void openMaterial(const QString& qn);
    void openElement(const QString& qn, const QString& kind);   // "component" or "material"
    void addFavourite(const QString& qn, const QString& kind);
    void refreshFavourites();
    void loadFavourites();
    void saveFavourites();
    void askAboutStaleFiles();
    void refreshScreenshotState();
    void setXRay(bool on);
    void highlightInView(const std::string& id);   // as hovering an outline row (UI checks)
    void findInView(const std::string& id, bool instance);   // [UI-S3] enter down to it, select, frame

private slots:
    void onRevisionChanged();
    void onTabChanged();
    void onOutlineChanged(QTreeWidgetItem* item);
    void onOutlineMenu(const QPoint& pos);
    void onProblemClicked(QTreeWidgetItem* item);
    void save();
    void switchProject(bool isNew);   // [PRJ-11] File > New Project (true), Open Project (false)

protected:
    void closeEvent(QCloseEvent* e) override;

private:
    struct Tab {
        std::string component;
        View3D* view = nullptr;
        QWidget* page = nullptr;
        std::map<std::string, bool> checks;   // outline check states by row id (view state only)
        std::set<std::string> expanded;       // expanded outline rows
        std::map<std::string, double> pose;   // [UI-M2] joint values (canonical paths); empty = home
        std::string poseName;                 // the named pose last applied
        bool poseFromMcp = false;             // [Q-8] set by the model with show_pose; cleared when the user moves on
        std::string poseNote;                 // the model's note with it
        // [UI-R1] The scene is built in the background; the view shows the last one meanwhile.
        struct SceneResult {
            Scene scene;
            std::vector<Problem> problems;
            std::shared_ptr<const Project> project;   // what it was built from
            std::map<std::string, double> pose;
            std::vector<double> solved;               // the system's values at that pose
            bool exact = true;                        // moved from home (not a drag preview)
        };
        std::unique_ptr<LatestJob<SceneResult>> sceneJob;
        bool fitPending = false;              // fit the camera to the next scene (a new tab)
        bool panesWaiting = false;            // [PERF-17] problems and DOF asked before the first scene
        std::vector<Problem> sceneProblems;   // from building the scene (e.g. a pose it could not reach)
        // [UI-R2] The solution on screen (a drag preview moves from it), and exact poses solved
        // from home for this revision (returning to one is immediate).
        std::shared_ptr<const Project> shownProject;
        std::vector<double> shownSolved;
        std::shared_ptr<const Project> exactProject;
        std::map<std::map<std::string, double>, std::vector<double>> exactPoses;
        std::vector<std::string> contextStack;   // [UI-S2] entered instances, innermost last
        std::vector<std::pair<std::string, bool>> pendingFind;   // a Find in 3D view waiting for the scene
    };
    // [UI-R1] Problems and Inspector, computed in the background.
    struct PanesResult {
        std::string component;
        std::vector<Problem> problems;
        std::string dofText, error;
        std::vector<std::array<std::string, 3>> rows;   // path, value, unit
    };
    static QIcon kindIcon(const std::string& kind);
    // Unsaved changes: asks Save, Discard or Cancel before `doing` (closing, opening another project); false to stay.
    bool confirmLeave(const QString& doing);
    std::function<QString(const QString&)> switcher_;
    QAction* newProjectAction_ = nullptr;
    QAction* openProjectAction_ = nullptr;
    QMenu* exportMenu_ = nullptr;           // File > Export Component: only for a Component tab
    bool eventFilter(QObject* obj, QEvent* e) override;
    Tab* currentTab();
    std::shared_ptr<const Project> projectFor(const Tab& t) const;
    void refreshTree();
    void refreshTab(Tab& t, bool keepCamera, bool preview = false);
    void refreshOutline();
    void refreshProblems();
    std::vector<Problem> asPrintedProblems() const;
    void refreshInspector();
    void refreshMotion();
    void publishViewerState();
    void refreshStatus();
    void applyVisibility();
    void showSource();
    void showMonitor();
    void showSpecial(QWidget* page, const QString& title);   // [UI-T1] open or focus a special tab
    void applyDockMode();                                     // [UI-T2] docks per mode (design / special tab)
    void lookAtBlueprint(const std::string& name);
    void exportMesh(const QString& format);   // "stl" | "obj" | "html"
    void exportSdf();                         // [SDF-1] a Gazebo model folder
    void setMode(View3D::Mode m);
    void enterInstance(const QString& id);
    void goBack();
    void goHome();
    void applyContext(Tab& t);
    void selectInOutline(const std::string& id);
    void refreshSource();

    script::Session* session_;
    mcp::McpServer* server_;
    QTreeWidget* tree_ = nullptr;
    QTreeWidget* outline_ = nullptr;
    QListWidget* favourites_ = nullptr;
    std::vector<std::pair<QString, QString>> favouriteList_;   // qualified name, kind; saved with Save
    bool favouritesDirty_ = false;
    bool askingStale_ = false;
    bool keepStaleFiles_ = false;   // [SAVE-7] --no-delete-stale-files: never ask, never delete
    std::set<std::string> shownKinds_{"material", "route"};
    static bool constructionOnly(const Component& c);   // the outline's filter
    QTabWidget* tabs_ = nullptr;
    QTreeWidget* problems_ = nullptr;
    QTableWidget* inspector_ = nullptr;
    QWidget* motion_ = nullptr;             // [UI-M2, UI-M3] pose buttons and joint sliders
    QTimer* poseTimer_ = nullptr;           // rebuilds the view shortly after a slider moves
    QLabel* dofLabel_ = nullptr;
    QLabel* statusMcp_ = nullptr;
    QLabel* statusBusy_ = nullptr;
    int busy_ = 0;                          // background jobs running
    void setBusy(bool on);
    std::unique_ptr<LatestJob<PanesResult>> panesJob_;
    void applyPanes(const PanesResult& r);
    MonitorWindow* monitor_ = nullptr;      // a tab, opened from View > MCP Monitor
    class BomPanel* bomPage_ = nullptr;     // [UI-T1] View > Bill of Materials
    class PrintPlanPanel* planPage_ = nullptr;   // View > Print Plan
    // [UI-T2] One saved dock layout per mode: 0 design tabs, 1 special tabs (BOM, Print Plan, MCP Monitor: no
    // docks at first), 2 material tabs (no outline, no motion at first).
    std::array<QByteArray, 4> layouts_;   // per dock mode: design, full page, material, print plan
    int dockMode_ = 0;
    std::map<std::string, class MaterialPanel*> materialTabs_;   // open material tabs, by qualified name
    View3D::Mode mode_ = View3D::Mode::Select;
    QAction* screenshotAction_ = nullptr;
    QAction* fitAction_ = nullptr;
    QAction* selectAction_ = nullptr;
    QAction* measureAction_ = nullptr;
    QAction* backAction_ = nullptr;
    QAction* homeAction_ = nullptr;
    QAction* orthoAction_ = nullptr;
    bool ortho_ = false;
    std::map<QString, QAction*> viewActions_;   // standard views, checked while the view is one
    void refreshViewButtons();
    class HelpWindow* help_ = nullptr;
    QWidget* sourceWindow_ = nullptr;       // "View > Show source...": the XML of the open Component
    QPlainTextEdit* source_ = nullptr;
    std::vector<std::unique_ptr<Tab>> tabList_;
    std::vector<Problem> tabProblems_;
    bool updatingOutline_ = false;
    bool xray_ = false;
    QAction* xrayAction_ = nullptr;
    // [PLAN-12] View > As printed: sliced parts shown as their toolpaths, here and in the Print Plan's bed view.
    QAction* asPrintedAction_ = nullptr;
    QDockWidget* printDock_ = nullptr;      // "3D print preview": what of the toolpaths to show (Component views)
    QLabel* printFigures_ = nullptr;
    QSlider* printUpTo_ = nullptr;
    std::map<int, QCheckBox*> printFeatures_;   // by slicer::Feature
    std::map<std::string, std::shared_ptr<const bom::AsPrinted>> asPrinted_;   // by product
    // [BOM-10] Whether a scene body is the shape sliced for a printed part: by body id and the part (cleared with asPrinted_).
    std::map<std::pair<std::string, const bom::PrintedPart*>, bool> slicedShapes_;
    std::string asPrintedKey_;              // what asPrinted_ was read from (revision, files' times)
    bool asPrintedRunning_ = false;
    void refreshAsPrinted();                // reads the G-codes again when they or the design changed (background)
    void applyAsPrinted(Tab& t);            // lays the toolpaths onto the tab's bodies (or takes them away)
    // [MASS-3] View > Centre of mass: of the selection, else of the active parts (the entered instance, or all).
    QAction* massAction_ = nullptr;
    QLabel* statusMass_ = nullptr;
    void applyCentreOfMass(Tab& t);
};

} // namespace rc::app
