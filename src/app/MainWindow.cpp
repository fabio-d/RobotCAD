#include "app/MainWindow.h"
#include "app/Icons.h"

#include "app/HelpWindow.h"
#include "app/MaterialPanel.h"
#include "app/Scene.h"
#include "api/Export.h"
#include "eval/Poses.h"
#include "script/ViewerState.h"
#include "script/Blueprints.h"
#include "eval/Validate.h"
#include "expr/Units.h"
#include "io/ProjectIO.h"

#include <QAction>
#include <QActionGroup>
#include <QJsonObject>
#include <QInputDialog>
#include <QCloseEvent>
#include <QFileDialog>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QApplication>
#include <QDockWidget>
#include <QFutureWatcher>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QPushButton>
#include <QToolButton>
#include <QScrollArea>
#include <QSlider>
#include <QHeaderView>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPainter>
#include <QScrollBar>
#include <QStatusBar>
#include <QStyle>
#include <QToolBar>
#include <QVBoxLayout>

namespace rc::app {

namespace {

// The kinds of member the outline shows, in display order. Geometric kinds are
// drawn in the 3D view and are checkable; the others are listed only.
struct KindInfo {
    const char* key;
    const char* label;
    bool geometric;
    const char* explain;   // what the category is, for the filter button's tooltip
};
const KindInfo kKinds[] = {
    {"instance", "Instances", true, "Uses of other Components inside this one, each placed by mates."},
    {"material", "Material layers (parts)", true,
     "Layers made of a material: each body in one is a real, manufactured part."},
    {"construction", "Construction layers (operands, keep-outs)", true,
     "Helper volumes that are not parts: shapes used to cut others, and keep-out zones."},
    {"anchor", "Anchors", true, "Named points, axes, planes and frames that other members and Components refer to."},
    {"sketch", "Sketches", true, "2D profiles on a plane, with their entities; features turn them into solids."},
    {"query", "Query anchors", false, "Faces or edges found by a rule (e.g. the top faces of a feature), named for reuse."},
    {"parameter", "Parameters", false,
     "Values a template Component takes from each instance (shown first, in bold): Bolt<length, diameter>."},
    {"dimension", "Dimensions", false, "Sizes and angles with units, found by the solver from the constraints."},
    {"feature", "Features", false, "Steps that make solids: extrude, revolve, sweep, loft, fillet, chamfer, bevel."},
    {"modifier", "Modifiers", false, "Steps that cut (or intersect) layers with another layer's shape."},
    {"constraint", "Constraints and mates", false,
     "Relations the solver keeps true: sketch constraints, equations, and mates that place instances."},
    {"check", "Checks", false, "Tests the design must pass, re-evaluated after every edit."},
    {"joint", "Joints", true, "Deliberate motion between two parts: revolute, prismatic and others, with ranges."},
    {"pose", "Poses", false, "Named sets of joint values, such as home or raised."}};


// [UI-L1] A template Component shows its parameters as C++ does: "Bolt<length, diameter>", or with
// the defaults "Bolt<length=30mm, diameter=6mm>".
std::string signature(const std::string& name, const Component& c, bool withDefaults) {
    if (c.parameters.empty()) return name;
    std::string s = name + "<";
    for (size_t i = 0; i < c.parameters.size(); ++i) {
        const auto& p = c.parameters[i];
        s += (i ? ", " : "") + p.name + (withDefaults && !p.defaultText.empty() ? "=" + p.defaultText : "");
    }
    return s + ">";
}

// An instance's arguments, defaults included: "Bolt<length=40mm, diameter=6mm>".
std::string instanceCall(const Instance& in, const Component* cc) {
    std::string name = in.component;
    if (!cc || cc->parameters.empty()) return name;
    std::string s = name + "<";
    for (size_t i = 0; i < cc->parameters.size(); ++i) {
        const auto& p = cc->parameters[i];
        const std::string* b = in.bindings.find(p.name);
        s += (i ? ", " : "") + p.name + "=" + (b ? *b : p.defaultText);
    }
    return s + ">";
}

QString q(const std::string& s) { return QString::fromStdString(s); }

} // namespace

MainWindow::MainWindow(script::Session* session, mcp::McpServer* server, QWidget* parent)
    : QMainWindow(parent), session_(session), server_(server) {
    setWindowTitle("RobotCAD - " + q(session_->revisions().current().project->root));
    resize(1400, 900);

    // Outline on the left; project tree and favourites on the right [UI-L1..4].
    tree_ = new QTreeWidget;
    tree_->setHeaderHidden(true);
    tree_->setContextMenuPolicy(Qt::CustomContextMenu);
    auto* outlineBox = new QWidget;
    auto* ol = new QVBoxLayout(outlineBox);
    ol->setContentsMargins(0, 0, 0, 0);
    auto* bar = new QHBoxLayout;
    // [UI-L*] The outline's filter: one toggle per kind of member. Off: those rows leave
    // the tree and those things leave the view. Default: parts only.
    for (auto& k : kKinds) {
        if (std::string(k.key) == "instance") continue;
        auto* b = new QToolButton;
        b->setIcon(kindIcon(k.key));
        b->setCheckable(true);
        b->setAutoRaise(true);
        b->setChecked(shownKinds_.count(k.key) > 0);
        b->setToolTip(QString("<b>%1</b><br>%2<br><i>Click to show or hide them in the outline%3.</i>")
                          .arg(QString(k.label), QString(k.explain),
                               k.geometric ? QString(" (and in the 3D view)") : QString()));
        std::string key = k.key;
        connect(b, &QToolButton::toggled, this, [this, key](bool on) {
            if (on) shownKinds_.insert(key);
            else shownKinds_.erase(key);
            refreshOutline();
        });
        bar->addWidget(b);
    }
    bar->addStretch();
    ol->addLayout(bar);
    outline_ = new QTreeWidget;
    outline_->setHeaderLabels({"Member", "Detail"});
    outline_->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    ol->addWidget(outline_);
    favourites_ = new QListWidget;

    auto* outlineDock = new QDockWidget("Outline");
    outlineDock->setObjectName("outline");
    outlineDock->setWidget(outlineBox);
    addDockWidget(Qt::LeftDockWidgetArea, outlineDock);
    auto* projectDock = new QDockWidget("Project");
    projectDock->setObjectName("project");
    projectDock->setWidget(tree_);
    addDockWidget(Qt::RightDockWidgetArea, projectDock);
    auto* favouritesDock = new QDockWidget("Favourites");
    favouritesDock->setObjectName("favourites");
    favouritesDock->setWidget(favourites_);
    splitDockWidget(projectDock, favouritesDock, Qt::Vertical);
    resizeDocks({projectDock, favouritesDock}, {660, 330}, Qt::Vertical);
    resizeDocks({outlineDock, projectDock}, {340, 300}, Qt::Horizontal);

    // Centre: one tab per opened Component (a 3D view beside the XML).
    tabs_ = new QTabWidget;
    tabs_->setTabsClosable(true);
    tabs_->setDocumentMode(true);
    setCentralWidget(tabs_);

    // Problems panel [UI-P1, UI-P2].
    problems_ = new QTreeWidget;
    problems_->setHeaderLabels({"Severity", "Problem", "Members"});
    problems_->setColumnWidth(0, 80);
    problems_->setColumnWidth(1, 700);
    auto* pd = new QDockWidget("Problems");
    pd->setObjectName("problems");
    pd->setWidget(problems_);
    addDockWidget(Qt::BottomDockWidgetArea, pd);

    // Inspector: DOF and resolved values.
    auto* insp = new QWidget;
    auto* il = new QVBoxLayout(insp);
    dofLabel_ = new QLabel;
    dofLabel_->setWordWrap(true);
    il->addWidget(dofLabel_);
    inspector_ = new QTableWidget(0, 3);
    inspector_->setHorizontalHeaderLabels({"Resolved value", "Value", "Unit"});
    inspector_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    inspector_->verticalHeader()->hide();
    inspector_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    il->addWidget(inspector_);
    auto* id = new QDockWidget("Inspector");
    id->setObjectName("inspector");
    id->setWidget(insp);
    addDockWidget(Qt::BottomDockWidgetArea, id);
    tabifyDockWidget(pd, id);   // Problems and Inspector share the bottom area as tabs
    pd->raise();

    // Motion: named poses and one slider per joint variable. View state only [UI-M4].
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    motion_ = new QWidget;
    scroll->setWidget(motion_);
    auto* md = new QDockWidget("Motion");
    md->setObjectName("motion");
    md->setWidget(scroll);
    // Below the outline, as the favourites are below the project tree.
    splitDockWidget(outlineDock, md, Qt::Vertical);
    resizeDocks({outlineDock, md}, {660, 330}, Qt::Vertical);
    poseTimer_ = new QTimer(this);
    poseTimer_->setSingleShot(true);
    // [UI-R2] While a slider moves, previews follow it (each from the pose on screen; the job
    // queue keeps only the newest). When it rests, the exact pose, solved from home.
    poseTimer_->setInterval(300);
    connect(poseTimer_, &QTimer::timeout, this, [this] {
        if (Tab* t = currentTab()) refreshTab(*t, true);
        publishViewerState();
    });

    monitor_ = new MonitorWindow(session_);
    monitor_->setWindowFlags(Qt::Widget);
    monitor_->hide();

    // Menus and tool bar.
    auto* file = menuBar()->addMenu("&File");
    auto* saveAct = file->addAction("&Save", QKeySequence::Save, this, &MainWindow::save);
    saveAct->setToolTip("Write the current revision to disk");
    file->addAction("&Export mesh (STL, OBJ)...", QKeySequence("Ctrl+E"), this, &MainWindow::exportMesh);
    file->addAction("MCP &Monitor", QKeySequence("Ctrl+M"), this, &MainWindow::showMonitor);
    file->addSeparator();
    file->addAction("&Quit", QKeySequence::Quit, this, &QWidget::close);
    auto* view = menuBar()->addMenu("&View");
    view->addAction("Show &source...", QKeySequence("Ctrl+U"), this, &MainWindow::showSource);
    view->addSeparator();
    auto* fitAct = view->addAction("Fit all", QKeySequence("F"), this, [this] { if (auto* t = currentTab()) t->view->fitAll(); });
    fitAct->setToolTip("Frame the whole Component (F); a row's context menu has Find in 3D view for one item");
    // [UI-V9] Standard views; the one shown is checked (none after orbiting).
    auto* viewGroup = new QActionGroup(this);
    viewGroup->setExclusionPolicy(QActionGroup::ExclusionPolicy::ExclusiveOptional);
    for (auto [name, key, label] : {std::tuple{"iso", "1", "Iso"}, {"front", "2", "Front"}, {"back", "Ctrl+2", "Back"},
                                   {"left", "Ctrl+4", "Left"}, {"right", "4", "Right"}, {"top", "3", "Top"},
                                   {"bottom", "Ctrl+3", "Bottom"}}) {
        QString n = name;
        auto* a = view->addAction(QString(label) + (n == "iso" ? "metric" : ""), QKeySequence(key), this, [this, n] {
            if (auto* t = currentTab()) t->view->setStandardView(n);
        });
        a->setIconText(label);
        a->setToolTip(QString("%1 view (%2)").arg(label, key));
        a->setCheckable(true);
        viewGroup->addAction(a);
        viewActions_[n] = a;
    }
    // [BP-1] EXPERIMENTAL: blueprints, reference drawings behind the Component.
    auto* bpMenu = view->addMenu("&Blueprints (experimental)");
    connect(bpMenu, &QMenu::aboutToShow, this, [this, bpMenu] {
        bpMenu->clear();
        Tab* t = currentTab();
        auto* add = bpMenu->addAction("&Add blueprint image...", this, &MainWindow::addBlueprint);
        add->setEnabled(t != nullptr);
        if (!t) return;
        auto list = script::blueprints(t->component);
        if (!list.empty()) bpMenu->addSeparator();
        for (auto& b : list) {
            std::string id = b.id;
            bpMenu->addAction(QString("Remove %1 (%2, %3)").arg(q(b.id), q(b.view), QFileInfo(q(b.image)).fileName()), this, [this, id] {
                auto all = script::blueprints();
                all.erase(std::remove_if(all.begin(), all.end(), [&](auto& x) { return x.id == id; }), all.end());
                script::setBlueprints(all);
                applyBlueprints();
            });
        }
    });
    view->addSeparator();
    orthoAction_ = view->addAction("&Orthographic", QKeySequence("5"));
    orthoAction_->setCheckable(true);
    orthoAction_->setIconText("Ortho");
    orthoAction_->setToolTip("Orthographic projection instead of perspective (5)");
    connect(orthoAction_, &QAction::toggled, this, [this](bool on) {
        ortho_ = on;
        for (auto& t : tabList_) t->view->setOrtho(on);
    });
    view->addSeparator();
    // [UI-X1] X-ray: view state for every tab.
    auto* xray = xrayAction_ = view->addAction("&X-ray", QKeySequence("X"));
    xray->setCheckable(true);
    xray->setToolTip("X-ray: every body translucent (X)");
    connect(xray, &QAction::toggled, this, [this](bool on) {
        xray_ = on;
        for (auto& t : tabList_) t->view->setXRay(on);
        publishViewerState();
    });
    // [UI-S1, UI-V5] Select or measure; [UI-S2] back and home after entering an instance.
    view->addSeparator();
    auto* modes = new QActionGroup(this);
    selectAction_ = view->addAction("&Select", QKeySequence("S"), this, [this] { setMode(View3D::Mode::Select); });
    measureAction_ = view->addAction("&Measure (ruler)", QKeySequence("M"), this, [this] { setMode(View3D::Mode::Measure); });
    for (auto* a : {selectAction_, measureAction_}) {
        a->setCheckable(true);
        modes->addAction(a);
    }
    selectAction_->setChecked(true);
    // [UI-SH1] Screenshot: the current view freezes into a picture to draw on and copy.
    screenshotAction_ = view->addAction("Screens&hot", QKeySequence("P"), this, [this](bool on) {
        Tab* t = currentTab();
        if (!t) {
            screenshotAction_->setChecked(false);
            return;
        }
        if (on) {
            t->view->startScreenshot();
            t->view->setFocus();
        } else {
            t->view->endScreenshot();
        }
    });
    screenshotAction_->setCheckable(true);
    screenshotAction_->setToolTip("Screenshot (P): freeze the view, draw on it, Ctrl+C or Return copies it; Esc leaves");
    selectAction_->setToolTip("Select mode: a click selects in the outline, a double click enters an instance (S)");
    measureAction_->setToolTip("Measure mode: click two things for the distance between them (M). "
                               "Shift+click on the same spot picks the next thing under it; Ctrl+click picks the axes to measure along");
    backAction_ = view->addAction(style()->standardIcon(QStyle::SP_ArrowBack), "&Back", QKeySequence("Alt+Left"), this, &MainWindow::goBack);
    backAction_->setToolTip("Back out of the entered instance (Alt+Left)");
    homeAction_ = view->addAction(style()->standardIcon(QStyle::SP_DirHomeIcon), "&Home (top level)", QKeySequence("Alt+Home"), this, &MainWindow::goHome);
    homeAction_->setToolTip("Back to the whole Component (Alt+Home)");
    backAction_->setIconText(QString::fromUtf8("\u25C0 Back"));
    homeAction_->setIconText(QString::fromUtf8("\u2302 Home"));
    auto* help = menuBar()->addMenu("&Help");
    help->addAction("&Documentation", QKeySequence::HelpContents, this, [this] {
        if (!help_) help_ = new HelpWindow(this);
        help_->show();
        help_->raise();
        help_->activateWindow();
    });
    help->addSeparator();
    help->addAction("&About RobotCAD", this, [this] {
        QMessageBox::about(this, "About RobotCAD",
                           QString("<h3>RobotCAD %1</h3><p>Parametric CAD for robots, designed by an AI model through MCP "
                                   "and inspected here.</p><p>MCP server: <tt>%2</tt><br>Built with Qt %3 and Open CASCADE.</p>")
                               .arg(QApplication::applicationVersion().isEmpty() ? "0.1.0" : QApplication::applicationVersion(),
                                    server_ ? server_->url() : QString("not running"), QT_VERSION_STR));
    });
    help->addAction("About &Qt", qApp, &QApplication::aboutQt);
    auto* tb = addToolBar("Main");
    tb->setObjectName("main_toolbar");
    tb->addAction(saveAct);
    // [UI-V9] The view's state as buttons: mode, X-ray, projection, standard views.
    auto* vb = addToolBar("View");
    vb->setObjectName("view_toolbar");
    vb->setToolButtonStyle(Qt::ToolButtonTextOnly);
    vb->addAction(selectAction_);
    vb->addAction(measureAction_);
    vb->addAction(screenshotAction_);
    selectAction_->setIconText("Select");
    measureAction_->setIconText("Measure");
    xrayAction_->setIconText("X-ray");
    vb->addSeparator();
    vb->addAction(backAction_);
    vb->addAction(homeAction_);
    vb->addSeparator();
    vb->addAction(xrayAction_);
    vb->addAction(orthoAction_);
    vb->addSeparator();
    vb->addAction(fitAct);
    vb->addWidget(new QLabel(" View: "));
    for (const char* n : {"iso", "front", "back", "left", "right", "top", "bottom"}) vb->addAction(viewActions_[n]);
    backAction_->setEnabled(false);
    homeAction_->setEnabled(false);

    statusMcp_ = new QLabel;
    statusRevision_ = new QLabel;
    statusSaved_ = new QLabel;
    statusBusy_ = new QLabel;
    statusBar()->addPermanentWidget(statusBusy_);
    statusBar()->addPermanentWidget(statusSaved_);
    statusBar()->addPermanentWidget(statusRevision_);
    statusBar()->addPermanentWidget(statusMcp_);

    connect(session_, &script::Session::revisionChanged, this, &MainWindow::onRevisionChanged, Qt::QueuedConnection);
    // [Q-8] The model shows the user a pose: open the Component, set the pose, with its note.
    connect(session_, &script::Session::showRequested, this,
            [this](QString comp, QString pose, QVariantMap values, QString note) {
                openComponent(comp);
                Tab* t = currentTab();
                if (!t) return;
                t->pose.clear();
                for (auto it = values.begin(); it != values.end(); ++it) t->pose[it.key().toStdString()] = it.value().toDouble();
                t->poseName = pose.toStdString();
                t->poseNote = note.toStdString();
                t->poseFromMcp = true;
                refreshTab(*t, true);
                refreshMotion();
                publishViewerState();
                if (auto* d = findChild<QDockWidget*>("motion")) d->raise();
            },
            Qt::QueuedConnection);
    script::showHandlerFlag() = true;
    connect(tabs_, &QTabWidget::currentChanged, this, &MainWindow::onTabChanged);
    connect(tabs_, &QTabWidget::tabCloseRequested, this, [this](int i) {
        QWidget* page = tabs_->widget(i);
        tabs_->removeTab(i);
        if (page == monitor_) {   // closed, not destroyed: File > MCP Monitor opens it again
            monitor_->hide();
            return;
        }
        tabList_.erase(std::remove_if(tabList_.begin(), tabList_.end(), [page](auto& t) { return t->page == page; }),
                       tabList_.end());
        for (auto it = materialTabs_.begin(); it != materialTabs_.end(); ++it)
            if (it->second == page) { materialTabs_.erase(it); break; }
        page->deleteLater();
    });
    // Every element opens in a tab: a Component in a 3D view, a material in its panel [UI-MAT1].
    connect(tree_, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* it) {
        openElement(it->data(0, Qt::UserRole).toString(), it->data(0, Qt::UserRole + 1).toString());
    });
    connect(tree_, &QWidget::customContextMenuRequested, this, [this](const QPoint& p) {
        auto* it = tree_->itemAt(p);
        if (!it) return;
        const QString kind = it->data(0, Qt::UserRole + 1).toString(), qn = it->data(0, Qt::UserRole).toString();
        QMenu m;
        if (kind == "component" || kind == "material") {
            m.addAction("Open", this, [this, qn, kind] { openElement(qn, kind); });
            m.addAction("Add to favourites", this, [this, qn, kind] { addFavourite(qn, kind); });
        }
        // [PRJ-9] Folders: run as an edit from the UI (a revision, in the monitor, undoable) [UI-X5].
        const QString parent = kind == "folder" ? qn : QString();
        if (!m.isEmpty()) m.addSeparator();
        m.addAction(style()->standardIcon(QStyle::SP_FileDialogNewFolder),
                    parent.isEmpty() ? "New folder..." : "New folder in " + parent + "...", this, [this, parent] {
            bool ok = false;
            QString name = QInputDialog::getText(this, "New folder", "Folder name (letters, digits, _):", QLineEdit::Normal, "", &ok);
            if (!ok || name.trimmed().isEmpty()) return;
            QString full = parent.isEmpty() ? name.trimmed() : parent + "::" + name.trimmed();
            runUiEdit("create_folder(" + jsString(full) + ");", "New folder");
        });
        if (kind == "folder") {
            m.addAction("Rename folder...", this, [this, qn] {
                bool ok = false;
                QString name = QInputDialog::getText(this, "Rename folder",
                                                     "New full name (elements inside are renamed and every reference rewritten):",
                                                     QLineEdit::Normal, qn, &ok);
                if (!ok || name.trimmed().isEmpty() || name.trimmed() == qn) return;
                runUiEdit("return rename_folder(" + jsString(qn) + ", " + jsString(name.trimmed()) + ").renamed;", "Rename folder");
            });
            bool empty = it->childCount() == 0;
            QAction* rm = m.addAction(empty ? "Remove folder" : "Remove folder (only when empty)", this, [this, qn] {
                runUiEdit("remove_folder(" + jsString(qn) + ");", "Remove folder");
            });
            rm->setEnabled(empty);
        }
        m.exec(tree_->viewport()->mapToGlobal(p));
    });
    // [UI-S1] Clicking a row selects what it stands for in the view.
    connect(outline_, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* it) {
        Tab* t = currentTab();
        if (!t) return;
        std::string id = it->data(0, Qt::UserRole).toString().toStdString();
        t->view->setSelected(id == "root" ? "" : id);
    });
    connect(outline_, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* it) {
        Tab* t = currentTab();
        QString id = it->data(0, Qt::UserRole).toString();
        if (!t || it->data(0, Qt::UserRole + 1).toString() != "instance") return;
        if (id == "root") return goHome();
        t->contextStack.push_back(id.mid(9).toStdString());   // "instance:a/b" -> "a/b"
        applyContext(*t);
    });
    // [UI-L4] A favourite's menu: open it, or take it off the list.
    favourites_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(favourites_, &QWidget::customContextMenuRequested, this, [this](const QPoint& p) {
        QListWidgetItem* it = favourites_->itemAt(p);
        if (!it) return;
        const QString qn = it->data(Qt::UserRole).toString(), kind = it->data(Qt::UserRole + 1).toString();
        QMenu m;
        m.addAction("Open", this, [this, qn, kind] { openElement(qn, kind); });
        m.addAction("Remove from favourites", this, [this, it] { delete favourites_->takeItem(favourites_->row(it)); });
        m.exec(favourites_->viewport()->mapToGlobal(p));
    });
    connect(favourites_, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* it) {
        openElement(it->data(Qt::UserRole).toString(), it->data(Qt::UserRole + 1).toString());
    });
    connect(outline_, &QTreeWidget::itemChanged, this, &MainWindow::onOutlineChanged);
    outline_->setContextMenuPolicy(Qt::CustomContextMenu);
    // Hovering a row highlights what it stands for in the 3D view, as hovering in the view does.
    outline_->setMouseTracking(true);
    outline_->viewport()->installEventFilter(this);
    connect(outline_, &QTreeWidget::itemEntered, this, [this](QTreeWidgetItem* it) {
        Tab* t = currentTab();
        if (!t) return;
        std::set<std::string> ids;
        std::function<void(QTreeWidgetItem*)> collect = [&](QTreeWidgetItem* x) {
            std::string id = x->data(0, Qt::UserRole).toString().toStdString();
            if (!id.empty() && id != "root") ids.insert(id);
            for (int i = 0; i < x->childCount(); ++i) collect(x->child(i));   // a sketch: its entities
        };
        if (it->data(0, Qt::UserRole).toString() != "root") collect(it);
        t->view->setHighlighted(ids);
    });
    connect(outline_, &QTreeWidget::customContextMenuRequested, this, &MainWindow::onOutlineMenu);
    // Expanded rows are remembered per tab, like check states.
    auto rememberExpansion = [this](QTreeWidgetItem* it, bool open) {
        Tab* t = currentTab();
        if (!t || updatingOutline_) return;
        std::string id = it->data(0, Qt::UserRole).toString().toStdString();
        if (id.empty()) id = it->text(0).toStdString();
        if (open) t->expanded.insert(id);
        else t->expanded.erase(id);
    };
    connect(outline_, &QTreeWidget::itemExpanded, this, [rememberExpansion](QTreeWidgetItem* it) { rememberExpansion(it, true); });
    connect(outline_, &QTreeWidget::itemCollapsed, this, [rememberExpansion](QTreeWidgetItem* it) { rememberExpansion(it, false); });
    connect(problems_, &QTreeWidget::itemClicked, this, &MainWindow::onProblemClicked);

    refreshTree();
    refreshStatus();
    auto proj = session_->revisions().current().project;
    if (proj->component("Main")) openComponent("Main");
    else if (!proj->components.empty()) openComponent(q(proj->components.begin()->first));
}

MainWindow::Tab* MainWindow::currentTab() {
    QWidget* page = tabs_->currentWidget();
    for (auto& t : tabList_)
        if (t->page == page) return t.get();
    return nullptr;
}

std::shared_ptr<const Project> MainWindow::projectFor(const Tab& t) const {
    return session_->revisions().current().project;
}

void MainWindow::openComponent(const QString& qn) {
    for (auto& t : tabList_)
        if (q(t->component) == qn) {
            tabs_->setCurrentWidget(t->page);
            return;
        }
    auto tab = std::make_unique<Tab>();
    tab->component = qn.toStdString();
    tab->view = new View3D;
    tab->view->setXRay(xray_);
    tab->page = tab->view;
    connect(tab->view, &View3D::hovered, this, [this](const QString& t) {
        statusBar()->showMessage(t.section('\n', 0, 0));
    });
    tab->view->setMode(mode_);
    tab->view->setOrtho(ortho_);
    tab->view->setBlueprints(script::blueprints(tab->component));
    connect(tab->view, &View3D::viewChanged, this, &MainWindow::refreshViewButtons);
    connect(tab->view, &View3D::screenshotEnded, this, [this] {
        if (screenshotAction_) screenshotAction_->setChecked(false);
    });
    connect(tab->view, &View3D::screenshotCopied, this, [this] {
        statusBar()->showMessage("Screenshot copied to the clipboard", 4000);
    });
    connect(tab->view, &View3D::selected, this, [this](const QString& id) { selectInOutline(id.toStdString()); });
    connect(tab->view, &View3D::enterRequested, this, &MainWindow::enterInstance);
    connect(tab->view, &View3D::measured, this, [this](const QString& t) {
        if (!t.isEmpty()) statusBar()->showMessage(t.section('\n', 0, 0));
    });
    QString title = qn;
    Tab* raw = tab.get();
    tabList_.push_back(std::move(tab));
    tabs_->addTab(raw->page, title);
    tabs_->setCurrentWidget(raw->page);
    refreshTab(*raw, false);
    onTabChanged();
}

void MainWindow::openElement(const QString& qn, const QString& kind) {
    if (kind == "component") openComponent(qn);
    else if (kind == "material") openMaterial(qn);
}

// [UI-MAT1] A material in a tab of its own: properties, where it is used, a preview.
void MainWindow::openMaterial(const QString& qn) {
    auto found = materialTabs_.find(qn.toStdString());
    if (found != materialTabs_.end()) {
        tabs_->setCurrentWidget(found->second);
        return;
    }
    auto* panel = new MaterialPanel;
    panel->showMaterial(session_->revisions().current().project, qn.toStdString());
    materialTabs_[qn.toStdString()] = panel;
    auto project = session_->revisions().current().project;
    const Material* m = project->material(qn.toStdString());
    tabs_->addTab(panel, m ? icons::material(QColor(q(m->colour))) : QIcon(), qn);
    tabs_->setCurrentWidget(panel);
}

// [UI-L4] A favourite shows the element's icon and short name; the full name is the tooltip.
void MainWindow::addFavourite(const QString& qn, const QString& kind) {
    for (int i = 0; i < favourites_->count(); ++i)
        if (favourites_->item(i)->data(Qt::UserRole).toString() == qn) return;
    auto* it = new QListWidgetItem;
    it->setData(Qt::UserRole, qn);
    it->setData(Qt::UserRole + 1, kind);
    favourites_->addItem(it);
    refreshFavourites();
}

void MainWindow::refreshFavourites() {
    auto project = session_->revisions().current().project;
    for (int i = favourites_->count() - 1; i >= 0; --i) {
        QListWidgetItem* it = favourites_->item(i);
        const std::string qn = it->data(Qt::UserRole).toString().toStdString();
        if (const Component* c = project->component(qn)) {
            it->setIcon(icons::component(c->isTemplate()));
            it->setText(q(signature(leafOf(qn), *c, false)));
            it->setToolTip(q(signature(qn, *c, true) + (c->doc.empty() ? "" : "\n" + c->doc)));
        } else if (const Material* m = project->material(qn)) {
            it->setIcon(icons::material(QColor(q(m->colour))));
            it->setText(q(leafOf(qn)));
            it->setToolTip(q(qn + " (material)" + (m->doc.empty() ? "" : "\n" + m->doc)));
        } else {
            delete favourites_->takeItem(i);   // deleted or renamed
        }
    }
}

// A JavaScript string literal.
QString MainWindow::jsString(const QString& s) {
    QString o = "\"";
    for (QChar c : s) {
        if (c == '"' || c == '\\') o += '\\';
        o += c;
    }
    return o + "\"";
}

// [UI-X5] A project change made from the UI (folders): an edit like any other, labelled "ui".
void MainWindow::runUiEdit(const QString& script, const QString& what) {
    auto* watcher = new QFutureWatcher<script::ToolReply>(this);
    connect(watcher, &QFutureWatcher<script::ToolReply>::finished, this, [this, watcher, what] {
        auto r = watcher->result();
        watcher->deleteLater();
        if (r.isError) QMessageBox::warning(this, what, q(r.text));
        else statusBar()->showMessage(what + ": done", 5000);
    });
    watcher->setFuture(session_->submit("edit", QJsonObject{{"script", script}}, "ui"));
}

void MainWindow::setBusy(bool on) {
    busy_ += on ? 1 : -1;
    if (busy_ < 0) busy_ = 0;
    statusBusy_->setText(busy_ ? "<i>updating...</i>" : "");
}

void MainWindow::refreshTab(Tab& t, bool keepCamera, bool preview) {
    // [UI-R1] Built on a pool thread from an immutable revision; applied here when done.
    if (!keepCamera) t.fitPending = true;
    if (!t.sceneJob) {
        Tab* tp = &t;
        t.sceneJob = std::make_unique<LatestJob<Tab::SceneResult>>(
            this,
            [this, tp](Tab::SceneResult r) {
                const bool keep = !tp->fitPending;
                tp->fitPending = false;
                tp->view->setScene(std::move(r.scene), keep);
                if (currentTab() == tp) applyVisibility();
                tp->shownProject = r.project;
                tp->shownSolved = r.solved;
                if (r.exact && !r.pose.empty() && !r.solved.empty()) {
                    if (tp->exactProject != r.project) {
                        tp->exactPoses.clear();
                        tp->exactProject = r.project;
                    }
                    if (tp->exactPoses.size() > 64) tp->exactPoses.clear();
                    tp->exactPoses[r.pose] = r.solved;
                }
                bool changed = !(r.problems.empty() && tp->sceneProblems.empty());
                tp->sceneProblems = std::move(r.problems);
                if (changed && currentTab() == tp) refreshProblems();
            },
            [this](bool on) { setBusy(on); });
    }
    auto project = projectFor(t);
    std::string comp = t.component;
    auto pose = t.pose;
    // [UI-R2] Where to move from: an exact pose already solved here (a no-op move), else for a
    // drag preview the solution on screen, else home. The exact result is what scripts compute.
    std::vector<double> start;
    bool exact = !preview;
    if (t.exactProject == project)
        if (auto it = t.exactPoses.find(pose); it != t.exactPoses.end()) { start = it->second; exact = true; }
    if (start.empty() && preview && t.shownProject == project) start = t.shownSolved;
    t.sceneJob->request([project, comp, pose, start, exact]() {
        Tab::SceneResult r;
        r.project = project;
        r.pose = pose;
        r.exact = exact;
        if (project->component(comp))
            r.scene = buildScene(*project, comp, r.problems, &pose, start.empty() ? nullptr : &start, &r.solved);
        return r;
    });
}

void MainWindow::onRevisionChanged() {
    refreshTree();
    // A tab whose Component no longer exists (deleted or renamed) closes, and the status bar says so.
    {
        auto project = session_->revisions().current().project;
        QStringList closed;
        for (size_t i = 0; i < tabList_.size();) {
            Tab* t = tabList_[i].get();
            if (project->component(t->component)) { ++i; continue; }
            closed << q(t->component);
            QWidget* page = t->page;
            tabs_->removeTab(tabs_->indexOf(page));
            tabList_.erase(tabList_.begin() + long(i));
            page->deleteLater();
        }
        for (auto it = materialTabs_.begin(); it != materialTabs_.end();) {
            if (project->material(it->first)) {
                it->second->showMaterial(project, it->first);
                ++it;
                continue;
            }
            closed << q(it->first);
            tabs_->removeTab(tabs_->indexOf(it->second));
            it->second->deleteLater();
            it = materialTabs_.erase(it);
        }
        if (!closed.isEmpty())
            statusBar()->showMessage("Closed " + closed.join(", ") + ": no longer in the project (deleted or renamed)", 8000);
        refreshFavourites();
    }
    for (auto& t : tabList_) {   // a pose that no longer resolves falls back to home
        auto project = projectFor(*t);
        if (!t->poseName.empty() && project->component(t->component) &&
            !eval::poseExists(*project, *project->component(t->component), t->poseName)) {
            t->pose.clear();
            t->poseName.clear();
        }
    }
    for (auto& t : tabList_)
        refreshTab(*t, true);
    onTabChanged();
    refreshStatus();
}

void MainWindow::onTabChanged() {
    for (auto& t : tabList_)   // [UI-SH1] navigating away ends a screenshot
        if (t.get() != currentTab()) t->view->endScreenshot();
    if (Tab* t = currentTab()) applyContext(*t);
    else {
        backAction_->setEnabled(false);
        homeAction_->setEnabled(false);
    }
    refreshViewButtons();
    refreshOutline();
    refreshProblems();
    refreshInspector();
    refreshSource();
    refreshMotion();
    publishViewerState();
}

void MainWindow::publishViewerState() {
    script::ViewerState s;
    if (Tab* t = currentTab()) {
        s.component = t->component;
        s.pose = t->poseName;
        s.jointValues = t->pose;
    }
    s.xray = xray_;
    script::setViewerState(s);
}

// [UI-M2, UI-M3] Pose buttons and joint sliders for the Component in the current tab.
void MainWindow::refreshMotion() {
    if (auto* old = motion_->layout()) {
        while (auto* item = old->takeAt(0)) {
            if (auto* w = item->widget()) w->deleteLater();
            delete item;
        }
        delete old;
    }
    auto* form = new QFormLayout(motion_);
    Tab* t = currentTab();
    if (!t) return;
    auto project = projectFor(*t);
    const Component* c = project->component(t->component);
    if (!c) return;
    auto joints = eval::allJoints(*project, *c);
    if (joints.empty()) {
        form->addRow(new QLabel("No joints: nothing moves."));
        return;
    }
    std::vector<Problem> ignored;
    auto home = eval::poseValues(*project, *c, "home", ignored);
    auto current = home;
    for (auto& [k, v] : t->pose) current[k] = v;
    // [Q-8] What the model asked the user to look at.
    // Checked here from the values shown, not taken from the request.
    bool outside = false;
    for (auto& j : joints) {
        auto it = current.find(j.path());
        if (it == current.end()) continue;
        if (j.bounded && (it->second < j.lo - 1e-9 || it->second > j.hi + 1e-9)) outside = true;
        if (auto o = eval::outerJointName(*project, *c, j.path()); o && o->second.bounded) {
            const double v = (it->second - o->second.offset) / o->second.scale;   // in the exposed terms
            if (v < o->second.lo - 1e-9 || v > o->second.hi + 1e-9) outside = true;
        }
    }
    if (t->poseFromMcp || outside) {
        std::string text = t->poseFromMcp ? "Pose set via MCP" : "";
        if (t->poseFromMcp && !t->poseNote.empty()) text += ": " + t->poseNote;
        if (outside) text += std::string(text.empty() ? "" : " ") + "(outside the joint ranges)";
        auto* note = new QLabel(q(text));
        note->setWordWrap(true);
        note->setStyleSheet(outside ? "color: #B00020; font-weight: bold;" : "font-weight: bold;");
        form->addRow(note);
    }
    // [UI-M2] One pose chooser: home first, then the named poses; shows the pose last applied.
    std::vector<std::string> names{"home"};   // then own poses, then the instances' ("head.look_left_up")
    for (auto& n : eval::reachablePoses(*project, *c))
        if (n != "home") names.push_back(n);
    auto* chooser = new QToolButton;
    chooser->setPopupMode(QToolButton::InstantPopup);
    chooser->setToolButtonStyle(Qt::ToolButtonTextOnly);
    chooser->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    const bool atHome = t->pose.empty() && t->poseName.empty();
    const std::string shown = atHome ? "home" : t->poseName;
    chooser->setText(shown.empty() ? "(custom)" : q(shown));
    chooser->setToolTip("Show the Component at one of its poses (view only; nothing is saved). An instance's pose "
                        "(instance.pose) moves that instance only.");
    auto* menu = new QMenu(chooser);
    menu->setToolTipsVisible(true);
    for (auto& n : names) {
        QAction* act = menu->addAction(q(n));
        if (auto* p = c->pose(n)) act->setToolTip(q(p->doc));
        connect(act, &QAction::triggered, this, [this, n] {
            Tab* t = currentTab();
            if (!t) return;
            auto project = projectFor(*t);
            const Component* c = project->component(t->component);
            if (!c) return;
            std::vector<Problem> problems;
            auto values = eval::poseValues(*project, *c, n, problems);
            const auto dot = n.find('.');
            if (dot == std::string::npos) {
                t->pose = values;
                t->poseName = n;
            } else {
                // An instance's pose moves that instance only; the rest stays where it is.
                const std::string inst = n.substr(0, dot);
                std::vector<Problem> ignored;
                auto current = eval::poseValues(*project, *c, "home", ignored);
                for (auto& [k, v] : t->pose) current[k] = v;
                for (auto& [k, v] : values)
                    if (k.rfind(inst + "/", 0) == 0 || k.rfind(inst + ".", 0) == 0) current[k] = v;
                // Named only when the result is exactly that pose (everything else at home).
                bool exact = true;
                for (auto& [k, v] : values) exact &= std::fabs(current[k] - v) < 1e-9;
                t->pose = current;
                t->poseName = exact ? n : std::string();
            }
            t->poseFromMcp = false;
            refreshTab(*t, true);
            // Rebuilt after the menu has closed: the chooser owns this action.
            QTimer::singleShot(0, this, [this] { refreshMotion(); });
            publishViewerState();
        });
    }
    chooser->setMenu(menu);
    form->addRow(new QLabel("Pose"), chooser);
    // Exposed names where there are any.
    std::map<std::string, std::string> alias;   // own exposures, or a child's ("head.pan")
    for (auto& j : joints)
        if (auto o = eval::outerJointName(*project, *c, j.path())) alias[j.path()] = o->first;
    for (auto& inner : joints) {
        const std::string path = inner.path();
        // Shown in the exposed terms where the joint is exposed (remap and narrowed range).
        eval::JointRef j = inner;
        if (alias.count(path))
            if (auto r = eval::resolveJoint(*project, *c, alias[path], false, nullptr)) j = *r;
        const double scale = j.scale, offset = j.offset;
        auto outerOf = [scale, offset](double v) { return (v - offset) / scale; };
        double lo = j.bounded ? j.lo : (j.angle ? -M_PI : -100.0), hi = j.bounded ? j.hi : (j.angle ? M_PI : 100.0);
        const double f = j.angle ? 180.0 / M_PI : 1.0;   // shown in degrees or mm, tenths on the slider
        auto* s = new QSlider(Qt::Horizontal);
        s->setRange(int(std::lround(lo * f * 10)), int(std::lround(hi * f * 10)));
        s->setValue(int(std::lround(outerOf(current[path]) * f * 10)));
        auto* value = new QLabel(QString::number(outerOf(current[path]) * f, 'f', 1) + (j.angle ? " deg" : " mm"));
        value->setMinimumWidth(70);
        s->setMinimumWidth(120);   // a narrow panel must not squeeze the slider into a dot
        auto* row = new QWidget;
        auto* rl = new QHBoxLayout(row);
        rl->setContentsMargins(0, 0, 0, 0);
        rl->addWidget(s, 1);
        rl->addWidget(value);
        std::string label = alias.count(path) ? alias[path] + " (" + path + ")" : path;
        auto* name = new QLabel(q(label));
        name->setWordWrap(true);
        if (j.joint) name->setToolTip(q(j.joint->doc));
        form->addRow(name, row);
        connect(s, &QSlider::valueChanged, this, [this, path, f, value, scale, offset, chooser, angle = j.angle](int v) {
            Tab* t = currentTab();
            if (!t) return;
            t->pose[path] = scale * (v / 10.0 / f) + offset;
            t->poseName.clear();
            t->poseFromMcp = false;
            chooser->setText("(custom)");
            value->setText(QString::number(v / 10.0, 'f', 1) + (angle ? " deg" : " mm"));
            refreshTab(*t, true, true);
            poseTimer_->start();
        });
    }
}

void MainWindow::showSource() {
    if (!sourceWindow_) {
        sourceWindow_ = new QWidget(this, Qt::Window);
        sourceWindow_->resize(720, 640);
        auto* l = new QVBoxLayout(sourceWindow_);
        l->setContentsMargins(0, 0, 0, 0);
        source_ = new QPlainTextEdit;
        source_->setReadOnly(true);   // the UI does not edit the design [PRI-1]
        source_->setFont(QFont("monospace"));
        source_->setLineWrapMode(QPlainTextEdit::NoWrap);
        l->addWidget(source_);
    }
    refreshSource();
    sourceWindow_->show();
    sourceWindow_->raise();
    sourceWindow_->activateWindow();
}

void MainWindow::refreshSource() {
    if (!source_) return;
    Tab* t = currentTab();
    if (!t) {
        sourceWindow_->setWindowTitle("RobotCAD - Source");
        source_->clear();
        return;
    }
    auto project = projectFor(*t);
    QString title = q(t->component);
    sourceWindow_->setWindowTitle("RobotCAD - Source of " + title);
    const Component* c = project->component(t->component);
    int scroll = source_->verticalScrollBar()->value();
    source_->setPlainText(c ? q(io::componentToXml(*c)) : "This Component does not exist in this revision.");
    source_->verticalScrollBar()->setValue(scroll);
}

void MainWindow::refreshTree() {
    auto project = session_->revisions().current().project;
    tree_->clear();
    std::map<QString, QTreeWidgetItem*> folders;
    std::function<QTreeWidgetItem*(const QString&)> folderItem = [&](const QString& path) -> QTreeWidgetItem* {
        if (path.isEmpty()) return nullptr;
        if (folders.count(path)) return folders[path];
        int k = path.lastIndexOf("::");
        QTreeWidgetItem* parent = folderItem(k < 0 ? QString() : path.left(k));
        auto* it = new QTreeWidgetItem({k < 0 ? path : path.mid(k + 2)});
        it->setIcon(0, style()->standardIcon(QStyle::SP_DirIcon));
        it->setData(0, Qt::UserRole, path);
        it->setData(0, Qt::UserRole + 1, "folder");
        it->setToolTip(0, "Folder " + path);
        if (parent) parent->addChild(it);
        else tree_->addTopLevelItem(it);
        folders[path] = it;
        return it;
    };
    for (auto& f : project->folders) folderItem(q(f));   // [PRJ-9] empty folders too
    auto add = [&](const std::string& qn, QTreeWidgetItem* it) {
        QTreeWidgetItem* parent = folderItem(q(folderOf(qn)));
        if (parent) parent->addChild(it);
        else tree_->addTopLevelItem(it);
    };
    for (auto& [qn, c] : project->components) {
        auto* it = new QTreeWidgetItem({q(signature(leafOf(qn), *c, false))});
        // Template Components look different from non-template ones and list their parameters [UI-L1, US-23].
        it->setIcon(0, icons::component(c->isTemplate()));
        it->setToolTip(0, q(signature(qn, *c, true) + (c->isTemplate() ? "\nA template Component: each instance gives its parameters." : "\nA Component.") + "\n" + c->doc));
        it->setData(0, Qt::UserRole, q(qn));
        it->setData(0, Qt::UserRole + 1, "component");
        add(qn, it);
    }
    for (auto& [qn, m] : project->materials) {
        auto* it = new QTreeWidgetItem({q(leafOf(qn))});
        it->setIcon(0, icons::material(QColor(q(m->colour))));
        it->setToolTip(0, q(qn + " (material " + m->colour + ")\n" + m->doc));
        it->setData(0, Qt::UserRole, q(qn));
        it->setData(0, Qt::UserRole + 1, "material");
        add(qn, it);
    }
    for (auto& f : project->unknownFiles) {
        auto* it = new QTreeWidgetItem({q(f)});
        it->setIcon(0, icons::unknownFile());
        it->setToolTip(0, "A file the program does not know. It belongs to the project directory and is kept.");
        tree_->addTopLevelItem(it);
    }
    tree_->expandAll();
}


QIcon MainWindow::kindIcon(const std::string& kind) { return icons::kind(kind); }

void MainWindow::refreshOutline() {
    updatingOutline_ = true;
    outline_->clear();
    Tab* t = currentTab();
    if (!t) { updatingOutline_ = false; return; }
    auto project = projectFor(*t);
    const Component* c = project->component(t->component);
    if (!c) { updatingOutline_ = false; return; }
    const auto& rv = project->resolvedFor(t->component);
    auto shown = [&](const std::string& kind) { return kind == "instance" || shownKinds_.count(kind) > 0; };

    // One row. Checkable rows remember their state per tab; new rows get the default:
    // everything at the top level, only material (and instances) below it.
    auto item = [&](QTreeWidgetItem* parent, const std::string& kind, const std::string& name, const QString& detail,
                    const std::string& doc, const std::string& id, bool topLevel) {
        auto* it = new QTreeWidgetItem({q(name), detail});
        it->setIcon(0, kindIcon(kind));
        it->setToolTip(0, q(name + (doc.empty() ? "" : "\n" + doc)));
        it->setToolTip(1, detail);   // the Detail column is often cut: hovering shows all of it
        it->setData(0, Qt::UserRole + 1, q(kind));
        if (!id.empty()) it->setData(0, Qt::UserRole, q(id));   // also for hover highlighting
        if (!id.empty() && kind != "instance") {
            it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
            auto st = t->checks.find(id);
            bool on = st != t->checks.end() ? st->second : (topLevel || kind == "material" || kind == "instance");
            it->setCheckState(0, on ? Qt::Checked : Qt::Unchecked);
        } else {
            it->setFlags(it->flags() & ~Qt::ItemIsUserCheckable);
        }
        parent->addChild(it);
        if (t->expanded.count(id.empty() ? q(name).toStdString() : id)) it->setExpanded(true);
        return it;
    };
    auto constraintText = [](const Constraint& k) {
        std::string refs;
        for (auto& r : k.refs) refs += (refs.empty() ? "" : ", ") + r;
        return q(k.type + (refs.empty() ? "" : "(" + refs + ")") + (k.value.empty() ? "" : " " + k.value));
    };

    // Everything a Component is made of, sorted by kind; instances recursively.
    std::function<void(QTreeWidgetItem*, const Component&, const std::string&, const Component*, int)> addMembers =
        [&](QTreeWidgetItem* parent, const Component& comp, const std::string& path, const Component* owner, int depth) {
            const bool top = path.empty();
            const std::string pre = top ? "" : "instance:" + path + "/";
            const ResolvedValues& values = project->resolvedFor(comp.qualifiedName);
            auto exposed = [&](const std::string& kind, const std::string& n) {
                std::string s;
                for (auto& e : comp.exposures)
                    if (e.kind == kind && e.member == n) s += (s.empty() ? "  exposed as " : ", ") + e.as;
                return q(s);
            };
            // [UI-L2] A template's parameters come first, in bold, whatever the filter: they are what an
            // instance chooses.
            if (top)
                for (auto& p2 : comp.parameters) {
                    std::string what = p2.type == "number" ? "default " + p2.defaultText + (p2.unit.empty() ? "" : " (" + p2.unit + ")")
                                                           : p2.type + ", default " + p2.defaultText;
                    auto* pi = item(parent, "parameter", p2.name, q(what), p2.doc, "", top);
                    QFont bf = pi->font(0);
                    bf.setBold(true);
                    pi->setFont(0, bf);
                }
            for (auto& in : comp.instances) {
                std::string ipath = top ? in.name : path + "/" + in.name;
                const Component* cc = project->component(in.component);
                QString detail = q(instanceCall(in, cc)) + (in.reference ? " (reference)" : "");
                auto* it = item(parent, "instance", in.name, detail, in.doc, "instance:" + ipath, top);
                it->setIcon(0, icons::instance(cc && cc->isTemplate(), false));
                if (cc && depth < 8) addMembers(it, *cc, ipath, &comp, depth + 1);
            }
            for (const char* kind : {"material", "construction"}) {
                if (!shown(kind)) continue;
                for (auto& l : comp.layers) {
                    if ((l.kind == "material") != (std::string(kind) == "material")) continue;
                    // A child layer the parent merges into its own: its bodies are drawn there.
                    std::string into;
                    if (owner && !top) {
                        std::string inst = path.substr(path.rfind('/') == std::string::npos ? 0 : path.rfind('/') + 1);
                        for (auto& pl : owner->layers)
                            for (auto& m : pl.merge)
                                for (auto& e : comp.exposures)
                                    if (e.kind == "layer" && e.member == l.name && m == inst + "." + e.as) into = pl.name;
                    }
                    std::string merge;
                    for (auto& m : l.merge) merge += (merge.empty() ? "  merges " : ", ") + m;
                    QString detail = q((l.kind == "material" ? l.material : l.role) + merge) + exposed("layer", l.name);
                    if (!into.empty()) detail += q("  (merged into the parent's layer " + into + ")");
                    std::string id = into.empty() ? (top ? "layer:" + l.name : pre + l.name) : "";
                    item(parent, kind, l.name, detail, l.doc, id, top);
                }
            }
            if (shown("anchor")) {
                item(parent, "anchor", "origin", "frame", "The Component's own frame", pre + "anchor:origin", top);
                for (auto& a : comp.anchors)
                    if (a.type != "faces" && a.type != "edges")
                        item(parent, "anchor", a.name, q(a.type + ": " + a.definition) + exposed("anchor", a.name), a.doc,
                             pre + "anchor:" + a.name, top);
            }
            if (shown("sketch"))
                for (auto& s : comp.sketches) {
                    auto* si = item(parent, "sketch", s.name, q("on " + s.plane), s.doc, pre + "sketch:" + s.name, top);
                    for (auto& e : s.entities)
                        item(si, "sketch", e.name, QString(entityKindName(e.kind)) + (e.construction ? " (construction)" : ""),
                             e.doc, pre + "entity:" + s.name + "." + e.name, top);
                    if (shown("constraint"))
                        for (auto& k : s.constraints) item(si, "constraint", k.name, constraintText(k), k.doc, "", top);
                }
            if (shown("query"))
                for (auto& a : comp.anchors)
                    if (a.type == "faces" || a.type == "edges")
                        item(parent, "query", a.name, q(a.type + " " + a.definition) + exposed("anchor", a.name), a.doc, "", top);
            if (shown("dimension"))
                for (auto& d : comp.dimensions) {
                    auto u = expr::parseUnitSpec(d.unit);
                    auto it = values.values.find(d.name);
                    double v = (it == values.values.end() ? d.defaultValue : it->second) / (u ? u->factor : 1);
                    item(parent, "dimension", d.name, QString::number(v, 'g', 8) + " " + q(d.unit) + exposed("dimension", d.name),
                         d.doc, "", top);
                }
            if (shown("feature"))
                for (auto& f : comp.features) {
                    std::string what = f.type + (f.sketch.empty() ? "" : " of " + f.sketch) + " into " + f.layer;
                    item(parent, "feature", f.name, q(what), f.doc, "", top);
                }
            if (shown("modifier"))
                for (auto& m : comp.modifiers) {
                    std::string tg;
                    for (auto& x : m.targets) tg += (tg.empty() ? "" : ", ") + x;
                    item(parent, "modifier", m.name, q(m.op + " " + m.operand + " from " + tg), m.doc, "", top);
                }
            if (shown("constraint"))
                for (auto& k : comp.constraints) item(parent, "constraint", k.name, constraintText(k), k.doc, "", top);
            if (shown("check"))
                for (auto& ch : comp.checks) item(parent, "check", ch.name, q(ch.expression), ch.doc, "", top);
            if (shown("joint"))
                for (auto& j : comp.joints)
                    item(parent, "joint", j.name, q(j.type + (j.motor ? ", motor" : "") + ": " + j.a + " to " + j.b) + exposed("joint", j.name),
                         j.doc, "", top);
            if (shown("pose"))
                for (auto& p : comp.poses) item(parent, "pose", p.name, q("pose"), p.doc, "", top);
        };

    // The single root: the Component itself.
    auto* root = new QTreeWidgetItem({q(signature(t->component, *c, true)), q(c->isTemplate() ? "template Component" : "Component")});
    root->setIcon(0, icons::component(c->isTemplate()));
    root->setToolTip(0, q(t->component + "\n" + c->doc));
    root->setToolTip(1, root->text(1));
    root->setData(0, Qt::UserRole, "root");
    root->setData(0, Qt::UserRole + 1, "instance");
    root->setFlags(root->flags() & ~Qt::ItemIsUserCheckable);   // the Component itself is always shown
    QFont f = root->font(0);
    f.setBold(true);
    root->setFont(0, f);
    outline_->addTopLevelItem(root);
    addMembers(root, *c, "", nullptr, 0);
    (void)rv;
    root->setExpanded(true);
    updatingOutline_ = false;
    applyVisibility();
}

void MainWindow::onOutlineChanged(QTreeWidgetItem* it) {
    if (updatingOutline_ || !it) return;
    Tab* t = currentTab();
    std::string id = it->data(0, Qt::UserRole).toString().toStdString();
    if (t && !id.empty() && it->data(0, Qt::CheckStateRole).isValid()) t->checks[id] = it->checkState(0) == Qt::Checked;
    applyVisibility();
}

void MainWindow::onOutlineMenu(const QPoint& pos) {
    QTreeWidgetItem* it = outline_->itemAt(pos);
    if (!it) return;
    QMenu menu;
    // [UI-S3] Every row: find what it stands for in the 3D view (selected and framed).
    {
        const std::string id = it->data(0, Qt::UserRole).toString().toStdString();
        QAction* find = menu.addAction("Find in 3D view", this, [this, id] {
            Tab* t = currentTab();
            if (!t) return;
            if (id == "root") {
                t->view->fitAll();
                return;
            }
            t->view->setSelected(id);
            t->view->fitTo(id);
        });
        Tab* t = currentTab();
        bool drawn = t && !id.empty() && (id == "root" || t->view->hasDrawn(id));
        find->setEnabled(drawn);
        if (!drawn) find->setText("Find in 3D view (nothing drawn for this row)");
    }
    if (it->data(0, Qt::UserRole + 1).toString() != "instance") {
        menu.exec(outline_->viewport()->mapToGlobal(pos));
        return;
    }
    menu.addSeparator();
    // "Hide all X" / "Show all X" below this Component, recursively.
    std::map<std::string, std::pair<int, int>> counts;   // kind -> (rows, checked rows)
    std::function<void(QTreeWidgetItem*)> count = [&](QTreeWidgetItem* x) {
        for (int i = 0; i < x->childCount(); ++i) {
            QTreeWidgetItem* ch = x->child(i);
            if (ch->data(0, Qt::CheckStateRole).isValid()) {
                auto& c = counts[ch->data(0, Qt::UserRole + 1).toString().toStdString()];
                ++c.first;
                if (ch->checkState(0) == Qt::Checked) ++c.second;
            }
            count(ch);
        }
    };
    count(it);
    for (auto& k : kKinds) {
        if (!k.geometric || !counts.count(k.key)) continue;
        bool any = counts[k.key].second > 0;
        std::string kind = k.key;
        QString label = QString(any ? "Hide all " : "Show all ") + QString(k.label).section(" (", 0, 0).toLower();
        menu.addAction(kindIcon(kind), label, this, [this, it, kind, any] {
            Tab* t = currentTab();
            updatingOutline_ = true;
            std::function<void(QTreeWidgetItem*)> set = [&](QTreeWidgetItem* x) {
                for (int i = 0; i < x->childCount(); ++i) {
                    QTreeWidgetItem* ch = x->child(i);
                    if (ch->data(0, Qt::CheckStateRole).isValid() && ch->data(0, Qt::UserRole + 1).toString().toStdString() == kind) {
                        ch->setCheckState(0, any ? Qt::Unchecked : Qt::Checked);
                        if (t) t->checks[ch->data(0, Qt::UserRole).toString().toStdString()] = !any;
                    }
                    set(ch);
                }
            };
            set(it);
            updatingOutline_ = false;
            applyVisibility();
        });
    }
    menu.exec(outline_->viewport()->mapToGlobal(pos));
}

bool MainWindow::eventFilter(QObject* obj, QEvent* e) {
    if (outline_ && obj == outline_->viewport() && e->type() == QEvent::Leave)
        if (Tab* t = currentTab()) t->view->setHighlighted({});
    return QMainWindow::eventFilter(obj, e);
}

void MainWindow::applyVisibility() {
    Tab* t = currentTab();
    if (!t) return;
    std::set<std::string> hidden;
    std::function<void(QTreeWidgetItem*, bool)> walk = [&](QTreeWidgetItem* it, bool parentHidden) {
        // Only rows that show a checkbox count; a row without one reports Unchecked.
        bool hasCheckbox = it->data(0, Qt::CheckStateRole).isValid();
        bool h = parentHidden || (hasCheckbox && it->checkState(0) == Qt::Unchecked);
        std::string id = it->data(0, Qt::UserRole).toString().toStdString();
        if (h && !id.empty() && id != "root") hidden.insert(id);
        for (int i = 0; i < it->childCount(); ++i) walk(it->child(i), h);
    };
    for (int i = 0; i < outline_->topLevelItemCount(); ++i) walk(outline_->topLevelItem(i), false);
    std::set<std::string> kinds;   // kinds the filter switches off leave the view too
    for (const char* k : {"material", "construction", "anchor", "sketch"})
        if (!shownKinds_.count(k)) kinds.insert(k);
    t->view->setHidden(hidden);
    t->view->setHiddenKinds(kinds);
}

void MainWindow::refreshProblems() {
    // [UI-R1] Validation and the DOF report run on a pool thread; both panes update together.
    Tab* t = currentTab();
    if (!t) {
        applyPanes(PanesResult{});
        return;
    }
    if (!panesJob_)
        panesJob_ = std::make_unique<LatestJob<PanesResult>>(
            this, [this](PanesResult r) { applyPanes(r); }, [this](bool on) { setBusy(on); });
    auto project = projectFor(*t);
    std::string comp = t->component;
    panesJob_->request([project, comp]() {
        PanesResult r;
        r.component = comp;
        const Component* c = project->component(comp);
        if (!c) return r;
        r.problems = eval::validateComponent(*project, comp);
        try {
            eval::ComponentSystem cs(*project, *c, project->resolvedFor(comp));
            auto d = cs.dofReport();
            for (auto& g : d.groups) {
                Problem p;
                p.severity = Severity::Info;
                p.code = "design_dof";
                p.message = "free (keeps its current value): " + g.text;
                p.members = g.members;
                r.problems.push_back(p);
            }
            r.dofText = d.text("");
            for (auto& u : cs.system().unknowns) {
                if (u.role == solver::UnknownRole::Aux || u.role == solver::UnknownRole::Joint) continue;
                // Placement rotations are unit quaternions (qw, qx, qy, qz): no unit.
                const bool quaternion = u.role == solver::UnknownRole::Placement && u.path.size() > 3 &&
                                        u.path.compare(u.path.size() - 3, 2, ".q") == 0;
                std::string unit = u.angle ? "deg" : quaternion ? "" : "mm";
                double v = u.angle ? u.value * 180 / 3.14159265358979323846 : u.value;
                if (auto dim = c->dimension(u.path)) {
                    unit = dim->unit;
                    auto ui = expr::parseUnitSpec(unit);
                    v = u.value / (ui ? ui->factor : 1);
                }
                r.rows.push_back({u.path, QString::number(v, 'g', 10).toStdString(), unit});
            }
        } catch (const Rejection& e) {
            r.error = e.problem.message;
        }
        return r;
    });
}

void MainWindow::applyPanes(const PanesResult& r) {
    problems_->clear();
    auto add = [&](const Problem& p) {
        std::string members;
        for (auto& m : p.members) members += (members.empty() ? "" : ", ") + m;
        auto* it = new QTreeWidgetItem({severityName(p.severity), q(p.text()), q(members)});
        it->setToolTip(1, q(p.text()));
        it->setData(0, Qt::UserRole, q(members));
        QColor c = p.severity == Severity::Error ? QColor("#B02020") : p.severity == Severity::Warning ? QColor("#A06000") : QColor("#404040");
        it->setForeground(0, c);
        problems_->addTopLevelItem(it);
    };
    for (auto& p : session_->loadProblems()) add(p);
    Tab* t = currentTab();
    // A result for another tab (switched meanwhile) is not shown; that tab's own request follows.
    if (!t || t->component != r.component) {
        inspector_->setRowCount(0);
        dofLabel_->clear();
        return;
    }
    for (auto& p : r.problems) add(p);
    for (auto& p : t->sceneProblems) add(p);
    inspector_->setRowCount(0);
    if (!r.error.empty()) dofLabel_->setText(q(r.error));
    else
        dofLabel_->setText(q("<b>" + r.component + "</b><br>" + r.dofText).toHtmlEscaped().replace("&lt;b&gt;", "<b>")
                               .replace("&lt;/b&gt;", "</b>").replace("&lt;br&gt;", "<br>").replace("\n", "<br>"));
    for (auto& row : r.rows) {
        int n = inspector_->rowCount();
        inspector_->insertRow(n);
        for (int c = 0; c < 3; ++c) inspector_->setItem(n, c, new QTableWidgetItem(q(row[size_t(c)])));
    }
}

void MainWindow::setXRay(bool on) { xrayAction_->setChecked(on); }

void MainWindow::highlightInView(const std::string& id) {
    if (Tab* t = currentTab()) t->view->setHighlighted({id});
}

void MainWindow::onProblemClicked(QTreeWidgetItem* item) {
    // [UI-P2] Highlight the members involved.
    Tab* t = currentTab();
    if (!t) return;
    QStringList members = item->data(0, Qt::UserRole).toString().split(", ", Qt::SkipEmptyParts);
    std::set<std::string> ids;
    outline_->clearSelection();
    std::function<void(QTreeWidgetItem*)> walk = [&](QTreeWidgetItem* it) {
        QString id = it->data(0, Qt::UserRole).toString();
        for (auto& m : members) {
            QString name = m.section(' ', 0, 0);
            if (it->text(0) == name || id.endsWith("." + name) || id.endsWith(":" + name) ||
                (name.contains('.') && id.contains(name.section('.', 0, 1)))) {
                it->setSelected(true);
                outline_->scrollToItem(it);
                if (!id.isEmpty()) ids.insert(id.toStdString());
            }
        }
        for (int i = 0; i < it->childCount(); ++i) walk(it->child(i));
    };
    for (int i = 0; i < outline_->topLevelItemCount(); ++i) walk(outline_->topLevelItem(i));
    t->view->setHighlighted(ids);
}

void MainWindow::refreshInspector() {
    // Filled with the Problems pane, from the same background job [UI-R1].
}

void MainWindow::refreshStatus() {
    statusMcp_->setText("MCP: " + server_->url());
    auto cur = session_->revisions().current();
    statusRevision_->setText(QString("revision #%1").arg(cur.id));
    statusSaved_->setText(session_->unsaved() ? "<b style='color:#B02020'>unsaved</b>" : "saved");
}

// Closing with unsaved changes asks first; a call the model is running is waited for.
void MainWindow::closeEvent(QCloseEvent* e) {
    if (!session_->unsaved()) {
        e->accept();
        return;
    }
    auto choice = QMessageBox::question(this, "Unsaved changes",
                                        "The design has changes that are not saved. Save them before closing?",
                                        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
    if (choice == QMessageBox::Cancel) {
        e->ignore();
        return;
    }
    if (choice == QMessageBox::Save) {
        auto future = session_->submit("save", {}, "ui");
        future.waitForFinished();   // after any running call: one worker thread
        auto r = future.result();
        if (r.isError) {
            QMessageBox::warning(this, "Save", q(r.text) + "\n\nThe window stays open.");
            e->ignore();
            return;
        }
    }
    e->accept();
}

void MainWindow::save() {
    auto* watcher = new QFutureWatcher<script::ToolReply>(this);
    connect(watcher, &QFutureWatcher<script::ToolReply>::finished, this, [this, watcher] {
        auto r = watcher->result();
        watcher->deleteLater();
        if (r.isError) QMessageBox::warning(this, "Save", q(r.text));
        else statusBar()->showMessage(q(r.text), 5000);
        refreshStatus();
    });
    watcher->setFuture(session_->submit("save", {}, "ui"));
}


} // namespace rc::app

namespace rc::app {

void MainWindow::refreshViewButtons() {
    Tab* t = currentTab();
    QString name = t ? t->view->viewName() : QString();
    for (auto& [n, a] : viewActions_) a->setChecked(n == name);
}

void MainWindow::applyBlueprints() {
    for (auto& t : tabList_) t->view->setBlueprints(script::blueprints(t->component));
}

// [BP-1] An image placed behind the current Component in one standard view: its centre along the
// view's right and up axes and its width, in mm. The view switches to it, orthographic.
void MainWindow::addBlueprint() {
    Tab* t = currentTab();
    if (!t) return;
    QString file = QFileDialog::getOpenFileName(this, "Blueprint image", QDir::homePath(), "Images (*.png *.jpg *.jpeg *.bmp *.gif *.webp)");
    if (file.isEmpty()) return;
    QImage im = script::blueprintImage(file.toStdString());
    if (im.isNull()) {
        QMessageBox::warning(this, "Blueprint", "The image cannot be read: " + file);
        return;
    }
    QDialog d(this);
    d.setWindowTitle("Place the blueprint");
    auto* f = new QFormLayout(&d);
    auto* viewBox = new QComboBox;
    viewBox->addItems({"front", "back", "left", "right", "top", "bottom"});
    QString cur = t->view->viewName();
    if (viewBox->findText(cur) >= 0) viewBox->setCurrentText(cur);
    auto spin = [](double lo, double hi, double v, const QString& suffix) {
        auto* s = new QDoubleSpinBox;
        s->setRange(lo, hi);
        s->setDecimals(3);
        s->setValue(v);
        s->setSuffix(suffix);
        return s;
    };
    auto* width = spin(0.001, 1e6, 100, " mm");
    auto* cx = spin(-1e6, 1e6, 0, " mm");
    auto* cy = spin(-1e6, 1e6, 0, " mm");
    auto* opacity = spin(0.05, 1, 0.6, "");
    opacity->setSingleStep(0.05);
    f->addRow(new QLabel(QString("%1 (%2 x %3 pixels). The image lies on the view's plane through the origin; "
                                 "its centre is placed along the view's right and up axes.")
                             .arg(QFileInfo(file).fileName()).arg(im.width()).arg(im.height())));
    f->addRow("View", viewBox);
    f->addRow("Width in the world", width);
    f->addRow("Centre, right", cx);
    f->addRow("Centre, up", cy);
    f->addRow("Opacity", opacity);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    connect(buttons, &QDialogButtonBox::accepted, &d, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
    f->addRow(buttons);
    if (d.exec() != QDialog::Accepted) return;
    auto all = script::blueprints();
    int n = 1;
    for (auto& b : all) n = std::max(n, QString::fromStdString(b.id).mid(2).toInt() + 1);
    script::Blueprint b;
    b.id = "bp" + std::to_string(n);
    b.component = t->component;
    b.image = file.toStdString();
    b.view = viewBox->currentText().toStdString();
    b.centre[0] = cx->value();
    b.centre[1] = cy->value();
    b.width = width->value();
    b.opacity = opacity->value();
    all.push_back(b);
    script::setBlueprints(all);
    applyBlueprints();
    orthoAction_->setChecked(true);   // blueprints show only in orthographic views, looking at their side
    t->view->setStandardView(q(b.view));
    t->view->fitAll();
    statusBar()->showMessage(QString("Blueprint %1 added behind %2 in the %3 view (orthographic)")
                                 .arg(q(b.id), q(t->component), q(b.view)), 8000);
}

void MainWindow::showMonitor() {
    if (tabs_->indexOf(monitor_) < 0) tabs_->addTab(monitor_, "MCP Monitor");
    monitor_->show();
    tabs_->setCurrentWidget(monitor_);
}

// [UI-X4, EXM-*] The Component in the current tab, at the pose shown.
void MainWindow::exportMesh() {
    Tab* t = currentTab();
    if (!t) {
        QMessageBox::information(this, "Export mesh", "Open a Component first: the export writes the one in the current tab.");
        return;
    }
    auto project = projectFor(*t);
    QString dir = project->root.empty() ? QDir::homePath() : q(project->root);
    QString suggested = dir + "/" + q(leafOf(t->component)) + ".stl";
    QString file = QFileDialog::getSaveFileName(this, "Export " + q(t->component), suggested,
                                                "STL, one file per part (*.stl);;OBJ with materials (*.obj)");
    if (file.isEmpty()) return;
    api::MeshExportRequest req;
    req.component = t->component;
    req.path = file.toStdString();
    req.pose = t->pose;
    req.poseLabel = t->pose.empty() ? "home" : t->poseName.empty() ? "as shown (slider values)" : "`" + t->poseName + "`";
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto r = api::exportMesh(*project, req);
    QApplication::restoreOverrideCursor();
    if (!r.ok) QMessageBox::warning(this, "Export mesh", q(r.text));
    else if (!r.warnings.empty()) QMessageBox::warning(this, "Export mesh: written, with warnings", q(r.text));
    else statusBar()->showMessage(q(r.text).section('\n', 0, 0), 8000);
}

void MainWindow::setMode(View3D::Mode m) {
    mode_ = m;
    for (auto& t : tabList_) t->view->setMode(m);
    (m == View3D::Mode::Select ? selectAction_ : measureAction_)->setChecked(true);
    statusBar()->showMessage(m == View3D::Mode::Measure
                                 ? "Measure: click two things (vertex, edge, face, anchor). Shift+click the same spot for what is behind; Ctrl+click sets the axes."
                                 : "Select: a click selects in the outline (Shift+click the same spot for what is behind); a double click enters an instance.",
                             6000);
}

// The outline row for a view id: the row itself, else the nearest row above it
// ("instance:a/b/frame#2" -> "instance:a/b/frame" -> "instance:a/b" -> "instance:a").
void MainWindow::selectInOutline(const std::string& id) {
    if (id.empty()) {
        outline_->clearSelection();
        return;
    }
    std::map<std::string, QTreeWidgetItem*> rows;
    std::function<void(QTreeWidgetItem*)> walk = [&](QTreeWidgetItem* it) {
        std::string rid = it->data(0, Qt::UserRole).toString().toStdString();
        if (!rid.empty()) rows.emplace(rid, it);
        for (int i = 0; i < it->childCount(); ++i) walk(it->child(i));
    };
    for (int i = 0; i < outline_->topLevelItemCount(); ++i) walk(outline_->topLevelItem(i));
    std::string k = id;
    while (!k.empty()) {
        if (auto it = rows.find(k); it != rows.end()) {
            for (QTreeWidgetItem* p = it->second->parent(); p; p = p->parent()) p->setExpanded(true);
            outline_->setCurrentItem(it->second);
            outline_->scrollToItem(it->second);
            return;
        }
        size_t cut = k.find_last_of("#/");
        if (cut == std::string::npos || cut < std::string("instance:").size()) break;
        k = k.substr(0, cut);
    }
    if (auto it = rows.find("root"); it != rows.end()) outline_->setCurrentItem(it->second);
}

// [UI-S2] A double click on something inside an instance enters the next instance level down
// toward it; the rest of the Component is ghosted.
void MainWindow::enterInstance(const QString& qid) {
    Tab* t = currentTab();
    if (!t) return;
    std::string id = qid.toStdString();
    const std::string pre = "instance:";
    if (id.compare(0, pre.size(), pre) != 0) return;   // the Component's own member: nothing to enter
    std::string rest = id.substr(pre.size());           // "a/b/layer"
    std::string ctx = t->contextStack.empty() ? "" : t->contextStack.back();
    if (!ctx.empty()) {
        if (rest.compare(0, ctx.size() + 1, ctx + "/") != 0) return;
        rest = rest.substr(ctx.size() + 1);
    }
    size_t slash = rest.find('/');
    if (slash == std::string::npos) return;              // a member of the entered instance itself
    std::string next = (ctx.empty() ? "" : ctx + "/") + rest.substr(0, slash);
    t->contextStack.push_back(next);
    applyContext(*t);
    selectInOutline("instance:" + next);
}

void MainWindow::goBack() {
    Tab* t = currentTab();
    if (!t || t->contextStack.empty()) return;
    t->contextStack.pop_back();
    applyContext(*t);
    selectInOutline(t->contextStack.empty() ? "" : "instance:" + t->contextStack.back());
}

void MainWindow::goHome() {
    Tab* t = currentTab();
    if (!t || t->contextStack.empty()) return;
    t->contextStack.clear();
    applyContext(*t);
    selectInOutline("");
}

void MainWindow::applyContext(Tab& t) {
    t.view->setContext(t.contextStack.empty() ? "" : t.contextStack.back());
    backAction_->setEnabled(!t.contextStack.empty());
    homeAction_->setEnabled(!t.contextStack.empty());
}

} // namespace rc::app
