#include "app/MainWindow.h"
#include "app/ProjectHost.h"
#include "app/BomPanel.h"
#include "app/PrintPlanPanel.h"
#include "app/PreferencesDialog.h"
#include "render/Blueprints.h"
#include "app/Icons.h"

#include "app/HelpWindow.h"
#include "app/MaterialPanel.h"
#include "api/PrintExport.h"
#include "app/Scene.h"
#include "api/Export.h"
#include "api/ExportSdf.h"
#include "eval/Poses.h"
#include "script/ViewerState.h"
#include "eval/Validate.h"
#include "expr/Units.h"
#include "io/ProjectIO.h"
#include "solver/Profile.h"

#include <QAction>
#include <limits>
#include <QGridLayout>
#include <QPainter>
#include <QtConcurrent/QtConcurrentRun>
#include <QActionGroup>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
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
    {"route", "Cables (routes)", true,
     "Cables laid through frames (add_route): their wires are drawn in their colours, but are not parts."},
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
    {"pose", "Poses", false, "Named sets of joint values, such as home or raised."},
    {"blueprint", "Blueprints", false,
     "Reference images (drawings) to trace over. Shown behind the model in the orthographic view looking straight "
     "at them; double click one to look at it."}};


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
    setWindowTitle("RobotCAD - " + q(session_->revisions().current().project->root) + "[*]");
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
    loadFavourites();

    // Centre: one tab per opened Component (a 3D view beside the XML).
    tabs_ = new QTabWidget;
    tabs_->setTabsClosable(true);
    tabs_->setDocumentMode(true);
    // [UI-T3] The tab widget's minimum would be the largest of its pages' (a special tab's tree and
    // details): with the docks around it, more than the screen, and the window grew on a tab switch.
    tabs_->setMinimumSize(320, 240);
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
    {   // [PLAN-12] The 3D print preview: what of the toolpaths the Component views show (As printed only).
        auto* w = new QWidget;
        auto* l = new QVBoxLayout(w);
        auto* hint = new QLabel("Sliced parts are shown as their toolpaths (View > As printed). By default only the part "
                                "itself, fully printed.");
        hint->setWordWrap(true);
        l->addWidget(hint);
        const std::vector<std::pair<slicer::Feature, bool>> features = {
            {slicer::Feature::OuterWall, true},  {slicer::Feature::InnerWall, true},   {slicer::Feature::Overhang, true},
            {slicer::Feature::Infill, true},     {slicer::Feature::SolidInfill, true}, {slicer::Feature::TopSurface, true},
            {slicer::Feature::Bridge, true},     {slicer::Feature::Other, true},       {slicer::Feature::Support, false},
            {slicer::Feature::SupportInterface, false}};
        auto* grid = new QGridLayout;
        int i = 0;
        for (auto [f, on] : features) {
            QString name = slicer::featureName(f);
            name[0] = name[0].toUpper();
            auto* cb = new QCheckBox(name);
            cb->setObjectName(QString("feature_%1").arg(int(f)));
            cb->setChecked(on);
            QPixmap sw(12, 12);
            const auto c = slicer::featureColour(f);
            sw.fill(QColor::fromRgbF(c[0], c[1], c[2]));
            cb->setIcon(QIcon(sw));
            printFeatures_[int(f)] = cb;
            grid->addWidget(cb, i / 2, i % 2);
            ++i;
            connect(cb, &QCheckBox::toggled, this, [this] {
                if (Tab* t = currentTab()) applyAsPrinted(*t);
            });
        }
        l->addLayout(grid);
        auto* upRow = new QHBoxLayout;
        auto* upLabel = new QLabel("Printed up to: 100%");
        printUpTo_ = new QSlider(Qt::Horizontal);
        printUpTo_->setObjectName("printedUpTo");
        printUpTo_->setRange(0, 100);
        printUpTo_->setValue(100);
        printUpTo_->setToolTip("Each part as printed up to this share of its own print height");
        upRow->addWidget(upLabel);
        upRow->addWidget(printUpTo_, 1);
        l->addLayout(upRow);
        connect(printUpTo_, &QSlider::valueChanged, this, [this, upLabel](int v) {
            upLabel->setText(QString("Printed up to: %1%").arg(v));
            if (Tab* t = currentTab()) applyAsPrinted(*t);
        });
        printFigures_ = new QLabel;
        printFigures_->setObjectName("printFigures");
        printFigures_->setWordWrap(true);
        printFigures_->setTextFormat(Qt::RichText);
        l->addWidget(printFigures_);
        l->addStretch();
        auto* sc = new QScrollArea;
        sc->setWidgetResizable(true);
        sc->setWidget(w);
        printDock_ = new QDockWidget("3D print preview");
        printDock_->setObjectName("printPreview");
        printDock_->setWidget(sc);
        tabifyDockWidget(md, printDock_);   // a tab beside Motion
        printDock_->hide();
        md->raise();
    }
    poseTimer_ = new QTimer(this);
    poseTimer_->setSingleShot(true);
    // [UI-R2] While a slider moves, previews follow it (each from the pose on screen; the job
    // queue keeps only the newest). When it rests, the exact pose, solved from home.
    poseTimer_->setInterval(300);
    connect(poseTimer_, &QTimer::timeout, this, [this] {
        if (Tab* t = currentTab()) refreshTab(*t, true);
        publishViewerState();
    });

    monitor_ = new MonitorWindow(session_, this);   // children: they go with the window, before its session [PRJ-11]
    monitor_->setWindowFlags(Qt::Widget);
    monitor_->hide();
    bomPage_ = new BomPanel(session_, this);
    bomPage_->hide();
    connect(bomPage_, &BomPanel::findInView, this, [this](QString comp, QString id, bool instance) {
        openComponent(comp);
        findInView(id.toStdString(), instance);
    });
    planPage_ = new PrintPlanPanel(session_, this);
    planPage_->hide();
    // [PLAN-5, PLAN-8] Export a group into the print plan folder: the window's own job (not an MCP call). Every
    // warning of the export stays among the Problems until that group is exported again (never dropped).
    connect(planPage_, &PrintPlanPanel::exportRequested, this, [this](QString root, QString group, QString templateName, bool reset) {
        auto* w = new QFutureWatcher<script::ToolReply>(this);
        connect(w, &QFutureWatcher<script::ToolReply>::finished, this, [this, w, group] {
            auto r = w->result();
            w->deleteLater();
            setBusy(false);
            std::vector<std::string> warnings;
            for (const QString& line : q(r.text).split('\n'))
                if (line.startsWith("warning: ")) warnings.push_back(line.mid(9).toStdString());
            planPage_->setExportWarnings(group.toStdString(), warnings);
            if (r.isError || !warnings.empty()) QMessageBox::warning(this, "Export", q(r.text));
            else statusBar()->showMessage("Exported " + group, 5000);
            planPage_->exportFinished(group.toStdString(), !r.isError, r.text);   // "Do you want to slice too?"
        });
        setBusy(true);
        QJsonObject args{{"root", root}, {"group", group}, {"reset", reset}};
        if (!templateName.isEmpty()) args["template"] = templateName;
        w->setFuture(session_->submitInternal("export_print_plan", args));
    });
    connect(planPage_, &PrintPlanPanel::problemsChanged, this, [this] {
        if (tabs_->currentWidget() == planPage_) refreshProblems();
        refreshAsPrinted();   // [PLAN-12] a G-code or 3MF may have changed (only reads again when so)
    });
    connect(session_, &script::Session::revisionChanged, this, [this] { refreshAsPrinted(); }, Qt::QueuedConnection);

    // Menus and tool bar.
    auto* file = menuBar()->addMenu("&File");
    newProjectAction_ = file->addAction("&New Project...", QKeySequence::New, this, [this] { switchProject(true); });
    newProjectAction_->setToolTip("Start a new project in an empty folder (in this window)");
    openProjectAction_ = file->addAction("&Open Project...", QKeySequence::Open, this, [this] { switchProject(false); });
    openProjectAction_->setToolTip("Open the project in a folder (in this window)");
    newProjectAction_->setEnabled(false);
    openProjectAction_->setEnabled(false);
    file->addSeparator();
    auto* saveAct = file->addAction("&Save Project", QKeySequence::Save, this, &MainWindow::save);
    saveAct->setToolTip("Write the project (its current revision and its print plans) to disk");
    exportMenu_ = file->addMenu("&Export Component");
    exportMenu_->addAction("Export as &STL...", QKeySequence("Ctrl+E"), this, [this] { exportMesh("stl"); });
    exportMenu_->addAction("Export as &OBJ...", this, [this] { exportMesh("obj"); });
    exportMenu_->addAction("Export as &HTML (WebGL)...", this, [this] { exportMesh("html"); });
    exportMenu_->addAction("Export as &Gazebo model (SDF)...", this, [this] { exportSdf(); });
    exportMenu_->setEnabled(false);
    file->addSeparator();
    file->addAction("&Quit", QKeySequence::Quit, this, &QWidget::close);
    auto* edit = menuBar()->addMenu("&Edit");
    // [SLC-5] Global settings, not per project: the slicers and their templates.
    edit->addAction("&Preferences...", QKeySequence("Ctrl+,"), this, [this] {
        PreferencesDialog dlg(this);
        dlg.exec();
    });
    auto* view = menuBar()->addMenu("&View");
    // [UI-T1] Special tabs: opened, or focused when open.
    view->addAction("MCP &Monitor", QKeySequence("Ctrl+M"), this, &MainWindow::showMonitor);
    view->addAction("&Bill of Materials", this, [this] {
        if (Tab* t = currentTab()) bomPage_->preselect(t->component);   // [BOM-9] the current design's product
        showSpecial(bomPage_, "Bill of Materials");
    });
    view->addAction("&Print Plan", this, &MainWindow::showPrintPlan);
    view->addSeparator();
    view->addAction("Show &source...", QKeySequence("Ctrl+U"), this, &MainWindow::showSource);
    view->addSeparator();
    auto* fitAct = view->addAction("Fit all", QKeySequence("F"), this, [this] { if (auto* t = currentTab()) t->view->fitAll(); });
    fitAction_ = fitAct;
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
        a->setIcon(icons::tool("view:" + std::string(name)));
        a->setToolTip(QString("%1 view (%2)").arg(label, key));
        a->setCheckable(true);
        viewGroup->addAction(a);
        viewActions_[n] = a;
    }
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
    // [PLAN-12] As printed: sliced parts as their toolpaths, in the Component views and the Print Plan's bed view.
    auto* ap = asPrintedAction_ = view->addAction("As &printed");
    ap->setCheckable(true);
    ap->setIconText("As printed");
    {
        QPixmap pm(32, 32);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        const QColor layers[] = {QColor("#FF7D38"), QColor("#FFE64D"), QColor("#B03029"), QColor("#FF7D38"), QColor("#FFE64D")};
        for (int i = 0; i < 5; ++i) {
            p.setPen(QPen(layers[i], 3, Qt::SolidLine, Qt::RoundCap));
            p.drawLine(6, 27 - i * 5, 26, 27 - i * 5);
        }
        p.setPen(QPen(QColor("#404040"), 2));
        p.setBrush(QColor("#808080"));
        p.drawPolygon(QPolygon({QPoint(12, 2), QPoint(20, 2), QPoint(16, 8)}));
        ap->setIcon(QIcon(pm));
    }
    ap->setToolTip("As printed: sliced parts shown as their toolpaths, here and in the Print Plan's bed view "
                   "(the 3D print preview dock chooses what of them)");
    connect(ap, &QAction::toggled, this, [this](bool on) {
        if (printDock_) {
            printDock_->setVisible(on && dockMode_ == 0);
            if (on && dockMode_ == 0) printDock_->raise();
        }
        planPage_->setAsPrinted(on);
        if (on) refreshAsPrinted();
        for (auto& t : tabList_) applyAsPrinted(*t);
    });
    // [MASS-3] Centre of mass: of what is selected, else of the active parts; known masses only.
    auto* ma = massAction_ = view->addAction("Centre of &mass");
    ma->setCheckable(true);
    ma->setIconText("Centre of mass");
    {
        QPixmap pm(32, 32);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        const QRectF box(6, 6, 20, 20);
        p.setPen(Qt::NoPen);
        for (int k = 0; k < 4; ++k) {
            p.setBrush(k % 2 ? Qt::white : Qt::black);
            p.drawPie(box, k * 90 * 16, 90 * 16);
        }
        p.setPen(QPen(Qt::black, 1.5));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(box);
        ma->setIcon(QIcon(pm));
    }
    ma->setToolTip("Centre of mass of the selection, else of the active parts, from known masses only: printed parts "
                   "from their sliced G-code, others as declared (set_mass)");
    connect(ma, &QAction::toggled, this, [this](bool on) {
        if (on) refreshAsPrinted();   // the printed parts' masses come from the G-code
        for (auto& t : tabList_) applyCentreOfMass(*t);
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
        refreshScreenshotState();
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
    backAction_->setIconText("Back");
    homeAction_->setIconText("Home");
    // [UI-V9] Pictures for the tool bars (the names are the tooltips and the menus' text).
    for (auto [a, n] : {std::pair{newProjectAction_, "new"}, {openProjectAction_, "open"}, {saveAct, "save"}, {selectAction_, "select"}, {measureAction_, "measure"},
                        {screenshotAction_, "screenshot"}, {backAction_, "back"}, {homeAction_, "home"},
                        {xrayAction_, "xray"}, {orthoAction_, "ortho"}, {fitAction_, "fit"}})
        a->setIcon(icons::tool(n));
    saveAct->setToolTip("Save Project: write the current revision and the print plans to disk (Ctrl+S)");
    fitAction_->setToolTip("Fit all: frame the whole Component (F); a row's context menu has Find in 3D view for one item");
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
    tb->addAction(newProjectAction_);   // as in the File menu
    tb->addAction(openProjectAction_);
    tb->addSeparator();
    tb->addAction(saveAct);
    // [UI-V9] The view's state as buttons: mode, X-ray, projection, standard views.
    auto* vb = addToolBar("View");
    vb->setObjectName("view_toolbar");
    vb->setToolButtonStyle(Qt::ToolButtonIconOnly);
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
    vb->addAction(asPrintedAction_);
    vb->addAction(massAction_);
    vb->addAction(orthoAction_);
    vb->addSeparator();
    vb->addAction(fitAct);
    for (const char* n : {"iso", "front", "back", "left", "right", "top", "bottom"}) vb->addAction(viewActions_[n]);
    backAction_->setEnabled(false);
    homeAction_->setEnabled(false);

    statusMcp_ = new QLabel;
    statusBusy_ = new QLabel;
    statusBar()->addPermanentWidget(statusBusy_);
    statusBar()->addPermanentWidget(statusMcp_);

    connect(session_, &script::Session::revisionChanged, this, &MainWindow::onRevisionChanged, Qt::QueuedConnection);
    connect(session_, &script::Session::savedChanged, this, &MainWindow::refreshStatus, Qt::QueuedConnection);
    connect(session_, &script::Session::staleFilesFound, this, &MainWindow::askAboutStaleFiles, Qt::QueuedConnection);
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
        if (page == monitor_ || page == bomPage_ || page == planPage_) {   // closed, not destroyed: the View menu opens it again
            page->hide();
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
        m.exec(tree_->viewport()->mapToGlobal(p));
    });
    // [UI-S1] Clicking a row selects what it stands for in the view.
    connect(outline_, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* it) {
        Tab* t = currentTab();
        if (!t) return;
        std::string id = it->data(0, Qt::UserRole).toString().toStdString();
        t->view->setSelected(id == "root" ? "" : id);
        applyCentreOfMass(*t);   // [MASS-3] of the selection
    });
    connect(outline_, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* it) {
        Tab* t = currentTab();
        QString id = it->data(0, Qt::UserRole).toString();
        if (t && id.startsWith("blueprint:")) return lookAtBlueprint(id.mid(10).toStdString());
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
        m.addAction("Remove from favourites", this, [this, qn] {
            std::erase_if(favouriteList_, [&](const auto& f) { return f.first == qn; });
            favouritesDirty_ = true;
            refreshFavourites();
            refreshStatus();
        });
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
    connect(tab->view, &View3D::viewChanged, this, &MainWindow::refreshViewButtons);
    connect(tab->view, &View3D::screenshotEnded, this, &MainWindow::refreshScreenshotState);
    connect(tab->view, &View3D::screenshotCopied, this, [this] {
        statusBar()->showMessage("Screenshot copied to the clipboard", 4000);
    });
    connect(tab->view, &View3D::selected, this, [this](const QString& id) {
        selectInOutline(id.toStdString());
        if (Tab* t = currentTab()) applyCentreOfMass(*t);   // [MASS-3] of the selection
    });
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

// [UI-L4] Favourites are view state, not design: favouriteList_ is the user's list, written to favourites.json in
// the project root by Save (with the design; no revision of their own). The list widget shows the entries whose
// element is in the current revision: one deleted or renamed is hidden, not forgotten, so undoing the change
// brings it back; Save writes only the entries the saved project has, so the file forgets it then.
void MainWindow::addFavourite(const QString& qn, const QString& kind) {
    for (auto& f : favouriteList_)
        if (f.first == qn) return;
    favouriteList_.push_back({qn, kind});
    favouritesDirty_ = true;
    refreshFavourites();
    refreshStatus();
}

// A favourite shows the element's icon and short name; the full name is the tooltip.
void MainWindow::refreshFavourites() {
    auto project = session_->revisions().current().project;
    favourites_->clear();
    for (auto& [qnQ, kind] : favouriteList_) {
        const std::string qn = qnQ.toStdString();
        auto* it = new QListWidgetItem;
        if (const Component* c = project->component(qn)) {
            it->setIcon(icons::component(c->isTemplate()));
            it->setText(q(signature(leafOf(qn), *c, false)));
            it->setToolTip(q(signature(qn, *c, true) + (c->doc.empty() ? "" : "\n" + c->doc)));
        } else if (const Material* m = project->material(qn)) {
            it->setIcon(icons::material(QColor(q(m->colour))));
            it->setText(q(leafOf(qn)));
            it->setToolTip(q(qn + " (material)" + (m->doc.empty() ? "" : "\n" + m->doc)));
        } else {
            delete it;   // deleted or renamed in this revision: hidden
            continue;
        }
        it->setData(Qt::UserRole, qnQ);
        it->setData(Qt::UserRole + 1, kind);
        favourites_->addItem(it);
    }
}

static QString favouritesPath(const std::string& root) { return QDir(QString::fromStdString(root)).filePath("favourites.json"); }

void MainWindow::loadFavourites() {
    QFile f(favouritesPath(session_->revisions().current().project->root));
    if (f.open(QIODevice::ReadOnly)) {
        const QJsonArray list = QJsonDocument::fromJson(f.readAll()).object().value("favourites").toArray();
        for (const auto& v : list) {
            const QJsonObject o = v.toObject();
            const QString qn = o.value("name").toString();
            if (!qn.isEmpty()) favouriteList_.push_back({qn, o.value("kind").toString()});
        }
    }
    refreshFavourites();
}

// After a successful save: the entries the saved project has. The file goes when the list is empty.
void MainWindow::saveFavourites() {
    auto project = session_->revisions().current().project;
    const QString path = favouritesPath(project->root);
    QJsonArray list;
    for (auto& [qn, kind] : favouriteList_)
        if (project->component(qn.toStdString()) || project->material(qn.toStdString()))
            list.append(QJsonObject{{"name", qn}, {"kind", kind}});
    if (list.isEmpty()) {
        if (QFile::exists(path) && !QFile::remove(path)) return statusBar()->showMessage("Could not remove favourites.json", 8000);
        favouritesDirty_ = false;
        return;
    }
    QSaveFile f(path);
    if (!f.open(QIODevice::WriteOnly)) return statusBar()->showMessage("Could not write favourites.json", 8000);
    f.write(QJsonDocument(QJsonObject{{"favourites", list}}).toJson());
    if (!f.commit()) return statusBar()->showMessage("Could not write favourites.json", 8000);
    favouritesDirty_ = false;
}

// [UI-SH1] While the current tab shows a screenshot, the actions that would change the view behind
// it are off (only Esc or the Screenshot button leave).
void MainWindow::refreshScreenshotState() {
    Tab* t = currentTab();
    const bool shot = t && t->view->screenshotting();
    if (screenshotAction_) {
        QSignalBlocker block(screenshotAction_);
        screenshotAction_->setChecked(shot);
    }
    std::vector<QAction*> view = {selectAction_, measureAction_, xrayAction_, orthoAction_, fitAction_};
    for (auto& [n, a] : viewActions_) view.push_back(a);
    for (QAction* a : view)
        if (a) a->setEnabled(!shot);
    if (backAction_ && homeAction_) {
        if (shot) {
            backAction_->setEnabled(false);
            homeAction_->setEnabled(false);
        } else if (t) {
            applyContext(*t);   // sets Back and Home as the entered instance allows
        }
    }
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
                applyAsPrinted(*tp);   // [PLAN-12] the toolpaths follow the bodies' frames at this pose
                applyCentreOfMass(*tp);
                solver::timing::mark("scene " + tp->component);
                if (currentTab() == tp) applyVisibility();
                if (!tp->pendingFind.empty() && currentTab() == tp) {   // asked before the scene was there
                    auto [id, instance] = tp->pendingFind.front();
                    tp->pendingFind.clear();
                    findInView(id, instance);
                }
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
                bool changed = !(r.problems.empty() && tp->sceneProblems.empty()) || tp->panesWaiting;
                tp->panesWaiting = false;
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
            r.scene = buildScene(*project, comp, r.problems, &pose, start.empty() ? nullptr : &start, &r.solved, project, !exact);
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
    applyDockMode();
    exportMenu_->setEnabled(currentTab() != nullptr);   // not on a special tab (BOM, print plan, monitor)
    refreshScreenshotState();   // [UI-SH1] each tab keeps its own screenshot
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
        it->setIcon(0, icons::component(c->isTemplate(), c->supplyMethod, c->manufacturingProcess, c->willGenerateBom));
        // [BOM-1] How it is obtained, in words.
        std::string supply = c->supplyMethod.empty() ? "Supply method not declared (a problem: set_supply_method)."
                             : c->supplyMethod == "purchased" ? "Purchased."
                             : c->supplyMethod == "none" ? "Supply: none (an assembly)."
                                                          : "Manufactured: " + c->manufacturingProcess + ".";
        if (c->willGenerateBom) supply += " A product: it has a bill of materials and a print plan.";
        it->setToolTip(0, q(signature(qn, *c, true) + (c->isTemplate() ? "\nA template Component: each instance gives its parameters." : "\nA Component.") +
                            "\n" + supply + "\n" + c->doc));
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
    // [UI-L5] A Component with nothing but construction layers (a cutter such as a cable route) shows them:
    // with the default filter it would look empty.
    const bool onlyConstruction = constructionOnly(*c);
    auto shown = [&](const std::string& kind) {
        return kind == "instance" || shownKinds_.count(kind) > 0 || (kind == "construction" && onlyConstruction);
    };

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
        if (!id.empty() && kind != "instance" && kind != "blueprint") {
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
                QString detail = q(instanceCall(in, cc)) + (in.reference ? " (reference)" : "") +
                                 (in.mirror.empty() ? QString() : q(" mirrored across its " + in.mirror));
                auto* it = item(parent, "instance", in.name, detail, in.doc, "instance:" + ipath, top);
                // [MIR-1] The mirror mark: a mirror image, a different part; its frames are left-handed.
                it->setIcon(0, icons::instance(cc && cc->isTemplate(), !in.mirror.empty()));
                if (!in.mirror.empty())
                    it->setToolTip(0, it->toolTip(0) + q("\nMirror image of " + in.component + " across its own " + in.mirror +
                                                         ": a different manufactured part; its frames are mirrored "
                                                         "(left-handed) and its joints turn the other way."));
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
            if (shown("route"))   // [CAB-2]
                for (auto& r : comp.routes) {
                    std::string via;
                    for (auto& v : r.via) via += (via.empty() ? " via " : ", ") + v.anchor + " (r " + v.bendRadius + ")";
                    item(parent, "route", r.name, q("cable " + r.cable + ": from " + r.from + via + " to " + r.to), r.doc,
                         top ? "layer:" + r.name : "", top);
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
            // [BP-2] Only the open Component's own blueprints are drawn (an instance's are not).
            if (top && shown("blueprint"))
                for (auto& b : comp.blueprints) {
                    const double mm = b.mmPerPixel();
                    std::string on = render::isStandardSide(b.on) ? b.on + " view" : "frame " + b.on;
                    QString detail = q("on " + on + ", ") +
                                     QString("%1 x %2 mm").arg((b.crop[2] - b.crop[0]) * b.pixelWidth * mm, 0, 'g', 6)
                                         .arg((b.crop[3] - b.crop[1]) * b.pixelHeight * mm, 0, 'g', 6);
                    item(parent, "blueprint", b.name, detail, b.doc, "blueprint:" + b.name, top);
                }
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
    // [UI-S3] A row with something drawn: find it in the 3D view (selected and framed).
    {
        const std::string id = it->data(0, Qt::UserRole).toString().toStdString();
        Tab* t = currentTab();
        if (t && id.rfind("blueprint:", 0) == 0)
            menu.addAction("Look at it in 3D view", this, [this, id] { lookAtBlueprint(id.substr(10)); });
        else if (t && !id.empty() && (id == "root" || t->view->hasDrawn(id)))
            menu.addAction("Find in 3D view", this, [this, id, instance = it->data(0, Qt::UserRole + 1).toString() == "instance"] {
                findInView(id, instance);
            });
    }
    if (it->data(0, Qt::UserRole + 1).toString() != "instance") {
        if (!menu.isEmpty()) menu.exec(outline_->viewport()->mapToGlobal(pos));
        return;
    }
    if (!menu.isEmpty()) menu.addSeparator();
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
    if (!menu.isEmpty()) menu.exec(outline_->viewport()->mapToGlobal(pos));
}

bool MainWindow::eventFilter(QObject* obj, QEvent* e) {
    if (outline_ && obj == outline_->viewport() && e->type() == QEvent::Leave)
        if (Tab* t = currentTab()) t->view->setHighlighted({});
    return QMainWindow::eventFilter(obj, e);
}

// [UI-L5] Nothing but construction layers: no material layer, no instance, no route.
bool MainWindow::constructionOnly(const Component& c) {
    if (!c.instances.empty() || !c.routes.empty()) return false;
    bool any = false;
    for (auto& l : c.layers) {
        if (l.kind == "material") return false;
        any = true;
    }
    return any;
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
    const Component* shownComp = projectFor(*t)->component(t->component);
    for (const char* k : {"material", "construction", "route", "anchor", "sketch"})
        if (!shownKinds_.count(k) && !(std::string(k) == "construction" && shownComp && constructionOnly(*shownComp)))
            kinds.insert(k);
    t->view->setHidden(hidden);
    t->view->setHiddenKinds(kinds);
}

// The notes of the last As printed reading (View > As printed or Centre of mass): parts not shown as printed, and why.
std::vector<Problem> MainWindow::asPrintedProblems() const {
    std::vector<Problem> out;
    for (auto& [root, ap] : asPrinted_)
        for (auto& n : ap->notes) {
            Problem p;
            p.severity = Severity::Warning;
            p.code = "as_printed";
            p.message = n;
            p.members = {root};
            out.push_back(std::move(p));
        }
    return out;
}

void MainWindow::refreshProblems() {
    // [PLAN-*] The Print Plan tab's problems: its plan, its files, its exports' warnings.
    if (planPage_ && tabs_->currentWidget() == planPage_) {
        problems_->clear();
        std::vector<Problem> planProblems = planPage_->problems();
        for (auto& p : asPrintedProblems()) planProblems.push_back(p);
        for (auto& p : planProblems) {
            auto* it = new QTreeWidgetItem({severityName(p.severity), q(p.text()), q([&] {
                                                std::string m;
                                                for (auto& x : p.members) m += (m.empty() ? "" : ", ") + x;
                                                return m;
                                            }())});
            it->setToolTip(1, q(p.text()));
            it->setForeground(0, p.severity == Severity::Error ? QColor("#B02020") : p.severity == Severity::Warning ? QColor("#A06000") : QColor("#404040"));
            problems_->addTopLevelItem(it);
        }
        return;
    }
    // [UI-R1] Validation and the DOF report run on a pool thread; both panes update together.
    Tab* t = currentTab();
    if (!t) {
        applyPanes(PanesResult{});
        return;
    }
    if (!panesJob_)
        panesJob_ = std::make_unique<LatestJob<PanesResult>>(
            this, [this](PanesResult r) { applyPanes(r); }, [this](bool on) { setBusy(on); });
    // [PERF-17] Render first: until a tab shows its first scene, validation and the DOF report wait for it, so
    // the first build has the machine to itself (and they then find it in the build cache). Later refreshes
    // (edits, poses) run beside the scene as before.
    if (!t->shownProject) {
        t->panesWaiting = true;
        applyPanes(PanesResult{});   // not another tab's results meanwhile
        return;
    }
    auto project = projectFor(*t);
    std::string comp = t->component;
    panesJob_->request([project, comp]() {
        PanesResult r;
        r.component = comp;
        const Component* c = project->component(comp);
        if (!c) return r;
        // The edit that made this revision validated it already (when it changed this Component).
        if (auto kept = eval::recallValidation(project, comp)) r.problems = std::move(*kept);
        else r.problems = eval::validateComponent(*project, comp);
        for (auto& p : eval::supplyProblems(*project, comp)) r.problems.push_back(p);   // [BOM-1]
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
    for (auto& p : asPrintedProblems()) add(p);   // [SLC-14, BOM-10] what As printed could not show, and why
    Tab* t = currentTab();
    // A result for another tab (switched meanwhile) is not shown; that tab's own request follows.
    if (!t || t->component != r.component) {
        inspector_->setRowCount(0);
        dofLabel_->clear();
        return;
    }
    for (auto& p : r.problems) add(p);
    for (auto& p : t->sceneProblems) add(p);
    solver::timing::mark("panes " + r.component);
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
    // Unsaved changes: the usual "*" after the project in the window title.
    setWindowTitle("RobotCAD - " + q(session_->revisions().current().project->root) + "[*]");
    setWindowModified(session_->unsaved() || favouritesDirty_);
}

// Closing with unsaved changes asks first; a call the model is running is waited for.
void MainWindow::closeEvent(QCloseEvent* e) {
    if (confirmLeave("closing")) e->accept();
    else e->ignore();
}

bool MainWindow::confirmLeave(const QString& doing) {
    if (!session_->unsaved() && !favouritesDirty_) return true;
    // [PLAN-6] Two sources: the design (a revision not saved) and the plans (BOM, notes, print plans).
    const bool design = !session_->revisions().isSaved(), plans = session_->planUnsaved();
    const QString what = design && plans ? "The design and the print plans have changes"
                         : plans           ? "The bills of materials or print plans have changes"
                         : design          ? "The design has changes"
                                           : "The favourites have changes";
    auto choice = QMessageBox::question(this, "Unsaved changes", what + " that are not saved. Save them before " + doing + "?",
                                        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
    if (choice == QMessageBox::Cancel) return false;
    if (choice == QMessageBox::Save) {
        auto future = session_->submitInternal("save", {});
        future.waitForFinished();   // after any running call: one worker thread
        auto r = future.result();
        if (r.isError) {
            QMessageBox::warning(this, "Save Project", q(r.text) + "\n\nNothing else is done.");
            return false;
        }
        saveFavourites();
        askAboutStaleFiles();
    }
    return true;
}

void MainWindow::setProjectSwitcher(std::function<QString(const QString&)> switcher) {
    switcher_ = std::move(switcher);
    newProjectAction_->setEnabled(bool(switcher_));
    openProjectAction_->setEnabled(bool(switcher_));
}

bool MainWindow::slicing() const { return planPage_ && planPage_->slicing(); }

// [PRJ-11] The user's only: the model cannot switch projects. Refused while a call runs or a group is slicing
// (asked before the dialogs and again after them: a call may have started meanwhile).
void MainWindow::switchProject(bool isNew) {
    if (!switcher_) return;
    const QString title = isNew ? "New Project" : "Open Project";
    auto busy = [&] {
        QString why = session_->busy() ? "A call is running (from the model or the window). Try again when it has finished."
                      : slicing()      ? "A print group is being sliced. Cancel the slicing or wait for it to finish."
                                       : QString();
        if (!why.isEmpty()) QMessageBox::information(this, title, why);
        return !why.isEmpty();
    };
    if (busy()) return;
    if (!confirmLeave(isNew ? "starting a new project" : "opening another project")) return;
    const QString dir = isNew ? ProjectHost::askNewProject(this) : ProjectHost::askOpenProject(this);
    if (dir.isEmpty() || busy()) return;
    if (QString why = switcher_(dir); !why.isEmpty()) QMessageBox::warning(this, title, why);
}

void MainWindow::takeLayoutFrom(MainWindow& old) {
    old.layouts_[size_t(old.dockMode_)] = old.saveState();
    layouts_ = old.layouts_;
    restoreGeometry(old.saveGeometry());
    if (!layouts_[0].isEmpty()) restoreState(layouts_[0]);
    if (printDock_) printDock_->setVisible(asPrintedAction_ && asPrintedAction_->isChecked());
}

// [SAVE-7] A save never deletes files by itself: the files of elements that no longer exist are listed, and the
// user deletes them or keeps them (kept, they are read again as elements at the next start).
void MainWindow::askAboutStaleFiles() {
    if (askingStale_) return;
    askingStale_ = true;
    for (auto stale = session_->takeStaleFiles(); !stale.empty(); stale = session_->takeStaleFiles()) {
        if (keepStaleFiles_) {
            statusBar()->showMessage(QString("Kept %1 file(s) of removed elements on disk (--no-delete-stale-files)").arg(stale.size()), 8000);
            continue;
        }
        QStringList list;
        for (auto& f : stale) list << q(f);
        QMessageBox box(QMessageBox::Question, "Files to delete",
                        "The following files were found to not belong to the project and can be deleted:\n\n  " +
                            list.join("\n  ") +
                            "\n\nIgnore keeps them on disk; at the next start they are read again as part of the project.",
                        QMessageBox::NoButton, this);
        QPushButton* del = box.addButton("Delete", QMessageBox::DestructiveRole);
        box.addButton(QMessageBox::Ignore);
        box.setDefaultButton(del);
        box.exec();
        if (box.clickedButton() != del) {
            statusBar()->showMessage(QString("Kept %1 file(s) on disk").arg(stale.size()), 8000);
            continue;
        }
        auto failed = io::removeProjectFiles(session_->revisions().current().project->root, stale);
        if (failed.empty()) {
            statusBar()->showMessage(QString("Deleted %1 file(s)").arg(stale.size()), 8000);
        } else {
            QStringList f;
            for (auto& x : failed) f << q(x);
            QMessageBox::warning(this, "Files to delete", "Could not delete:\n  " + f.join("\n  "));
        }
    }
    askingStale_ = false;
}

void MainWindow::save() {
    auto* watcher = new QFutureWatcher<script::ToolReply>(this);
    connect(watcher, &QFutureWatcher<script::ToolReply>::finished, this, [this, watcher] {
        auto r = watcher->result();
        watcher->deleteLater();
        if (r.isError) {
            QMessageBox::warning(this, "Save Project", q(r.text));
        } else {
            statusBar()->showMessage(q(r.text), 5000);
            saveFavourites();
        }
        refreshStatus();
    });
    watcher->setFuture(session_->submitInternal("save", {}));
}


} // namespace rc::app

namespace rc::app {

void MainWindow::refreshViewButtons() {
    Tab* t = currentTab();
    QString name = t ? t->view->viewName() : QString();
    for (auto& [n, a] : viewActions_) a->setChecked(n == name);
}

// [BP-2] Orthographic, looking straight at the blueprint (the standard view when it is one).
void MainWindow::lookAtBlueprint(const std::string& name) {
    Tab* t = currentTab();
    if (!t || t->view->screenshotting()) return;
    if (orthoAction_ && !orthoAction_->isChecked()) orthoAction_->setChecked(true);
    if (t->view->lookAtBlueprint(name))
        statusBar()->showMessage(QString("Looking at blueprint %1 (orthographic)").arg(q(name)), 5000);
    else
        statusBar()->showMessage(QString("Blueprint %1 is not drawn: its plane does not resolve (see Problems)").arg(q(name)), 8000);
}

void MainWindow::showMonitor() { showSpecial(monitor_, "MCP Monitor"); }

void MainWindow::showPrintPlan() {
    if (Tab* t = currentTab()) planPage_->preselect(t->component);
    showSpecial(planPage_, "Print Plan");
}

void MainWindow::showSpecial(QWidget* page, const QString& title) {
    if (tabs_->indexOf(page) < 0) tabs_->addTab(page, title);
    page->show();
    tabs_->setCurrentWidget(page);
}

// [UI-T2] Docks per kind of tab. The Bill of Materials, Print Plan and MCP Monitor take the whole window:
// every dock is hidden there. A material tab has no outline and no motion: those two are hidden. Each mode
// keeps its own layout (a dock reopened in a mode is remembered for that mode), and returning to a design
// tab restores the design layout.
void MainWindow::applyDockMode() {
    QWidget* page = tabs_->currentWidget();
    bool material = false;
    for (auto& [qn, panel] : materialTabs_) material |= page && panel == page;
    const int mode = page && page == planPage_ ? 3 : page && (page == bomPage_ || page == monitor_) ? 1 : material ? 2 : 0;
    if (mode == dockMode_) return;
    layouts_[size_t(dockMode_)] = saveState();
    const QSize keep = size();   // [UI-T3] a layout never resizes the window
    dockMode_ = mode;
    if (!layouts_[size_t(mode)].isEmpty()) {
        restoreState(layouts_[size_t(mode)]);
    } else if (mode == 1) {
        for (auto* d : findChildren<QDockWidget*>()) d->hide();
    } else if (mode == 3) {   // [PLAN-*] the Print Plan: only the Problems dock (its plan's problems)
        for (auto* d : findChildren<QDockWidget*>()) d->setVisible(d->objectName() == "problems");
    } else if (mode == 2) {
        if (!layouts_[0].isEmpty()) restoreState(layouts_[0]);   // as the design tabs, less outline and motion
        for (auto* d : findChildren<QDockWidget*>())
            if (d->objectName() == "outline" || d->objectName() == "motion") d->hide();
    }
    if (printDock_) printDock_->setVisible(dockMode_ == 0 && asPrintedAction_ && asPrintedAction_->isChecked());
    if (!isMaximized() && !isFullScreen() && size() != keep) resize(keep);
}

// [UI-X4, EXM-*] The Component in the current tab, at the pose shown.
void MainWindow::exportMesh(const QString& format) {
    Tab* t = currentTab();
    if (!t) return;   // the menu is disabled without a Component tab
    auto project = projectFor(*t);
    QString dir = project->root.empty() ? QDir::homePath() : q(project->root);
    QString suggested = dir + "/" + q(leafOf(t->component)) + "." + format;
    QString filter = format == "stl"   ? "STL, one file per part (*.stl)"
                     : format == "obj" ? "OBJ with materials (*.obj)"
                                       : "HTML page with WebGL: parts, joint sliders, poses, cables (*.html)";
    QString file = QFileDialog::getSaveFileName(this, "Export " + q(t->component), suggested, filter);
    if (file.isEmpty()) return;
    if (QFileInfo(file).suffix().isEmpty()) file += "." + format;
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

// [SDF-1] The Component in the current tab, at home (joint positions are 0 there), into a folder named after the model.
void MainWindow::exportSdf() {
    Tab* t = currentTab();
    if (!t) return;
    auto project = projectFor(*t);
    QString start = project->root.empty() ? QDir::homePath() : q(project->root);
    QString dir = QFileDialog::getExistingDirectory(this, "Export " + q(t->component) + " as a Gazebo model: choose or create its folder "
                                                          "(the folder's name is the model's name)", start);
    if (dir.isEmpty()) return;
    api::SdfExportRequest req;
    req.component = t->component;
    req.directory = dir.toStdString();
    req.bom = &session_->bomStore();
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto r = api::exportSdf(*project, req);
    QApplication::restoreOverrideCursor();
    if (!r.ok) QMessageBox::warning(this, "Export Gazebo model", q(r.text));
    else if (!r.warnings.empty()) QMessageBox::warning(this, "Export Gazebo model: written, with warnings", q(r.text));
    else QMessageBox::information(this, "Export Gazebo model", q(r.text));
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

// [UI-S3] Find in 3D view (outline rows, the BOM's copies): as if double-clicked down to the item, so
// the rest is ghosted; the item selected and framed. An instance is entered itself; a body or anchor
// inside one enters the instances that hold it. Before the tab's scene is there, done when it arrives.
void MainWindow::findInView(const std::string& id, bool instance) {
    Tab* t = currentTab();
    if (!t) return;
    if (id.empty() || id == "root") {
        t->contextStack.clear();
        applyContext(*t);
        t->view->fitAll();
        return;
    }
    if (!t->view->hasDrawn(id)) {
        if (!t->shownProject) t->pendingFind = {{id, instance}};   // no scene yet
        return;
    }
    std::vector<std::string> stack;
    const std::string pre = "instance:";
    if (id.compare(0, pre.size(), pre) == 0) {
        const std::string path = id.substr(pre.size());
        for (size_t at = path.find('/'); at != std::string::npos; at = path.find('/', at + 1)) stack.push_back(path.substr(0, at));
        if (instance) stack.push_back(path);
    }
    t->contextStack = stack;
    applyContext(*t);
    t->view->setSelected(id);
    applyCentreOfMass(*t);
    t->view->fitTo(id);
    selectInOutline(id);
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
    applyAsPrinted(t);   // [PLAN-12] only the active parts are as printed
    applyCentreOfMass(t);
    backAction_->setEnabled(!t.contextStack.empty());
    homeAction_->setEnabled(!t.contextStack.empty());
}

void MainWindow::refreshAsPrinted() {
    const bool wanted = (asPrintedAction_ && asPrintedAction_->isChecked()) || (massAction_ && massAction_->isChecked());
    if (!wanted) return;
    auto cur = session_->revisions().current();
    auto project = cur.project;
    const slicer::Slicer& sl = slicer::current();
    // What the toolpaths depend on: the design (the parts' frames) and the files.
    std::string key = std::to_string(cur.id);
    std::vector<std::string> roots;
    for (auto& root : session_->bomStore().roots()) {
        auto d = session_->bomStore().get(root);
        if (!d || !d->snapshot || d->plan.groups.empty() || !project->component(root) || project->root.empty()) continue;
        roots.push_back(root);
        for (auto& g : d->plan.groups)
            for (int f = -1; f < 64; ++f) {   // the 3MF, then each bed's G-code [SLC-14]
                const std::string out = bom::groupFile(*project, root, g.name, sl.outputExtension());
                const QFileInfo fi(q(f < 0 ? bom::groupFile(*project, root, g.name, sl.projectExtension()) : slicer::bedOutputFile(out, f)));
                key += "|" + fi.filePath().toStdString() + "@" + std::to_string(fi.exists() ? fi.lastModified().toMSecsSinceEpoch() : 0);
                if (f > 0 && !fi.exists()) break;
            }
    }
    if (key == asPrintedKey_ || asPrintedRunning_) return;
    asPrintedRunning_ = true;
    std::map<std::string, bom::RootData> data;
    for (auto& r : roots) data[r] = *session_->bomStore().get(r);
    auto* w = new QFutureWatcher<std::map<std::string, std::shared_ptr<const bom::AsPrinted>>>(this);
    connect(w, &QFutureWatcher<std::map<std::string, std::shared_ptr<const bom::AsPrinted>>>::finished, this, [this, w, key] {
        asPrinted_ = w->result();
        slicedShapes_.clear();
        asPrintedKey_ = key;
        asPrintedRunning_ = false;
        w->deleteLater();
        setBusy(false);
        for (auto& t : tabList_) {
            applyAsPrinted(*t);
            applyCentreOfMass(*t);
        }
        refreshProblems();    // the notes go to the Problems dock too
        refreshAsPrinted();   // changed again meanwhile?
    });
    setBusy(true);
    w->setFuture(QtConcurrent::run([project, data] {
        std::map<std::string, std::shared_ptr<const bom::AsPrinted>> out;
        for (auto& [root, d] : data) out[root] = std::make_shared<const bom::AsPrinted>(bom::asPrinted(*project, d, root));
        return out;
    }));
}

void MainWindow::applyAsPrinted(Tab& t) {
    const bool on = asPrintedAction_ && asPrintedAction_->isChecked();
    if (!on) {
        if (!t.view->scene().toolpaths.empty()) t.view->setToolpaths({});
        t.view->setReplaced({});
        return;
    }
    std::set<int> shown;
    for (auto& [f, cb] : printFeatures_)
        if (cb->isChecked()) shown.insert(f);
    const float upTo = printUpTo_ ? float(printUpTo_->value()) / 100.0f : 1.0f;
    // A body's part: its Component, layer and body name; among variants, the one with this copy.
    std::map<std::string, std::vector<std::pair<const bom::Part*, std::string>>> parts;   // owner|layer|name -> (part, root)
    std::map<std::string, bom::RootData> datas;
    for (auto& [root, ap] : asPrinted_) {
        auto d = session_->bomStore().get(root);
        if (d && d->snapshot) datas[root] = std::move(*d);
    }
    for (auto& [root, d] : datas)
        for (auto& p : d.snapshot->parts)
            if (bom::isPrinted(p)) parts[p.component + "|" + p.layer + "|" + p.body].push_back({&p, root});
    std::vector<SceneToolpaths> paths;
    std::set<std::string> replaced;
    double grams = 0, mm = 0, support = 0;
    bool unknownGrams = false, stale = false;
    std::set<std::string> groups;
    std::map<std::string, std::pair<const bom::PrintedPart*, int>> sources;   // part id -> its G-code, copies shown
    int shownParts = 0;
    for (auto& b : t.view->scene().bodies) {
        // The active parts only: all at Home, those of the entered instance deeper in the tree.
        if (b.owner.empty() || b.construction || !t.view->inContext(b.id)) continue;
        auto it = parts.find(b.owner + "|" + b.layer + "|" + b.name);
        if (it == parts.end()) continue;
        const bom::PrintedPart* pp = nullptr;
        // [BOM-10] Only on a body of the shape that was sliced (not, say, its mirror image: a stale BOM).
        auto isSliced = [&](const bom::PrintedPart& cand) {
            auto key = std::make_pair(b.id, &cand);
            auto c = slicedShapes_.find(key);
            if (c == slicedShapes_.end()) c = slicedShapes_.emplace(key, bom::slicedShape(cand, b.mesh)).first;
            return c->second;
        };
        auto pick = [&](bool exact) {
            for (auto& [p, root] : it->second) {
                const auto& ap = asPrinted_.at(root);
                auto f = ap->parts.find(p->id);
                if (f == ap->parts.end()) continue;
                const bool has = std::find(p->copies.begin(), p->copies.end(), b.instance) != p->copies.end();
                if (exact && has) return isSliced(f->second) ? &f->second : nullptr;
                if (!exact && isSliced(f->second)) return &f->second;   // a Component alone: the part of that shape
            }
            return static_cast<const bom::PrintedPart*>(nullptr);
        };
        bool named = false;   // a copy of the product: its own part decides
        if (asPrinted_.count(t.component))
            for (auto& [p, root] : it->second) named |= std::find(p->copies.begin(), p->copies.end(), b.instance) != p->copies.end();
        pp = pick(named);
        if (!pp) continue;
        SceneToolpaths sp;
        sp.id = "toolpaths:" + b.id;
        sp.xyz.reserve(pp->segments.size() * 6);
        sp.rgb.reserve(pp->segments.size() * 6);
        for (size_t i = 0; i < pp->segments.size(); ++i) {
            const auto& sg = pp->segments[i];
            if (!shown.count(int(sg.feature))) continue;
            if (upTo < 1 && pp->bedZ[i] > upTo * pp->height + 1e-3) continue;
            const QVector3D a = b.frame.map(QVector3D(sg.a[0], sg.a[1], sg.a[2])), c = b.frame.map(QVector3D(sg.b[0], sg.b[1], sg.b[2]));
            const auto col = slicer::featureColour(sg.feature);
            sp.xyz.insert(sp.xyz.end(), {a.x(), a.y(), a.z(), c.x(), c.y(), c.z()});
            sp.rgb.insert(sp.rgb.end(), {col[0], col[1], col[2], col[0], col[1], col[2]});
        }
        paths.push_back(std::move(sp));
        replaced.insert(b.id);
        ++shownParts;
        mm += pp->filamentMm;
        support += pp->supportMm;
        if (pp->grams < 0) unknownGrams = true;
        else grams += pp->grams;
        stale |= pp->stale;
        groups.insert(pp->group);
        auto& src = sources[pp->part];
        src.first = pp;
        ++src.second;
    }
    t.view->setToolpaths(std::move(paths));
    t.view->setReplaced(replaced);
    if (&t != currentTab() || !printFigures_) return;
    // The figures: the shown parts (each copy counted), and their groups' G-codes as a whole.
    QString text;
    if (asPrintedRunning_ && asPrinted_.empty()) text = "<i>Reading the G-code...</i>";
    else if (!shownParts) text = "No sliced part here: slice its print groups in View > Print Plan.";
    else {
        text = QString("<b>%1 sliced part%2 shown</b>: %3%4 m of filament").arg(shownParts).arg(shownParts == 1 ? "" : "s")
                   .arg(unknownGrams ? QString() : QString::number(grams, 'f', 1) + " g, ").arg(mm / 1000, 0, 'f', 2);
        if (support > 0) text += QString(", plus %1 m for their supports").arg(support / 1000, 0, 'f', 2);
        text += ".";
        if (stale) text += "<br><span style='color:#A06000'>Some G-code is older than its 3MF: slice again.</span>";
        for (auto& [root, ap] : asPrinted_)
            for (auto& g : groups)
                if (auto s = ap->summaries.find(g); s != ap->summaries.end())
                    text += "<br>Group <b>" + q(g).toHtmlEscaped() + "</b>: " + q(s->second.text()).toHtmlEscaped();
        // Where each shown part's toolpaths come from: its group and bed.
        text += "<br>";
        for (auto& [id, src] : sources) {
            const auto colons = id.rfind("::");
            const std::string shortId = colons == std::string::npos ? id : id.substr(colons + 2);
            const bom::PrintedPart& pp = *src.first;
            std::string from = pp.group + (pp.beds > 1 ? ", bed " + std::to_string(pp.bed + 1) : "");
            text += "<br>" + q(shortId + " from " + from).toHtmlEscaped() +
                    (pp.stale ? " <span style='color:#A06000'>(older than its 3MF)</span>" : "");
        }
    }
    for (auto& [root, ap] : asPrinted_)
        for (auto& n : ap->notes) text += "<br><span style='color:#A06000'>" + q(n).toHtmlEscaped() + "</span>";
    printFigures_->setText(text);
}

void MainWindow::applyCentreOfMass(Tab& t) {
    if (!massAction_ || !massAction_->isChecked()) {
        t.view->setMarker(std::nullopt);
        if (statusMass_ && &t == currentTab()) statusMass_->clear();
        return;
    }
    // What it is of: the selection (an instance or a body), else the active parts.
    const std::string sel = t.view->selectedId();
    auto under = [](const std::string& id, const std::string& s) {
        return id == s || (id.size() > s.size() && id.compare(0, s.size(), s) == 0 && (id[s.size()] == '/' || id[s.size()] == '#'));
    };
    std::vector<bom::MassBody> bodies;
    std::vector<geom::Mesh> worldless;   // (meshes are already in world coordinates in the scene)
    float groundZ = std::numeric_limits<float>::max();
    for (auto& b : t.view->scene().bodies) {
        for (size_t k = 2; k < b.mesh.positions.size(); k += 3) groundZ = std::min(groundZ, b.mesh.positions[k]);
        if (b.owner.empty()) continue;
        if (!sel.empty() ? !under(b.id, sel) : !t.view->inContext(b.id)) continue;
        bom::MassBody mb;
        mb.owner = b.owner;
        mb.layer = b.layer;
        mb.name = b.name;
        mb.instance = b.instance;
        for (int i = 0; i < 3; ++i) {
            mb.t[i] = b.frame(i, 3);
            for (int j = 0; j < 3; ++j) mb.R(i, j) = b.frame(i, j);
        }
        mb.mesh = &b.mesh;
        mb.skip = b.construction;
        mb.route = b.kind == "route";
        bodies.push_back(mb);
    }
    std::map<std::string, bom::RootData> products;
    for (auto& root : session_->bomStore().roots())
        if (auto d = session_->bomStore().get(root); d && d->snapshot) products[root] = std::move(*d);
    const bom::MassResult m = bom::massProperties(*session_->revisions().current().project, t.component, bodies, products, asPrinted_);
    QString label = q(m.text());
    if (asPrintedRunning_ && asPrinted_.empty()) label += " (reading the G-code...)";
    if (m.known.empty()) t.view->setMarker(std::nullopt);
    else
        t.view->setMarker(View3D::Marker{QVector3D(float(m.centre.x()), float(m.centre.y()), float(m.centre.z())),
                                         groundZ == std::numeric_limits<float>::max() ? 0.0f : groundZ, label});
    if (&t != currentTab()) return;
    if (!statusMass_) {
        statusMass_ = new QLabel;
        statusBar()->addPermanentWidget(statusMass_);
    }
    QString tip = "Centre of mass of " + (sel.empty() ? QString(t.contextStack.empty() ? "everything shown" : "the entered instance")
                                                       : "the selection " + q(sel)) + ": known masses only.";
    for (auto& k : m.known) tip += "\n  " + q(k.what) + ": " + QString::number(k.grams, 'f', 2) + " g (" + q(k.source) + ")";
    if (!m.unknown.empty()) {
        tip += "\nUnknown (not counted):";
        for (auto& u : m.unknown) tip += "\n  " + q(u);
    }
    if (m.cables) tip += "\nCables are not counted.";
    statusMass_->setText("Centre of mass: " + label + (m.known.empty() ? " (nothing known)" : ""));
    statusMass_->setToolTip(tip);
}

} // namespace rc::app
