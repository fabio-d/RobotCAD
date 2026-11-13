#include "app/MainWindow.h"

#include "app/Scene.h"
#include "eval/Validate.h"
#include "expr/Units.h"
#include "io/ProjectIO.h"

#include <QAction>
#include <QApplication>
#include <QDockWidget>
#include <QFutureWatcher>
#include <QHBoxLayout>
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

QIcon swatch(const QString& colour) {
    QPixmap pm(14, 14);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setBrush(QColor(colour));
    p.setPen(QColor("#404040"));
    p.drawRect(1, 1, 12, 12);
    return QIcon(pm);
}

QIcon letterIcon(const QString& letter, const QColor& colour) {
    QPixmap pm(16, 16);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.setBrush(colour);
    p.setPen(Qt::NoPen);
    p.drawRoundedRect(0, 0, 16, 16, 3, 3);
    p.setPen(Qt::white);
    QFont f;
    f.setPixelSize(11);
    f.setBold(true);
    p.setFont(f);
    p.drawText(QRect(0, 0, 16, 16), Qt::AlignCenter, letter);
    return QIcon(pm);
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
    showHidden_ = new QToolButton;
    showHidden_->setText("Show hidden");
    showHidden_->setCheckable(true);
    showHidden_->setToolTip("Show the private members of child instances. "
                            "Uncheck an item in the outline to hide it in the 3D view; that is view state only.");
    bar->addWidget(showHidden_);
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

    monitor_ = new MonitorWindow(session_, this);
    connect(monitor_, &MonitorWindow::openRevision, this, [this](int rev) {
        auto* t = currentTab();
        openComponent(t ? q(t->component) : "Main", rev);
        raise();
    });

    // Menus and tool bar.
    auto* file = menuBar()->addMenu("&File");
    auto* saveAct = file->addAction("&Save", QKeySequence::Save, this, &MainWindow::save);
    saveAct->setToolTip("Write the current revision to disk (outside git mode)");
    file->addSeparator();
    file->addAction("&Quit", QKeySequence::Quit, this, &QWidget::close);
    auto* view = menuBar()->addMenu("&View");
    view->addAction("MCP &Monitor", QKeySequence("Ctrl+M"), monitor_, [this] {
        monitor_->show();
        monitor_->raise();
    });
    view->addAction("Show &source...", QKeySequence("Ctrl+U"), this, &MainWindow::showSource);
    view->addSeparator();
    view->addAction("Fit all", QKeySequence("F"), this, [this] { if (auto* t = currentTab()) t->view->fitAll(); });
    for (auto [name, key] : {std::pair{"Isometric", "1"}, {"Front", "2"}, {"Top", "3"}, {"Right", "4"}})
        view->addAction(name, QKeySequence(key), this, [this, n = QString(name).toLower()] {
            if (auto* t = currentTab()) t->view->setStandardView(n == "isometric" ? "iso" : n);
        });
    auto* help = menuBar()->addMenu("&Help");
    help->addAction("Read me first", this, &MainWindow::showReadMeFirst);
    auto* tb = addToolBar("Main");
    tb->setObjectName("main_toolbar");
    tb->addAction(saveAct);
    tb->addAction("Monitor", this, [this] { monitor_->show(); monitor_->raise(); });

    statusMcp_ = new QLabel;
    statusRevision_ = new QLabel;
    statusSaved_ = new QLabel;
    statusBar()->addPermanentWidget(statusSaved_);
    statusBar()->addPermanentWidget(statusRevision_);
    statusBar()->addPermanentWidget(statusMcp_);

    connect(session_, &script::Session::revisionChanged, this, &MainWindow::onRevisionChanged, Qt::QueuedConnection);
    connect(tabs_, &QTabWidget::currentChanged, this, &MainWindow::onTabChanged);
    connect(tabs_, &QTabWidget::tabCloseRequested, this, [this](int i) {
        QWidget* page = tabs_->widget(i);
        tabs_->removeTab(i);
        tabList_.erase(std::remove_if(tabList_.begin(), tabList_.end(), [page](auto& t) { return t->page == page; }),
                       tabList_.end());
        page->deleteLater();
    });
    connect(tree_, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* it) {
        if (it->data(0, Qt::UserRole + 1).toString() == "component") openComponent(it->data(0, Qt::UserRole).toString());
    });
    connect(tree_, &QWidget::customContextMenuRequested, this, [this](const QPoint& p) {
        auto* it = tree_->itemAt(p);
        if (!it || it->data(0, Qt::UserRole + 1).toString() != "component") return;
        QMenu m;
        m.addAction("Open", this, [this, it] { openComponent(it->data(0, Qt::UserRole).toString()); });
        m.addAction("Add to favourites", this, [this, it] {
            QString qn = it->data(0, Qt::UserRole).toString();
            if (favourites_->findItems(qn, Qt::MatchExactly).isEmpty()) favourites_->addItem(qn);
        });
        m.exec(tree_->viewport()->mapToGlobal(p));
    });
    connect(favourites_, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* it) { openComponent(it->text()); });
    connect(outline_, &QTreeWidget::itemChanged, this, &MainWindow::onOutlineChanged);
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
    if (t.pinnedRevision)
        if (auto r = session_->revisions().get(t.pinnedRevision)) return r->project;
    return session_->revisions().current().project;
}

void MainWindow::openComponent(const QString& qn, int pinnedRevision) {
    for (auto& t : tabList_)
        if (q(t->component) == qn && t->pinnedRevision == pinnedRevision) {
            tabs_->setCurrentWidget(t->page);
            return;
        }
    auto tab = std::make_unique<Tab>();
    tab->component = qn.toStdString();
    tab->pinnedRevision = pinnedRevision;
    tab->view = new View3D;
    tab->page = tab->view;
    connect(tab->view, &View3D::hovered, this, [this](const QString& t) {
        statusBar()->showMessage(t.section('\n', 0, 0));
    });
    QString title = qn + (pinnedRevision ? QString(" @ #%1").arg(pinnedRevision) : QString());
    Tab* raw = tab.get();
    tabList_.push_back(std::move(tab));
    tabs_->addTab(raw->page, title);
    tabs_->setCurrentWidget(raw->page);
    refreshTab(*raw, false);
    onTabChanged();
}

void MainWindow::refreshTab(Tab& t, bool keepCamera) {
    auto project = projectFor(t);
    tabProblems_.clear();
    if (!project->component(t.component)) {
        t.view->setScene({}, keepCamera);
        return;
    }
    Scene scene = buildScene(*project, t.component, tabProblems_);
    t.view->setScene(std::move(scene), keepCamera);
}

void MainWindow::onRevisionChanged() {
    refreshTree();
    for (auto& t : tabList_)
        if (!t->pinnedRevision) refreshTab(*t, true);
    onTabChanged();
    refreshStatus();
}

void MainWindow::onTabChanged() {
    refreshOutline();
    refreshProblems();
    refreshInspector();
    refreshSource();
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
    QString title = q(t->component) + (t->pinnedRevision ? QString(" @ #%1").arg(t->pinnedRevision) : QString());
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
        if (parent) parent->addChild(it);
        else tree_->addTopLevelItem(it);
        folders[path] = it;
        return it;
    };
    auto add = [&](const std::string& qn, QTreeWidgetItem* it) {
        QTreeWidgetItem* parent = folderItem(q(folderOf(qn)));
        if (parent) parent->addChild(it);
        else tree_->addTopLevelItem(it);
    };
    for (auto& [qn, c] : project->components) {
        auto* it = new QTreeWidgetItem({q(leafOf(qn))});
        // Template Components look different from non-template ones [UI-L1, US-23].
        it->setIcon(0, c->isTemplate() ? letterIcon("T", QColor("#8050C0")) : letterIcon("C", QColor("#3070C0")));
        it->setToolTip(0, q(qn + (c->isTemplate() ? " (template Component)" : " (Component)") + "\n" + c->doc));
        it->setData(0, Qt::UserRole, q(qn));
        it->setData(0, Qt::UserRole + 1, "component");
        add(qn, it);
    }
    for (auto& [qn, m] : project->materials) {
        auto* it = new QTreeWidgetItem({q(leafOf(qn))});
        it->setIcon(0, swatch(q(m->colour)));
        it->setToolTip(0, q(qn + " (material " + m->colour + ")\n" + m->doc));
        it->setData(0, Qt::UserRole + 1, "material");
        add(qn, it);
    }
    for (auto& f : project->unknownFiles) {
        auto* it = new QTreeWidgetItem({q(f)});
        it->setIcon(0, letterIcon("?", QColor("#A08020")));
        it->setToolTip(0, "A file the program does not know. It belongs to the project directory and is kept.");
        tree_->addTopLevelItem(it);
    }
    tree_->expandAll();
}

void MainWindow::refreshOutline() {
    updatingOutline_ = true;
    outline_->clear();
    Tab* t = currentTab();
    if (!t) { updatingOutline_ = false; return; }
    auto project = projectFor(*t);
    const Component* c = project->component(t->component);
    if (!c) { updatingOutline_ = false; return; }
    const auto& rv = project->resolvedFor(t->component);
    auto group = [&](const QString& name) {
        auto* g = new QTreeWidgetItem({name});
        QFont f = g->font(0);
        f.setBold(true);
        g->setFont(0, f);
        outline_->addTopLevelItem(g);
        return g;
    };
    auto item = [&](QTreeWidgetItem* parent, const std::string& name, const QString& detail, const std::string& doc,
                    const std::string& id) {
        auto* it = new QTreeWidgetItem({q(name), detail});
        it->setToolTip(0, q(name + (doc.empty() ? "" : "\n" + doc)));
        it->setToolTip(1, it->toolTip(0));
        if (!id.empty()) {
            it->setData(0, Qt::UserRole, q(id));
            it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
            it->setCheckState(0, Qt::Checked);
        } else {
            it->setFlags(it->flags() & ~Qt::ItemIsUserCheckable);
        }
        parent->addChild(it);
        return it;
    };
    auto exposed = [&](const std::string& kind, const std::string& n) {
        QString s;
        for (auto& e : c->exposures)
            if (e.kind == kind && e.member == n) s += (s.isEmpty() ? "  exposed as " : ", ") + q(e.as);
        return s;
    };
    if (!c->parameters.empty()) {
        auto* g = group("Parameters");
        for (auto& p : c->parameters) item(g, p.name, q(p.type + " = " + p.defaultText), p.doc, "");
    }
    if (!c->dimensions.empty()) {
        auto* g = group("Dimensions");
        for (auto& d : c->dimensions) {
            auto u = expr::parseUnitSpec(d.unit);
            auto it = rv.values.find(d.name);
            double v = (it == rv.values.end() ? d.defaultValue : it->second) / (u ? u->factor : 1);
            item(g, d.name, QString::number(v, 'g', 8) + " " + q(d.unit) + exposed("dimension", d.name), d.doc, "");
        }
    }
    {
        auto* g = group("Anchors");
        item(g, "origin", "frame", "The Component's own frame", "anchor:origin");
        for (auto& a : c->anchors) item(g, a.name, q(a.type + ": " + a.definition) + exposed("anchor", a.name), a.doc, "anchor:" + a.name);
    }
    if (!c->layers.empty()) {
        auto* g = group("Layers");
        for (auto& l : c->layers)
        {
            std::string merge;
            for (auto& m : l.merge) merge += (merge.empty() ? "  merges " : ", ") + m;
            item(g, l.name, q((l.kind == "material" ? l.material : "construction, " + l.role) + merge) + exposed("layer", l.name), l.doc,
                 "layer:" + l.name);
        }
    }
    if (!c->sketches.empty()) {
        auto* g = group("Sketches");
        for (auto& s : c->sketches) {
            auto* si = item(g, s.name, q("on " + s.plane), s.doc, "sketch:" + s.name);
            for (auto& e : s.entities)
                item(si, e.name, QString(entityKindName(e.kind)) + (e.construction ? " (construction)" : ""), e.doc,
                     "entity:" + s.name + "." + e.name);
            if (!s.constraints.empty()) {
                // [UI-L2, US-15] Constraints are listed.
                auto* ci = new QTreeWidgetItem({"constraints", QString::number(s.constraints.size())});
                si->addChild(ci);
                for (auto& k : s.constraints) {
                    std::string refs;
                    for (auto& r : k.refs) refs += (refs.empty() ? "" : ", ") + r;
                    item(ci, k.name, q(k.type + (refs.empty() ? "" : "(" + refs + ")") + (k.value.empty() ? "" : " " + k.value)), k.doc, "");
                }
            }
        }
    }
    if (!c->instances.empty()) {
        // [UI-L*] Instances, recursively, each with a visibility checkbox for its subtree.
        auto* g = group("Instances");
        std::function<void(QTreeWidgetItem*, const Component&, const std::string&, int)> addInstances =
            [&](QTreeWidgetItem* parent, const Component& owner, const std::string& prefix, int depth) {
                for (auto& in : owner.instances) {
                    std::string path = prefix.empty() ? in.name : prefix + "/" + in.name;
                    QString detail = q(in.component) + (in.reference ? " (reference)" : "");
                    auto* it = item(parent, in.name, detail, in.doc, "instance:" + path);
                    const Component* cc = project->component(in.component);
                    if (!cc) continue;
                    // The instance's own layers, each hideable: construction operands deep in
                    // the tree can be switched off without hiding the whole instance.
                    for (auto& l : cc->layers) {
                        std::string into;
                        if (depth == 0)
                            for (auto& pl : c->layers)
                                for (auto& m : pl.merge)
                                    if (m == in.name + "." + l.name) into = pl.name;
                        QString what = q(l.kind == "material" ? l.material : "construction, " + l.role);
                        if (!into.empty()) what += q("  (merged into this Component's layer " + into + ")");
                        auto* li = item(it, l.name, what, l.doc, into.empty() ? "instance:" + path + "/" + l.name : "");
                        if (l.kind == "construction") {
                            QFont f = li->font(0);
                            f.setItalic(true);
                            li->setFont(0, f);
                            li->setFont(1, f);
                        }
                    }
                    // Its exposed anchors (drawn for direct instances, where mates use them), each hideable.
                    if (depth == 0)
                        for (auto& e : cc->exposures) {
                            if (e.kind != "anchor") continue;
                            const Anchor* an = cc->anchor(e.member);
                            auto* ai = item(it, e.as, q("anchor" + (an ? ", " + an->type : std::string()) +
                                                         (e.member != e.as ? " (" + e.member + ")" : std::string())),
                                            an ? an->doc : std::string(), "instance:" + path + "/anchor:" + e.as);
                            (void)ai;
                        }
                    if (depth < 8) addInstances(it, *cc, path, depth + 1);
                }
            };
        addInstances(g, *c, "", 0);
    }
    if (!c->features.empty()) {
        auto* g = group("Features");
        for (auto& f : c->features) item(g, f.name, q(f.type + " of " + f.sketch + " into " + f.layer), f.doc, "");
    }
    if (!c->modifiers.empty()) {
        auto* g = group("Modifiers");
        for (auto& m : c->modifiers) {
            std::string t;
            for (auto& x : m.targets) t += (t.empty() ? "" : ", ") + x;
            item(g, m.name, q(m.op + " " + m.operand + " from " + t), m.doc, "");
        }
    }
    if (!c->constraints.empty()) {
        auto* g = group("Constraints");
        for (auto& k : c->constraints) {
            std::string refs;
            for (auto& r : k.refs) refs += (refs.empty() ? "" : ", ") + r;
            item(g, k.name, q(k.type + (refs.empty() ? "" : "(" + refs + ")") + (k.value.empty() ? "" : " " + k.value)), k.doc, "");
        }
    }
    if (!c->checks.empty()) {
        auto* g = group("Checks");
        for (auto& ch : c->checks) item(g, ch.name, q(ch.expression), ch.doc, "");
    }
    outline_->expandToDepth(1);
    updatingOutline_ = false;
}

void MainWindow::onOutlineChanged(QTreeWidgetItem*) {
    if (!updatingOutline_) applyVisibility();
}

void MainWindow::applyVisibility() {
    Tab* t = currentTab();
    if (!t) return;
    std::set<std::string> hidden;
    std::function<void(QTreeWidgetItem*, bool)> walk = [&](QTreeWidgetItem* it, bool parentHidden) {
        // Only rows that show a checkbox count. QTreeWidgetItem is user-checkable by default, and a row
        // without check-state data reports Unchecked, which would hide everything below a group row.
        bool hasCheckbox = it->data(0, Qt::CheckStateRole).isValid();
        bool h = parentHidden || (hasCheckbox && it->checkState(0) == Qt::Unchecked);
        std::string id = it->data(0, Qt::UserRole).toString().toStdString();
        if (h && !id.empty()) hidden.insert(id);
        for (int i = 0; i < it->childCount(); ++i) walk(it->child(i), h);
    };
    for (int i = 0; i < outline_->topLevelItemCount(); ++i) walk(outline_->topLevelItem(i), false);
    t->view->setHidden(hidden);
}

void MainWindow::refreshProblems() {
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
    if (!t) return;
    auto project = projectFor(*t);
    if (!project->component(t->component)) return;
    for (auto& p : eval::validateComponent(*project, t->component)) add(p);
    try {
        eval::ComponentSystem cs(*project, *project->component(t->component), project->resolvedFor(t->component));
        auto d = cs.dofReport();
        for (auto& g : d.groups) {
            Problem p;
            p.severity = Severity::Info;
            p.code = "design_dof";
            p.message = "design DOF: " + g.text;
            p.members = g.members;
            add(p);
        }
    } catch (const Rejection&) {
    }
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
    inspector_->setRowCount(0);
    dofLabel_->clear();
    Tab* t = currentTab();
    if (!t) return;
    auto project = projectFor(*t);
    const Component* c = project->component(t->component);
    if (!c) return;
    try {
        eval::ComponentSystem cs(*project, *c, project->resolvedFor(t->component));
        auto d = cs.dofReport();
        dofLabel_->setText(q("<b>" + t->component + "</b><br>" + d.text("")).toHtmlEscaped().replace("&lt;b&gt;", "<b>")
                               .replace("&lt;/b&gt;", "</b>").replace("&lt;br&gt;", "<br>").replace("\n", "<br>"));
        for (auto& u : cs.system().unknowns) {
            if (u.role == solver::UnknownRole::Aux) continue;
            std::string unit = u.angle ? "deg" : "mm";
            double v = u.angle ? u.value * 180 / 3.14159265358979323846 : u.value;
            if (auto dim = c->dimension(u.path)) {
                unit = dim->unit;
                auto ui = expr::parseUnitSpec(unit);
                v = u.value / (ui ? ui->factor : 1);
            }
            int row = inspector_->rowCount();
            inspector_->insertRow(row);
            inspector_->setItem(row, 0, new QTableWidgetItem(q(u.path)));
            inspector_->setItem(row, 1, new QTableWidgetItem(QString::number(v, 'g', 10)));
            inspector_->setItem(row, 2, new QTableWidgetItem(q(unit)));
        }
    } catch (const Rejection& r) {
        dofLabel_->setText(q(r.problem.message));
    }
}

void MainWindow::refreshStatus() {
    statusMcp_->setText("MCP: " + server_->url());
    auto cur = session_->revisions().current();
    statusRevision_->setText(QString("revision #%1").arg(cur.id));
    if (session_->gitMode()) statusSaved_->setText("git mode");
    else statusSaved_->setText(session_->unsaved() ? "<b style='color:#B02020'>unsaved</b>" : "saved");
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

void MainWindow::showReadMeFirst() {
    // [TERM-3] The caution on "part" appears early in the UI help.
    QMessageBox::information(
        this, "Read me first",
        "<p><b>A Component is not a part.</b> A Component is a reusable definition, like a class. A <i>part</i> is "
        "one body in a material layer: a real, manufactured piece.</p>"
        "<p>The design is authored by an AI model through MCP. This window is for watching, inspecting and "
        "verifying; it does not edit the design. Saving writes the current revision to disk.</p>"
        "<p>Expose (make public to a parent) is not export (write a file). A mate (rigid) is not a joint "
        "(leaves motion). An anchor is not a Bezier control point.</p>"
        "<p>Connect your MCP client to <tt>" + server_->url() + "</tt>.</p>");
}

} // namespace rc::app
