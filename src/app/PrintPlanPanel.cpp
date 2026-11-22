#include "app/PrintPlanPanel.h"

#include "api/PrintExport.h"
#include "app/View3D.h"
#include "io/Zip.h"
#include "slicer/Slicer.h"

#include <QApplication>
#include <QDateTime>
#include <QDir>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDrag>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QMimeData>
#include <QPainter>
#include <QPainterPath>
#include <QProcess>
#include <QSplitter>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrentRun>

#include <cmath>
#include <map>
#include <set>

namespace rc::app {

namespace {

QString q(const std::string& s) { return QString::fromStdString(s); }
const char* kMime = "application/x-robotcad-plan-part";
constexpr int kGroupRole = Qt::UserRole;        // group name ("" = Ungrouped)
constexpr int kUngroupedRole = Qt::UserRole + 1;
constexpr int kPartRole = Qt::UserRole;
constexpr int kCountRole = Qt::UserRole + 1;
const QSize kIcon(96, 96);

// The parts list: drags a part (its id and the group it is in).
class PartList : public QListWidget {
public:
    std::string group;   // the group shown ("" = Ungrouped)
    using QListWidget::QListWidget;

protected:
    QStringList mimeTypes() const override { return {kMime}; }
    QMimeData* mimeData(const QList<QListWidgetItem*>& items) const override {
        if (items.isEmpty()) return nullptr;
        auto* m = new QMimeData;
        m->setData(kMime, (items.front()->data(kPartRole).toString() + "\n" + q(group)).toUtf8());
        return m;
    }
};

// The groups list: takes a dropped part onto a group (or Ungrouped).
class GroupList : public QListWidget {
public:
    std::function<void(const std::string& part, const std::string& from, const std::string& to)> dropped;
    using QListWidget::QListWidget;

protected:
    void dragEnterEvent(QDragEnterEvent* e) override {
        if (e->mimeData()->hasFormat(kMime)) e->acceptProposedAction();
    }
    void dragMoveEvent(QDragMoveEvent* e) override {
        QListWidgetItem* it = itemAt(e->position().toPoint());
        if (e->mimeData()->hasFormat(kMime) && it) {
            const QStringList d = QString::fromUtf8(e->mimeData()->data(kMime)).split('\n');
            if (d.size() == 2 && d[1] != it->data(kGroupRole).toString()) {
                e->acceptProposedAction();
                return;
            }
        }
        e->ignore();
    }
    void dropEvent(QDropEvent* e) override {
        QListWidgetItem* it = itemAt(e->position().toPoint());
        const QStringList d = QString::fromUtf8(e->mimeData()->data(kMime)).split('\n');
        if (!it || d.size() != 2) return;
        e->acceptProposedAction();
        const std::string part = d[0].toStdString(), from = d[1].toStdString(), to = it->data(kGroupRole).toString().toStdString();
        if (dropped && from != to) QMetaObject::invokeMethod(this, [=, this] { dropped(part, from, to); }, Qt::QueuedConnection);
    }
};

QColor stateColour(bom::FileState s) {
    switch (s) {
    case bom::FileState::Ready: return QColor("#2E9E44");
    case bom::FileState::OutOfDate: return QColor("#D08A00");
    case bom::FileState::NotExported: return QColor("#9A9A9A");
    case bom::FileState::Checking: return QColor("#3C7DD9");
    case bom::FileState::Unknown: return QColor("#C03030");
    }
    return Qt::gray;
}

// A flat-shaded body of a project object under a build item's transform, with its sharp edges.
SceneBody itemBody(const slicer::ProjectObject& o, const std::array<double, 12>& t, const std::string& id, const QColor& colour) {
    SceneBody b;
    b.id = id;
    b.label = o.name;
    b.colour = colour;
    auto world = [&](const std::array<float, 3>& v) {
        return QVector3D(float(v[0] * t[0] + v[1] * t[3] + v[2] * t[6] + t[9]), float(v[0] * t[1] + v[1] * t[4] + v[2] * t[7] + t[10]),
                         float(v[0] * t[2] + v[1] * t[5] + v[2] * t[8] + t[11]));
    };
    std::vector<QVector3D> w(o.vertices.size());
    for (size_t i = 0; i < w.size(); ++i) w[i] = world(o.vertices[i]);
    std::vector<QVector3D> normals(o.triangles.size());
    for (size_t i = 0; i < o.triangles.size(); ++i) {
        const auto& tr = o.triangles[i];
        normals[i] = QVector3D::normal(w[tr[0]], w[tr[1]], w[tr[2]]);
        for (int k = 0; k < 3; ++k) {
            const QVector3D& p = w[tr[size_t(k)]];
            b.mesh.positions.insert(b.mesh.positions.end(), {p.x(), p.y(), p.z()});
            b.mesh.normals.insert(b.mesh.normals.end(), {normals[i].x(), normals[i].y(), normals[i].z()});
            b.mesh.indices.push_back(unsigned(i * 3 + size_t(k)));
        }
    }
    // Sharp edges (more than 30 degrees) and open ones.
    std::map<std::pair<unsigned, unsigned>, std::vector<size_t>> edges;
    for (size_t i = 0; i < o.triangles.size(); ++i)
        for (int k = 0; k < 3; ++k) {
            unsigned a = o.triangles[i][size_t(k)], c = o.triangles[i][size_t((k + 1) % 3)];
            edges[{std::min(a, c), std::max(a, c)}].push_back(i);
        }
    for (auto& [e, ts] : edges)
        if (ts.size() != 2 || QVector3D::dotProduct(normals[ts[0]], normals[ts[1]]) < 0.866f)
            b.mesh.edges.push_back({w[e.first].x(), w[e.first].y(), w[e.first].z(), w[e.second].x(), w[e.second].y(), w[e.second].z()});
    return b;
}

// The bed: a thin plate with a 50 mm grid.
// [SLC-14] Bed `index` (0 = the first) of several, at `offset` from the first.
SceneBody bedBody(const std::array<double, 3>& bed, int index = 0, std::array<double, 2> offset = {0, 0}) {
    SceneBody b;
    b.id = index == 0 ? "bed" : "bed:" + std::to_string(index + 1);
    b.label = (index == 0 ? std::string("bed ") : "bed " + std::to_string(index + 1) + ": ") + std::to_string(int(bed[0])) + " x " +
              std::to_string(int(bed[1])) + " mm";
    b.colour = QColor("#D8D8D8");
    const float W = float(bed[0]), D = float(bed[1]), z = -0.2f, X = float(offset[0]), Y = float(offset[1]);
    b.mesh.positions = {X, Y, z, X + W, Y, z, X + W, Y + D, z, X, Y + D, z};
    b.mesh.normals = {0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1};
    b.mesh.indices = {0, 1, 2, 0, 2, 3};
    b.mesh.edges.push_back({X, Y, 0, X + W, Y, 0, X + W, Y + D, 0, X, Y + D, 0, X, Y, 0});
    for (float x = 50; x < W; x += 50) b.mesh.edges.push_back({X + x, Y, 0, X + x, Y + D, 0});
    for (float y = 50; y < D; y += 50) b.mesh.edges.push_back({X, Y + y, 0, X + W, Y + y, 0});
    return b;
}

bool isBedBody(const std::string& id) { return id == "bed" || id.rfind("bed:", 0) == 0; }

} // namespace



PrintPlanPanel::PrintPlanPanel(script::Session* session, QWidget* parent) : QWidget(parent), session_(session) {
    auto* l = new QVBoxLayout(this);
    auto* top = new QHBoxLayout;
    top->addWidget(new QLabel("Product:"));
    roots_ = new QComboBox;
    roots_->setMinimumWidth(200);
    top->addWidget(roots_);
    top->addStretch();
    l->addLayout(top);

    auto* frame = new QFrame;
    frame->setStyleSheet("QFrame { background: #FFE6A8; border-radius: 4px; }");
    auto* bl = new QHBoxLayout(frame);
    bannerText_ = new QLabel;
    bannerText_->setWordWrap(true);
    bl->addWidget(bannerText_, 1);
    update_ = new QPushButton("Update");
    bl->addWidget(update_);
    banner_ = frame;
    l->addWidget(banner_);

    // Top: the selected group's bed. Bottom: groups | details.
    auto* vsplit = new QSplitter(Qt::Vertical);
    vsplit->setObjectName("printPlanSplit");
    auto* bedBox = new QWidget;
    auto* bv = new QVBoxLayout(bedBox);
    bv->setContentsMargins(0, 0, 0, 0);
    bed_ = new View3D;
    bed_->setObjectName("bed");
    bv->addWidget(bed_, 1);
    auto* noteRow = new QHBoxLayout;
    bedNote_ = new QLabel;
    bedNote_->setObjectName("bedNote");
    bedNote_->setStyleSheet("color: #555");
    noteRow->addWidget(bedNote_, 1);
    viewer_ = new QPushButton("Show in G-code viewer");
    viewer_->setObjectName("viewer");
    viewer_->setToolTip("Open the group's G-code in the slicer's own viewer, to check it");
    noteRow->addWidget(viewer_);
    viewerRow_ = noteRow;   // [SLC-14] one more button per other bed, added by showBed
    bv->addLayout(noteRow);
    vsplit->addWidget(bedBox);

    auto* hsplit = new QSplitter(Qt::Horizontal);
    auto* gl = new GroupList;
    groups_ = gl;
    groups_->setObjectName("groups");
    groups_->setViewMode(QListView::IconMode);
    groups_->setIconSize(kIcon);
    groups_->setGridSize(QSize(kIcon.width() + 40, kIcon.height() + 44));
    groups_->setResizeMode(QListView::Adjust);
    groups_->setMovement(QListView::Static);
    groups_->setWordWrap(true);
    groups_->setAcceptDrops(true);
    groups_->viewport()->setAcceptDrops(true);
    groups_->setDragDropMode(QAbstractItemView::DropOnly);
    groups_->setContextMenuPolicy(Qt::CustomContextMenu);
    gl->dropped = [this](const std::string& part, const std::string& from, const std::string& to) {
        if (!data_) return;
        int count = 0;
        if (from.empty()) {
            for (auto& a : bom::assignments(*data_))
                if (a.part == part) count = a.needed - a.assigned;
        } else {
            for (auto& g : data_->plan.groups)
                if (g.name == from)
                    for (auto& e : g.entries)
                        if (e.part == part) count = e.count;
        }
        movePart(part, from, to, count);
    };
    hsplit->addWidget(groups_);

    auto* details = new QWidget;
    auto* dl = new QVBoxLayout(details);
    dl->setContentsMargins(4, 0, 0, 0);
    title_ = new QLabel;
    title_->setObjectName("groupTitle");
    title_->setTextFormat(Qt::RichText);
    title_->setWordWrap(true);
    dl->addWidget(title_);
    auto* row = new QHBoxLayout;
    state_ = new QLabel;
    state_->setObjectName("groupState");
    state_->setTextFormat(Qt::RichText);
    state_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);   // never widens the layout
    title_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    row->addWidget(state_, 1);
    export_ = new QToolButton;
    export_->setObjectName("export");
    export_->setText("Export");
    export_->setPopupMode(QToolButton::MenuButtonPopup);
    export_->setToolButtonStyle(Qt::ToolButtonTextOnly);
    auto* exportMenu = new QMenu(export_);
    QAction* resetAct = exportMenu->addAction("Export (reset from template)...");
    resetAct->setObjectName("exportReset");
    export_->setMenu(exportMenu);
    row->addWidget(export_);
    slice_ = new QPushButton("Slice");
    slice_->setObjectName("slice");
    row->addWidget(slice_);
    open_ = new QPushButton("Open in slicer");
    open_->setObjectName("openInSlicer");
    row->addWidget(open_);
    done_ = new QCheckBox("Done");
    done_->setObjectName("done");
    done_->setToolTip("Printed: a mark for you, nothing else changes");
    row->addWidget(done_);
    dl->addLayout(row);
    auto* pl = new PartList;
    parts_ = pl;
    parts_->setObjectName("parts");
    parts_->setViewMode(QListView::IconMode);
    parts_->setIconSize(kIcon);
    parts_->setGridSize(QSize(kIcon.width() + 40, kIcon.height() + 44));
    parts_->setResizeMode(QListView::Adjust);
    parts_->setMovement(QListView::Static);
    parts_->setWordWrap(true);
    parts_->setDragEnabled(true);
    parts_->setDragDropMode(QAbstractItemView::DragOnly);
    parts_->setDefaultDropAction(Qt::MoveAction);
    parts_->setContextMenuPolicy(Qt::CustomContextMenu);
    dl->addWidget(parts_, 1);
    hsplit->addWidget(details);
    hsplit->setStretchFactor(0, 2);
    hsplit->setStretchFactor(1, 3);
    vsplit->addWidget(hsplit);
    vsplit->setStretchFactor(0, 2);   // 40% : 60%
    vsplit->setStretchFactor(1, 3);
    l->addWidget(vsplit, 1);

    job_ = std::make_unique<LatestJob<std::vector<bom::GroupStatus>>>(this, [this](std::vector<bom::GroupStatus> s) {
        statuses_ = std::move(s);
        fillGroups();
        fillDetails();
        showBed();
        watchFiles();
        emit problemsChanged();
    });
    recheckTimer_.setSingleShot(true);
    recheckTimer_.setInterval(300);   // debounced: a slicer saving writes several times
    connect(&recheckTimer_, &QTimer::timeout, this, &PrintPlanPanel::recheck);
    connect(&watcher_, &QFileSystemWatcher::directoryChanged, this, [this] { recheckTimer_.start(); });
    connect(&watcher_, &QFileSystemWatcher::fileChanged, this, [this] { recheckTimer_.start(); });
    connect(qApp, &QApplication::applicationStateChanged, this, [this](Qt::ApplicationState s) {
        if (s == Qt::ApplicationActive && isVisible()) recheckTimer_.start();   // back from the slicer
    });

    connect(roots_, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(groups_, &QListWidget::currentItemChanged, this, [this] {
        fillDetails();
        showBed();
    });
    connect(groups_, &QWidget::customContextMenuRequested, this, &PrintPlanPanel::groupMenu);
    connect(parts_, &QWidget::customContextMenuRequested, this, &PrintPlanPanel::partMenu);
    connect(parts_, &QListWidget::currentItemChanged, this, [this](QListWidgetItem* it) {
        std::set<std::string> ids;
        if (it) {
            const std::string part = it->data(kPartRole).toString().toStdString();
            for (int k = 0; k < 64; ++k) ids.insert("part:" + part + "#" + std::to_string(k));
        }
        bed_->setHighlighted(ids);
    });
    connect(bed_, &View3D::selected, this, [this](const QString& id) {
        if (!id.startsWith("part:")) return;
        const QString part = id.mid(5).section('#', 0, 0);
        for (int i = 0; i < parts_->count(); ++i)
            if (parts_->item(i)->data(kPartRole).toString() == part) parts_->setCurrentRow(i);
    });
    connect(export_, &QToolButton::clicked, this, [this] { requestExport(selectedGroup(), false); });
    connect(slice_, &QPushButton::clicked, this, [this] {
        if (process_) {   // Cancel
            process_->kill();
            return;
        }
        slice(selectedGroup());
    });
    connect(open_, &QPushButton::clicked, this, [this] { launchSlicer(false, 0); });
    connect(viewer_, &QPushButton::clicked, this, [this] { launchSlicer(true, 0); });
    connect(resetAct, &QAction::triggered, this, [this] { requestExport(selectedGroup(), true); });
    connect(done_, &QCheckBox::clicked, this, [this](bool on) {
        apply({QVariantMap{{"op", "set_group"}, {"group", q(selectedGroup())}, {"done", on}}});
    });
    connect(update_, &QPushButton::clicked, this, [this] {
        const std::string r = root();
        if (r.empty() || updating_) return;
        updating_ = true;
        update_->setEnabled(false);
        auto* w = new QFutureWatcher<script::ToolReply>(this);
        connect(w, &QFutureWatcher<script::ToolReply>::finished, this, [this, w] {
            auto reply = w->result();
            w->deleteLater();
            updating_ = false;
            update_->setEnabled(true);
            if (reply.isError) QMessageBox::warning(this, "Print Plan", q(reply.text));
            refresh();
        });
        w->setFuture(session_->submitInternal("update_bom", QJsonObject{{"root", q(r)}}));
    });
    connect(session_, &script::Session::bomChanged, this, [this] { refresh(); }, Qt::QueuedConnection);
    connect(session_, &script::Session::revisionChanged, this, [this] { refresh(); }, Qt::QueuedConnection);
    connect(session_, &script::Session::printFilesChanged, this, [this] { recheckTimer_.start(); }, Qt::QueuedConnection);
    refresh();
}

PrintPlanPanel::~PrintPlanPanel() = default;

bool PrintPlanPanel::event(QEvent* e) {
    if (e->type() == QEvent::Show) {
        recheckTimer_.start();
        if (!sized_) {   // 40% for the bed, the rest for the groups and parts
            sized_ = true;
            if (auto* split = findChild<QSplitter*>("printPlanSplit")) {
                const int h = std::max(400, split->height());
                split->setSizes({h * 2 / 5, h - h * 2 / 5});
            }
        }
    }
    return QWidget::event(e);
}

std::string PrintPlanPanel::root() const { return roots_->currentText().toStdString(); }

void PrintPlanPanel::preselect(const std::string& component) {
    fillRoots();
    const int i = roots_->findText(q(component));
    if (i >= 0) roots_->setCurrentIndex(i);
}

void PrintPlanPanel::fillRoots() {
    auto project = session_->revisions().current().project;
    const QString keep = roots_->currentText();
    QStringList names;
    for (auto& [qn, c] : project->components)
        if (c->willGenerateBom) names << q(qn);
    QStringList now;
    for (int i = 0; i < roots_->count(); ++i) now << roots_->itemText(i);
    if (now == names) return;
    QSignalBlocker block(roots_);
    roots_->clear();
    roots_->addItems(names);
    const int i = roots_->findText(keep);
    roots_->setCurrentIndex(i >= 0 ? i : 0);
}

void PrintPlanPanel::refresh() {
    fillRoots();
    const std::string r = root();
    data_ = r.empty() ? std::nullopt : session_->bomStore().get(r);
    if (r.empty()) {
        bannerText_->setText("No product in this project. A product is a Component with will_generate_bom.");
        update_->hide();
        banner_->show();
    } else if (!data_ || !data_->snapshot) {
        bannerText_->setText(q("There is no bill of materials of `" + r + "` yet: the print plan needs one."));
        update_->setText("Make it");
        update_->show();
        banner_->show();
    } else {
        const std::string why = bom::staleReason(*data_->snapshot, bom::stalenessKeys(*session_->revisions().current().project, r));
        if (why.empty()) banner_->hide();
        else {
            bannerText_->setText(q("The bill of materials is out of date: " + why + "."));
            update_->setText("Update");
            update_->show();
            banner_->show();
        }
    }
    recheck();
}

void PrintPlanPanel::recheck() {
    const std::string r = root();
    data_ = r.empty() ? std::nullopt : session_->bomStore().get(r);
    auto project = session_->revisions().current().project;
    if (!data_) {
        statuses_.clear();
    } else {
        auto quick = bom::quickStatus(*project, *data_, r);
        for (auto& s : quick)   // the preview stays shown while checking
            for (auto& old : statuses_)
                if (old.group == s.group) s.preview = old.preview;
        statuses_ = quick;
        if (data_->snapshot && !data_->plan.groups.empty()) {
            const bom::RootData d = *data_;
            job_->request([project, d, r, quick] { return bom::checkStatus(*project, d, r, quick); });
        }
        // [PLAN-10] Thumbnails missing (they live in memory only: after a start): drawn in the background.
        if (data_->snapshot) {
            bool missing = false;
            for (auto& p : data_->snapshot->parts) missing |= bom::isPrinted(p) && p.thumbnail.empty();
            if (missing && thumbnailsAsked_.insert(project->root + "|" + r).second) {
                auto* w = new QFutureWatcher<std::map<std::string, std::string>>(this);
                connect(w, &QFutureWatcher<std::map<std::string, std::string>>::finished, this, [this, w, r] {
                    session_->setThumbnails(r, w->result());
                    w->deleteLater();
                    data_ = session_->bomStore().get(root());
                    fillGroups();
                    fillDetails();
                });
                w->setFuture(QtConcurrent::run([project, r] {
                    std::map<std::string, std::string> out;
                    for (auto& p : bom::compute(*project, r, true).parts) out[p.id] = p.thumbnail;
                    return out;
                }));
            }
        }
    }
    fillGroups();
    fillDetails();
    showBed();
    watchFiles();
    emit problemsChanged();
}

void PrintPlanPanel::watchFiles() {
    if (!watcher_.files().isEmpty()) watcher_.removePaths(watcher_.files());
    if (!watcher_.directories().isEmpty()) watcher_.removePaths(watcher_.directories());
    auto project = session_->revisions().current().project;
    if (project->root.empty() || root().empty()) return;
    const QString dir = q(bom::printPlanDirectory(*project, root()));
    if (QFileInfo::exists(dir)) watcher_.addPath(dir);   // files added, removed, renamed
    for (auto& s : statuses_)
        for (auto* f : {&s.projectFile, &s.outputFile})   // a file saved in place
            if (QFileInfo::exists(q(*f))) watcher_.addPath(q(*f));
}

const bom::GroupStatus* PrintPlanPanel::statusOf(const std::string& group) const {
    for (auto& s : statuses_)
        if (s.group == group) return &s;
    return nullptr;
}

QIcon PrintPlanPanel::partIcon(const std::string& part, int count) const {
    QPixmap pm(kIcon);
    pm.fill(Qt::white);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    const bom::Part* bp = nullptr;
    if (data_ && data_->snapshot)
        for (auto& x : data_->snapshot->parts)
            if (x.id == part) bp = &x;
    if (bp && !bp->thumbnail.empty()) {
        QPixmap t;
        t.loadFromData(QByteArray::fromBase64(QByteArray::fromStdString(bp->thumbnail)), "PNG");
        p.drawPixmap(pm.rect(), t);
    } else {
        p.setPen(QColor("#999"));
        p.drawText(pm.rect(), Qt::AlignCenter, bp ? "..." : "missing");
    }
    // The count, a badge in the corner.
    const QString text = "x" + QString::number(count);
    QFont f = p.font();
    f.setBold(true);
    p.setFont(f);
    const QRect r = p.fontMetrics().boundingRect(text).adjusted(-6, -2, 6, 2);
    QRect badge(pm.width() - r.width() - 2, pm.height() - r.height() - 2, r.width(), r.height());
    QPainterPath path;
    path.addRoundedRect(badge, 8, 8);
    p.fillPath(path, QColor(40, 90, 170));
    p.setPen(Qt::white);
    p.drawText(badge, Qt::AlignCenter, text);
    return QIcon(pm);
}

QIcon PrintPlanPanel::groupIcon(const bom::PlanGroup* g, const bom::GroupStatus* st) const {
    QPixmap pm(kIcon);
    pm.fill(Qt::white);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    // The 3MF's own picture of its plate, else a mosaic of its parts.
    QPixmap shot;
    if (g && st && QFileInfo::exists(q(st->projectFile))) {
        std::string png;
        if (io::readZipEntry(st->projectFile, "Metadata/thumbnail.png", png)) shot.loadFromData(QByteArray::fromStdString(png), "PNG");
    }
    if (!shot.isNull()) {
        p.drawPixmap(pm.rect(), shot.scaled(kIcon, Qt::KeepAspectRatio, Qt::SmoothTransformation));
    } else {
        std::vector<std::string> parts;
        if (g)
            for (auto& e : g->entries) parts.push_back(e.part);
        else if (data_)
            for (auto& a : bom::assignments(*data_))
                if (a.assigned < a.needed) parts.push_back(a.part);
        const int n = int(std::ceil(std::sqrt(double(std::max<size_t>(1, std::min<size_t>(parts.size(), 9))))));
        const int cell = kIcon.width() / n;
        for (size_t i = 0; i < parts.size() && i < size_t(n * n); ++i) {
            const bom::Part* bp = nullptr;
            if (data_ && data_->snapshot)
                for (auto& x : data_->snapshot->parts)
                    if (x.id == parts[i]) bp = &x;
            if (!bp || bp->thumbnail.empty()) continue;
            QPixmap t;
            t.loadFromData(QByteArray::fromBase64(QByteArray::fromStdString(bp->thumbnail)), "PNG");
            p.drawPixmap(QRect(int(i % size_t(n)) * cell, int(i / size_t(n)) * cell, cell, cell), t);
        }
        if (!g) {
            p.setPen(QPen(QColor("#D08A00"), 3));
            p.drawRect(pm.rect().adjusted(1, 1, -2, -2));
        }
    }
    p.setPen(QColor("#888"));
    p.setBrush(Qt::NoBrush);
    p.drawRect(pm.rect().adjusted(0, 0, -1, -1));
    if (st) {   // the files' states: two dots, 3MF and G-code
        int x = 4;
        for (auto s : {st->project, st->output}) {
            p.setPen(Qt::white);
            p.setBrush(stateColour(s));
            p.drawEllipse(QRect(x, 4, 14, 14));
            x += 16;
        }
    }
    if (g && g->done) {
        p.setPen(QPen(QColor("#2E9E44"), 4));
        p.drawLine(kIcon.width() - 30, kIcon.height() - 18, kIcon.width() - 20, kIcon.height() - 8);
        p.drawLine(kIcon.width() - 20, kIcon.height() - 8, kIcon.width() - 4, kIcon.height() - 28);
    }
    return QIcon(pm);
}

void PrintPlanPanel::fillGroups() {
    const std::string keep = selectedGroup();
    const bool hadSelection = groups_->currentItem();
    QSignalBlocker block(groups_);
    if (!data_ || !data_->snapshot) {
        groups_->clear();
        return;
    }
    // Updated in place: the same items when the number of groups is the same.
    std::vector<std::string> want{""};
    for (auto& g : data_->plan.groups) want.push_back(g.name);
    if (groups_->count() != int(want.size())) {
        groups_->clear();
        for (size_t i = 0; i < want.size(); ++i) groups_->addItem(new QListWidgetItem);
    }
    int ungrouped = 0;
    for (auto& a : bom::assignments(*data_)) ungrouped += std::max(0, a.needed - a.assigned);
    for (size_t i = 0; i < want.size(); ++i) {
        QListWidgetItem* it = groups_->item(int(i));
        const bool isUngrouped = i == 0;
        const bom::PlanGroup* g = isUngrouped ? nullptr : &data_->plan.groups[i - 1];
        const bom::GroupStatus* st = g ? statusOf(g->name) : nullptr;
        it->setData(kGroupRole, q(want[i]));
        it->setData(kUngroupedRole, isUngrouped);
        it->setText(isUngrouped ? QString("Ungrouped (%1)").arg(ungrouped) : q(g->name));
        it->setIcon(groupIcon(g, st));
        it->setToolTip(isUngrouped ? "Parts not in a group yet: drag them onto a group"
                                   : q(g->name + (g->settings.empty() ? "" : "\n" + g->settings) + "\n3MF: " +
                                       bom::fileStateName(st ? st->project : bom::FileState::Checking) +
                                       "\nG-code: " + bom::fileStateName(st ? st->output : bom::FileState::Checking)));
        it->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsDropEnabled);
    }
    int select = 0;
    for (int i = 0; i < groups_->count(); ++i)
        if (groups_->item(i)->data(kGroupRole).toString().toStdString() == keep) select = i;
    if (!hadSelection && groups_->count() > 1) select = 1;   // the first group, at first
    groups_->setCurrentRow(select);
}

std::string PrintPlanPanel::selectedGroup() const {
    auto* it = groups_->currentItem();
    return it ? it->data(kGroupRole).toString().toStdString() : std::string();
}

void PrintPlanPanel::selectGroup(const std::string& group) {
    for (int i = 0; i < groups_->count(); ++i)
        if (groups_->item(i)->data(kGroupRole).toString().toStdString() == group) groups_->setCurrentRow(i);
}

void PrintPlanPanel::fillDetails() {
    const std::string group = selectedGroup();
    static_cast<PartList*>(parts_)->group = group;
    const bom::PlanGroup* g = nullptr;
    if (data_)
        for (auto& x : data_->plan.groups)
            if (!group.empty() && x.name == group) g = &x;
    std::vector<std::pair<std::string, int>> entries;
    if (g)
        for (auto& e : g->entries) entries.push_back({e.part, e.count});
    else if (data_ && data_->snapshot)
        for (auto& a : bom::assignments(*data_))
            if (a.assigned < a.needed) entries.push_back({a.part, a.needed - a.assigned});
    export_->setVisible(g);
    done_->setVisible(g);
    slice_->setVisible(g);
    open_->setVisible(g);
    if (!g) {
        title_->setText(data_ && data_->snapshot ? "<b>Ungrouped</b> <span style='color:#666'>parts not in a group yet: drag them onto a "
                                                   "group on the left (right-click there for a new group)</span>"
                                                 : QString());
        state_->clear();
    } else {
        title_->setText("<b>" + q(g->name).toHtmlEscaped() + "</b>" +
                        (g->settings.empty() ? QString() : " <span style='color:#666'>" + q(g->settings).toHtmlEscaped() + "</span>"));
        const bom::GroupStatus* st = statusOf(g->name);
        auto dot = [](bom::FileState s) {
            return "<span style='color:" + stateColour(s).name() + "'>&#9679;</span> " + QString(bom::fileStateName(s));
        };
        state_->setText("3MF: " + dot(st ? st->project : bom::FileState::Checking) + " &nbsp; G-code: " +
                        dot(st ? st->output : bom::FileState::Checking));
        state_->setToolTip(st ? q(st->detail) : QString());
        const bool exists = st && st->project != bom::FileState::NotExported;
        if (process_ && slicingGroup_ == g->name) {   // only the percentage: the step's name is in the tooltip
            const std::string pct = slicingProgress_.substr(0, slicingProgress_.find(' '));
            const std::string beds = slicingBeds_ > 1 ? " bed " + std::to_string(slicingBed_ + 1) + "/" + std::to_string(slicingBeds_) : "";
            state_->setText(state_->text() + " &nbsp; <b>slicing" + q(beds) + " " + q(pct).toHtmlEscaped() + "</b>");
            state_->setToolTip(q(slicingProgress_));
        }
        slice_->setEnabled(exists && (!process_ || slicingGroup_ == g->name));
        slice_->setText(process_ && slicingGroup_ == g->name ? "Cancel slicing" : "Slice");
        slice_->setToolTip(st && st->project == bom::FileState::OutOfDate ? "The 3MF is out of date: export (update) it first, or slice it as it is"
                                                                         : "Slice the group's 3MF into its G-code with " + q(slicer::current().name()));
        open_->setEnabled(exists);
        open_->setText(q("Open in " + slicer::current().name()));
        export_->setToolTip(exists ? "Update the group's 3MF in place, keeping what you did in the slicer"
                                   : "Write the group's 3MF from a template (Edit > Preferences)");
        QSignalBlocker b(done_);
        done_->setChecked(g->done);
    }
    // The parts, updated in place.
    const QString keep = parts_->currentItem() ? parts_->currentItem()->data(kPartRole).toString() : QString();
    QSignalBlocker block(parts_);
    while (parts_->count() > int(entries.size())) delete parts_->takeItem(parts_->count() - 1);
    while (parts_->count() < int(entries.size())) parts_->addItem(new QListWidgetItem);
    std::set<std::string> known;
    if (data_ && data_->snapshot)
        for (auto& p : data_->snapshot->parts) known.insert(p.id);
    for (size_t i = 0; i < entries.size(); ++i) {
        QListWidgetItem* it = parts_->item(int(i));
        const auto& [part, count] = entries[i];
        it->setData(kPartRole, q(part));
        it->setData(kCountRole, count);
        // Short: the Component's leaf and the layer ("Shin.shin"), the full id in the tooltip.
        const auto colons = part.rfind("::");
        it->setText(q(colons == std::string::npos ? part : part.substr(colons + 2)));
        it->setIcon(partIcon(part, count));
        std::string tip = part + " x" + std::to_string(count);
        if (!known.count(part)) tip += "\nNo longer in the bill of materials: remove it from the group";
        if (data_)
            if (auto n = data_->notes.find(part); n != data_->notes.end()) tip += "\nNote: " + n->second;
        it->setToolTip(q(tip));
        it->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsDragEnabled);
        if (it->data(kPartRole).toString() == keep) parts_->setCurrentItem(it);
    }
}

// Opens the group's project in the slicer, or bed `bed`'s G-code in its viewer.
void PrintPlanPanel::launchSlicer(bool viewer, int bed) {
    const bom::GroupStatus* st = statusOf(selectedGroup());
    if (!st) return;
    const slicer::Slicer& sl = slicer::current();
    const slicer::Command c = slicer::command(sl.id());
    if (c.empty()) {
        QMessageBox::warning(this, q(sl.name()), q(sl.name() + " was not found: set where it is in Edit > Preferences."));
        return;
    }
    QStringList args;
    for (auto& a : c.args) args << q(a);
    for (auto& a : viewer ? sl.viewerArguments(slicer::bedOutputFile(st->outputFile, bed)) : sl.openArguments(st->projectFile)) args << q(a);
    if (!QProcess::startDetached(q(c.program), args))
        QMessageBox::warning(this, q(sl.name()), q("Could not start " + c.text() + "."));
}

void PrintPlanPanel::showBed() {
    const bom::GroupStatus* st = statusOf(selectedGroup());
    // [SLC-11] The G-code's figures, and the viewer, when there is one.
    const bool hasOutput = st && QFileInfo::exists(q(st->outputFile));
    viewer_->setVisible(hasOutput);
    // [SLC-14] One viewer button per bed that has a G-code, when there are several.
    int sliced = 0;
    while (hasOutput && sliced < 64 && QFileInfo::exists(q(slicer::bedOutputFile(st->outputFile, sliced)))) ++sliced;
    viewer_->setText(sliced > 1 ? "Bed 1 in G-code viewer" : "Show in G-code viewer");
    while (int(bedViewers_.size()) < sliced - 1) {
        const int bed = int(bedViewers_.size()) + 1;
        auto* b = new QPushButton(QString("Bed %1 in G-code viewer").arg(bed + 1));
        b->setObjectName(QString("viewer_bed%1").arg(bed + 1));
        b->setToolTip(QString("Open bed %1's G-code in the slicer's own viewer, to check it").arg(bed + 1));
        connect(b, &QPushButton::clicked, this, [this, bed] { launchSlicer(true, bed); });
        viewerRow_->addWidget(b);
        bedViewers_.push_back(b);
    }
    for (size_t i = 0; i < bedViewers_.size(); ++i) bedViewers_[i]->setVisible(int(i) + 1 < sliced);
    std::string figures;
    for (int b = 0; hasOutput && b < 64; ++b) {   // [SLC-14] every bed's G-code
        const std::string out = slicer::bedOutputFile(st->outputFile, b);
        if (!QFileInfo::exists(q(out))) break;
        if (auto sum = slicer::current().readSummary(out)) figures += (figures.empty() ? "" : "; ") + (b ? "bed " + std::to_string(b + 1) + ": " : std::string()) + sum->text();
    }
    std::string file;
    bool preview = false;
    if (st && QFileInfo::exists(q(st->projectFile))) file = st->projectFile;
    else if (st && st->preview) preview = true;
    const qint64 time = (file.empty() ? 0 : QFileInfo(q(file)).lastModified().toMSecsSinceEpoch()) +
                        (hasOutput ? QFileInfo(q(st->outputFile)).lastModified().toMSecsSinceEpoch() : 0);
    const std::string key = selectedGroup() + "|" + file + (asPrinted_ ? "|printed" : "") +
                            (preview ? "|preview" + std::to_string(reinterpret_cast<std::uintptr_t>(st->preview.get())) : "");
    if (key == shownBedFile_ && time == shownBedTime_ && (!file.empty() || preview)) return;
    const bool sameGroup = !shownBedFile_.empty() && shownBedFile_.substr(0, shownBedFile_.find('|')) == selectedGroup();
    shownBedFile_ = key;
    shownBedTime_ = time;
    Scene scene;
    std::array<double, 3> bed = data_ ? data_->plan.bed : std::array<double, 3>{250, 210, 220};
    std::vector<std::array<double, 2>> plates{{0, 0}};   // [SLC-14] where each bed is
    std::map<std::string, int> bedOfBody;
    if (!file.empty() || preview) {
        std::string why;
        auto c = preview ? std::optional<slicer::ProjectContents>(*st->preview) : slicer::current().readProject(file, why);
        if (!c) {
            bedNote_->setText(q("Cannot read " + file + ": " + why));
        } else {
            if (c->bed) bed = *c->bed;
            std::map<std::string, int> copy;
            plates = c->bedOffsets;
            auto project = session_->revisions().current().project;
            for (auto& item : c->items) {
                const auto& o = c->objects[item.object];
                QColor colour("#B0B0B0");   // the user's own objects
                if (data_ && data_->snapshot)
                    for (auto& p : data_->snapshot->parts)
                        if (p.id == o.name) {
                            colour = QColor(q(p.colour.empty() ? "#E0C060" : p.colour));
                            if (const Material* m = project->material(p.material)) colour = QColor(q(m->colour));
                        }
                scene.bodies.push_back(itemBody(o, item.transform, "part:" + o.name + "#" + std::to_string(copy[o.name]++), colour));
                bedOfBody[scene.bodies.back().id] = item.bed;
            }
            bedNote_->setText(preview ? "Not exported yet: the layout an export would write (export it, then arrange it in the slicer)."
                                      : QFileInfo(q(file)).fileName() + " as saved " +
                                            QFileInfo(q(file)).lastModified().toString("yyyy-MM-dd hh:mm") +
                                            (figures.empty() ? QString() : q("  \u2014  G-code: " + figures)));
        }
    } else {
        bedNote_->setText(selectedGroup().empty()                                     ? QString("Ungrouped parts are not on a bed: drag them onto a group.")
                          : st && st->project == bom::FileState::NotExported ? QString("Not exported yet: preparing the layout...")
                                                                            : QString());
    }
    for (int i = int(plates.size()) - 1; i >= 0; --i) scene.bodies.insert(scene.bodies.begin(), bedBody(bed, i, plates[size_t(i)]));
    // [PLAN-12] As printed: the G-code's toolpaths on the bed (the parts themselves, no supports, skirt or wipe tower);
    // [SLC-14] each bed's own G-code, moved to where that bed is. Only the items of a bed that has one are replaced.
    std::set<std::string> replaced;
    if (asPrinted_ && hasOutput) {
        std::set<int> sliced;
        for (int pb = 0; pb < int(plates.size()); ++pb) {
            const std::string out = slicer::bedOutputFile(st->outputFile, pb);
            const std::string bedTag = plates.size() > 1 ? "bed " + std::to_string(pb + 1) + " " : "";
            if (!QFileInfo::exists(q(out))) {
                bedNote_->setText(bedNote_->text() + q("  (" + bedTag + "not sliced)"));
                continue;
            }
            std::string why;
            auto tp = slicer::current().readToolpaths(out, why);
            if (!tp) {
                bedNote_->setText(bedNote_->text() + q("  (" + bedTag + "G-code: " + why + ")"));
                continue;
            }
            const float ox = float(plates[size_t(pb)][0]), oy = float(plates[size_t(pb)][1]);
            SceneToolpaths sp;
            sp.id = "toolpaths:bed" + std::to_string(pb + 1);
            for (auto& sg : tp->segments) {
                if (sg.feature == slicer::Feature::Support || sg.feature == slicer::Feature::SupportInterface ||
                    sg.feature == slicer::Feature::Skirt || sg.feature == slicer::Feature::WipeTower)
                    continue;
                // Outside every object: the purge line and the like (when the G-code labels its objects).
                if (sg.object < 0 && (!tp->objects.empty() || sg.feature == slicer::Feature::Other)) continue;
                const auto c = slicer::featureColour(sg.feature);
                sp.xyz.insert(sp.xyz.end(), {sg.a[0] + ox, sg.a[1] + oy, sg.a[2], sg.b[0] + ox, sg.b[1] + oy, sg.b[2]});
                sp.rgb.insert(sp.rgb.end(), {c[0], c[1], c[2], c[0], c[1], c[2]});
            }
            scene.toolpaths.push_back(std::move(sp));
            sliced.insert(pb);
        }
        for (auto& b : scene.bodies) {
            if (isBedBody(b.id)) continue;
            auto ib = bedOfBody.find(b.id);
            if (sliced.count(ib == bedOfBody.end() ? 0 : ib->second)) replaced.insert(b.id);
        }
    }
    const bool noPaths = scene.toolpaths.empty();
    bed_->setScene(std::move(scene), sameGroup);
    if (noPaths) bed_->setToolpaths({});   // setScene keeps the previous ones otherwise
    bed_->setReplaced(replaced);
    if (!sameGroup) {   // from the front, looking down onto the bed as standing at the printer
        bed_->fitAll();
        bed_->setViewAngles(0, 60);
    }
}

void PrintPlanPanel::setAsPrinted(bool on) {
    if (asPrinted_ == on) return;
    asPrinted_ = on;
    showBed();
}

void PrintPlanPanel::setExportWarnings(const std::string& group, const std::vector<std::string>& warnings) {
    exportWarnings_[group] = warnings;
    emit problemsChanged();
}

std::vector<Problem> PrintPlanPanel::problems() const {
    std::vector<Problem> out;
    if (!data_) return out;
    out = bom::planProblems(*data_, root());
    for (auto& s : statuses_)
        if (s.project == bom::FileState::Unknown) {
            Problem p;
            p.severity = Severity::Warning;
            p.code = "print_file_unchecked";
            p.component = root();
            p.message = "print group `" + s.group + "`: its 3MF could not be checked: " + s.detail;
            p.guide = "bom";
            out.push_back(p);
        }
    for (auto& [g, ms] : sliceMessages_)   // [SLC-10] every line the slicer printed besides its progress
        for (auto& [error, line] : ms) {
            Problem p;
            p.severity = error ? Severity::Error : Severity::Warning;
            p.code = "print_slice";
            p.component = root();
            p.message = slicer::current().name() + " slicing `" + g + "`: " + line;
            p.guide = "bom";
            out.push_back(p);
        }
    for (auto& [g, ws] : exportWarnings_)
        for (auto& w : ws) {
            Problem p;
            p.severity = Severity::Warning;
            p.code = "print_export";
            p.component = root();
            p.message = "export of `" + g + "`: " + w;
            p.guide = "bom";
            out.push_back(p);
        }
    return out;
}

bool PrintPlanPanel::apply(const QVariantList& operations) {
    const std::string r = root();
    if (r.empty()) return false;
    try {
        session_->editPrintPlan(r, operations);
    } catch (const Rejection& e) {
        QMessageBox::warning(this, "Print Plan", q(e.problem.message + (e.problem.hint.empty() ? "" : "\n" + e.problem.hint)));
        return false;
    }
    emit session_->bomChanged(q(r));
    emit session_->savedChanged();
    recheck();
    return true;
}

void PrintPlanPanel::movePart(const std::string& part, const std::string& from, const std::string& to, int count) {
    if (count <= 0 || !data_) return;
    if (to.empty()) {   // back to Ungrouped
        int have = 0;
        for (auto& g : data_->plan.groups)
            if (g.name == from)
                for (auto& e : g.entries)
                    if (e.part == part) have = e.count;
        apply({QVariantMap{{"op", "assign"}, {"part", q(part)}, {"group", q(from)}, {"count", have - count}}});
        return;
    }
    QVariantMap op{{"op", "move"}, {"part", q(part)}, {"to", q(to)}, {"count", count}};
    if (!from.empty()) op["from"] = q(from);
    apply({op});
}

void PrintPlanPanel::requestExport(const std::string& group, bool reset) {
    const bom::GroupStatus* st = statusOf(group);
    if (group.empty() || !st) return;
    const bool exists = st->project != bom::FileState::NotExported;
    const slicer::Slicer& sl = slicer::current();
    if (reset && exists &&
        QMessageBox::question(this, "Reset from template",
                              q("Write `" + group + "." + sl.projectExtension() + "` anew from a template?\n\nWhat you did to it in " +
                                sl.name() + " (arrangement, settings, supports) is lost; the old file goes to the trash.")) != QMessageBox::Yes)
        return;
    QString templateName;
    if (reset || !exists) {
        auto list = slicer::templates(sl.id());
        if (list.empty()) {
            if (QMessageBox::question(this, "Export", q("There is no " + sl.name() + " template yet (Edit > Preferences).\n\nExport without "
                                                       "settings? " + sl.name() + " then uses its current ones.")) != QMessageBox::Yes)
                return;
        } else {
            // The templates with what each sets (as in Edit > Preferences); the default preselected.
            QDialog dlg(this);
            dlg.setWindowTitle(reset ? "Reset from template" : "Export");
            dlg.resize(900, 320);
            auto* v = new QVBoxLayout(&dlg);
            v->addWidget(new QLabel(q("Template for `" + group + "` (its printer, filament and print settings):")));
            auto* tree = new QTreeWidget;
            tree->setObjectName("templatePicker");
            tree->setRootIsDecorated(false);
            tree->setHeaderLabels({"Name", "Printer", "Print", "Filament", "Nozzle", "Infill", "Supports", "Bed"});
            for (auto& t : list) {
                std::string why;
                auto info = sl.templateInfo(t.file, why);
                QStringList cols{q(t.name)};
                if (info) {
                    QString bedText;
                    if (info->bed) bedText = QString("%1 x %2 x %3 mm").arg((*info->bed)[0]).arg((*info->bed)[1]).arg((*info->bed)[2]);
                    cols << q(info->printer) << q(info->print) << q(info->filament) << q(info->nozzle.empty() ? "" : info->nozzle + " mm")
                         << q(info->infill) << q(info->supports) << bedText;
                } else {
                    cols << q("cannot be read: " + why);
                }
                auto* it = new QTreeWidgetItem(cols);
                it->setToolTip(0, q(t.file));
                if (t.isDefault) {
                    QFont f = it->font(0);
                    f.setBold(true);
                    it->setFont(0, f);
                    it->setText(0, it->text(0) + " (default)");
                }
                it->setData(0, Qt::UserRole, q(t.name));
                tree->addTopLevelItem(it);
                if (t.isDefault) tree->setCurrentItem(it);
            }
            if (!tree->currentItem()) tree->setCurrentItem(tree->topLevelItem(0));
            for (int c = 0; c < tree->columnCount(); ++c) tree->resizeColumnToContents(c);
            v->addWidget(tree, 1);
            auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
            bb->button(QDialogButtonBox::Ok)->setText(reset ? "Reset" : "Export");
            connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
            connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
            connect(tree, &QTreeWidget::itemDoubleClicked, &dlg, &QDialog::accept);
            v->addWidget(bb);
            if (dlg.exec() != QDialog::Accepted || !tree->currentItem()) return;
            templateName = tree->currentItem()->data(0, Qt::UserRole).toString();
        }
    }
    emit exportRequested(q(root()), q(group), templateName, reset);
}

void PrintPlanPanel::groupMenu(const QPoint& pos) {
    if (!data_ || !data_->snapshot) return;
    QListWidgetItem* it = groups_->itemAt(pos);
    const bool isGroup = it && !it->data(kUngroupedRole).toBool();
    const std::string g = isGroup ? it->data(kGroupRole).toString().toStdString() : std::string();
    QMenu m(this);
    m.addAction("New group...", this, [this] {
        bool ok = false;
        const QString name = QInputDialog::getText(this, "New print group", "Name (it names the group's files):", QLineEdit::Normal,
                                                   QString(), &ok).trimmed();
        if (ok && !name.isEmpty() && apply({QVariantMap{{"op", "add_group"}, {"name", name}}})) selectGroup(name.toStdString());
    });
    if (isGroup) {
        m.addSeparator();
        m.addAction("Rename...", this, [this, g] {
            bool ok = false;
            const QString name = QInputDialog::getText(this, "Rename print group", "Name (its files are renamed too):", QLineEdit::Normal,
                                                       q(g), &ok).trimmed();
            if (ok && !name.isEmpty() && name != q(g) && apply({QVariantMap{{"op", "rename_group"}, {"group", q(g)}, {"name", name}}}))
                selectGroup(name.toStdString());
        });
        m.addAction("Settings note...", this, [this, g] {
            std::string cur;
            for (auto& x : data_->plan.groups)
                if (x.name == g) cur = x.settings;
            bool ok = false;
            const QString text = QInputDialog::getText(this, "Print group " + q(g), "What to print it with (a note for you):",
                                                       QLineEdit::Normal, q(cur), &ok);
            if (ok) apply({QVariantMap{{"op", "set_group"}, {"group", q(g)}, {"settings", text.trimmed()}}});
        });
        m.addSeparator();
        m.addAction("Export", this, [this, g] { requestExport(g, false); });
        m.addAction("Export (reset from template)...", this, [this, g] { requestExport(g, true); });
        m.addSeparator();
        m.addAction("Delete...", this, [this, g] {
            if (QMessageBox::question(this, "Delete print group",
                                      q("Delete the group `" + g + "`? Its parts go back to Ungrouped; its files go to the trash.")) ==
                QMessageBox::Yes)
                apply({QVariantMap{{"op", "delete_group"}, {"group", q(g)}}});
        });
    }
    m.exec(groups_->viewport()->mapToGlobal(pos));
}

void PrintPlanPanel::partMenu(const QPoint& pos) {
    QListWidgetItem* it = parts_->itemAt(pos);
    if (!it || !data_) return;
    const std::string part = it->data(kPartRole).toString().toStdString(), from = selectedGroup();
    const int count = it->data(kCountRole).toInt();
    QMenu m(this);
    if (!from.empty()) {
        m.addAction("Set quantity...", this, [this, part, from, count] {
            bool ok = false;
            const int n = QInputDialog::getInt(this, "Set quantity", q("How many " + part + " in `" + from + "` (0 removes it):"), count, 0, 999, 1, &ok);
            if (ok && n != count) apply({QVariantMap{{"op", "assign"}, {"part", q(part)}, {"group", q(from)}, {"count", n}}});
        });
    }
    QMenu* to = m.addMenu("Move to");
    auto howMany = [this, part, count](int& n) {
        if (count <= 1) return (n = count) > 0;
        bool ok = false;
        n = QInputDialog::getInt(this, "Move", q("How many of " + part + "?"), count, 1, count, 1, &ok);
        return ok;
    };
    if (!from.empty())
        to->addAction("Ungrouped", this, [this, part, from, howMany] {
            int n = 0;
            if (howMany(n)) movePart(part, from, "", n);
        });
    for (auto& g : data_->plan.groups) {
        if (g.name == from) continue;
        const std::string target = g.name;
        to->addAction(q(target), this, [this, part, from, target, howMany] {
            int n = 0;
            if (howMany(n)) movePart(part, from, target, n);
        });
    }
    to->setEnabled(!to->isEmpty());
    m.exec(parts_->viewport()->mapToGlobal(pos));
}

void PrintPlanPanel::slice(const std::string& group) {
    const bom::GroupStatus* st = statusOf(group);
    if (process_ || !st || !QFileInfo::exists(q(st->projectFile))) return;
    const slicer::Slicer& sl = slicer::current();
    if (slicer::command(sl.id()).empty()) {
        QMessageBox::warning(this, "Slice", q(sl.name() + " was not found: set where it is in Edit > Preferences."));
        return;
    }
    // [SLC-14] One G-code per bed: the slicer's command line slices the first bed only, so each other bed is sliced
    // from a copy of the project where only its items are printed, moved onto the first bed.
    std::string why;
    auto pc = sl.readProject(st->projectFile, why);
    slicingBeds_ = pc ? std::max(1, pc->beds) : 1;
    sliceMessages_[group].clear();
    sliceBed(group, 0);
}

void PrintPlanPanel::sliceBed(const std::string& group, int bed) {
    const bom::GroupStatus* st = statusOf(group);
    if (!st) return;
    const slicer::Slicer& sl = slicer::current();
    const slicer::Command c = slicer::command(sl.id());
    auto& msgs = sliceMessages_[group];
    const std::string bedName = slicingBeds_ > 1 ? "bed " + std::to_string(bed + 1) + ": " : "";
    std::string project = st->projectFile;
    if (bed > 0) {
        if (!bedDir_ || !bedDir_->isValid()) bedDir_ = std::make_unique<QTemporaryDir>();
        project = bedDir_->filePath(q("bed" + std::to_string(bed + 1) + "." + sl.projectExtension())).toStdString();
        std::string why;
        if (!sl.bedProject(st->projectFile, bed, project, why)) {
            msgs.push_back({true, bedName + "cannot make its project to slice: " + why});
            sliceFinished(group, bed);
            return;
        }
    }
    // Written under a temporary name in the same folder, renamed when the slicer succeeded: the G-code is
    // always a whole, genuine file of the slicer.
    const QString output = q(slicer::bedOutputFile(st->outputFile, bed));
    const QString temp = QFileInfo(output).dir().filePath(QFileInfo(output).completeBaseName() + ".slicing." + q(sl.outputExtension()));
    QStringList args;
    for (auto& a : c.args) args << q(a);
    for (auto& a : sl.sliceArguments(project, temp.toStdString())) args << q(a);
    process_ = new QProcess(this);
    slicingGroup_ = group;
    slicingBed_ = bed;
    slicingProgress_ = "0%";
    auto read = [this, bedName](bool err) {
        const QByteArray data = err ? process_->readAllStandardError() : process_->readAllStandardOutput();
        for (const QByteArray& raw : data.split('\n')) {
            const std::string line = QString::fromUtf8(raw).trimmed().toStdString();
            if (line.empty()) continue;
            const slicer::OutputLine o = slicer::current().parseOutputLine(line, err);
            if (o.kind == slicer::OutputLine::Progress) slicingProgress_ = std::to_string(o.percent) + "% " + o.text;
            else if (o.kind == slicer::OutputLine::Message) sliceMessages_[slicingGroup_].push_back({o.error, bedName + o.text});
        }
        if (selectedGroup() == slicingGroup_) fillDetails();
    };
    connect(process_, &QProcess::readyReadStandardOutput, this, [read] { read(false); });
    connect(process_, &QProcess::readyReadStandardError, this, [read] { read(true); });
    connect(process_, &QProcess::finished, this, [this, output, temp, bedName](int code, QProcess::ExitStatus status) {
        const std::string group = slicingGroup_;
        const int bed = slicingBed_;
        process_->deleteLater();
        process_ = nullptr;
        auto& msgs = sliceMessages_[group];
        const bool ok = status == QProcess::NormalExit && code == 0 && QFileInfo::exists(temp);
        if (ok) {
            QFile::remove(output);
            if (!QFile::rename(temp, output)) msgs.push_back({true, bedName + "could not rename " + temp.toStdString() + " to " + output.toStdString()});
        } else {
            QFile::remove(temp);
            msgs.push_back({true, bedName + (status == QProcess::CrashExit ? std::string("stopped (cancelled, or it crashed)")
                                                                           : "failed (exit code " + std::to_string(code) + ")")});
        }
        if (!ok && status == QProcess::CrashExit) slicingBeds_ = bed + 1;   // cancelled: not the other beds
        sliceFinished(group, bed);
    });
    connect(process_, &QProcess::errorOccurred, this, [this, c](QProcess::ProcessError e) {
        if (e == QProcess::FailedToStart && process_) {
            sliceMessages_[slicingGroup_].push_back({true, "could not start " + c.text()});
            process_->deleteLater();
            process_ = nullptr;
            const std::string group = slicingGroup_;
            slicingBeds_ = slicingBed_ + 1;
            sliceFinished(group, slicingBed_);
        }
    });
    process_->start(q(c.program), args);
    fillDetails();
}

void PrintPlanPanel::sliceFinished(const std::string& group, int bed) {
    if (bed + 1 < slicingBeds_) {
        sliceBed(group, bed + 1);
        return;
    }
    slicingGroup_.clear();
    bedDir_.reset();
    // The G-codes of beds the group no longer has go to the trash (they would be shown as printed otherwise).
    if (const bom::GroupStatus* st = statusOf(group))
        for (int b = slicingBeds_; b < 64; ++b) {
            const QString old = q(slicer::bedOutputFile(st->outputFile, b));
            if (QFileInfo::exists(old)) QFile::moveToTrash(old);
        }
    recheck();
    auto& msgs = sliceMessages_[group];
    bool errors = false;
    QString text;
    for (auto& [error, line] : msgs) {
        errors |= error;
        text += q((error ? "error: " : "warning: ") + line) + "\n";
    }
    if (!msgs.empty())
        QMessageBox::warning(this, "Slice", q("Slicing `" + group + "`" + (errors ? " failed" : " finished with messages")) + ":\n\n" + text);
}

void PrintPlanPanel::exportFinished(const std::string& group, bool ok, const std::string& reply) {
    if (!ok || reply.find("already up to date") != std::string::npos) return;
    const slicer::Slicer& sl = slicer::current();
    if (slicer::command(sl.id()).empty()) return;
    if (QMessageBox::question(this, "Export", q("`" + group + "` was exported. Do you want to slice it too?")) == QMessageBox::Yes) {
        recheck();   // its file is there now
        slice(group);
    }
}

} // namespace rc::app
