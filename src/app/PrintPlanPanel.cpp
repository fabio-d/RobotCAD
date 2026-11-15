#include "app/PrintPlanPanel.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDrag>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QFutureWatcher>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QLayout>
#include <QLineEdit>
#include <QMessageBox>
#include <QMimeData>
#include <QMouseEvent>
#include <QPixmap>
#include <QScrollArea>
#include <QShortcut>
#include <QSpinBox>
#include <QSplitter>

#include <functional>
#include <map>

namespace rc::app {

namespace {

QString q(const std::string& s) { return QString::fromStdString(s); }
const char* kMime = "application/x-robotcad-plan-tile";

// Lays its items out left to right, wrapping (Qt's flow layout example, trimmed).
class FlowLayout : public QLayout {
public:
    explicit FlowLayout(QWidget* parent) : QLayout(parent) { setSpacing(8); }
    ~FlowLayout() override {
        while (auto* i = takeAt(0)) delete i;
    }
    void addItem(QLayoutItem* item) override { items_.push_back(item); }
    int count() const override { return int(items_.size()); }
    QLayoutItem* itemAt(int i) const override { return i >= 0 && i < count() ? items_[size_t(i)] : nullptr; }
    QLayoutItem* takeAt(int i) override {
        if (i < 0 || i >= count()) return nullptr;
        auto* it = items_[size_t(i)];
        items_.erase(items_.begin() + i);
        return it;
    }
    Qt::Orientations expandingDirections() const override { return {}; }
    bool hasHeightForWidth() const override { return true; }
    int heightForWidth(int w) const override { return place(QRect(0, 0, w, 0), true); }
    void setGeometry(const QRect& r) override {
        QLayout::setGeometry(r);
        place(r, false);
    }
    QSize sizeHint() const override { return minimumSize(); }
    QSize minimumSize() const override {
        QSize s;
        for (auto* i : items_) s = s.expandedTo(i->minimumSize());
        const QMargins m = contentsMargins();
        return s + QSize(m.left() + m.right(), m.top() + m.bottom());
    }

private:
    int place(const QRect& r, bool test) const {
        const QMargins m = contentsMargins();
        const QRect a = r.adjusted(m.left(), m.top(), -m.right(), -m.bottom());
        int x = a.x(), y = a.y(), line = 0;
        for (auto* i : items_) {
            const QSize h = i->sizeHint();
            if (x + h.width() > a.right() && line > 0) {
                x = a.x();
                y += line + spacing();
                line = 0;
            }
            if (!test) i->setGeometry(QRect(QPoint(x, y), h));
            x += h.width() + spacing();
            line = std::max(line, h.height());
        }
        return y + line - r.y() + m.bottom();
    }
    std::vector<QLayoutItem*> items_;
};

// A part tile: drags itself (part id and the group it comes from).
class Tile : public QFrame {
public:
    std::string part, group;   // group "" = Ungrouped
    std::function<void()> clicked;
    using QFrame::QFrame;

protected:
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::LeftButton) press_ = e->position().toPoint();
        if (clicked) clicked();
        QFrame::mousePressEvent(e);
    }
    void mouseMoveEvent(QMouseEvent* e) override {
        if (!(e->buttons() & Qt::LeftButton) || (e->position().toPoint() - press_).manhattanLength() < QApplication::startDragDistance())
            return;
        auto* drag = new QDrag(this);
        auto* mime = new QMimeData;
        mime->setData(kMime, QByteArray::fromStdString(part + "\n" + group));
        drag->setMimeData(mime);
        drag->setPixmap(grab().scaledToWidth(110, Qt::SmoothTransformation));
        drag->exec(Qt::MoveAction);
    }

private:
    QPoint press_;
};

// A section takes dropped tiles.
class Section : public QFrame {
public:
    std::string group;   // "" = Ungrouped
    std::function<void(const std::string& part, const std::string& from)> dropped;
    explicit Section(QWidget* parent = nullptr) : QFrame(parent) { setAcceptDrops(true); }

protected:
    void dragEnterEvent(QDragEnterEvent* e) override {
        if (e->mimeData()->hasFormat(kMime)) e->acceptProposedAction();
    }
    void dropEvent(QDropEvent* e) override {
        const QStringList v = QString::fromUtf8(e->mimeData()->data(kMime)).split('\n');
        if (v.size() == 2 && dropped) dropped(v[0].toStdString(), v[1].toStdString());
        e->acceptProposedAction();
    }
};

} // namespace

PrintPlanPanel::PrintPlanPanel(script::Session* session, QWidget* parent) : QWidget(parent), session_(session) {
    auto* l = new QVBoxLayout(this);
    auto* top = new QHBoxLayout;
    top->addWidget(new QLabel("Product:"));
    roots_ = new QComboBox;
    roots_->setMinimumContentsLength(20);
    top->addWidget(roots_);
    auto* add = new QPushButton("New group");
    add->setToolTip("A print group: one 3MF, printed with the same settings");
    top->addWidget(add);
    auto* undo = new QPushButton("Undo");
    undo->setToolTip("Undo the last change to this print plan (Ctrl+Z in this tab)");
    top->addWidget(undo);
    top->addStretch();
    exportAll_ = new QPushButton("Export all (3MF)");
    exportAll_->setToolTip("One 3MF per group");
    top->addWidget(exportAll_);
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

    auto* split = new QSplitter(Qt::Horizontal);
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    sections_ = new QWidget;
    sectionsLayout_ = new QVBoxLayout(sections_);
    scroll->setWidget(sections_);
    split->addWidget(scroll);
    detail_ = new QLabel;
    detail_->setTextFormat(Qt::RichText);
    detail_->setWordWrap(true);
    detail_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    detail_->setMinimumWidth(220);
    split->addWidget(detail_);
    split->setStretchFactor(0, 4);
    split->setStretchFactor(1, 1);
    auto* vsplit = new QSplitter(Qt::Vertical);
    vsplit->addWidget(split);
    problems_ = new QTreeWidget;
    problems_->setHeaderLabels({"Severity", "Problem"});
    problems_->setColumnWidth(0, 80);
    problems_->setRootIsDecorated(false);
    vsplit->addWidget(problems_);
    vsplit->setStretchFactor(0, 5);
    vsplit->setStretchFactor(1, 1);
    l->addWidget(vsplit, 1);

    connect(roots_, &QComboBox::currentIndexChanged, this, [this] {
        undo_.clear();
        refresh();
    });
    connect(add, &QPushButton::clicked, this, [this] {
        bool ok = false;
        const QString name = QInputDialog::getText(this, "New print group", "Name (e.g. \"Plate 1, PLA black\"):",
                                                   QLineEdit::Normal, QString(), &ok).trimmed();
        if (ok && !name.isEmpty()) apply({QVariantMap{{"op", "add_group"}, {"name", name}}});
    });
    connect(undo, &QPushButton::clicked, this, &PrintPlanPanel::undo);
    auto* sc = new QShortcut(QKeySequence::Undo, this);
    sc->setContext(Qt::WidgetWithChildrenShortcut);
    connect(sc, &QShortcut::activated, this, &PrintPlanPanel::undo);
    connect(exportAll_, &QPushButton::clicked, this, [this] { emit exportRequested(q(root()), QString()); });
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
    refresh();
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
    exportAll_->setEnabled(data_ && data_->snapshot && !data_->plan.groups.empty());
    rebuild();
}

bool PrintPlanPanel::apply(const QVariantList& operations) {
    const std::string r = root();
    auto d = session_->bomStore().get(r);
    if (!d || !d->snapshot) return false;
    bom::RootData copy = *d;
    try {
        bom::applyPlanOperations(copy, operations);
    } catch (const Rejection& e) {
        QMessageBox::warning(this, "Print Plan", q(e.problem.message));
        return false;
    }
    undo_.push_back(d->plan);
    session_->setPlan(r, copy.plan);
    data_ = session_->bomStore().get(r);
    rebuild();
    return true;
}

void PrintPlanPanel::undo() {
    if (undo_.empty() || root().empty()) return;
    bom::Plan p = undo_.back();
    undo_.pop_back();
    session_->setPlan(root(), p);
    data_ = session_->bomStore().get(root());
    rebuild();
}

void PrintPlanPanel::rebuild() {
    while (auto* item = sectionsLayout_->takeAt(0)) {
        if (auto* w = item->widget()) {
            w->hide();
            w->setParent(nullptr);   // gone from the tab now (a drop may still be running inside it)
            w->deleteLater();
        }
        delete item;
    }
    problems_->clear();
    if (!data_ || !data_->snapshot) {
        detail_->clear();
        sectionsLayout_->addStretch();
        return;
    }
    for (auto& g : data_->plan.groups) {
        std::vector<std::pair<std::string, int>> tiles;
        for (auto& e : g.entries) tiles.push_back({e.part, e.count});
        sectionsLayout_->addWidget(makeSection(&g, tiles));
    }
    std::vector<std::pair<std::string, int>> ungrouped;
    for (auto& a : bom::assignments(*data_))
        if (a.assigned < a.needed) ungrouped.push_back({a.part, a.needed - a.assigned});
    sectionsLayout_->addWidget(makeSection(nullptr, ungrouped));
    sectionsLayout_->addStretch();
    for (auto& p : bom::planProblems(*data_, root())) {
        auto* it = new QTreeWidgetItem(problems_);
        it->setText(0, q(severityName(p.severity)));
        it->setText(1, q(p.message));
        it->setToolTip(1, q(p.hint));
    }
    showPart(shownPart_);
}

QWidget* PrintPlanPanel::makeSection(const bom::PlanGroup* group, const std::vector<std::pair<std::string, int>>& tiles) {
    auto* s = new Section;
    s->group = group ? group->name : "";
    s->setObjectName(group ? "group" : "ungrouped");
    s->setFrameShape(QFrame::StyledPanel);
    if (!group) s->setStyleSheet("Section, QFrame#ungrouped { background: #FFF1D0; }");
    auto* v = new QVBoxLayout(s);
    auto* head = new QHBoxLayout;
    auto* title = new QLabel(group ? "<b>" + q(group->name).toHtmlEscaped() + "</b>" : QString("<b>Ungrouped</b>"));
    head->addWidget(title);
    if (group) {
        QString info;
        if (!group->settings.empty()) info += q(group->settings).toHtmlEscaped();
        if (!group->templateFile.empty())
            info += (info.isEmpty() ? "" : " &middot; ") + QString("template ") + q(group->templateFile).toHtmlEscaped();
        auto* il = new QLabel("<span style='color:#666'>" + info + "</span>");
        head->addWidget(il, 1);
        auto* done = new QCheckBox("Done");
        done->setChecked(group->done);
        const std::string name = group->name;
        connect(done, &QCheckBox::toggled, this,
                [this, name](bool on) { apply({QVariantMap{{"op", "set_group"}, {"group", q(name)}, {"done", on}}}); });
        head->addWidget(done);
        auto button = [&](const QString& text, const QString& tip, std::function<void()> f) {
            auto* b = new QPushButton(text);
            b->setToolTip(tip);
            connect(b, &QPushButton::clicked, this, f);
            head->addWidget(b);
        };
        button("Rename", "Rename this group", [this, name] {
            bool ok = false;
            const QString n = QInputDialog::getText(this, "Rename print group", "Name:", QLineEdit::Normal, q(name), &ok).trimmed();
            if (ok && !n.isEmpty() && n != q(name)) apply({QVariantMap{{"op", "rename_group"}, {"group", q(name)}, {"name", n}}});
        });
        button("Settings...", "Print settings and the PrusaSlicer template", [this, name] { editGroupSettings(name); });
        button("Delete", "Delete this group (its parts become ungrouped)",
               [this, name] { apply({QVariantMap{{"op", "delete_group"}, {"group", q(name)}}}); });
        button("Export 3MF", "Write this group as a 3MF for PrusaSlicer", [this, name] { emit exportRequested(q(root()), q(name)); });
    } else {
        head->addWidget(new QLabel("<span style='color:#7A5A00'>printed parts not in a group yet: drag them onto a group</span>"), 1);
    }
    v->addLayout(head);
    auto* body = new QWidget;
    auto* flow = new FlowLayout(body);
    for (auto& [part, count] : tiles) flow->addWidget(makeTile(part, count, group));
    if (tiles.empty()) flow->addWidget(new QLabel(group ? "<i>empty: drop parts here</i>" : "<i>every printed part is in a group</i>"));
    v->addWidget(body);
    s->dropped = [this, group](const std::string& part, const std::string& from) {
        const std::string to = group ? group->name : "";
        if (from == to) return;
        if (to.empty()) {   // back to Ungrouped: out of its group
            apply({QVariantMap{{"op", "assign"}, {"part", q(part)}, {"group", q(from)}, {"count", 0}}});
            return;
        }
        QVariantMap op{{"op", "move"}, {"part", q(part)}, {"to", q(to)}};
        if (!from.empty()) op["from"] = q(from);
        apply({op});
    };
    return s;
}

QWidget* PrintPlanPanel::makeTile(const std::string& part, int count, const bom::PlanGroup* group) {
    auto* t = new Tile;
    t->part = part;
    t->group = group ? group->name : "";
    t->setFrameShape(QFrame::StyledPanel);
    t->setFixedWidth(150);
    t->setCursor(Qt::OpenHandCursor);
    auto* v = new QVBoxLayout(t);
    v->setContentsMargins(6, 6, 6, 6);
    const bom::Part* p = nullptr;
    for (auto& x : data_->snapshot->parts)
        if (x.id == part) p = &x;
    auto* img = new QLabel;
    img->setFixedSize(136, 110);
    img->setAlignment(Qt::AlignCenter);
    if (p && !p->thumbnail.empty()) {
        QPixmap pm;
        pm.loadFromData(QByteArray::fromBase64(QByteArray::fromStdString(p->thumbnail)), "PNG");
        img->setPixmap(pm.scaled(136, 110, Qt::KeepAspectRatio, Qt::SmoothTransformation));
    } else {
        img->setText(p ? "(no picture)" : "missing");
    }
    v->addWidget(img);
    std::string name = p ? p->component.substr(p->component.rfind(':') == std::string::npos ? 0 : p->component.rfind(':') + 1) : part;
    if (p && p->body != p->layer) name += " " + p->body;
    auto* nl = new QLabel("<b>" + q(name).toHtmlEscaped() + "</b>");
    nl->setToolTip(q(part));
    v->addWidget(nl);
    if (p && !p->variant.empty()) v->addWidget(new QLabel("<span style='color:#666'>" + q(p->variant).toHtmlEscaped() + "</span>"));
    if (!p) {
        t->setStyleSheet("QFrame { background: #F6D0D0; }");
        auto* rm = new QPushButton("Remove");
        connect(rm, &QPushButton::clicked, this, [this, part, group] {
            if (group) apply({QVariantMap{{"op", "assign"}, {"part", q(part)}, {"group", q(group->name)}, {"count", 0}}});
        });
        v->addWidget(rm);
    } else {
        const int needed = p->quantity;
        auto* row = new QHBoxLayout;
        auto* badge = new QLabel(QString::fromUtf8("<b>×%1</b>").arg(count) + (count < needed || !group ? QString(" of %1").arg(needed) : QString()));
        row->addWidget(badge);
        if (group) {   // [PLAN-2] split: how many of this part this group prints
            auto* spin = new QSpinBox;
            spin->setRange(1, std::max(count, needed) + 8);
            spin->setValue(count);
            spin->setToolTip("How many this group prints; the rest goes back to Ungrouped (more than needed: spares)");
            const std::string g = group->name;
            connect(spin, &QSpinBox::editingFinished, this, [this, spin, part, g, count] {
                if (spin->value() != count)
                    apply({QVariantMap{{"op", "assign"}, {"part", q(part)}, {"group", q(g)}, {"count", spin->value()}}});
            });
            row->addWidget(spin);
        }
        v->addLayout(row);
    }
    t->clicked = [this, part] { showPart(part); };
    return t;
}

void PrintPlanPanel::showPart(const std::string& part) {
    shownPart_ = part;
    if (!data_ || !data_->snapshot || part.empty()) {
        detail_->setText("<i>Click a tile for its details.</i>");
        return;
    }
    const bom::Part* p = nullptr;
    for (auto& x : data_->snapshot->parts)
        if (x.id == part) p = &x;
    QString t = "<b>" + q(part).toHtmlEscaped() + "</b><br>";
    if (!p) {
        detail_->setText(t + "Not in the bill of materials any more: remove it from its groups.");
        return;
    }
    if (!p->thumbnail.empty()) t += "<img src='data:image/png;base64," + q(p->thumbnail) + "' width='160'><br>";
    if (!p->variant.empty()) t += "Variant: " + q(p->variant).toHtmlEscaped() + "<br>";
    t += QString("Needed: %1<br>").arg(p->quantity);
    for (auto& g : data_->plan.groups)
        for (auto& e : g.entries)
            if (e.part == part) t += QString("In %1: %2<br>").arg(q(g.name).toHtmlEscaped()).arg(e.count);
    t += QString("Box: %1 x %2 x %3 mm<br>").arg(p->size[0], 0, 'f', 1).arg(p->size[1], 0, 'f', 1).arg(p->size[2], 0, 'f', 1);
    t += "Material: " + q(p->material).toHtmlEscaped() + " (" + q(p->process) + ")<br>";
    if (auto it = data_->notes.find(part); it != data_->notes.end()) t += "Note: " + q(it->second).toHtmlEscaped() + "<br>";
    detail_->setText(t);
}

void PrintPlanPanel::editGroupSettings(const std::string& group) {
    const bom::PlanGroup* g = nullptr;
    for (auto& x : data_->plan.groups)
        if (x.name == group) g = &x;
    if (!g) return;
    QDialog dlg(this);
    dlg.setWindowTitle("Print group " + q(group));
    auto* f = new QFormLayout(&dlg);
    auto* settings = new QLineEdit(q(g->settings));
    settings->setPlaceholderText("e.g. PLA black, 0.2 mm, 3 perimeters");
    f->addRow("Settings:", settings);
    auto* row = new QHBoxLayout;
    auto* tmpl = new QLineEdit(q(g->templateFile));
    tmpl->setPlaceholderText("a PrusaSlicer project (.3mf) saved from its window");
    row->addWidget(tmpl, 1);
    auto* browse = new QPushButton("...");
    connect(browse, &QPushButton::clicked, &dlg, [&] {
        const QString file = QFileDialog::getOpenFileName(&dlg, "PrusaSlicer project", QString(), "3MF projects (*.3mf)");
        if (!file.isEmpty()) tmpl->setText(file);
    });
    row->addWidget(browse);
    f->addRow("Template:", row);
    auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    f->addRow(bb);
    if (dlg.exec() != QDialog::Accepted) return;
    apply({QVariantMap{{"op", "set_group"}, {"group", q(group)}, {"settings", settings->text().trimmed()},
                       {"template", tmpl->text().trimmed()}}});
}

} // namespace rc::app
