#include "app/BomPanel.h"

#include "api/PrintExport.h"
#include "eval/ComponentSystem.h"
#include "geom/Build.h"

#include <QDir>
#include <QFileDialog>
#include <QFrame>
#include <QFutureWatcher>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QMessageBox>
#include <QScrollArea>
#include <QSplitter>
#include <QVBoxLayout>

#include <map>
#include <set>

namespace rc::app {

namespace {
QString q(const std::string& s) { return QString::fromStdString(s); }

// [BOM-9] "Purchased", "Manufactured (FDM)", "None"; "Not declared" in red.
QString supplyText(const bom::Part& p) {
    if (p.purchased) return "Purchased";
    if (p.supply.empty()) return "Not declared";
    if (p.supply == "manufactured") {
        const QString proc = q(p.process);
        return "Manufactured" + (proc.isEmpty() ? QString() : " (" + (proc == "other" ? QString("other") : proc.toUpper()) + ")");
    }
    QString s = q(p.supply);
    if (!s.isEmpty()) s[0] = s[0].toUpper();
    return s;
}

QString sizeText(const std::array<double, 3>& s) {
    return QString("%1 x %2 x %3").arg(s[0], 0, 'f', 1).arg(s[1], 0, 'f', 1).arg(s[2], 0, 'f', 1);
}

// Sorts numbers as numbers (Quantity), the rest as text.
class Row : public QTreeWidgetItem {
public:
    using QTreeWidgetItem::QTreeWidgetItem;
    bool operator<(const QTreeWidgetItem& o) const override {
        const int c = treeWidget() ? treeWidget()->sortColumn() : 0;
        if (c == 0) return data(0, Qt::UserRole + 1).toInt() < o.data(0, Qt::UserRole + 1).toInt();
        return text(c).localeAwareCompare(o.text(c)) < 0;
    }
};
} // namespace

BomPanel::BomPanel(script::Session* session, QWidget* parent) : QWidget(parent), session_(session) {
    auto* l = new QVBoxLayout(this);
    auto* top = new QHBoxLayout;
    top->addWidget(new QLabel("Product:"));
    roots_ = new QComboBox;
    roots_->setMinimumContentsLength(20);
    top->addWidget(roots_);
    top->addStretch();
    laser_ = new QPushButton("Export laser parts...");
    laser_->setToolTip("Write each laser part's outline as DXF and SVG, for a laser cutter");
    top->addWidget(laser_);
    l->addLayout(top);

    // [BOM-9] The banner: no snapshot yet, or one that no longer matches the design.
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
    tree_ = new QTreeWidget;
    tree_->setHeaderLabels({"Quantity", "Part", "Supply", "Material", "Box (mm)"});
    tree_->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    tree_->setTreePosition(1);   // the expand arrows go with the part names, the quantities stay aligned
    tree_->setSortingEnabled(true);   // click a header to sort
    tree_->sortByColumn(1, Qt::AscendingOrder);
    split->addWidget(tree_);

    // The details: the preview on the top 30%, the rest in one scroll area (both directions).
    auto* detail = new QWidget;
    auto* dl = new QVBoxLayout(detail);
    dl->setContentsMargins(0, 0, 0, 0);
    view_ = new View3D;
    view_->setMinimumHeight(60);
    dl->addWidget(view_, 3);
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    auto* body = new QWidget;
    auto* sl = new QVBoxLayout(body);
    numbers_ = new QLabel;
    numbers_->setTextFormat(Qt::RichText);
    numbers_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    numbers_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    sl->addWidget(numbers_);
    copies_ = new QWidget;   // "Used by": a row per copy, in the one scroll area
    auto* cl = new QVBoxLayout(copies_);
    cl->setContentsMargins(0, 0, 0, 0);
    sl->addWidget(copies_);
    notesTitle_ = new QLabel("<b>Notes</b>");
    sl->addWidget(notesTitle_);
    note_ = new QPlainTextEdit;
    note_->setFixedHeight(90);
    note_->setMinimumWidth(200);
    note_->setPlaceholderText("Notes on this part (where to buy it, how to print it, ...)");
    sl->addWidget(note_);
    saveNote_ = new QPushButton("Keep note");
    saveNote_->setToolTip("Keep the note with the product's plans (written to disk with File > Save Project)");
    sl->addWidget(saveNote_, 0, Qt::AlignRight);
    sl->addStretch();
    scroll->setWidget(body);
    dl->addWidget(scroll, 7);
    split->addWidget(detail);
    split->setStretchFactor(0, 3);
    split->setStretchFactor(1, 2);
    l->addWidget(split, 1);

    sceneJob_ = std::make_unique<LatestJob<PartScene>>(this, [this](PartScene r) {
        if (r.part != shownPart_) return;
        view_->setScene(std::move(r.scene), false);
        view_->fitAll();
    });

    connect(roots_, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(tree_, &QTreeWidget::currentItemChanged, this, [this] {
        const QString id = tree_->currentItem() ? tree_->currentItem()->data(0, Qt::UserRole).toString() : QString();
        if (id.startsWith("group:")) showGroup(id.mid(6).toStdString());
        else showPart(selectedPart());
    });
    connect(saveNote_, &QPushButton::clicked, this, [this] {
        if (const bom::Part* p = selectedPart()) session_->setPartNote(root(), p->id, note_->toPlainText().trimmed().toStdString());
    });
    connect(update_, &QPushButton::clicked, this, [this] {
        const std::string r = root();
        if (r.empty() || updating_) return;
        updating_ = true;
        update_->setEnabled(false);
        bannerText_->setText(bannerText_->text() + " Updating...");
        auto* w = new QFutureWatcher<script::ToolReply>(this);
        connect(w, &QFutureWatcher<script::ToolReply>::finished, this, [this, w] {
            auto reply = w->result();
            w->deleteLater();
            updating_ = false;
            update_->setEnabled(true);
            if (reply.isError) QMessageBox::warning(this, "Bill of Materials", q(reply.text));
            refresh();
        });
        w->setFuture(session_->submitInternal("update_bom", QJsonObject{{"root", q(r)}}));
    });
    // [LASER-1] The laser parts as DXF and SVG: a folder, then the window's own job.
    connect(laser_, &QPushButton::clicked, this, [this] {
        const std::string r = root();
        if (r.empty()) return;
        auto project = session_->revisions().current().project;
        const QString dir = QFileDialog::getExistingDirectory(this, "Export the laser parts of " + q(r),
                                                              q(bom::defaultExportDirectory(*project, r) + "/laser"));
        if (dir.isEmpty()) return;
        QDir().mkpath(dir);
        laser_->setEnabled(false);
        auto* w = new QFutureWatcher<script::ToolReply>(this);
        connect(w, &QFutureWatcher<script::ToolReply>::finished, this, [this, w] {
            auto reply = w->result();
            w->deleteLater();
            laser_->setEnabled(true);
            if (reply.isError) QMessageBox::warning(this, "Export laser parts", q(reply.text));
            else QMessageBox::information(this, "Export laser parts", q(reply.text));
        });
        w->setFuture(session_->submitInternal("export_laser", QJsonObject{{"root", q(r)}, {"directory", dir}}));
    });
    connect(session_, &script::Session::bomChanged, this, [this] { refresh(); }, Qt::QueuedConnection);
    connect(session_, &script::Session::revisionChanged, this, [this] { refresh(); }, Qt::QueuedConnection);
    refresh();
}

std::string BomPanel::root() const { return roots_->currentText().toStdString(); }

void BomPanel::preselect(const std::string& component) {
    fillRoots();
    const int i = roots_->findText(q(component));
    if (i >= 0) roots_->setCurrentIndex(i);
}

void BomPanel::fillRoots() {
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

void BomPanel::refresh() {
    fillRoots();
    const std::string r = root();
    data_ = r.empty() ? std::nullopt : session_->bomStore().get(r);
    if (r.empty()) {
        bannerText_->setText("No product in this project. A product is a Component with will_generate_bom "
                             "(set_will_generate_bom in an edit).");
        update_->hide();
        banner_->show();
    } else if (!data_ || !data_->snapshot) {
        bannerText_->setText(q("There is no bill of materials of `" + r + "` yet."));
        update_->setText("Make it");
        update_->show();
        banner_->show();
    } else {
        const std::string why = bom::staleReason(*data_->snapshot, bom::stalenessKeys(*session_->revisions().current().project, r));
        if (why.empty()) {
            banner_->hide();
        } else {
            bannerText_->setText(q("The bill of materials is out of date: " + why + "."));
            update_->setText("Update");
            update_->show();
            banner_->show();
        }
    }
    fillTree();
}

void BomPanel::fillTree() {
    const QString selected = tree_->currentItem() ? tree_->currentItem()->data(0, Qt::UserRole).toString() : QString();
    QSignalBlocker block(tree_);
    tree_->setSortingEnabled(false);
    tree_->clear();
    variantNames_.clear();
    if (!data_ || !data_->snapshot) {
        tree_->setSortingEnabled(true);
        laser_->setEnabled(false);
        clearDetail();
        return;
    }
    std::map<std::string, std::vector<const bom::Part*>> byComponent;
    bool laser = false;
    for (auto& p : data_->snapshot->parts) {
        byComponent[p.component].push_back(&p);
        laser |= !p.purchased && p.process == "laser";
    }
    laser_->setEnabled(laser);
    QTreeWidgetItem* reselect = nullptr;
    auto fill = [&](QTreeWidgetItem* it, const bom::Part& p, const QString& label, int quantity) {
        it->setText(0, QString::number(quantity));
        it->setData(0, Qt::UserRole + 1, quantity);
        it->setTextAlignment(0, Qt::AlignRight | Qt::AlignVCenter);
        it->setText(1, label);
        it->setText(2, supplyText(p));
        it->setText(3, q(p.material));
        if (!p.purchased) it->setText(4, sizeText(p.size));
        it->setData(0, Qt::UserRole, q(p.id));
        it->setToolTip(1, q(p.id + (p.doc.empty() ? "" : "\n" + p.doc)));
        if (p.supply.empty() && !p.purchased)
            for (int c = 0; c < 5; ++c) it->setForeground(c, QColor("#C02020"));
        if (q(p.id) == selected) reselect = it;
    };
    for (auto& [comp, parts] : byComponent) {
        auto* top = new Row(tree_);
        int total = 0;
        for (auto* p : parts) total += p->quantity;
        if (parts.size() == 1) {
            fill(top, *parts.front(), q(comp), total);
            continue;
        }
        fill(top, *parts.front(), q(comp), total);
        top->setData(0, Qt::UserRole, q("group:" + comp));
        if (q("group:" + comp) == selected) reselect = top;
        for (auto* p : parts)   // the same material for all, or none shown
            if (p->material != parts.front()->material) top->setText(3, QString());
        top->setText(4, QString());
        std::set<std::string> bodies;
        std::map<std::string, int> numbered;   // per body
        for (auto* p : parts) bodies.insert(p->body);
        for (auto* p : parts)
            if (!p->variant.empty()) variantNames_[p->id] = "Variant #" + std::to_string(++numbered[p->body]);
        for (auto* p : parts) {
            auto* it = new Row(top);
            fill(it, *p, variantLabel(*p), p->quantity);
        }
    }
    tree_->setSortingEnabled(true);
    if (reselect) {
        tree_->setCurrentItem(reselect);
        const QString id = reselect->data(0, Qt::UserRole).toString();
        if (id.startsWith("group:")) showGroup(id.mid(6).toStdString());
        else showPart(selectedPart());
    } else {
        clearDetail();
    }
}

// A row under its Component: the body (when there are several) and "Variant #n" (when copies differ).
QString BomPanel::variantLabel(const bom::Part& p) const {
    std::set<std::string> bodies;
    if (data_ && data_->snapshot)
        for (auto& x : data_->snapshot->parts)
            if (x.component == p.component) bodies.insert(x.body);
    std::string label = bodies.size() > 1 ? p.body : "";
    if (auto it = variantNames_.find(p.id); it != variantNames_.end()) label += (label.empty() ? "" : ", ") + it->second;
    return q(label.empty() ? p.id : label);
}

const bom::Part* BomPanel::selectedPart() const {
    if (!data_ || !data_->snapshot || !tree_->currentItem()) return nullptr;
    const std::string id = tree_->currentItem()->data(0, Qt::UserRole).toString().toStdString();
    for (auto& p : data_->snapshot->parts)
        if (p.id == id) return &p;
    return nullptr;
}

void BomPanel::clearDetail() {
    auto* cl = static_cast<QVBoxLayout*>(copies_->layout());
    while (auto* item = cl->takeAt(0)) {
        delete item->widget();
        delete item;
    }
    shownPart_.clear();
    numbers_->setText("<i>Select a part.</i>");
    note_->clear();
    note_->setEnabled(false);
    saveNote_->setEnabled(false);
    for (QWidget* w : {static_cast<QWidget*>(notesTitle_), static_cast<QWidget*>(note_), static_cast<QWidget*>(saveNote_)})
        w->setVisible(true);
    view_->setScene(Scene{}, false);
}

// The modifiers from outside that cut this variant, with the Component that declares each.
QStringList BomPanel::cutsOf(const bom::Part& p) const {
    QStringList cuts;
    if (p.cutBy.empty() || p.copies.empty()) return cuts;
    auto project = session_->revisions().current().project;
    std::vector<const Component*> chain{project->component(root())};
    const std::string& path = p.copies.front();
    size_t from = 0;
    while (from < path.size() && chain.back()) {
        size_t to = path.find('/', from);
        if (to == std::string::npos) to = path.size();
        const Instance* in = chain.back()->instance(path.substr(from, to - from));
        chain.push_back(in ? project->component(in->component) : nullptr);
        from = to + 1;
    }
    for (auto& m : p.cutBy) {
        std::string owner;
        for (auto* c : chain)
            if (c)
                for (auto& md : c->modifiers)
                    if (md.name == m) owner = c->qualifiedName;
        cuts << q(m + (owner.empty() ? "" : " (in " + owner + ")")).toHtmlEscaped();
    }
    return cuts;
}

// [BOM-9] A Component with several parts: each variant (and body) with what makes it differ.
void BomPanel::showGroup(const std::string& component) {
    clearDetail();
    if (!data_ || !data_->snapshot) return;
    std::vector<const bom::Part*> parts;
    for (auto& p : data_->snapshot->parts)
        if (p.component == component) parts.push_back(&p);
    if (parts.empty()) return;
    int total = 0;
    for (auto* p : parts) total += p->quantity;
    QString n = "<b>" + q(component).toHtmlEscaped() + "</b><br>";
    n += "Supply: " + supplyText(*parts.front()) + "<br>";
    n += QString("Quantity: %1, in %2 kinds<br>").arg(total).arg(parts.size());
    n += "<table cellspacing=0 cellpadding=3>";
    for (auto* p : parts) {
        QString what;
        const QStringList cuts = cutsOf(*p);
        if (!cuts.isEmpty()) what = (p->variant.rfind("mirrored", 0) == 0 ? "a mirror image, cut by " : "cut by ") + cuts.join(", ");
        else if (p->variant == "plain") what = "not cut";
        else if (p->variant == "mirrored") what = "a mirror image of the others";
        else if (!p->variant.empty()) what = q(p->variant).toHtmlEscaped();
        else what = "body " + q(p->body).toHtmlEscaped();
        n += "<tr><td><b>" + variantLabel(*p).toHtmlEscaped() + "</b></td><td align=right>&times;" +
             QString::number(p->quantity) + "</td><td style='white-space:nowrap'>" + what + "</td></tr>";
    }
    n += "</table>";
    numbers_->setText(n);
    for (QWidget* w : {static_cast<QWidget*>(notesTitle_), static_cast<QWidget*>(note_), static_cast<QWidget*>(saveNote_)})
        w->setVisible(false);   // notes are per part: on the variants' rows
    shownPart_ = parts.front()->id;   // the preview shows the first kind
    requestScene(*parts.front());
}

void BomPanel::showPart(const bom::Part* p) {
    clearDetail();
    if (!p) return;
    shownPart_ = p->id;
    note_->setEnabled(true);
    saveNote_->setEnabled(true);
    const std::string r = root();
    auto project = session_->revisions().current().project;
    QString n = "<b>" + q(p->component).toHtmlEscaped() + "</b>";
    if (auto it = variantNames_.find(p->id); it != variantNames_.end()) n += ", " + q(it->second);
    n += "<br><span style='color:gray'>" + q(p->id).toHtmlEscaped() + "</span><br>";
    n += "Supply: " + supplyText(*p) + "<br>";
    if (!p->purchased) {
        n += QString("Volume: %1 cm&sup3;<br>").arg(p->volume / 1000.0, 0, 'f', 2);
        n += "Box: " + sizeText(p->size) + " mm<br>";
        n += "Material: " + q(p->material).toHtmlEscaped() + "<br>";
        std::string face;
        if (const Component* c = project->component(p->component))
            if (const Layer* l = c->layer(p->layer)) face = l->printFace;
        n += "Print face: " + (face.empty() ? QString("the largest planar face it can stand on") : q(face).toHtmlEscaped()) + "<br>";
    }
    n += QString("Quantity: %1<br><br><b>Used by</b>").arg(p->quantity);
    numbers_->setText(n);
    auto* cl = static_cast<QVBoxLayout*>(copies_->layout());
    for (auto& copy : p->copies) {
        auto* row = new QWidget;
        auto* rl = new QHBoxLayout(row);
        rl->setContentsMargins(0, 0, 0, 0);
        rl->addWidget(new QLabel(copy.empty() ? q("(the product's own body)") : q(copy)));
        auto* find = new QPushButton("Find in 3D");
        find->setToolTip("Open the product with this copy selected and framed, the rest ghosted");
        const bool instance = p->purchased && !copy.empty();
        const QString id = copy.empty() ? q("layer:" + p->layer) : instance ? q("instance:" + copy) : q("instance:" + copy + "/" + p->body);
        connect(find, &QPushButton::clicked, this, [this, r, id, instance] { emit findInView(q(r), id, instance); });
        rl->addWidget(find);
        rl->addStretch();
        cl->addWidget(row);
    }
    std::string note;
    if (data_)
        if (auto nit = data_->notes.find(p->id); nit != data_->notes.end()) note = nit->second;
    note_->setPlainText(q(note));
    requestScene(*p);
}

// The part in 3D, from the design as it is now (built in the background; cached).
void BomPanel::requestScene(const bom::Part& p) {
    auto project = session_->revisions().current().project;
    const std::string r = root();
    const std::string partId = p.id, inst = p.copies.empty() ? "" : p.copies.front(), body = p.body;
    const bool purchased = p.purchased;
    sceneJob_->request([project, r, partId, inst, body, purchased]() {
        PartScene out;
        out.part = partId;
        const Component* c = project->component(r);
        if (!c) return out;
        try {
            eval::ComponentSystem cs(*project, *c, project->resolvedFor(r));
            if (!cs.solve().converged) return out;
            auto built = geom::build(*project, cs);
            for (auto& b : built.bodies) {
                if (b.construction || b.reference || b.mesh.empty() || !b.route.empty()) continue;
                const bool match = purchased ? (inst.empty() || b.instance == inst || b.instance.rfind(inst + "/", 0) == 0)
                                             : (b.instance == inst && b.name == body);
                if (!match) continue;
                SceneBody sb;
                sb.id = "body:" + b.name;
                sb.label = partId;
                sb.colour = QColor(QString::fromStdString(b.colour));
                sb.mesh = b.mesh;
                out.scene.bodies.push_back(std::move(sb));
            }
        } catch (...) {
        }
        return out;
    });
}

} // namespace rc::app
