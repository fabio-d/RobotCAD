#include "app/BomPanel.h"

#include "eval/ComponentSystem.h"
#include "geom/Build.h"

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

std::string supplyText(const bom::Part& p) {
    if (p.purchased) return "purchased";
    if (p.supply.empty()) return "not declared";
    if (p.supply == "manufactured") return "manufactured: " + p.process;
    return p.supply;
}

QString sizeText(const std::array<double, 3>& s) {
    return QString("%1 x %2 x %3").arg(s[0], 0, 'f', 1).arg(s[1], 0, 'f', 1).arg(s[2], 0, 'f', 1);
}
} // namespace

BomPanel::BomPanel(script::Session* session, QWidget* parent) : QWidget(parent), session_(session) {
    auto* l = new QVBoxLayout(this);
    auto* top = new QHBoxLayout;
    top->addWidget(new QLabel("Product:"));
    roots_ = new QComboBox;
    roots_->setMinimumContentsLength(20);
    top->addWidget(roots_);
    top->addSpacing(12);
    top->addWidget(new QLabel("Show:"));
    supply_ = new QComboBox;
    supply_->addItems({"All", "Purchased", "Manufactured"});
    top->addWidget(supply_);
    process_ = new QComboBox;
    process_->addItems({"Any process", "fdm", "resin", "laser", "cnc", "other"});
    top->addWidget(process_);
    top->addStretch();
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
    tree_->setHeaderLabels({"Part", "Qty", "Supply", "Material", "Box (mm)"});
    tree_->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    split->addWidget(tree_);

    auto* detail = new QWidget;
    auto* dl = new QVBoxLayout(detail);
    view_ = new View3D;
    view_->setMinimumHeight(240);
    dl->addWidget(view_, 2);
    numbers_ = new QLabel;
    numbers_->setTextFormat(Qt::RichText);
    numbers_->setWordWrap(true);
    dl->addWidget(numbers_);
    dl->addWidget(new QLabel("<b>Used by</b>"));
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    copies_ = new QWidget;
    new QVBoxLayout(copies_);
    scroll->setWidget(copies_);
    scroll->setMaximumHeight(160);
    dl->addWidget(scroll);
    cuts_ = new QLabel;
    cuts_->setWordWrap(true);
    dl->addWidget(cuts_);
    dl->addWidget(new QLabel("<b>Notes</b>"));
    note_ = new QPlainTextEdit;
    note_->setMaximumHeight(90);
    note_->setPlaceholderText("Notes on this part (where to buy it, how to print it, ...)");
    dl->addWidget(note_);
    saveNote_ = new QPushButton("Keep note");
    saveNote_->setToolTip("Keep the note with the product's plans (written to disk with File > Save)");
    dl->addWidget(saveNote_, 0, Qt::AlignRight);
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
    connect(supply_, &QComboBox::currentIndexChanged, this, [this] { fillTree(); });
    connect(process_, &QComboBox::currentIndexChanged, this, [this] { fillTree(); });
    connect(tree_, &QTreeWidget::currentItemChanged, this, [this] { showPart(selectedPart()); });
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
        w->setFuture(session_->submit("update_bom", QJsonObject{{"root", q(r)}}, "ui"));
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
    tree_->clear();
    if (!data_ || !data_->snapshot) {
        showPart(nullptr);
        return;
    }
    const int sf = supply_->currentIndex();
    const QString pf = process_->currentIndex() > 0 ? process_->currentText() : QString();
    std::map<std::string, std::vector<const bom::Part*>> byComponent;
    for (auto& p : data_->snapshot->parts) {
        if (sf == 1 && !p.purchased) continue;
        if (sf == 2 && (p.purchased || p.supply != "manufactured")) continue;
        if (!pf.isEmpty() && q(p.process) != pf) continue;
        byComponent[p.component].push_back(&p);
    }
    QTreeWidgetItem* reselect = nullptr;
    auto fill = [&](QTreeWidgetItem* it, const bom::Part& p, const QString& label) {
        it->setText(0, label);
        it->setText(1, QString::number(p.quantity));
        it->setText(2, q(supplyText(p)));
        it->setText(3, q(p.material));
        if (!p.purchased) it->setText(4, sizeText(p.size));
        it->setData(0, Qt::UserRole, q(p.id));
        it->setToolTip(0, q(p.id + (p.doc.empty() ? "" : "\n" + p.doc)));
        if (p.supply.empty())
            for (int c = 0; c < 5; ++c) it->setForeground(c, QColor("#C02020"));
        if (q(p.id) == selected) reselect = it;
    };
    for (auto& [comp, parts] : byComponent) {
        auto* top = new QTreeWidgetItem(tree_);
        int total = 0;
        for (auto* p : parts) total += p->quantity;
        if (parts.size() == 1) {
            fill(top, *parts.front(), q(comp));
            continue;
        }
        fill(top, *parts.front(), q(comp));
        top->setText(0, q(comp) + QString::fromUtf8(" ×") + QString::number(total));
        top->setText(1, QString::number(total));
        top->setData(0, Qt::UserRole, QString());
        std::set<std::string> bodies;
        for (auto* p : parts) bodies.insert(p->body);
        for (auto* p : parts) {
            auto* it = new QTreeWidgetItem(top);
            std::string label = bodies.size() > 1 ? p->body : "";
            if (!p->variant.empty()) label += (label.empty() ? "" : ", ") + p->variant;
            fill(it, *p, q(label.empty() ? p->id : label) + QString::fromUtf8(" ×") + QString::number(p->quantity));
        }
    }
    if (reselect) {
        tree_->setCurrentItem(reselect);
        showPart(selectedPart());
    } else {
        showPart(nullptr);
    }
}

const bom::Part* BomPanel::selectedPart() const {
    if (!data_ || !data_->snapshot || !tree_->currentItem()) return nullptr;
    const std::string id = tree_->currentItem()->data(0, Qt::UserRole).toString().toStdString();
    for (auto& p : data_->snapshot->parts)
        if (p.id == id) return &p;
    return nullptr;
}

void BomPanel::showPart(const bom::Part* p) {
    auto* cl = static_cast<QVBoxLayout*>(copies_->layout());
    while (auto* item = cl->takeAt(0)) {
        delete item->widget();
        delete item;
    }
    shownPart_ = p ? p->id : "";
    note_->setEnabled(p != nullptr);
    saveNote_->setEnabled(p != nullptr);
    if (!p) {
        numbers_->setText("<i>Select a part.</i>");
        cuts_->clear();
        note_->clear();
        view_->setScene(Scene{}, false);
        return;
    }
    const std::string r = root();
    auto project = session_->revisions().current().project;
    QString n = "<b>" + q(p->id).toHtmlEscaped() + "</b><br>";
    if (!p->variant.empty()) n += "Variant: " + q(p->variant).toHtmlEscaped() + "<br>";
    n += "Supply: " + q(supplyText(*p)) + "<br>";
    if (!p->purchased) {
        n += QString("Volume: %1 cm&sup3;<br>").arg(p->volume / 1000.0, 0, 'f', 2);
        n += "Box: " + sizeText(p->size) + " mm<br>";
        n += "Material: " + q(p->material).toHtmlEscaped() + "<br>";
        std::string face;
        if (const Component* c = project->component(p->component))
            if (const Layer* l = c->layer(p->layer)) face = l->printFace;
        n += "Print face: " + (face.empty() ? QString("the largest planar face it can stand on") : q(face).toHtmlEscaped()) + "<br>";
    }
    n += QString("Quantity: %1").arg(p->quantity);
    numbers_->setText(n);
    for (auto& copy : p->copies) {
        auto* row = new QWidget;
        auto* rl = new QHBoxLayout(row);
        rl->setContentsMargins(0, 0, 0, 0);
        rl->addWidget(new QLabel(copy.empty() ? q("(the product's own body)") : q(copy)), 1);
        auto* find = new QPushButton("Find in 3D");
        const QString id = p->purchased ? q("instance:" + copy) : q("instance:" + copy + "/" + p->body);
        const QString own = q("layer:" + p->layer);
        connect(find, &QPushButton::clicked, this, [this, r, id, own, copy] { emit findInView(q(r), copy.empty() ? own : id); });
        rl->addWidget(find);
        cl->addWidget(row);
    }
    cl->addStretch();
    // The modifiers from outside that cut this variant, with the Component that declares each.
    QStringList cuts;
    if (!p->cutBy.empty() && !p->copies.empty()) {
        std::vector<const Component*> chain{project->component(r)};
        const std::string& path = p->copies.front();
        size_t from = 0;
        while (from < path.size() && chain.back()) {
            size_t to = path.find('/', from);
            if (to == std::string::npos) to = path.size();
            const Instance* in = chain.back()->instance(path.substr(from, to - from));
            chain.push_back(in ? project->component(in->component) : nullptr);
            from = to + 1;
        }
        for (auto& m : p->cutBy) {
            std::string owner;
            for (auto* c : chain)
                if (c)
                    for (auto& md : c->modifiers)
                        if (md.name == m) owner = c->qualifiedName;
            cuts << q(m + (owner.empty() ? "" : " (in " + owner + ")")).toHtmlEscaped();
        }
    }
    cuts_->setText(cuts.isEmpty() ? QString() : "<b>Cut by</b> " + cuts.join(", "));
    std::string note;
    if (data_)
        if (auto nit = data_->notes.find(p->id); nit != data_->notes.end()) note = nit->second;
    note_->setPlainText(q(note));
    // The part in 3D, from the design as it is now (built in the background; cached).
    const std::string partId = p->id, inst = p->copies.empty() ? "" : p->copies.front(), body = p->body;
    const bool purchased = p->purchased;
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
                if (b.construction || b.reference || b.mesh.empty()) continue;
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
